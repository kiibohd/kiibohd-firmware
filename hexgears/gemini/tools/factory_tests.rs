use std::{cell::Cell, convert::Infallible};

use embedded_hal::digital::{ErrorType, InputPin, OutputPin};
use kll_core::{
    CapabilityEvent, CapabilityRun, StorageOperation, TriggerEvent,
    layout::{LayerLookup, LayerState, TriggerEventIterator},
    pixel::{AnimationControl, GammaControl, LedControl},
    trigger::Phro,
};

use crate::{
    factory_lighting::{Action, DEFAULT_FRAME_MS, FactoryLighting},
    kll::*,
    layout::{COLS, ROWS, USAGES},
    led_map::{KEYS, LOCKS, TEST_PIXELS, UNDERGLOW, WAVES},
    lighting::{BRIGHTNESS_LIMIT, CHANNELS, Mode},
    matrix::Matrix,
};

struct Column<'a>(usize, &'a Cell<Option<usize>>);
impl ErrorType for Column<'_> {
    type Error = Infallible;
}
impl OutputPin for Column<'_> {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        if self.1.get() == Some(self.0) {
            self.1.set(None);
        }
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        assert!(self.1.replace(Some(self.0)).is_none());
        Ok(())
    }
}

struct Row<'a>(
    usize,
    &'a Cell<Option<usize>>,
    &'a Cell<[[bool; COLS]; ROWS]>,
);
impl ErrorType for Row<'_> {
    type Error = Infallible;
}
impl InputPin for Row<'_> {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.2.get()[self.0][self.1.get().unwrap()])
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(!self.is_high()?)
    }
}

#[test]
fn scans_every_factory_position_and_filters_bounce_across_timer_wrap() {
    let column = Cell::new(None);
    let switches = Cell::new([[false; COLS]; ROWS]);
    let mut matrix = Matrix::new(
        std::array::from_fn(|i| Column(i, &column)),
        std::array::from_fn(|i| Row(i, &column, &switches)),
    );
    assert!(matrix.event_at(0).is_none());
    assert!(matrix.event_at(115).is_none());
    let populated: Vec<_> = USAGES
        .iter()
        .flatten()
        .enumerate()
        .filter_map(|(i, &key)| (key != 0).then_some(i as u16 + 1))
        .collect();
    assert_eq!(populated.len(), 87);
    for index in 1..=114 {
        assert_eq!(
            matrix.event_at(index).is_some(),
            populated.contains(&(index as u16))
        );
    }
    assert!(matches!(
        matrix.event_at(108),
        Some(TriggerEvent::Switch {
            state: Phro::Off,
            ..
        })
    ));

    matrix.press_ms = 4;
    matrix.release_ms = 9;
    let mut sweep = |now, closed, wake| {
        switches.set([[closed; COLS]; ROWS]);
        let mut events = Vec::new();
        for col in 0..COLS {
            assert_eq!(column.get(), Some(col));
            let (samples, complete) = matrix.scan(now);
            assert_eq!(complete, col == COLS - 1);
            events.extend(samples.into_iter().flatten());
        }
        assert_eq!(matrix.take_wake_request(), wake);
        assert!(!matrix.take_wake_request());
        events
    };
    assert!(sweep(u32::MAX - 5, true, false).is_empty());
    assert!(sweep(u32::MAX - 4, false, false).is_empty());
    assert!(sweep(u32::MAX - 2, true, false).is_empty());
    assert!(sweep(0, true, false).is_empty());
    let check = |events: Vec<TriggerEvent>, expected| {
        let mut indices = Vec::new();
        for event in events {
            let TriggerEvent::Switch { index, state, .. } = event else {
                panic!("{event:?}")
            };
            assert_eq!(state, expected);
            indices.push(index);
        }
        indices.sort_unstable();
        assert_eq!(indices, populated);
    };
    check(sweep(1, true, true), Phro::Press);
    check(sweep(2, false, false), Phro::Hold);
    check(sweep(10, false, false), Phro::Hold);
    check(sweep(11, false, false), Phro::Release);
    assert!(sweep(12, false, false).is_empty());
    assert!(matches!(
        matrix.event_at(108),
        Some(TriggerEvent::Switch {
            state: Phro::Off,
            ..
        })
    ));
}

type State = LayerState<'static, 256, 32, 16, 8, 64, 64, 16>;

fn tick(state: &mut State, keys: &[(u16, Phro)]) -> Vec<CapabilityRun> {
    for &(index, state_in) in keys {
        state
            .process_trigger::<64>(TriggerEvent::Switch {
                index,
                state: state_in,
                last_state: 0,
            })
            .unwrap();
    }
    let mut result = Vec::new();
    state.finish_scan::<64, 1>(
        &|_| TriggerEventIterator::new(Default::default()),
        |action, state| {
            result.push(action);
            if let CapabilityRun::LayerState {
                layer,
                layer_state,
                state: event,
            } = action
            {
                let change =
                    state.set_layer_flag(layer, layer_state, event == CapabilityEvent::Initial);
                if change != TriggerEvent::None {
                    state.process_trigger::<64>(change).unwrap();
                    return true;
                }
            }
            false
        },
    );
    result
}

#[test]
fn factory_layers_emit_usb_controls_and_release_held_actions() {
    use CapabilityEvent::{Initial, Last};
    let mut state = State::new(
        LayerLookup::new(
            LAYER_LOOKUP,
            TRIGGER_GUIDES,
            RESULT_GUIDES,
            TRIGGER_RESULT_MAPPING,
            &[0],
        ),
        0,
    );
    let volume = tick(&mut state, &[(17, Phro::Press)]);
    assert!(
        volume
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidKeyboard { state: Initial, .. })),
        "{volume:?}"
    );
    assert!(
        volume
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidConsumerControl { state: Initial, .. })),
        "{volume:?}"
    );
    tick(&mut state, &[(17, Phro::Release)]);
    let layer = tick(&mut state, &[(108, Phro::Press)]);
    assert!(layer.iter().any(|a| matches!(
        a,
        CapabilityRun::LayerState {
            layer: 1,
            state: Initial,
            ..
        }
    )));
    let media = tick(&mut state, &[(17, Phro::Press)]);
    assert!(
        media
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidConsumerControl { state: Initial, .. }))
    );
    assert!(
        !media
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidKeyboard { .. }))
    );
    let system = tick(&mut state, &[(86, Phro::Press)]);
    assert!(
        system
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidSystemControl { state: Initial, .. })),
        "{system:?}"
    );
    let system_release = tick(&mut state, &[(86, Phro::Release)]);
    assert!(
        system_release
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidSystemControl { state: Last, .. }))
    );
    let dfu = tick(&mut state, &[(1, Phro::Press)]);
    assert!(
        dfu.iter()
            .any(|a| matches!(a, CapabilityRun::McuFlashMode { state: Initial })),
        "{dfu:?}"
    );
    tick(&mut state, &[(1, Phro::Release)]);
    let protocol = tick(&mut state, &[(3, Phro::Press)]);
    assert!(
        protocol
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidProtocol { state: Initial, .. }))
    );
    let nested = tick(&mut state, &[(90, Phro::Press)]);
    assert!(nested.iter().any(|a| matches!(
        a,
        CapabilityRun::LayerState {
            layer: 2,
            state: Initial,
            ..
        }
    )));
    let wave = tick(&mut state, &[(8, Phro::Press)]);
    assert!(
        wave.iter().any(|a| matches!(
            a,
            CapabilityRun::Rotate {
                index: 6,
                increment: 1,
                state: Initial
            }
        )),
        "{wave:?}"
    );
    tick(&mut state, &[(8, Phro::Release), (90, Phro::Release)]);
    let save = tick(&mut state, &[(13, Phro::Press)]);
    assert!(
        save.iter().any(|a| matches!(
            a,
            CapabilityRun::StorageControl {
                operation: StorageOperation::Save,
                state: Initial
            }
        )),
        "{save:?}"
    );
    tick(&mut state, &[(108, Phro::Release)]);
    let released = tick(&mut state, &[(17, Phro::Release)]);
    assert!(
        released
            .iter()
            .any(|a| matches!(a, CapabilityRun::HidConsumerControl { state: Last, .. }))
    );
}

fn pixel(frames: &[[u8; CHANNELS]; 2], pixel: &[usize; 3]) -> [u8; 3] {
    pixel.map(|index| frames[index / CHANNELS][index % CHANNELS])
}

#[test]
fn factory_waves_pause_rotate_restore_and_keep_host_lock_lamps() {
    let mut board = FactoryLighting::default();
    assert_eq!(board.lights.mode, Mode::Rainbow);
    assert_eq!(board.frame_ms, DEFAULT_FRAME_MS);
    let initial = board.frames();
    for _ in 0..8 {
        board.advance();
    }
    assert_ne!(board.frames(), initial);
    board.apply(Action::Animate(AnimationControl::Pause));
    let paused = board.frames();
    for _ in 0..8 {
        board.advance();
    }
    assert_eq!(board.frames(), paused);
    board.apply(Action::Animate(AnimationControl::Forward));
    for _ in WAVES {
        board.apply(Action::Rotate(6, 1));
        board.frames();
    }
    assert_eq!(board.lights.mode, Mode::Rainbow);
    board.apply(Action::Rotate(0, 1));
    board.apply(Action::Rotate(1, -1));
    let grouped = board.frames();
    assert_eq!(pixel(&grouped, &KEYS[0]), pixel(&grouped, &KEYS[1]));
    assert_ne!(pixel(&grouped, &KEYS[0]), pixel(&grouped, &UNDERGLOW[0]));
    board.set_layers(2);
    assert_ne!(board.frames(), grouped);
    board.set_layers(4);
    board.frames();

    for index in [2, 3, 5] {
        board.apply(Action::Rotate(index, 1));
        board.apply(Action::Rotate(index, -2));
    }
    for index in [8, 9] {
        board.apply(Action::Rotate(index, -1));
    }
    for _ in 0..900 {
        board.advance();
        board.frames();
    }
    board.apply(Action::Rotate(255, 1));
    board.apply(Action::Rotate(7, 1));
    assert_ne!(pixel(&board.frames(), &TEST_PIXELS.unwrap()[0]), [0; 3]);
    board.press_ms = 7;
    board.release_ms = 15;
    let settings = board.encode();
    board.reset();
    board.restore(settings);
    assert_eq!(board.encode(), settings);
    assert_eq!(board.lights.mode, Mode::Test);
    board.apply(Action::Rotate(6, 1));
    board.apply(Action::Animate(AnimationControl::Reset));

    board.lights.locks = 0b111;
    board.apply(Action::Led(LedControl::DisableLeds, 0));
    let dark = board.frames();
    for &(bit, address) in LOCKS {
        assert_ne!(board.lights.locks & (1 << bit), 0);
        assert_eq!(pixel(&dark, &address), [155; 3]);
    }
    board.reset();
    assert_eq!(board.lights.locks, 0b111);
    assert_eq!(board.lights.mode, Mode::Rainbow);
    board.restore([255; crate::LIGHTING_SETTINGS_LENGTH]);
    assert_eq!(board.press_ms, 50);
    assert_eq!(board.release_ms, 50);
    assert_eq!(board.frame_ms, 255);
    board.frames();
}

#[test]
fn brightness_gamma_effect_speed_and_solid_color_controls() {
    let mut board = FactoryLighting::default();
    board.apply(Action::Led(LedControl::BrightnessSet, 0));
    assert_eq!(board.lights.brightness, 0);
    board.apply(Action::Led(LedControl::BrightnessIncrease, 255));
    assert_eq!(board.lights.brightness, BRIGHTNESS_LIMIT);
    board.apply(Action::Led(LedControl::BrightnessDecrease, 255));
    assert_eq!(board.lights.brightness, 0);
    board.apply(Action::Led(LedControl::BrightnessDefault, 0));
    board.lights.mode = Mode::Solid;
    board.lights.keys = [80, 0, 0];
    board.lights.underglow = [0, 0, 200];
    board.apply(Action::Gamma(GammaControl::Disable));
    let linear = board.frames();
    assert_eq!(pixel(&linear, &KEYS[0])[1..], [0, 0]);
    board.apply(Action::Gamma(GammaControl::Enable));
    assert_ne!(board.frames(), linear);
    board.apply(Action::Gamma(GammaControl::Toggle));
    assert_eq!(board.frames(), linear);
    board.apply(Action::Led(LedControl::FpsSet, 0));
    assert_eq!(board.frame_ms, 5);
    board.apply(Action::Led(LedControl::FpsDecrease, 4));
    assert_eq!(board.frame_ms, 9);
    board.apply(Action::Led(LedControl::FpsIncrease, 8));
    assert_eq!(board.frame_ms, 5);
    board.apply(Action::Led(LedControl::FpsDefault, 0));
    assert_eq!(board.frame_ms, DEFAULT_FRAME_MS);
    board.apply(Action::Led(LedControl::ToggleLeds, 0));
    assert_eq!(board.lights.mode, Mode::Off);
    board.apply(Action::Led(LedControl::ToggleLeds, 0));
    assert_ne!(board.lights.mode, Mode::Off);
    board.apply(Action::Led(LedControl::EnableLeds, 0));
    board.apply(Action::Animate(AnimationControl::PauseResume));
    assert!(board.lights.paused);
}

#[test]
fn manual_usb_swap_waits_for_ack_even_with_an_active_host() {
    let now = u32::MAX - 30;
    let mut ports = crate::usb_ports::UsbPorts::new(now);
    ports.request_switch(now);
    assert!(!ports.should_switch(18, true));
    assert!(ports.should_switch(19, true));
    assert!(!ports.should_switch(20, false));
}

#[test]
fn standalone_lighting_reset_restarts_phase() {
    let mut board = FactoryLighting::default();
    let mut phase = 5;
    crate::lighting_controls::apply(
        crate::lighting_controls::Action::Animate(AnimationControl::Reset),
        &mut board.lights,
        &mut phase,
        &mut board.frame_ms,
    );
    assert_eq!(phase, 0);
}
