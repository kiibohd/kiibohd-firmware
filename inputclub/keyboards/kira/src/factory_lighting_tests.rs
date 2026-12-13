use super::*;
use crate::lighting::{BRIGHTNESS_LIMIT, Mode};
use kll_core::pixel::{AnimationControl, GammaControl, LedControl};

#[test]
fn factory_controls_preserve_modes_and_bound_frame_timing() {
    let mut state = Lighting::default();
    let mut phase = 99;
    let mut period = DEFAULT_FRAME_MS;
    let mut act = |action| {
        apply(action, &mut state, &mut phase, &mut period);
        (state, phase, period)
    };
    assert_eq!(
        act(Action::Led(LedControl::DisableLeds, 255)).0.mode,
        Mode::Off
    );
    assert_eq!(
        act(Action::Led(LedControl::ToggleLeds, 0)).0.mode,
        Mode::Kira
    );
    assert_eq!(
        act(Action::Led(LedControl::ToggleLeds, 0)).0.mode,
        Mode::Off
    );
    assert_eq!(
        act(Action::Led(LedControl::EnableLeds, 255)).0.mode,
        Mode::Kira
    );
    assert_eq!(
        act(Action::Led(LedControl::BrightnessDecrease, 255))
            .0
            .brightness,
        0
    );
    assert_eq!(
        act(Action::Led(LedControl::BrightnessIncrease, 255))
            .0
            .brightness,
        BRIGHTNESS_LIMIT
    );
    assert_eq!(
        act(Action::Led(LedControl::BrightnessSet, 0)).0.brightness,
        0
    );
    assert_eq!(
        act(Action::Led(LedControl::BrightnessDefault, 0))
            .0
            .brightness,
        BRIGHTNESS_LIMIT
    );
    assert_eq!(
        act(Action::Led(LedControl::FpsIncrease, 255)).2,
        MIN_FRAME_MS
    );
    assert_eq!(act(Action::Led(LedControl::FpsSet, 20)).2, 20);
    assert_eq!(act(Action::Led(LedControl::FpsDecrease, 255)).2, 255);
    assert_eq!(
        act(Action::Led(LedControl::FpsDefault, 0)).2,
        DEFAULT_FRAME_MS
    );
    assert!(act(Action::Animate(AnimationControl::Pause)).0.paused);
    assert!(!act(Action::Animate(AnimationControl::PauseResume)).0.paused);
    assert!(act(Action::Animate(AnimationControl::Pause)).0.paused);
    assert!(!act(Action::Animate(AnimationControl::Forward)).0.paused);
    assert_eq!(act(Action::Animate(AnimationControl::ForwardOne)).1, 99);
    assert_eq!(act(Action::Animate(AnimationControl::Reset)).1, 0);
    assert_eq!(act(Action::Gamma(GammaControl::Enable)).0.settings()[7], 1);
    assert_eq!(act(Action::Gamma(GammaControl::Toggle)).0.settings()[7], 0);
    assert_eq!(act(Action::Gamma(GammaControl::Disable)).0.settings()[7], 0);
}

#[test]
fn profile_round_trips_and_checks_frame_period() {
    let mut lighting = Lighting::default();
    lighting.set_gamma(true);
    let saved = encode(lighting, 23);
    let mut restored = Lighting::default();
    let mut period = 0;
    restore(&mut restored, &mut period, saved);
    assert_eq!(restored.settings(), lighting.settings());
    assert_eq!(period, 23);
    restore(&mut restored, &mut period, encode(lighting, 0));
    assert_eq!(period, DEFAULT_FRAME_MS);
}
