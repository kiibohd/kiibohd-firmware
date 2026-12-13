use crate::{board, layout, startup};
use board::{COLS, ROWS};
use core::panic::PanicInfo;
use cortex_m_rt as _;
use embedded_hal::digital::{InputPin, OutputPin};
use heapless::{
    spsc::{Producer, Queue},
    Vec,
};
use kiibohd_hid_io::{CommandInterface, HidIoCommandId, KiibohdCommandInterface};
use kiibohd_usb::{CtrlState, HidCountryCode, HidInterface, KeyState, LedState};
use kll_core::{
    layout::{LayerLookup, LayerState, TriggerEventIterator},
    trigger::Phro,
    CapabilityRun, TriggerEvent,
};
use mk20dx_hal::{pac, prelude::*, timer::PitChannel, usb::UsbBus};
use static_cell::StaticCell;
use usb_device::{bus::UsbBusAllocator, prelude::*};

#[panic_handler]
fn panic(_: &PanicInfo<'_>) -> ! {
    loop {
        cortex_m::asm::wfi();
    }
}

const KEY_QUEUE: usize = 128;
const CTRL_QUEUE: usize = 8;
const LOOKUPS: usize = 32;
const MESSAGE: usize = kiibohd_hid_io::MESSAGE_LEN;
type Keyboard = HidInterface<'static, UsbBus, KEY_QUEUE, 8, 0, CTRL_QUEUE>;
type Kll = LayerState<'static, 256, 32, 4, 4, 64, 64, 16>;
type Hidio = CommandInterface<Identity, 3, 3, 64, MESSAGE, 277, 4>;

struct Identity;
impl KiibohdCommandInterface<MESSAGE> for Identity {
    fn h0001_device_name(&self) -> Option<&str> {
        Some(board::NAME)
    }
    fn h0001_firmware_name(&self) -> Option<&str> {
        Some("kiibohd-firmware")
    }
    fn h0001_device_vendor(&self) -> Option<&str> {
        Some(board::MANUFACTURER)
    }
}

#[derive(Clone, Copy)]
struct Switch {
    pressed: bool,
    pending: u8,
    age: u32,
}
impl Switch {
    const NEW: Self = Self {
        pressed: false,
        pending: 0,
        age: 0,
    };
    fn sample(&mut self, high: bool) -> Phro {
        self.age = self.age.saturating_add(1);
        if high != self.pressed {
            self.pending += 1;
            if self.pending >= 5 {
                self.pressed = high;
                self.pending = 0;
                self.age = 0;
                return if high { Phro::Press } else { Phro::Release };
            }
        } else {
            self.pending = 0;
        }
        if self.pressed {
            Phro::Hold
        } else {
            Phro::Off
        }
    }
}

#[rtic::app(device = mk20dx_hal, peripherals = false)]
mod app {
    use super::*;

    #[shared]
    struct Shared {
        usb: UsbDevice<'static, UsbBus>,
        hid: Keyboard,
    }
    #[local]
    struct Local {
        timer: PitChannel<0>,
        sense: [board::Sense; ROWS],
        strobe: [board::Strobe; COLS],
        switches: [[Switch; COLS]; ROWS],
        cycles_per_us: u32,
        layers: Kll,
        keys: Producer<'static, KeyState, KEY_QUEUE>,
        control: Producer<'static, CtrlState, CTRL_QUEUE>,
        hidio: Hidio,
    }

    #[init]
    fn init(_: init::Context) -> (Shared, Local) {
        let dp = pac::Peripherals::take().unwrap();
        let clocks = dp.mcg.constrain().freeze(board::osc!(dp), &dp.sim);
        let (sense, mut strobe) = board::configure_matrix!(dp);
        for pin in &mut strobe {
            pin.set_low().unwrap();
        }
        static USB: StaticCell<UsbBusAllocator<UsbBus>> = StaticCell::new();
        let bus = USB.init(UsbBusAllocator::new(dp.usb0.usb_bus(&dp.sim, &clocks)));
        static KEYS: StaticCell<Queue<KeyState, KEY_QUEUE>> = StaticCell::new();
        static CONTROL: StaticCell<Queue<CtrlState, CTRL_QUEUE>> = StaticCell::new();
        static LEDS: StaticCell<Queue<LedState, 8>> = StaticCell::new();
        let (keys, key_events) = KEYS.init(Queue::new()).split();
        let (control, control_events) = CONTROL.init(Queue::new()).split();
        let (led_events, _) = LEDS.init(Queue::new()).split();
        let hid = Keyboard::new(
            bus,
            HidCountryCode::NotSupported,
            key_events,
            led_events,
            control_events,
        );
        let usb = UsbDeviceBuilder::new(bus, UsbVidPid(board::VID, board::PID))
            .strings(&[StringDescriptors::default()
                .manufacturer(board::MANUFACTURER)
                .product(board::NAME)])
            .unwrap()
            .max_packet_size_0(64)
            .unwrap()
            .supports_remote_wakeup(true)
            .build();
        let hidio = Hidio::new(
            &[
                HidIoCommandId::SupportedIds,
                HidIoCommandId::GetInfo,
                HidIoCommandId::TestPacket,
            ],
            Identity,
        )
        .unwrap();
        let mut timer = dp.pit.split(&dp.sim, &clocks).ch0;
        timer.start_ticks(clocks.bus_clk().to_raw() / 1000 - 1);
        timer.enable_interrupt();
        let lookup = LayerLookup::new(
            layout::LAYER_LOOKUP,
            layout::TRIGGER_GUIDES,
            layout::RESULT_GUIDES,
            layout::TRIGGER_RESULT_MAPPING,
            layout::LOOP_CONDITION_LOOKUP,
        );
        (
            Shared { usb, hid },
            Local {
                timer,
                sense,
                strobe,
                switches: [[Switch::NEW; COLS]; ROWS],
                cycles_per_us: clocks.core_clk().to_raw() / 1_000_000,
                layers: Kll::new(lookup, 0),
                keys,
                control,
                hidio,
            },
        )
    }

    #[task(binds = PIT0, priority = 1, shared = [usb, hid], local = [timer, sense, strobe, switches, cycles_per_us, layers, keys, control])]
    fn scan(cx: scan::Context) {
        cx.local.timer.clear_interrupt();
        let mut wake = false;
        for (col, strobe) in cx.local.strobe.iter_mut().enumerate() {
            strobe.set_high().unwrap();
            cortex_m::asm::delay(*cx.local.cycles_per_us * 3);
            for (row, sense) in cx.local.sense.iter_mut().enumerate() {
                let switch = &mut cx.local.switches[row][col];
                let state = switch.sample(sense.is_high().unwrap());
                if state != Phro::Off {
                    wake |= state == Phro::Press;
                    let event = TriggerEvent::Switch {
                        state,
                        index: (1 + row * COLS + col) as u16,
                        last_state: switch.age,
                    };
                    let _ = cx.local.layers.process_trigger::<LOOKUPS>(event);
                }
            }
            strobe.set_low().unwrap();
        }
        let switches = cx.local.switches;
        let keys = cx.local.keys;
        let control = cx.local.control;
        cx.local.layers.finish_scan::<LOOKUPS, 1>(
            &|index| {
                let mut events = Vec::new();
                if let Some(cell) = index.checked_sub(1).filter(|cell| *cell < ROWS * COLS) {
                    let switch = switches[cell / COLS][cell % COLS];
                    let state = if switch.pressed {
                        Phro::Hold
                    } else {
                        Phro::Off
                    };
                    let _ = events.push(TriggerEvent::Switch {
                        state,
                        index: index as u16,
                        last_state: switch.age,
                    });
                }
                TriggerEventIterator::new(events)
            },
            |action, _| {
                match action {
                    CapabilityRun::HidKeyboard { .. } | CapabilityRun::HidKeyboardState { .. } => {
                        let _ = kiibohd_usb::enqueue_keyboard_event(action, keys);
                    }
                    CapabilityRun::HidConsumerControl { .. }
                    | CapabilityRun::HidSystemControl { .. } => {
                        let _ = kiibohd_usb::enqueue_ctrl_event(action, control);
                    }
                    CapabilityRun::McuFlashMode {
                        state: kll_core::CapabilityEvent::Initial,
                    } => startup::reset_to_loader(),
                    _ => {}
                }
                false
            },
        );
        (cx.shared.usb, cx.shared.hid).lock(|usb, hid| match usb.state() {
            UsbDeviceState::Configured => {
                if hid.push().is_ok() && hid.update() {
                    let _ = hid.push();
                }
            }
            UsbDeviceState::Suspend if wake => {
                let _ = UsbBus::remote_wakeup(usb);
            }
            _ => {}
        });
    }

    #[task(binds = USB0, priority = 2, shared = [usb, hid], local = [hidio])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        (cx.shared.usb, cx.shared.hid).lock(|usb, hid| {
            if usb.poll(&mut hid.interfaces()) {
                hid.pull_hidio(cx.local.hidio);
            }
            hid.push_hidio(cx.local.hidio);
        });
    }
}
