use crate::board;
use board::{COLS, ROWS};
use core::panic::PanicInfo;
use cortex_m_rt as _;
use embedded_hal::digital::{InputPin, OutputPin};
use heapless::spsc::{Producer, Queue};
use kiibohd_hid_io::{CommandInterface, HidIoCommandId, KiibohdCommandInterface};
use kiibohd_usb::{CtrlState, HidCountryCode, HidInterface, KeyState, LedState};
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
const USAGES: [[u8; COLS]; ROWS] = include!(concat!(env!("OUT_DIR"), "/usages.rs"));
const MESSAGE: usize = kiibohd_hid_io::MESSAGE_LEN;
type Keyboard = HidInterface<'static, UsbBus, KEY_QUEUE, 8, 0, CTRL_QUEUE>;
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
}
impl Switch {
    const NEW: Self = Self {
        pressed: false,
        pending: 0,
    };
    fn sample(&mut self, high: bool) -> Option<bool> {
        if high != self.pressed {
            self.pending += 1;
            if self.pending >= 5 {
                self.pressed = high;
                self.pending = 0;
                return Some(high);
            }
        } else {
            self.pending = 0;
        }
        None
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
        keys: Producer<'static, KeyState, KEY_QUEUE>,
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
        static USB_PACKETS: static_cell::ConstStaticCell<
            [mk20dx_hal::usb::UsbBuffer; 24 - UsbBus::TAIL_BUFFERS],
        > = static_cell::ConstStaticCell::new(
            [const { mk20dx_hal::usb::UsbBuffer::new() }; 24 - UsbBus::TAIL_BUFFERS],
        );
        let bus = USB.init(UsbBusAllocator::new(UsbBus::with_buffers(
            dp.usb0,
            &dp.sim,
            &clocks,
            USB_PACKETS.take(),
        )));
        static KEYS: StaticCell<Queue<KeyState, KEY_QUEUE>> = StaticCell::new();
        static CONTROL: StaticCell<Queue<CtrlState, CTRL_QUEUE>> = StaticCell::new();
        static LEDS: StaticCell<Queue<LedState, 8>> = StaticCell::new();
        let (keys, key_events) = KEYS.init(Queue::new()).split();
        let (_, control_events) = CONTROL.init(Queue::new()).split();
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
        (
            Shared { usb, hid },
            Local {
                timer,
                sense,
                strobe,
                switches: [[Switch::NEW; COLS]; ROWS],
                cycles_per_us: clocks.core_clk().to_raw() / 1_000_000,
                keys,
                hidio,
            },
        )
    }

    #[task(binds = PIT0, priority = 1, shared = [usb, hid], local = [timer, sense, strobe, switches, cycles_per_us, keys])]
    fn scan(cx: scan::Context) {
        cx.local.timer.clear_interrupt();
        let mut wake = false;
        for (col, strobe) in cx.local.strobe.iter_mut().enumerate() {
            strobe.set_high().unwrap();
            cortex_m::asm::delay(*cx.local.cycles_per_us * 3);
            for (row, sense) in cx.local.sense.iter_mut().enumerate() {
                let switch = &mut cx.local.switches[row][col];
                let usage = USAGES[row][col];
                if let Some(pressed) = switch
                    .sample(sense.is_high().unwrap())
                    .filter(|_| usage != 0)
                {
                    wake |= pressed;
                    let event = if pressed {
                        KeyState::Press(usage)
                    } else {
                        KeyState::Release(usage)
                    };
                    let _ = cx.local.keys.enqueue(event);
                }
            }
            strobe.set_low().unwrap();
        }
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
