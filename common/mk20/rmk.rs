use crate::{board, mk20_usb, startup};
use board::{COLS, ROWS};
use core::panic::PanicInfo;
use embassy_executor::Spawner;
use embassy_time::Timer;
use embassy_usb::class::hid::device::{Config as HidConfig, HidReaderWriter, State as HidState};
use kiibohd_hid_io::single_report::{REPORT_DESCRIPTOR, REPORT_SIZE, Request, reply, sync};
use mk20dx_hal::{interrupt, pac, prelude::*, timer, usb::embassy};
use rmk::{
    KeymapData,
    config::{
        BehaviorConfig, DeviceConfig, PositionalConfig, RmkConfig, VialConfig, build_serial_number,
    },
    debounce::default_debouncer::DefaultDebouncer,
    embassy_futures::join::join,
    host::HostService,
    keyboard::Keyboard,
    matrix::Matrix,
    run_all,
    types::{
        action::{Action, KeyAction},
        keycode::{HidKeyCode, KeyCode},
    },
    usb::UsbTransport,
};
use static_cell::StaticCell;

const LAYERS: usize = 4;
const USAGES: [[u8; COLS]; ROWS] = include!(concat!(env!("OUT_DIR"), "/usages.rs"));

#[panic_handler]
fn panic(_: &PanicInfo<'_>) -> ! {
    loop {
        cortex_m::asm::wfi();
    }
}

#[cortex_m_rt::interrupt]
fn USB0() {
    embassy::on_interrupt();
}

#[cortex_m_rt::interrupt]
fn PIT0() {
    timer::embassy::on_pit0_interrupt();
}

#[cortex_m_rt::interrupt]
fn PIT1() {
    timer::embassy::on_pit1_interrupt();
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let dp = pac::Peripherals::take().unwrap();
    let clocks = dp.mcg.constrain().freeze(board::osc!(dp), &dp.sim);
    let pit = dp.pit.split(&dp.sim, &clocks);
    // The PIT vectors above exclusively service the Embassy time driver.
    unsafe { timer::embassy::init(pit.ch0, pit.ch1) };
    let (sense, strobe) = board::configure_matrix!(dp);
    let cycles_per_us = clocks.core_clk().to_raw() / 1_000_000;
    let columns = strobe.map(|mut pin| {
        use embedded_hal::digital::OutputPin;
        pin.set_low().unwrap();
        Strobe { pin, cycles_per_us }
    });

    let config = RmkConfig {
        device_config: DeviceConfig {
            vid: board::VID,
            pid: board::PID,
            manufacturer: board::MANUFACTURER,
            product_name: board::NAME,
            serial_number: build_serial_number(
                dp.sim.uidl().read().bits().to_le_bytes().as_slice(),
            ),
            ..Default::default()
        },
        vial_config: VialConfig::new(
            board::VIAL_ID,
            include_bytes!(concat!(env!("OUT_DIR"), "/vial.json.xz")),
            board::VIAL_UNLOCK,
        ),
        ..Default::default()
    };
    static KEYMAP: StaticCell<KeymapData<ROWS, COLS, LAYERS>> = StaticCell::new();
    static BEHAVIOR: StaticCell<BehaviorConfig> = StaticCell::new();
    let mut actions = [[[KeyAction::Transparent; COLS]; ROWS]; LAYERS];
    actions[0] = USAGES.map(|row| {
        row.map(|usage| {
            if usage == 0 {
                KeyAction::No
            } else {
                KeyAction::Single(Action::Key(KeyCode::Hid(HidKeyCode::from(usage))))
            }
        })
    });
    let positional = PositionalConfig::default();
    let keymap = rmk::initialize_keymap(
        KEYMAP.init(KeymapData::new(actions)),
        BEHAVIOR.init(BehaviorConfig::default()),
        &positional,
    )
    .await;
    let mut matrix =
        Matrix::<_, _, _, ROWS, COLS, true>::new(sense, columns, DefaultDebouncer::new());
    let mut keyboard = Keyboard::new(&keymap);
    let host = HostService::new(&keymap, &config);

    // USB0 exclusively services the Embassy driver and owns this device.
    let driver = unsafe { embassy::Driver::new(dp.usb0, &dp.sim, &clocks) };
    let mut builder = UsbTransport::builder(mk20_usb::Driver(driver), config.device_config);
    static HID_IO: StaticCell<HidState> = StaticCell::new();
    let hid = HidReaderWriter::<_, REPORT_SIZE, REPORT_SIZE>::new(
        builder.usb_builder(),
        HID_IO.init(HidState::new()),
        HidConfig {
            report_descriptor: REPORT_DESCRIPTOR,
            request_handler: None,
            poll_ms: 1,
            max_packet_size: REPORT_SIZE as u16,
            hid_subclass: embassy_usb::class::hid::HidSubclass::No,
            hid_boot_protocol: embassy_usb::class::hid::HidBootProtocol::None,
            interface_name: Some("HID-IO"),
        },
    );
    let mut usb = builder.build().with_host_service(&host);
    join(
        async { run_all!(matrix, keyboard, usb).await },
        run_hid_io(hid),
    )
    .await;
}

struct Strobe {
    pin: board::Strobe,
    cycles_per_us: u32,
}

impl embedded_hal::digital::ErrorType for Strobe {
    type Error = core::convert::Infallible;
}

impl embedded_hal::digital::OutputPin for Strobe {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.pin.set_low()
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.pin.set_high()?;
        cortex_m::asm::delay(self.cycles_per_us * 3);
        Ok(())
    }
}

async fn run_hid_io(
    mut hid: HidReaderWriter<'static, mk20_usb::Driver, REPORT_SIZE, REPORT_SIZE>,
) -> ! {
    let mut request = [0; REPORT_SIZE];
    loop {
        hid.ready().await;
        let Ok(length) = hid.read(&mut request).await else {
            Timer::after_millis(1).await;
            continue;
        };
        let (command, data) = match Request::decode(&request[..length]) {
            Some(Request::Sync) => {
                let _ = hid.write(&sync()).await;
                continue;
            }
            Some(Request::Command { id, payload }) => (id, payload),
            None => continue,
        };
        let response = match (command, data) {
            (0, []) => reply(command, true, None, &[0, 0, 1, 0, 2, 0, 0x16, 0]),
            (1, [4]) => reply(command, true, Some(4), board::NAME.as_bytes()),
            (1, [7]) => reply(command, true, Some(7), board::MCU.as_bytes()),
            (1, [8]) => reply(command, true, Some(8), b"kiibohd-firmware (RMK)"),
            (1, [9]) => reply(command, true, Some(9), env!("CARGO_PKG_VERSION").as_bytes()),
            (1, [10]) => reply(command, true, Some(10), board::MANUFACTURER.as_bytes()),
            (2, data) => reply(command, true, None, data),
            (0x16, []) => reply(command, true, None, &[0, 0]),
            _ => reply(command, false, None, &[]),
        };
        if let Some(response) = response {
            if hid.write(&response).await.is_ok() && command == 0x16 && data.is_empty() {
                Timer::after_millis(50).await;
                startup::reset_to_loader();
            }
        }
    }
}
