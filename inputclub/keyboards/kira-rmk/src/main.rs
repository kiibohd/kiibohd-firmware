#![no_std]
#![no_main]

#[cfg(all(feature = "flash-storage", feature = "sram-qualification"))]
compile_error!("Use --no-default-features --features sram-qualification for the SRAM image.");

mod aux_hid;
mod keymap;
mod sam4_usb;

use atsam4_hal::{
    clock::{ClockController, MainClock, SlowClock, get_master_clock_frequency},
    define_pin_map,
    gpio::*,
    pac::{self, GPBR, Peripherals, interrupt},
    rtt::embassy_time as rtt,
    twi::{self, Twi0, Twi1},
    udp::embassy as udp,
    watchdog::Watchdog,
};
use core::{cell::Cell, convert::Infallible};
use cortex_m::peripheral::SCB;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    channel::Channel,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::class::hid::{
    HidBootProtocol, HidSubclass,
    device::{Config as HidConfig, HidReaderWriter, HidWriter, State as HidState},
};
use embedded_hal::digital::{ErrorType, OutputPin};
use embedded_hal_02::watchdog::Watchdog as _;
use embedded_hal_async::i2c::I2c;
use fugit::RateExtU32;
use keymap::{COLS, LAYERS, ROWS};
use kira_rmk::{
    debounce::Debounce,
    hid_io::{self, REPORT_SIZE, Report, State},
    lighting::{self, CHANNELS, Mode, Sync},
};
use panic_probe as _;
use paste::paste;
use rmk::{
    KeymapData,
    config::{BehaviorConfig, DeviceConfig, PositionalConfig, RmkConfig, VialConfig},
    debounce::{DebounceState, DebouncerTrait, KeyState},
    embassy_futures::{
        join::{join, join5},
        select::{Either, select},
    },
    event::{ActionEvent, EventSubscriber, LedIndicatorEvent, SubscribableEvent},
    hid::CompositeReportType,
    host::HostService,
    keyboard::Keyboard,
    matrix::Matrix,
    run_all,
    state::current_connection_status,
    types::{action::Action, connection::UsbState},
    usb::UsbTransport,
};
use static_cell::{ConstStaticCell, StaticCell};

const _: () = assert!(
    rmk::types::constants::ACTION_EVENT_SUB_SIZE > 0,
    "Build from the Kira RMK directory so Cargo loads the board's event config."
);

#[cfg(feature = "flash-storage")]
const RGB_STORAGE_SLOT: u8 = 0;

static BOARD: Mutex<CriticalSectionRawMutex, Cell<Option<State>>> = Mutex::new(Cell::new(None));
static AUX_REPORTS: Channel<CriticalSectionRawMutex, Report, 8> = Channel::new();
static NATIVE_REPORTS: Channel<CriticalSectionRawMutex, aux_hid::Report, 16> = Channel::new();

fn board<T>(f: impl FnOnce(&mut State) -> T) -> T {
    BOARD.lock(|cell| {
        let mut state = cell.get().unwrap_or_default();
        let lighting = state.lighting;
        let result = f(&mut state);
        if state.lighting != lighting {
            state.led_ready = 0;
        }
        cell.set(Some(state));
        result
    })
}

// Kira's six matrix sense pins all belong to PIOA.
const SENSE_MASK: u32 = (1 << 26) | (1 << 25) | (1 << 24) | (1 << 13) | (1 << 14) | (1 << 31);

define_pin_map! {
    struct Pins,

    pin row0 = a26<Input<PullDown>, into_pull_down_input>,
    pin row1 = a25<Input<PullDown>, into_pull_down_input>,
    pin row2 = a24<Input<PullDown>, into_pull_down_input>,
    pin row3 = a13<Input<PullDown>, into_pull_down_input>,
    pin row4 = a14<Input<PullDown>, into_pull_down_input>,
    pin row5 = a31<Input<PullDown>, into_pull_down_input>,

    pin col0 = b1<Output<PushPull>, into_push_pull_output>,
    pin col1 = b2<Output<PushPull>, into_push_pull_output>,
    pin col2 = b3<Output<PushPull>, into_push_pull_output>,
    pin col3 = a18<Output<PushPull>, into_push_pull_output>,
    pin col4 = a19<Output<PushPull>, into_push_pull_output>,
    pin col5 = a23<Output<PushPull>, into_push_pull_output>,
    pin col6 = a20<Output<PushPull>, into_push_pull_output>,
    pin col7 = a11<Output<PushPull>, into_push_pull_output>,
    pin col8 = a8<Output<PushPull>, into_push_pull_output>,
    pin col9 = a7<Output<PushPull>, into_push_pull_output>,
    pin col10 = a6<Output<PushPull>, into_push_pull_output>,
    pin col11 = a5<Output<PushPull>, into_push_pull_output>,
    pin col12 = a27<Output<PushPull>, into_push_pull_output>,
    pin col13 = a28<Output<PushPull>, into_push_pull_output>,
    pin col14 = a29<Output<PushPull>, into_push_pull_output>,
    pin col15 = a30<Output<PushPull>, into_push_pull_output>,
    pin col16 = a2<Output<PushPull>, into_push_pull_output>,
    pin col17 = a1<Output<PushPull>, into_push_pull_output>,
    pin col18 = a0<Output<PushPull>, into_push_pull_output>,

    pin led_shutdown = a15<Output<PushPull>, into_push_pull_output>,
    pin led_reset = a17<Output<PushPull>, into_push_pull_output>,
    pin twi0_sda = a3<Output<OpenDrain>, into_open_drain_output>,
    pin twi0_scl = a4<Output<OpenDrain>, into_open_drain_output>,
    pin twi1_sda = b4<Output<OpenDrain>, into_open_drain_output>,
    pin twi1_scl = b5<Output<OpenDrain>, into_open_drain_output>,

    pin usb_dm = b10<SysFn, into_system_function>,
    pin usb_dp = b11<SysFn, into_system_function>,
}

// The factory loader can leave SysTick running while the application starts.
#[cortex_m_rt::exception]
fn SysTick() {}

#[interrupt]
fn UDP() {
    udp::on_interrupt();
}

#[interrupt]
fn RTT() {
    rtt::on_interrupt();
}

#[interrupt]
fn TWI0() {
    twi::pdc::on_twi0_interrupt();
}

#[interrupt]
fn TWI1() {
    twi::pdc::on_twi1_interrupt();
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = Peripherals::take().unwrap();
    let mut core = cortex_m::Peripherals::take().unwrap();
    core.SYST.disable_interrupt();
    core.SYST.disable_counter();
    SCB::clear_pendst();

    let mut watchdog = Watchdog::new(p.WDT);
    watchdog.feed();
    write_bootloader_marker(&p.GPBR, false);

    // A loader may hand off while MCK is still sourced from a PLL. The
    // HAL reprograms PLLA, so switch to the main clock before invoking it.
    if matches!(p.PMC.pmc_mckr.read().css().bits(), 2 | 3) {
        p.PMC.pmc_mckr.modify(|_, w| w.css().main_clk());
        while p.PMC.pmc_sr.read().mckrdy().bit_is_clear() {}
    }
    let mut clocks = ClockController::new(
        p.PMC,
        &p.SUPC,
        &p.EFC0,
        MainClock::Crystal12MhzMck60Mhz,
        SlowClock::RcOscillator32Khz,
    );
    // The RTT interrupt is owned by the HAL time driver for the rest of the program.
    unsafe { rtt::init(p.RTT) };

    let ports = Ports::new(
        (p.PIOA, clocks.peripheral_clocks.pio_a.into_enabled_clock()),
        (p.PIOB, clocks.peripheral_clocks.pio_b.into_enabled_clock()),
    );
    let mut pins = Pins::new(ports, &p.MATRIX);
    let mut led_shutdown = pins.led_shutdown;
    let mut led_reset = pins.led_reset;
    led_shutdown.set_low().unwrap();
    led_reset.set_low().unwrap();
    Timer::after_millis(1).await;
    led_reset.set_high().unwrap();
    Timer::after_millis(1).await;
    led_reset.set_low().unwrap();
    Timer::after_millis(1).await;

    // Release any half-completed I²C byte left by a warm reset.
    led_shutdown.set_high().unwrap();
    Timer::after_millis(2).await;
    join(
        clear_led_bus(&mut pins.twi0_sda, &mut pins.twi0_scl),
        clear_led_bus(&mut pins.twi1_sda, &mut pins.twi1_scl),
    )
    .await;
    led_shutdown.set_low().unwrap();

    let twi0 = Twi0::new(
        p.TWI0,
        clocks.peripheral_clocks.twi_0.into_enabled_clock(),
        (
            pins.twi0_sda.into_peripheral_function_a(&p.MATRIX),
            pins.twi0_scl.into_peripheral_function_a(&p.MATRIX),
        ),
        100.kHz(),
    )
    .unwrap();
    let twi1 = Twi1::new(
        p.TWI1,
        clocks.peripheral_clocks.twi_1.into_enabled_clock(),
        (
            pins.twi1_sda.into_peripheral_function_a(&p.MATRIX),
            pins.twi1_scl.into_peripheral_function_a(&p.MATRIX),
        ),
        100.kHz(),
    )
    .unwrap();
    // The matching PAC handlers above exclusively service these PDC channels.
    let mut twi0 = unsafe { twi0.into_pdc_async() };
    let mut twi1 = unsafe { twi1.into_pdc_async() };

    const VIAL_KEYBOARD_ID: &[u8; 8] = b"\x4b\x69\x72\x61\xb0\xcb\x77\x42";
    const VIAL_DEFINITION: &[u8] = include_bytes!("../vial.json.xz");

    #[cfg(feature = "flash-storage")]
    let (flash, serial_number) = {
        // Use dedicated sectors before the signed boot journal and legacy settings.
        // Both flash linker scripts stop at this address.
        let region = unsafe { core::slice::from_raw_parts_mut(0x0047_a000 as *mut u32, 8192 / 4) };
        let efc = atsam4_hal::efc::Efc::new(p.EFC0, region);
        let serial = match efc.read_unique_id() {
            Ok(id) => rmk::config::build_serial_number(id.map(u32::to_le_bytes).as_flattened()),
            Err(_) => rmk::config::build_serial_number("Kira"),
        };
        (rmk::storage::async_flash_wrapper(efc), serial)
    };
    #[cfg(not(feature = "flash-storage"))]
    let serial_number = { rmk::config::build_serial_number("Kira-SRAM") };

    let config = RmkConfig {
        device_config: DeviceConfig {
            vid: 0x308f,
            pid: 0x0013,
            manufacturer: "Input Club",
            product_name: "Kira",
            serial_number,
            ..Default::default()
        },
        vial_config: VialConfig::new(VIAL_KEYBOARD_ID, VIAL_DEFINITION, &[(0, 0), (5, 5)]),
        ..Default::default()
    };

    static KEYMAP: ConstStaticCell<KeymapData<ROWS, COLS, LAYERS>> =
        ConstStaticCell::new(KeymapData::new(keymap::default_keymap()));
    static BEHAVIOR: StaticCell<BehaviorConfig> = StaticCell::new();
    let keymap_data = KEYMAP.take();
    let behavior = BEHAVIOR.init_with(BehaviorConfig::default);
    keymap::factory_combos(behavior);
    let positional = PositionalConfig::default();
    #[cfg(feature = "flash-storage")]
    let (keymap, mut storage) = rmk::initialize_keymap_and_storage(
        keymap_data,
        flash,
        &rmk::config::StorageConfig::default(),
        behavior,
        &positional,
    )
    .await;

    #[cfg(not(feature = "flash-storage"))]
    let keymap = rmk::initialize_keymap(keymap_data, behavior, &positional).await;

    let cycles_per_us = get_master_clock_frequency().raw() / 1_000_000;
    // Select and enable the peripheral-clock glitch filter on the sense inputs,
    // matching the original Kira GPIO configuration.
    let sense_port = unsafe { &*pac::PIOA::ptr() };
    unsafe {
        sense_port.ifscdr.write_with_zero(|w| w.bits(SENSE_MASK));
        sense_port.ifer.write_with_zero(|w| w.bits(SENSE_MASK));
    }
    let rows = [
        pins.row0.downgrade(),
        pins.row1.downgrade(),
        pins.row2.downgrade(),
        pins.row3.downgrade(),
        pins.row4.downgrade(),
        pins.row5.downgrade(),
    ];
    let columns = [
        pins.col0.downgrade(),
        pins.col1.downgrade(),
        pins.col2.downgrade(),
        pins.col3.downgrade(),
        pins.col4.downgrade(),
        pins.col5.downgrade(),
        pins.col6.downgrade(),
        pins.col7.downgrade(),
        pins.col8.downgrade(),
        pins.col9.downgrade(),
        pins.col10.downgrade(),
        pins.col11.downgrade(),
        pins.col12.downgrade(),
        pins.col13.downgrade(),
        pins.col14.downgrade(),
        pins.col15.downgrade(),
        pins.col16.downgrade(),
        pins.col17.downgrade(),
        pins.col18.downgrade(),
    ]
    .map(|mut pin| {
        pin.set_low().ok();
        Strobe { pin, cycles_per_us }
    });
    let mut matrix =
        Matrix::<_, _, _, ROWS, COLS, true>::new(rows, columns, KiraDebouncer::default());
    let mut keyboard = Keyboard::new(&keymap);
    let host = HostService::new(&keymap, &config);

    static USB: StaticCell<udp::State> = StaticCell::new();
    let driver = unsafe {
        udp::Driver::new(
            USB.init(udp::State::new()),
            p.UDP,
            clocks.peripheral_clocks.udp,
            pins.usb_dm,
            pins.usb_dp,
        )
    };
    let (usb, hid, native) = build_usb(sam4_usb::Driver(driver), config.device_config);
    let mut usb = usb.with_host_service(&host);
    defmt::info!("Kira RMK started");

    join5(
        async {
            #[cfg(feature = "flash-storage")]
            run_all!(matrix, keyboard, storage, usb).await;
            #[cfg(not(feature = "flash-storage"))]
            run_all!(matrix, keyboard, usb).await;
        },
        run_hid_io(hid),
        run_native_hid(native),
        capture_lighting_events(),
        run_board(&mut twi0, &mut twi1, led_shutdown, &mut watchdog, &p.GPBR),
    )
    .await;
}

// Keep the USB builder's temporary on its own stack during SRAM qualification.
#[inline(never)]
fn build_usb(
    driver: sam4_usb::Driver<'static>,
    config: DeviceConfig<'static>,
) -> (
    UsbTransport<'static, sam4_usb::Driver<'static>>,
    HidReaderWriter<'static, sam4_usb::Driver<'static>, REPORT_SIZE, REPORT_SIZE>,
    HidWriter<'static, sam4_usb::Driver<'static>, 3>,
) {
    let mut builder = UsbTransport::builder_with_auxiliary_handler(driver, config, send_aux);
    static HID_IO: StaticCell<HidState> = StaticCell::new();
    let hid = HidReaderWriter::<_, REPORT_SIZE, REPORT_SIZE>::new(
        builder.usb_builder(),
        HID_IO.init(HidState::new()),
        HidConfig {
            report_descriptor: hid_io::REPORT_DESCRIPTOR,
            request_handler: None,
            poll_ms: 1,
            max_packet_size: REPORT_SIZE as u16,
            hid_subclass: HidSubclass::No,
            hid_boot_protocol: HidBootProtocol::None,
            interface_name: Some("HID-IO"),
        },
    );
    static AUX_HID: StaticCell<HidState> = StaticCell::new();
    let native = HidWriter::<_, 3>::new(
        builder.usb_builder(),
        AUX_HID.init(HidState::new()),
        HidConfig {
            report_descriptor: aux_hid::DESCRIPTOR,
            request_handler: None,
            poll_ms: 1,
            max_packet_size: 3,
            hid_subclass: HidSubclass::No,
            hid_boot_protocol: HidBootProtocol::None,
            interface_name: Some("Media and System Controls"),
        },
    );
    (builder.build(), hid, native)
}

#[derive(Default)]
struct KiraDebouncer(Debounce<ROWS, COLS>);

impl DebouncerTrait<ROWS, COLS> for KiraDebouncer {
    fn detect_change_with_debounce(
        &mut self,
        row: usize,
        col: usize,
        sampled: bool,
        key: &KeyState,
    ) -> DebounceState {
        if self.0.update(
            (row, col),
            key.pressed,
            sampled,
            Instant::now().as_millis() as u32,
            board(|state| {
                if sampled {
                    state.press_ms
                } else {
                    state.release_ms
                }
            }),
        ) {
            DebounceState::Debounced
        } else if sampled == key.pressed {
            DebounceState::Ignored
        } else {
            DebounceState::InProgress
        }
    }
}

struct Strobe<P> {
    pin: P,
    cycles_per_us: u32,
}

impl<P: OutputPin<Error = Infallible>> ErrorType for Strobe<P> {
    type Error = Infallible;
}

impl<P: OutputPin<Error = Infallible>> OutputPin for Strobe<P> {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.pin.set_low()
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        // RMK leaves every column low between strobes. Discharge the
        // sense lines in that window, then restore them to inputs before
        // driving the next column. The pulldown and filter stay configured.
        let sense_port = unsafe { &*pac::PIOA::ptr() };
        unsafe {
            sense_port.codr.write_with_zero(|w| w.bits(SENSE_MASK));
            sense_port.oer.write_with_zero(|w| w.bits(SENSE_MASK));
        }
        cortex_m::asm::delay(self.cycles_per_us);
        unsafe { sense_port.odr.write_with_zero(|w| w.bits(SENSE_MASK)) };

        self.pin.set_high()?;
        cortex_m::asm::delay(self.cycles_per_us * 3);
        Ok(())
    }
}

fn send_aux(kind: CompositeReportType, data: &[u8]) {
    match (kind, data) {
        (CompositeReportType::Media, [low, high]) => {
            let _ = NATIVE_REPORTS.try_send(aux_hid::Report::Media([*low, *high]));
            return;
        }
        (CompositeReportType::System, [usage]) => {
            // Match the descriptor's Windows-compatible logical range (1..=55).
            let value = u8::checked_sub(*usage, 0x80).unwrap_or(0);
            let _ = NATIVE_REPORTS.try_send(aux_hid::Report::System(value));
            return;
        }
        (CompositeReportType::Mouse, _) => {}
        _ => return,
    }
    let mut report = [0; REPORT_SIZE];
    // HID-IO NaData, followed by the native HID report payload without its report ID.
    report[..4].copy_from_slice(&[0xa0, (data.len() + 2) as u8, 0x42, 0]);
    report[4..4 + data.len()].copy_from_slice(data);
    let _ = AUX_REPORTS.try_send(report);
}

async fn run_native_hid(mut hid: HidWriter<'static, sam4_usb::Driver<'static>, 3>) -> ! {
    loop {
        hid.ready().await;
        let _ = match NATIVE_REPORTS.receive().await {
            aux_hid::Report::Media([low, high]) => hid.write(&[aux_hid::MEDIA_ID, low, high]).await,
            aux_hid::Report::System(value) => hid.write(&[aux_hid::SYSTEM_ID, value]).await,
        };
    }
}

async fn run_hid_io(
    mut hid: HidReaderWriter<'static, sam4_usb::Driver<'static>, REPORT_SIZE, REPORT_SIZE>,
) -> ! {
    let mut request = [0; REPORT_SIZE];
    loop {
        hid.ready().await;
        match select(hid.read(&mut request), AUX_REPORTS.receive()).await {
            Either::First(Ok(length)) => {
                let mut state = board(|state| *state);
                if let Some(reply) = hid_io::respond(&request[..length], &mut state) {
                    // Merge only host-owned settings. Lock and bus state can change independently.
                    board(|current| {
                        let locks = current.lighting.locks;
                        current.lighting = state.lighting;
                        current.lighting.locks = locks;
                        current.press_ms = state.press_ms;
                        current.release_ms = state.release_ms;
                    });
                    if hid.write(&reply).await.is_ok() && state.dfu_requested {
                        Timer::after_millis(50).await;
                        board(|state| state.dfu_requested = true);
                    }
                }
            }
            Either::First(Err(_)) => Timer::after_millis(1).await,
            Either::Second(report) => {
                let _ = hid.write(&report).await;
            }
        }
    }
}

async fn save_rgb() -> bool {
    #[cfg(feature = "flash-storage")]
    {
        let bytes = board(|state| state.lighting.settings());
        rmk::storage::store_user_data(RGB_STORAGE_SLOT, &bytes)
            .await
            .is_ok()
            && rmk::storage::read_user_data(RGB_STORAGE_SLOT)
                .await
                .as_deref()
                == Some(&bytes)
    }
    #[cfg(not(feature = "flash-storage"))]
    false
}

async fn capture_lighting_events() -> ! {
    let mut locks = LedIndicatorEvent::subscriber();
    let mut actions = ActionEvent::subscriber();
    loop {
        match select(locks.next_event(), actions.next_event()).await {
            Either::First(event) => board(|state| state.lighting.locks = event.0.into_bits() & 7),
            Either::Second(event) if event.keyboard_event.pressed => {
                if let Action::User(action) = event.action {
                    board(|state| {
                        if action == 6 {
                            state.dfu_requested = true;
                        } else {
                            state.lighting.apply_action(action);
                        }
                    });
                }
            }
            Either::Second(_) => {}
        }
    }
}

async fn clear_led_bus(sda: &mut impl OutputPin, scl: &mut impl OutputPin) {
    sda.set_high().ok();
    scl.set_high().ok();
    Timer::after_micros(20).await;
    for _ in 0..9 {
        scl.set_low().ok();
        Timer::after_micros(20).await;
        scl.set_high().ok();
        Timer::after_micros(20).await;
    }
    scl.set_low().ok();
    sda.set_low().ok();
    Timer::after_micros(20).await;
    scl.set_high().ok();
    Timer::after_micros(20).await;
    sda.set_high().ok();
    Timer::after_micros(20).await;
}

async fn run_board(
    twi0: &mut impl I2c,
    twi1: &mut impl I2c,
    mut shutdown: impl OutputPin,
    watchdog: &mut Watchdog,
    backup: &GPBR,
) -> ! {
    #[cfg(feature = "flash-storage")]
    if let Some(bytes) = rmk::storage::read_user_data(RGB_STORAGE_SLOT).await {
        board(|state| state.lighting.restore_settings(&bytes));
    }

    let mut applied = [None, None];
    let mut enabled = false;
    let mut phase = 0u32;
    let mut previous_mode = None;
    loop {
        watchdog.feed();
        let state = board(|state| *state);
        if state.dfu_requested {
            write_bootloader_marker(backup, true);
            SCB::sys_reset();
        }

        let mut errors = [0; 2];
        if current_connection_status().usb == UsbState::Configured {
            if !enabled {
                shutdown.set_high().ok();
                Timer::after_millis(2).await;
                enabled = true;
            }
            if previous_mode != Some(state.lighting.mode) {
                phase = 0;
                previous_mode = Some(state.lighting.mode);
            }
            let [frame0, frame1] = state.lighting.frames(phase);
            if !state.lighting.paused {
                phase = phase.wrapping_add(64 + u32::from(state.lighting.speed) * 4);
                if state.lighting.mode == Mode::Orange {
                    phase = phase.min(256 << 8);
                }
            }
            let [applied0, applied1] = &mut applied;
            let (error0, error1) = join(
                update_driver(twi0, Sync::Master, applied0, frame0),
                update_driver(twi1, Sync::Slave, applied1, frame1),
            )
            .await;
            errors = [error0, error1];
        } else if enabled {
            shutdown.set_low().ok();
            applied = [None, None];
            enabled = false;
        }
        board(|current| {
            current.led_errors = errors;
            if current.lighting == state.lighting {
                current.led_ready =
                    u8::from(applied[0].is_some()) | (u8::from(applied[1].is_some()) << 1);
            }
        });
        Timer::after_millis(20).await;
    }
}

async fn update_driver(
    bus: &mut impl I2c,
    sync: Sync,
    applied: &mut Option<[u8; CHANNELS]>,
    frame: [u8; CHANNELS],
) -> u8 {
    if *applied == Some(frame) {
        return 0;
    }
    let transaction = async {
        if applied.is_none() {
            lighting::initialize(bus, sync).await?;
        }
        lighting::write_pwm(bus, &frame).await
    };
    match with_timeout(Duration::from_millis(60), transaction).await {
        Ok(Ok(())) => {
            *applied = Some(frame);
            0
        }
        failure => {
            use embedded_hal_async::i2c::{Error as _, ErrorKind};
            *applied = None;
            match failure {
                Ok(Err(error)) => match error.kind() {
                    ErrorKind::NoAcknowledge(_) => 1,
                    ErrorKind::ArbitrationLoss => 2,
                    ErrorKind::Overrun => 3,
                    _ => 4,
                },
                _ => 5,
            }
        }
    }
}

fn write_bootloader_marker(backup: &pac::GPBR, enter: bool) {
    let marker = *b"\xff\x00\x7fRESET TO LOADER\x7f\x00\xff\x00\x00\x00";
    for (register, word) in backup.gpbr.iter().zip(marker.as_chunks::<4>().0) {
        let bits = if enter { u32::from_le_bytes(*word) } else { 0 };
        unsafe { register.write_with_zero(|w| w.bits(bits)) };
    }
}
