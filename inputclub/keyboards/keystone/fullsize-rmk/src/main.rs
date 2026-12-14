#![no_std]
#![no_main]

#[cfg(all(feature = "flash-storage", feature = "sram-qualification"))]
compile_error!("Use --no-default-features --features sram-qualification for the SRAM image.");

mod keymap;
#[path = "../../../../../common/sam4s_mpu.rs"]
mod mpu;
#[path = "../../../../../common/sam4-rmk/sam4_usb.rs"]
mod sam4_usb;

use atsam4_hal::{
    clock::{ClockController, MainClock, SlowClock, get_master_clock_frequency},
    define_pin_map,
    gpio::*,
    pac::{GPBR, Peripherals, interrupt},
    rtt::embassy_time as rtt,
    udp::embassy as udp,
    watchdog::Watchdog,
};
use core::cell::RefCell;
use cortex_m::peripheral::SCB;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::hid::{
    HidBootProtocol, HidSubclass,
    device::{Config as HidConfig, HidReaderWriter, State as HidState},
};
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_02::watchdog::Watchdog as _;
use keymap::LAYERS;
use keystone_core::{
    board_map::{KeystoneVariant, PhysicalLayout},
    protocol::HostAction,
    settings::{KeystoneSettings, SLOT_BYTES, SettingsError, SettingsFlash},
};
use keystone_fullsize_rmk::{
    BOARD_NAME,
    hall_pipeline::HallPipeline,
    hid_io::{self, KeystoneHidIo, REPORT_SIZE},
    layout::{COLS, MSIZE, ROWS, SCANCODES, SWITCH_REMAP},
    lighting::Lighting,
    sam4_hw::{Is31fl3743bSpi, SensePins, StrobeBank, init_hall_adc, write_bootloader_marker},
    vial_rgb,
};
use panic_probe as _;
use paste::paste;
use rmk::{
    KeymapData,
    config::{BehaviorConfig, DeviceConfig, PositionalConfig, RmkConfig, VialConfig},
    embassy_futures::{
        join::join4,
        select::{Either, select},
    },
    event::{
        ActionEvent, EventSubscriber, KeyboardEvent, LedIndicatorEvent, SubscribableEvent,
        publish_event_async,
    },
    host::HostService,
    keyboard::Keyboard,
    keymap::KeyMap,
    run_all,
    state::current_connection_status,
    types::{action::Action, connection::UsbState},
    usb::UsbTransport,
};
use static_cell::{ConstStaticCell, StaticCell};

const _: () = assert!(
    rmk::types::constants::ACTION_EVENT_SUB_SIZE > 0,
    "Build from the Keystone Fullsize RMK directory so Cargo loads keyboard.toml."
);

#[cfg(feature = "flash-storage")]
const RGB_STORAGE_SLOT: u8 = 0;

struct BoardState {
    lighting: Lighting,
    settings: KeystoneSettings,
    settings_dirty: bool,
    recalibrate_all: bool,
    recalibrate_scancode: Option<u16>,
    dfu_requested: bool,
    unhealthy_keys: u16,
    travel: [u16; 116],
}

impl BoardState {
    const fn new() -> Self {
        Self {
            lighting: Lighting {
                mode: keystone_fullsize_rmk::lighting::Mode::Rainbow,
                speed: 96,
                hue: 0,
                saturation: 255,
                brightness: 160,
                paused: false,
                locks: 0,
                active_layer: 0,
            },
            settings: KeystoneSettings::factory_default(),
            settings_dirty: false,
            recalibrate_all: false,
            recalibrate_scancode: None,
            dfu_requested: false,
            unhealthy_keys: 0,
            travel: [0; 116],
        }
    }
}

static BOARD: Mutex<CriticalSectionRawMutex, RefCell<BoardState>> =
    Mutex::new(RefCell::new(BoardState::new()));

fn board<T>(f: impl FnOnce(&mut BoardState) -> T) -> T {
    BOARD.lock(|cell| f(&mut cell.borrow_mut()))
}

define_pin_map! {
    struct Pins,

    // PA15: IS31FL3743B SDB (HIGH = LEDs enabled, yellow DFU LEDs off; LOW = ISSI shutdown, yellow DFU LEDs on)
    pin debug_led = a15<Output<PushPull>, into_push_pull_output>,
    // PA16: Optional solenoid MOSFET gate (always parked LOW at boot)
    pin solenoid = a16<Output<PushPull>, into_push_pull_output>,

    // Hall sense rows (AD0, AD1, AD2, AD3, AD8, AD9)
    pin sense1 = a17<ExFn, into_extra_function>,
    pin sense2 = a18<ExFn, into_extra_function>,
    pin sense3 = a19<ExFn, into_extra_function>,
    pin sense4 = a20<ExFn, into_extra_function>,
    pin sense5 = a21<ExFn, into_extra_function>,
    pin sense6 = a22<ExFn, into_extra_function>,

    // 22 Active-LOW P-MOSFET column strobes
    pin strobe1 = b0<Output<PushPull>, into_push_pull_output>,
    pin strobe2 = b1<Output<PushPull>, into_push_pull_output>,
    pin strobe3 = b2<Output<PushPull>, into_push_pull_output>,
    pin strobe4 = b3<Output<PushPull>, into_push_pull_output>,
    pin strobe5 = b4<Output<PushPull>, into_push_pull_output>,
    pin strobe6 = b5<Output<PushPull>, into_push_pull_output>,
    pin strobe7 = b14<Output<PushPull>, into_push_pull_output>,
    pin strobe8 = a0<Output<PushPull>, into_push_pull_output>,
    pin strobe9 = a1<Output<PushPull>, into_push_pull_output>,
    pin strobe10 = a2<Output<PushPull>, into_push_pull_output>,
    pin strobe11 = a5<Output<PushPull>, into_push_pull_output>,
    pin strobe12 = a6<Output<PushPull>, into_push_pull_output>,
    pin strobe13 = a7<Output<PushPull>, into_push_pull_output>,
    pin strobe14 = a8<Output<PushPull>, into_push_pull_output>,
    pin strobe15 = a9<Output<PushPull>, into_push_pull_output>,
    pin strobe16 = a10<Output<PushPull>, into_push_pull_output>,
    pin strobe17 = a23<Output<PushPull>, into_push_pull_output>,
    pin strobe18 = a24<Output<PushPull>, into_push_pull_output>,
    pin strobe19 = a25<Output<PushPull>, into_push_pull_output>,
    pin strobe20 = a26<Output<PushPull>, into_push_pull_output>,
    pin strobe21 = a27<Output<PushPull>, into_push_pull_output>,
    pin strobe22 = a28<Output<PushPull>, into_push_pull_output>,

    // Layout straps (ANSI/ISO/JIS)
    pin cfg1 = a29<Input<PullDown>, into_pull_down_input>,
    pin cfg2 = a30<Input<PullDown>, into_pull_down_input>,

    // ISSI SPI CS + bus
    pin issi0_cs = a11<PfA, into_peripheral_function_a>,
    pin issi1_cs = a31<PfA, into_peripheral_function_a>,
    pin spi_miso = a12<PfA, into_peripheral_function_a>,
    pin spi_mosi = a13<PfA, into_peripheral_function_a>,
    pin spi_sck = a14<PfA, into_peripheral_function_a>,

    // DAC0 (PB13, reserved for Step 6 percussive key audio)
    pin dac = b13<ExFn, into_extra_function>,

    // USB (UDP)
    pin usb_dm = b10<SysFn, into_system_function>,
    pin usb_dp = b11<SysFn, into_system_function>,
}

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

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = Peripherals::take().unwrap();
    let mut core = cortex_m::Peripherals::take().unwrap();
    core.SYST.disable_interrupt();
    core.SYST.disable_counter();
    SCB::clear_pendst();
    mpu::configure(&mut core.MPU);

    let mut watchdog = Watchdog::new(p.WDT);
    watchdog.feed();
    write_bootloader_marker(&p.GPBR, false);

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
    unsafe { rtt::init(p.RTT) };

    let ports = Ports::new(
        (p.PIOA, clocks.peripheral_clocks.pio_a.into_enabled_clock()),
        (p.PIOB, clocks.peripheral_clocks.pio_b.into_enabled_clock()),
    );
    let mut pins = Pins::new(ports, &p.MATRIX);
    // Park optional solenoid MOSFET gate LOW immediately.
    let _ = pins.solenoid.set_low();

    let layout = PhysicalLayout::from_straps(
        pins.cfg1.is_high().unwrap_or(false),
        pins.cfg2.is_high().unwrap_or(false),
    );
    defmt::info!("Keystone FS RMK starting (layout={:?})", layout);

    // Release IS31FL3743B SDB (HIGH) so SPI init succeeds and yellow DFU LEDs stay OFF.
    let mut led_shutdown = pins.debug_led;
    let _ = led_shutdown.set_high();
    Timer::after_millis(2).await;

    let mut issi = Is31fl3743bSpi::new(
        p.SPI,
        clocks.peripheral_clocks.spi.into_enabled_clock(),
        pins.spi_miso,
        pins.spi_mosi,
        pins.spi_sck,
    );
    issi.initialize(255).await;

    let mut sense_pins = SensePins {
        sense1: pins.sense1,
        sense2: pins.sense2,
        sense3: pins.sense3,
        sense4: pins.sense4,
        sense5: pins.sense5,
        sense6: pins.sense6,
    };
    let _adc = init_hall_adc(
        p.ADC,
        clocks.peripheral_clocks.adc.into_enabled_clock(),
        &mut sense_pins,
    );

    let cycles_per_us = get_master_clock_frequency().raw() / 1_000_000;
    let strobes = StrobeBank::new(
        [
            pins.strobe1.downgrade(),
            pins.strobe2.downgrade(),
            pins.strobe3.downgrade(),
            pins.strobe4.downgrade(),
            pins.strobe5.downgrade(),
            pins.strobe6.downgrade(),
            pins.strobe7.downgrade(),
            pins.strobe8.downgrade(),
            pins.strobe9.downgrade(),
            pins.strobe10.downgrade(),
            pins.strobe11.downgrade(),
            pins.strobe12.downgrade(),
            pins.strobe13.downgrade(),
            pins.strobe14.downgrade(),
            pins.strobe15.downgrade(),
            pins.strobe16.downgrade(),
            pins.strobe17.downgrade(),
            pins.strobe18.downgrade(),
            pins.strobe19.downgrade(),
            pins.strobe20.downgrade(),
            pins.strobe21.downgrade(),
            pins.strobe22.downgrade(),
        ],
        cycles_per_us,
    );

    const VIAL_KEYBOARD_ID: &[u8; 8] = b"KeystnFS";
    const VIAL_DEFINITION: &[u8] = include_bytes!("../vial.json.xz");

    #[cfg(feature = "flash-storage")]
    let (flash, serial_number) = {
        // Dedicated 8 KiB RMK Vial partition at 0x0047_a000..0x0047_bfff.
        let region = unsafe { core::slice::from_raw_parts_mut(0x0047_a000 as *mut u32, 8192 / 4) };
        let efc = atsam4_hal::efc::Efc::new(p.EFC0, region);
        let serial = match efc.read_unique_id() {
            Ok(id) => rmk::config::build_serial_number(id.map(u32::to_le_bytes).as_flattened()),
            Err(_) => rmk::config::build_serial_number("KeystoneFS"),
        };
        (rmk::storage::async_flash_wrapper(efc), serial)
    };
    #[cfg(not(feature = "flash-storage"))]
    let serial_number = rmk::config::build_serial_number("KeystoneFS-SRAM");

    let config = RmkConfig {
        device_config: DeviceConfig {
            vid: 0x308f,
            pid: 0x0027,
            manufacturer: "Input Club",
            product_name: BOARD_NAME,
            serial_number,
            ..Default::default()
        },
        vial_config: VialConfig::new(VIAL_KEYBOARD_ID, VIAL_DEFINITION, &[(0, 0), (5, 6)]),
        ..Default::default()
    };

    static KEYMAP: ConstStaticCell<KeymapData<ROWS, COLS, LAYERS>> =
        ConstStaticCell::new(KeymapData::new(keymap::default_keymap()));
    static BEHAVIOR: StaticCell<BehaviorConfig> = StaticCell::new();
    let keymap_data = KEYMAP.take();
    let behavior = BEHAVIOR.init_with(BehaviorConfig::default);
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

    let mut hall_matrix = KeystoneHallMatrix::new(strobes);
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
    let (usb, hid) = build_usb(sam4_usb::Driver(driver), config.device_config);
    let mut usb = usb.with_host_service(&host);
    defmt::info!("Keystone FS RMK ready");

    join4(
        async {
            #[cfg(feature = "flash-storage")]
            run_all!(hall_matrix, keyboard, storage, usb).await;
            #[cfg(not(feature = "flash-storage"))]
            run_all!(hall_matrix, keyboard, usb).await;
        },
        run_hid_io(hid, layout),
        capture_board_events(),
        run_board(&mut issi, led_shutdown, &keymap, &mut watchdog, &p.GPBR),
    )
    .await;
}

#[inline(never)]
fn build_usb(
    driver: sam4_usb::Driver<'static>,
    config: DeviceConfig<'static>,
) -> (
    UsbTransport<'static, sam4_usb::Driver<'static>>,
    HidReaderWriter<'static, sam4_usb::Driver<'static>, REPORT_SIZE, REPORT_SIZE>,
) {
    let mut builder = UsbTransport::builder(driver, config);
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
    (builder.build(), hid)
}

struct KeystoneHallMatrix {
    strobes: StrobeBank<COLS>,
    pipeline: HallPipeline<MSIZE>,
}

impl KeystoneHallMatrix {
    fn new(strobes: StrobeBank<COLS>) -> Self {
        Self {
            strobes,
            pipeline: HallPipeline::new(KeystoneSettings::factory_default()),
        }
    }

    async fn run(&mut self) -> ! {
        loop {
            // Apply staged settings and recalibration requests cleanly at scan boundary.
            let (next_settings, recal_all, recal_sw) = board(|s| {
                let next = if s.settings_dirty {
                    s.settings_dirty = false;
                    Some(s.settings.clone())
                } else {
                    None
                };
                let all = core::mem::take(&mut s.recalibrate_all);
                let one = s.recalibrate_scancode.take();
                (next, all, one)
            });
            if let Some(settings) = next_settings {
                self.pipeline.stage_settings(settings);
            }
            self.pipeline.apply_scan_boundary();
            if recal_all {
                self.pipeline.recalibrate_all();
            }
            if let Some(sw) = recal_sw
                && let Some(pos) = SWITCH_REMAP.iter().position(|&s| u16::from(s) == sw)
            {
                self.pipeline.recalibrate_index(pos);
            }

            // Scan all 22 active-LOW P-MOSFET columns sequentially (1 column on at a time).
            #[allow(clippy::needless_range_loop)]
            for col in 0..COLS {
                let samples = self.strobes.scan_column(col);
                for (row, &raw) in samples.iter().enumerate() {
                    let scancode = SCANCODES[row][col];
                    if scancode == 0 {
                        continue;
                    }
                    let index = col * ROWS + row;
                    let update = self.pipeline.record(index, scancode, raw);
                    board(|s| s.travel[usize::from(scancode)] = update.travel);
                    if let Some(pressed) = update.digital_change {
                        publish_event_async(KeyboardEvent::key(row as u8, col as u8, pressed))
                            .await;
                    }
                }
            }

            let unhealthy = self.pipeline.unhealthy_keys();
            board(|s| s.unhealthy_keys = unhealthy);
            // ~1 kHz full-matrix scan cadence, yielding cleanly to USB & HID-IO tasks.
            Timer::after_micros(400).await;
        }
    }
}

struct NoopFlash;
impl SettingsFlash for NoopFlash {
    fn read_slot(&self, _slot: usize, buf: &mut [u8; SLOT_BYTES]) -> Result<(), SettingsError> {
        buf.fill(0xFF);
        Ok(())
    }
    fn erase_slot(&mut self, _slot: usize) -> Result<(), SettingsError> {
        Ok(())
    }
    fn program_slot(
        &mut self,
        _slot: usize,
        _offset: usize,
        _data: &[u8],
    ) -> Result<(), SettingsError> {
        Ok(())
    }
}

async fn run_hid_io(
    mut hid: HidReaderWriter<'static, sam4_usb::Driver<'static>, REPORT_SIZE, REPORT_SIZE>,
    layout: PhysicalLayout,
) -> ! {
    let mut hidio = KeystoneHidIo::new(
        BOARD_NAME,
        env!("CARGO_PKG_VERSION"),
        KeystoneVariant::Fullsize,
        layout,
        true,
        board(|s| s.settings.clone()),
        0,
    );
    let mut request = [0u8; REPORT_SIZE];
    loop {
        hid.ready().await;
        hidio.host.unhealthy_keys = board(|s| s.unhealthy_keys);
        match select(
            hid.read(&mut request),
            Timer::after(Duration::from_millis(10)),
        )
        .await
        {
            Either::First(Ok(length)) => {
                let outcome = hidio.respond::<NoopFlash>(&request[..length], None);
                match outcome.action {
                    HostAction::ApplySettings => {
                        let next = hidio.host.active.clone();
                        board(|s| {
                            s.settings = next;
                            s.settings_dirty = true;
                        });
                    }
                    HostAction::RecalibrateAll => board(|s| s.recalibrate_all = true),
                    HostAction::RecalibrateKey { scancode } => {
                        board(|s| s.recalibrate_scancode = Some(scancode))
                    }
                    HostAction::EnterDfu => {}
                    HostAction::PreviewAudio { .. } | HostAction::None => {}
                }
                if let Some(reply) = outcome.report
                    && hid.write(&reply).await.is_ok()
                    && outcome.action == HostAction::EnterDfu
                {
                    Timer::after_millis(50).await;
                    board(|s| s.dfu_requested = true);
                }
            }
            Either::First(Err(_)) => Timer::after_millis(1).await,
            Either::Second(()) => {
                if !hidio.host.subscribed.is_empty() {
                    let now_ms = Instant::now().as_millis() as u32;
                    let packet = hidio.build_telemetry_report(now_ms, |sw| {
                        board(|s| s.travel.get(usize::from(sw)).copied().unwrap_or(0))
                    });
                    if let Some(pkt) = packet
                        && hid.write(&pkt).await.is_err()
                    {
                        hidio.host.note_telemetry_drop();
                    }
                }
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
    }
    #[cfg(not(feature = "flash-storage"))]
    false
}

async fn capture_board_events() -> ! {
    let mut locks = LedIndicatorEvent::subscriber();
    let mut actions = ActionEvent::subscriber();
    loop {
        match select(locks.next_event(), actions.next_event()).await {
            Either::First(event) => board(|s| s.lighting.locks = event.0.into_bits() & 7),
            Either::Second(event) if event.keyboard_event.pressed => {
                if let Action::User(code) = event.action {
                    board(|s| match code {
                        0 => s.dfu_requested = true,
                        1..=5 => s.lighting.apply_action(code),
                        6 => {
                            s.settings.audio_muted = !s.settings.audio_muted;
                            s.settings_dirty = true;
                        }
                        7 => {
                            s.settings.audio_preset = (s.settings.audio_preset % 4) + 1;
                            s.settings_dirty = true;
                        }
                        _ => {}
                    });
                }
            }
            Either::Second(_) => {}
        }
    }
}

async fn run_board(
    issi: &mut Is31fl3743bSpi,
    mut led_shutdown: impl OutputPin,
    keymap: &KeyMap<'_>,
    watchdog: &mut Watchdog,
    backup: &GPBR,
) -> ! {
    #[cfg(feature = "flash-storage")]
    if let Some(bytes) = rmk::storage::read_user_data(RGB_STORAGE_SLOT).await {
        board(|s| s.lighting.restore_settings(&bytes));
    }

    let mut issi_active = true;
    let mut phase = 0u32;
    loop {
        watchdog.feed();
        let (dfu, lighting) = board(|s| {
            s.lighting.active_layer = keymap.active_layer();
            (s.dfu_requested, s.lighting)
        });
        if dfu {
            // Drive PA15 LOW: shuts down IS31FL3743B and illuminates yellow DFU LEDs.
            let _ = led_shutdown.set_low();
            write_bootloader_marker(backup, true);
            SCB::sys_reset();
        }

        let usb_status = current_connection_status().usb;
        if usb_status == UsbState::Configured {
            if !issi_active {
                issi.set_enabled(true);
                issi_active = true;
            }
            let frames = lighting.render(KeystoneVariant::Fullsize, phase);
            issi.write_pwm_frames(&frames);
            if !lighting.paused {
                phase = phase.wrapping_add(32 + u32::from(lighting.speed) * 2);
            }
        } else if issi_active {
            // Software shutdown keeps PA15 HIGH so yellow DFU LEDs stay OFF while suspended.
            issi.set_enabled(false);
            issi_active = false;
        }
        Timer::after_millis(16).await;
    }
}
