// Copyright 2021-2026 Jacob Alexander & Input Club Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

#![no_std]
#![no_main]

use kiibohd_atsam4s::hal::pac as sam4_pac;
#[path = "../../../../../common/sam4s_mpu.rs"]
mod mpu;
#[path = "../../../../../common/sam4_dacc.rs"]
mod sam4_dacc;

use crate::constants::*;
use keystone_core::{
    audio::AudioEngine,
    board_map::{INDICATOR_BOTTOM_LED3, INDICATOR_TOP_LED2, PhysicalLayout},
};
use keystonefs::{Pins, kll};
use kiibohd_atsam4s::{
    self, LayerState, UsbState,
    constants::*,
    hal::{
        InputPin, OutputPin,
        clock::{Enabled, MainClock, SlowClock, Tc0Clock, Tc1Clock},
        gpio::{Output, Pa15, PushPull},
        pac::{GPBR, TC0},
        pdc::ReadDma,
        prelude::*,
        timer::TimerCounterChannel,
        watchdog::Watchdog,
    },
    heapless::{
        self, String,
        spsc::{Consumer, Producer, Queue},
    },
    kiibohd_hid_io, kiibohd_usb,
    kll_core::{CapabilityEvent, CapabilityRun, hid::Protocol},
    usb::{UdpBus, usb_device::bus::UsbBusAllocator, usb_device::device::UsbDeviceState},
};
use rtic_monotonics::systick::prelude::*;

systick_monotonic!(Systick, 1_000);

mod constants;

fn write_bootloader_marker(backup: &GPBR, enter: bool) {
    let marker = *b"\xff\x00\x7fRESET TO LOADER\x7f\x00\xff\x00\x00\x00";
    let (chunks, _) = marker.as_chunks::<4>();
    for (register, chunk) in backup.gpbr.iter().zip(chunks) {
        let bits = if enter { u32::from_le_bytes(*chunk) } else { 0 };
        unsafe { register.write_with_zero(|w| w.bits(bits)) };
    }
}

/// Convert USB HID lock bits (`bit0=NumLock, bit1=CapsLock, bit2=ScrollLock`) into
/// hardware `[Blue, Green, Red]` values for the top indicator LED (`LED2`).
fn lock_leds_bgr(locks: u8) -> [u8; 3] {
    let num = (locks & 0x01) != 0;
    let caps = (locks & 0x02) != 0;
    let scroll = (locks & 0x04) != 0;
    let b = if caps || scroll { 140 } else { 0 };
    let g = if caps || num { 140 } else { 0 };
    let r = if caps { 140 } else { 0 };
    [b, g, r]
}

// ----- RTIC -----

// RTIC requires that unused interrupts are declared in an extern block when
// using software tasks; these free interrupts will be used to dispatch the
// software tasks.
#[rtic::app(device = kiibohd_atsam4s::hal::pac, peripherals = true, dispatchers = [UART1, USART0, USART1, SSC, PWM, ACC, TWI0, TWI1])]
mod app {
    use super::*;

    // ----- Types -----

    type LayerLookup = kiibohd_atsam4s::kll_core::layout::LayerLookup<'static, LAYOUT_SIZE>;
    type Matrix = kiibohd_atsam4s::hall_effect::HallMatrix<CSIZE, MSIZE>;

    // ----- Structs -----

    #[shared]
    struct Shared {
        adc: Option<kiibohd_atsam4s::hall_effect::AdcTransfer<ADC_BUF_SIZE>>,
        audio: AudioEngine,
        dacc: sam4_dacc::Sam4DaccAudio,
        hidio_intf: kiibohd_atsam4s::HidioCommandInterface,
        issi: kiibohd_atsam4s::issi_spi::Is31fl3743bAtsam4Dma<
            ISSI_DRIVER_CHIPS,
            ISSI_DRIVER_QUEUE_SIZE,
        >,
        layer_state: LayerState,
        led_lock_mask: [kiibohd_atsam4s::issi_spi::LedMask; LED_MASK_SIZE],
        led_test: kiibohd_atsam4s::LedTest,
        lock_leds: u8,
        manu_test_data: heapless::Vec<u8, { kiibohd_hid_io::MESSAGE_LEN - 4 }>,
        matrix: Matrix,
        protocol_request: Option<Protocol>,
        spi: Option<kiibohd_atsam4s::issi_spi::SpiParkedDma>,
        spi_rxtx: Option<kiibohd_atsam4s::issi_spi::SpiTransferRxTx>,
        tcc0: TimerCounterChannel<TC0, Tc0Clock<Enabled>, 0, TCC0_FREQ>,
        usb_dev: kiibohd_atsam4s::UsbDevice,
        usb_hid: kiibohd_atsam4s::HidInterface,
    }

    #[local]
    struct Local {
        backup: GPBR,
        ctrl_producer: Producer<'static, kiibohd_usb::CtrlState, CTRL_QUEUE_SIZE>,
        debug_led: Pa15<Output<PushPull>>,
        kbd_led_consumer: Consumer<'static, kiibohd_usb::LedState, KBD_LED_QUEUE_SIZE>,
        kbd_producer: Producer<'static, kiibohd_usb::KeyState, KBD_QUEUE_SIZE>,
        mouse_producer: Producer<'static, kiibohd_usb::MouseState, MOUSE_QUEUE_SIZE>,
        prev_pressed: [bool; MSIZE],
        rtt: kiibohd_atsam4s::RealTimeTimer,
        sense_pins: kiibohd_atsam4s::hall_effect::SensePins,
        tcc1: TimerCounterChannel<TC0, Tc1Clock<Enabled>, 1, TCC1_FREQ>,
        usb_state: UsbDeviceState,
        usb_state_consumer: Consumer<'static, kiibohd_atsam4s::UsbState, USB_STATE_QUEUE_SIZE>,
        usb_state_producer: Producer<'static, kiibohd_atsam4s::UsbState, USB_STATE_QUEUE_SIZE>,
        wdt: Watchdog,
    }

    #[init(
        local = [
            adc_buf: [u16; ADC_BUF_SIZE] = [0; ADC_BUF_SIZE],
            ctrl_queue: Queue<kiibohd_usb::CtrlState, CTRL_QUEUE_SIZE> = Queue::new(),
            kbd_queue: Queue<kiibohd_usb::KeyState, KBD_QUEUE_SIZE> = Queue::new(),
            kbd_led_queue: Queue<kiibohd_usb::LedState, KBD_LED_QUEUE_SIZE> = Queue::new(),
            mouse_queue: Queue<kiibohd_usb::MouseState, MOUSE_QUEUE_SIZE> = Queue::new(),
            usb_state_queue: Queue<UsbState, USB_STATE_QUEUE_SIZE> = Queue::new(),
            serial_number: String<126> = String::new(),
            spi_tx_buf: [u32; SPI_TX_BUF_SIZE] = [0; SPI_TX_BUF_SIZE],
            spi_rx_buf: [u32; SPI_RX_BUF_SIZE] = [0; SPI_RX_BUF_SIZE],
            usb_bus: Option<UsbBusAllocator<UdpBus>> = None,
    ])]
    fn init(cx: init::Context) -> (Shared, Local) {
        let mut mpu = cx.core.MPU;
        mpu::configure(&mut mpu);

        // Clear any stale DFU marker so a normal reset boots firmware.
        write_bootloader_marker(&cx.device.GPBR, false);

        let (wdt, mut clocks, chip, tc0_chs, rtt, gpio_ports, _efc) = kiibohd_atsam4s::initial_init(
            cx.device.CHIPID,
            cx.device.EFC0,
            cx.device.PIOA,
            cx.device.PIOB,
            cx.device.PMC,
            cx.device.RTT,
            &cx.device.SUPC,
            cx.device.TC0,
            cx.device.WDT,
            MainClock::Crystal12Mhz,
            SlowClock::RcOscillator32Khz,
            cx.local.serial_number,
            VERGEN_GIT_COMMIT_COUNT.parse().unwrap(),
            true,
        );

        // Setup pins
        let mut pins = Pins::new(gpio_ports, &cx.device.MATRIX);
        // Park optional solenoid MOSFET gate low at boot.
        let _ = pins.solenoid.set_low();

        // Detect PCB layout from PA29/PA30 hardware straps (ANSI/ISO/JIS).
        let layout = PhysicalLayout::from_straps(
            pins.cfg1.is_high().unwrap_or(false),
            pins.cfg2.is_high().unwrap_or(false),
        );
        defmt::info!("Keystone FS physical layout: {:?}", layout);

        let mut sense_pins = kiibohd_atsam4s::hall_effect::SensePins {
            sense1: pins.sense1,
            sense2: pins.sense2,
            sense3: pins.sense3,
            sense4: pins.sense4,
            sense5: pins.sense5,
            sense6: pins.sense6,
        };

        // Setup hall effect matrix
        let mut tcc0 = tc0_chs.ch0;
        let (adc, matrix) = kiibohd_atsam4s::hall_effect::init::<CSIZE, RSIZE, MSIZE>(
            cx.device.ADC,
            clocks.peripheral_clocks.adc.into_enabled_clock(),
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
            &mut sense_pins,
            &mut tcc0,
            kll::ANALOG_DISTANCE_KEYS,
        );

        // Setup kll-core
        let loop_condition_lookup = kll::LOOP_CONDITION_LOOKUP;
        let layer_lookup = LayerLookup::new(
            kll::LAYER_LOOKUP,
            kll::TRIGGER_GUIDES,
            kll::RESULT_GUIDES,
            kll::TRIGGER_RESULT_MAPPING,
            loop_condition_lookup,
        );
        let layer_state = LayerState::new(layer_lookup, 0);

        // ISSI + SPI Driver setup (drives PA15 high to release SDB and extinguish yellow DFU LEDs)
        let issi_default_brightness = 255;
        let issi_default_enable = true;
        let mut tcc1 = tc0_chs.ch1;
        let (spi_rxtx, mut issi) = kiibohd_atsam4s::issi_spi::init(
            &mut pins.debug_led,
            issi_default_brightness,
            issi_default_enable,
            cx.device.SPI,
            clocks.peripheral_clocks.spi.into_enabled_clock(),
            pins.spi_miso,
            pins.spi_mosi,
            cx.local.spi_rx_buf,
            pins.spi_sck,
            cx.local.spi_tx_buf,
            &mut tcc1,
        );

        for chip in issi.pwm_page_buf() {
            chip.iter_mut().for_each(|e| *e = 255);
        }
        for chip in issi.scaling_page_buf() {
            chip.iter_mut().for_each(|e| *e = 100);
        }
        issi.scaling().unwrap();
        issi.pwm().unwrap();

        // Dedicated indicator LEDs (LED2 top, LED3 bottom) between Esc and F1.
        let led_lock_mask = [
            kiibohd_atsam4s::issi_spi::LedMask::new(
                INDICATOR_TOP_LED2.0,
                INDICATOR_TOP_LED2.1,
                [0, 0, 0],
            ),
            kiibohd_atsam4s::issi_spi::LedMask::new(
                INDICATOR_BOTTOM_LED3.0,
                INDICATOR_BOTTOM_LED3.1,
                [0, 0, 0],
            ),
        ];

        // Setup USB + HID-IO interface with DFU flash-mode support enabled.
        let (usb_state_producer, usb_state_consumer) = cx.local.usb_state_queue.split();
        let usb_state = UsbDeviceState::Default;
        let (
            usb_dev,
            usb_hid,
            hidio_intf,
            ctrl_producer,
            kbd_led_consumer,
            kbd_producer,
            mouse_producer,
        ) = kiibohd_atsam4s::usb_init(
            &chip,
            cx.local.ctrl_queue,
            cx.local.kbd_led_queue,
            cx.local.kbd_queue,
            VERGEN_GIT_COMMIT_COUNT.parse().unwrap(),
            VERGEN_GIT_SEMVER,
            cx.local.mouse_queue,
            cx.local.serial_number,
            cx.device.UDP,
            clocks.peripheral_clocks.udp,
            pins.udp_ddm,
            pins.udp_ddp,
            cx.local.usb_bus,
            Default::default(),
            true,
        );

        // Initialize SAM4S DACC (PB13) + TC0 Ch2 at 44.1 kHz (muted by default).
        let mut dacc = sam4_dacc::Sam4DaccAudio::new();
        dacc.init(MCU_FREQ);
        let audio = AudioEngine::default();

        // Initialize the 1 kHz SysTick monotonic timer
        Systick::start(cx.core.SYST, MCU_FREQ);
        defmt::trace!("Systick (Monotonic) started");
        let _ = audio_service::spawn();

        // Manufacturing test data buffer (ready flag = 0, next strobe = 0)
        let manu_test_data = heapless::Vec::from_slice(&[0, 0]).unwrap();

        (
            Shared {
                adc: Some(adc.read(cx.local.adc_buf)),
                audio,
                dacc,
                hidio_intf,
                issi,
                layer_state,
                led_test: kiibohd_atsam4s::LedTest::Disabled,
                led_lock_mask,
                lock_leds: 0,
                manu_test_data,
                matrix,
                protocol_request: None,
                spi: None,
                spi_rxtx: Some(spi_rxtx),
                tcc0,
                usb_dev,
                usb_hid,
            },
            Local {
                backup: cx.device.GPBR,
                ctrl_producer,
                debug_led: pins.debug_led,
                kbd_led_consumer,
                kbd_producer,
                mouse_producer,
                prev_pressed: [false; MSIZE],
                rtt,
                sense_pins,
                tcc1,
                usb_state,
                usb_state_consumer,
                usb_state_producer,
                wdt,
            },
        )
    }

    /// Timer task (TC0): triggers the next Hall-effect ADC strobe read.
    #[task(priority = 13, binds = TC0, shared = [
        adc,
        tcc0,
    ])]
    fn tc0(cx: tc0::Context) {
        (cx.shared.adc, cx.shared.tcc0).lock(|adc, tcc0| {
            if tcc0.clear_interrupt_flags()
                && let Some(adc) = adc
            {
                adc.resume();
            }
        });
    }

    /// Timer task (TC1): schedules LED frame processing.
    #[task(priority = 13, binds = TC1, local = [
        tcc1,
    ], shared = [])]
    fn tc1(cx: tc1::Context) {
        if cx.local.tcc1.clear_interrupt_flags() && led_frame_process::spawn().is_err() {
            defmt::warn!("Unable to schedule frame...FPS unstable");
        }
    }

    /// Watchdog maintenance tick (500 ms RTT alarm).
    #[task(priority = 1, binds = RTT, local = [
        rtt,
        wdt,
    ])]
    fn rtt(cx: rtt::Context) {
        cx.local.rtt.clear_interrupt_flags();
        cx.local.wdt.feed();
    }

    /// LED Frame Processing Task (60 Hz).
    #[task(priority = 8, local = [
        usb_state_consumer,
    ], shared = [
        hidio_intf,
        issi,
        led_lock_mask,
        led_test,
        lock_leds,
        spi,
        spi_rxtx,
    ])]
    async fn led_frame_process(cx: led_frame_process::Context) {
        (
            cx.shared.hidio_intf,
            cx.shared.issi,
            cx.shared.led_lock_mask,
            cx.shared.led_test,
            cx.shared.lock_leds,
        )
            .lock(|hidio_intf, issi, led_lock_mask, led_test, lock_leds| {
                // Keep steady host lock LEDs on LED2 without decaying.
                led_lock_mask[0].mask = lock_leds_bgr(*lock_leds);
                led_lock_mask[0].frames_since_update = 0;
                led_lock_mask[1].frames_since_update = 0;

                // Look for manufacturing test commands
                let (regular_processing, spawn_led_test) =
                    kiibohd_atsam4s::issi_spi::led_frame_process_manufacturing_tests_task(
                        hidio_intf, issi, led_test,
                    );

                if spawn_led_test {
                    let _ = led_test::spawn();
                }

                // Enable SPI DMA to update frame (USB Suspend uses ISSI software shutdown
                // so PA15 stays high and the yellow DFU LEDs remain off while suspended).
                (cx.shared.spi, cx.shared.spi_rxtx).lock(|spi_periph, spi_rxtx| {
                    kiibohd_atsam4s::issi_spi::led_frame_process_is31fl3743b_dma_task(
                        hidio_intf,
                        issi,
                        spi_periph,
                        spi_rxtx,
                        led_lock_mask,
                        regular_processing,
                        cx.local.usb_state_consumer,
                    );
                });
            });
    }

    /// LED Test Results (2 ms settle per AN-107).
    #[task(priority = 7, shared = [
        hidio_intf,
        issi,
        led_test,
    ])]
    async fn led_test(cx: led_test::Context) {
        Systick::delay(2_u32.millis()).await;
        (cx.shared.hidio_intf, cx.shared.issi, cx.shared.led_test).lock(
            |hidio_intf, issi, led_test| {
                if kiibohd_atsam4s::issi_spi::led_test_task(hidio_intf, issi, led_test) {
                    let _ = led_test::spawn();
                    let _ = led_frame_process::spawn();
                }
            },
        );
    }

    /// Macro Processing Task.
    #[task(priority = 10, local = [
        ctrl_producer,
        kbd_led_consumer,
        kbd_producer,
        mouse_producer,
        prev_pressed,
    ], shared = [
        audio,
        hidio_intf,
        layer_state,
        lock_leds,
        matrix,
        protocol_request,
    ])]
    async fn macro_process(mut cx: macro_process::Context) {
        let mut flash = false;
        let mut protocol = None;
        (cx.shared.layer_state, cx.shared.matrix).lock(|layer_state, matrix| {
            // Detect confirmed physical press/release transitions for built-in DACC audio.
            cx.shared.audio.lock(|audio| {
                for (pos, &scan) in SWITCH_REMAP.iter().enumerate() {
                    if scan == 0 {
                        continue;
                    }
                    let is_down = matrix.state(pos).is_some_and(|st| {
                        st.ok().is_some_and(|sense| {
                            sense
                                .trigger_events::<MAX_PER_KEY_EVENTS>(usize::from(scan), false)
                                .any(|ev| {
                                    matches!(
                                        ev,
                                        kiibohd_atsam4s::kll_core::TriggerEvent::Switch {
                                            state: kiibohd_atsam4s::kll_core::trigger::Phro::Press
                                                | kiibohd_atsam4s::kll_core::trigger::Phro::Hold,
                                            ..
                                        }
                                    )
                                })
                        })
                    });
                    if is_down != cx.local.prev_pressed[pos] {
                        cx.local.prev_pressed[pos] = is_down;
                        audio.trigger_transition(is_down);
                    }
                }
            });
            // Query HID LED Events and track NumLock / CapsLock / ScrollLock.
            (cx.shared.hidio_intf, cx.shared.lock_leds).lock(|hidio_intf, locks| {
                kiibohd_atsam4s::macro_process_led_events_task(
                    cx.local.kbd_led_consumer,
                    hidio_intf,
                    layer_state,
                    |event| match event {
                        kiibohd_usb::LedState::Activate(id @ 1..=3) => *locks |= 1 << (id - 1),
                        kiibohd_usb::LedState::Deactivate(id @ 1..=3) => *locks &= !(1 << (id - 1)),
                        _ => {}
                    },
                );
            });

            let mut logical_matrix = kiibohd_atsam4s::hall_effect::LogicalMatrix {
                matrix,
                scancodes: SWITCH_REMAP,
            };
            kiibohd_atsam4s::macro_process_task::<CSIZE, MSIZE, _>(
                cx.local.ctrl_producer,
                cx.local.kbd_producer,
                cx.local.mouse_producer,
                layer_state,
                &mut logical_matrix,
                |action, layers| match action {
                    CapabilityRun::McuFlashMode {
                        state: CapabilityEvent::Initial,
                    } => {
                        flash = true;
                        false
                    }
                    CapabilityRun::HidProtocol {
                        state: CapabilityEvent::Initial,
                        mode,
                    } => {
                        protocol = Some(mode);
                        false
                    }
                    other => kiibohd_atsam4s::hall_effect::handle_layer_action(other, layers),
                },
            );
        });

        if protocol.is_some() {
            cx.shared
                .protocol_request
                .lock(|pending| *pending = protocol);
        }
        if flash {
            let _ = enter_dfu::spawn();
        }

        if usb_process::spawn().is_err() {
            defmt::warn!("Could not schedule usb_process");
        }
    }

    /// USB Outgoing Events Task.
    #[task(priority = 11, local = [
        usb_state,
        usb_state_producer,
    ], shared = [
        protocol_request,
        usb_dev,
        usb_hid,
    ])]
    async fn usb_process(mut cx: usb_process::Context) {
        let protocol = cx.shared.protocol_request.lock(Option::take);
        let usb_dev = cx.shared.usb_dev;
        let usb_hid = cx.shared.usb_hid;
        (usb_hid, usb_dev).lock(|usb_hid, usb_dev| {
            if let Some(protocol) = protocol {
                use kiibohd_usb::{HidProtocolMode, ProtocolModeConfig};
                let boot = match protocol {
                    Protocol::Boot => true,
                    Protocol::Application => false,
                    Protocol::Toggle => usb_hid.get_kbd_protocol_mode() != HidProtocolMode::Boot,
                };
                let (mode, config) = if boot {
                    (HidProtocolMode::Boot, ProtocolModeConfig::ForceBoot)
                } else {
                    (HidProtocolMode::Report, ProtocolModeConfig::ForceReport)
                };
                usb_hid.set_kbd_protocol_mode(mode, config);
            }
            kiibohd_atsam4s::usb_process_task(
                usb_dev,
                usb_hid,
                cx.local.usb_state,
                cx.local.usb_state_producer,
            );
        });
    }

    /// Controlled bootloader handoff (silences DACC, writes GPBR magic, shuts down ISSI, resets MCU).
    #[task(priority = 9, local = [backup, debug_led], shared = [audio, dacc])]
    async fn enter_dfu(cx: enter_dfu::Context) {
        (cx.shared.audio, cx.shared.dacc).lock(|audio, dacc| {
            audio.set_suspended(true);
            dacc.silence_now(audio);
        });
        // Allow host to receive the HID-IO ACK before resetting into DFU.
        Systick::delay(50_u32.millis()).await;
        // Drive PA15 low: puts IS31FL3743B in hardware shutdown and turns on yellow DFU LEDs.
        let _ = cx.local.debug_led.set_low();
        write_bootloader_marker(cx.local.backup, true);
        cortex_m::peripheral::SCB::sys_reset();
    }

    /// Periodic 2 ms DACC audio service task (keeps 5.8 ms PDC ping-pong buffers fed without underrun).
    #[task(priority = 6, shared = [audio, dacc, usb_dev])]
    async fn audio_service(mut cx: audio_service::Context) {
        loop {
            let configured = cx
                .shared
                .usb_dev
                .lock(|dev| dev.state() == UsbDeviceState::Configured);
            (&mut cx.shared.audio, &mut cx.shared.dacc).lock(|audio, dacc| {
                if configured {
                    audio.set_suspended(false);
                    dacc.poll(audio);
                } else {
                    audio.set_suspended(true);
                    dacc.silence_now(audio);
                }
            });
            Systick::delay(2_u32.millis()).await;
        }
    }

    /// ADC Interrupt.
    #[task(priority = 14, binds = ADC, local = [
        sense_pins,
    ], shared = [
        adc,
        hidio_intf,
        layer_state,
        manu_test_data,
        matrix,
        tcc0,
    ])]
    fn adc(cx: adc::Context) {
        let adc = cx.shared.adc;
        let hidio_intf = cx.shared.hidio_intf;
        let layer_state = cx.shared.layer_state;
        let manu_test_data = cx.shared.manu_test_data;
        let matrix = cx.shared.matrix;
        let sense_pins = cx.local.sense_pins;
        let tcc0 = cx.shared.tcc0;

        (adc, hidio_intf, layer_state, manu_test_data, matrix, tcc0).lock(
            |adc_pdc, hidio_intf, layer_state, manu_test_data, matrix, tcc0| {
                let strobe =
                    kiibohd_atsam4s::hall_effect::adc_irq::<CSIZE, RSIZE, MSIZE, ADC_BUF_SIZE>(
                        adc_pdc,
                        sense_pins,
                        tcc0,
                        hidio_intf,
                        layer_state,
                        manu_test_data,
                        matrix,
                        SWITCH_REMAP,
                        kll::ANALOG_DISTANCE_KEYS,
                    );

                if strobe == 0 && macro_process::spawn().is_err() {
                    defmt::warn!("Could not schedule macro_process");
                }
            },
        );
    }

    /// SPI Interrupt.
    #[task(priority = 12, binds = SPI, shared = [
        issi,
        spi,
        spi_rxtx,
    ])]
    fn spi(cx: spi::Context) {
        let issi = cx.shared.issi;
        let spi_periph = cx.shared.spi;
        let spi_rxtx = cx.shared.spi_rxtx;

        (issi, spi_periph, spi_rxtx).lock(|issi, spi_periph, spi_rxtx| {
            kiibohd_atsam4s::issi_spi::spi_irq(issi, spi_periph, spi_rxtx);
        });
    }

    /// USB Device Interrupt.
    #[task(priority = 14, binds = UDP, shared = [
        hidio_intf,
        manu_test_data,
        usb_dev,
        usb_hid,
    ])]
    fn udp(cx: udp::Context) {
        let usb_dev = cx.shared.usb_dev;
        let usb_hid = cx.shared.usb_hid;
        let hidio_intf = cx.shared.hidio_intf;
        let manu_test_data = cx.shared.manu_test_data;

        (usb_dev, usb_hid, hidio_intf, manu_test_data).lock(
            |usb_dev, usb_hid, hidio_intf, manu_test_data| {
                kiibohd_atsam4s::hall_effect::hidio_send_irq(hidio_intf, manu_test_data);
                kiibohd_atsam4s::udp_irq(usb_dev, usb_hid, hidio_intf);
                if hidio_intf.mut_interface().take_flash_request() {
                    let _ = enter_dfu::spawn();
                }
            },
        );
    }
}
