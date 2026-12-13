// Copyright 2021-2023 Jacob Alexander
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

#![no_std]
#![no_main]

#[path = "../../../common/sam4s_mpu.rs"]
mod mpu;

use crate::constants::*;
use atsam4_hal::{
    ToggleableOutputPin,
    clock::{Enabled, MainClock, SlowClock, Tc0Clock, Tc1Clock},
    gpio::*,
    pac::{GPBR, TC0, TWI0, TWI1},
    prelude::*,
    timer::TimerCounterChannel,
    twi::{
        Twi0, Twi1,
        pdc::{self, AsyncTwi},
    },
    udp::{UdpBus, usb_device::bus::UsbBusAllocator, usb_device::device::UsbDeviceState},
    watchdog::Watchdog,
};

use embedded_hal::digital::OutputPin;
use futures_util::future::join;
use gemini::{
    Pins, factory_lighting, kll, led_map::GLOBAL_CURRENT, lighting_store::LightingStore,
    usb_ports::UsbPorts,
};
use is31fl3733::{Is31fl3733, Sync};
use kiibohd_atsam4s::{
    self, LayerState, UsbState,
    constants::*,
    heapless::{
        Deque, String, Vec,
        spsc::{Consumer, Producer, Queue},
    },
    kiibohd_hid_io::{self, Commands, HidIoEvent, h0051},
    kiibohd_usb,
    kll_core::{CapabilityEvent, CapabilityRun, StorageOperation, TriggerEvent, hid::Protocol},
};
use rtic_monotonics::systick::prelude::*;

#[cfg(feature = "sram-qualification")]
use core::sync::atomic::{AtomicU32, Ordering};

#[cfg(feature = "sram-qualification")]
#[unsafe(no_mangle)]
static GEMINI_LED_FRAMES: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];

systick_monotonic!(Systick, 1_000);

mod constants;
#[path = "../../../common/sam4-rtic/led.rs"]
mod led;

// ----- RTIC -----

// RTIC requires that unused interrupts are declared in an extern block when
// using software tasks; these free interrupts will be used to dispatch the
// software tasks.
#[rtic::app(device = atsam4_hal::pac, peripherals = true, dispatchers = [UART1, USART0, USART1, SSC, PWM, ACC, ADC, SPI])]
mod app {
    use super::*;
    use factory_lighting::FactoryLighting;

    // ----- Types -----

    type LayerLookup = kiibohd_atsam4s::kll_core::layout::LayerLookup<'static, LAYOUT_SIZE>;
    type Matrix = gemini::matrix::Matrix<PioX<Output<PushPull>>, PioX<Input<PullDown>>>;

    struct LogicalMatrix<'a>(&'a Matrix);
    impl kiibohd_atsam4s::KeyScanning<MAX_PER_KEY_EVENTS> for LogicalMatrix<'_> {
        fn generate_events(
            &self,
            index: usize,
        ) -> kiibohd_atsam4s::kll_core::layout::TriggerEventIterator<MAX_PER_KEY_EVENTS> {
            let events = self.0.event_at(index).into_iter().collect();
            kiibohd_atsam4s::kll_core::layout::TriggerEventIterator::new(events)
        }
    }

    type Led0 = led::Controller<AsyncTwi<TWI0, (Pa3<PfA>, Pa4<PfA>)>>;
    type Led1 = led::Controller<AsyncTwi<TWI1, (Pb4<PfA>, Pb5<PfA>)>>;

    // ----- Structs -----

    //
    // Shared resources used by tasks/interrupts
    //
    #[shared]
    struct Shared {
        hidio_intf: kiibohd_atsam4s::HidioCommandInterface,
        layer_state: kiibohd_atsam4s::LayerState,
        storage_request: Option<StorageOperation>,
        lighting_actions: Deque<factory_lighting::Action, 16>,
        frame_period_ms: u8,
        protocol_request: Option<Protocol>,
        lock_leds: u8,
        active_layers: u8,
        port_switch: bool,
        matrix: Matrix,
        usb_dev: kiibohd_atsam4s::UsbDevice,
        usb_hid: kiibohd_atsam4s::HidInterface,
    }

    //
    // Local resources, static mut variables, no locking necessary
    // (e.g. can be initialized in init and used in 1 other task function)
    //
    #[local]
    struct Local {
        backup: GPBR,
        ctrl_producer: Producer<'static, kiibohd_usb::CtrlState, CTRL_QUEUE_SIZE>,
        debug_led: Pb0<Output<PushPull>>,
        kbd_led_consumer: Consumer<'static, kiibohd_usb::LedState, KBD_LED_QUEUE_SIZE>,
        led0: Led0,
        led1: Led1,
        led_shutdown: Pa15<Output<PushPull>>,
        led_reset: Pa17<Output<PushPull>>,
        lighting: FactoryLighting,
        lighting_store: Option<LightingStore<atsam4_hal::efc::Efc>>,
        active_frame_period_ms: u8,
        led_test_start: Option<u32>,
        led_enabled: bool,
        kbd_producer: Producer<'static, kiibohd_usb::KeyState, KBD_QUEUE_SIZE>,
        mouse_producer: Producer<'static, kiibohd_usb::MouseState, MOUSE_QUEUE_SIZE>,
        rtt: kiibohd_atsam4s::RealTimeTimer,
        tcc0: TimerCounterChannel<TC0, Tc0Clock<Enabled>, 0, TCC0_FREQ>,
        tcc1: TimerCounterChannel<TC0, Tc1Clock<Enabled>, 1, TCC1_FREQ>,
        usb_state: UsbDeviceState,
        usb_mux: Pa12<Output<PushPull>>,
        usb_ports: UsbPorts,
        //usb_state_consumer: Consumer<'static, kiibohd_atsam4s::UsbState, USB_STATE_QUEUE_SIZE>,
        usb_state_producer: Producer<'static, kiibohd_atsam4s::UsbState, USB_STATE_QUEUE_SIZE>,
        wdt: Watchdog,
    }

    //
    // Initialization
    //
    #[init(
        local = [
            ctrl_queue: Queue<kiibohd_usb::CtrlState, CTRL_QUEUE_SIZE> = Queue::new(),
            kbd_queue: Queue<kiibohd_usb::KeyState, KBD_QUEUE_SIZE> = Queue::new(),
            kbd_led_queue: Queue<kiibohd_usb::LedState, KBD_LED_QUEUE_SIZE> = Queue::new(),
            mouse_queue: Queue<kiibohd_usb::MouseState, MOUSE_QUEUE_SIZE> = Queue::new(),
            usb_state_queue: Queue<UsbState, USB_STATE_QUEUE_SIZE> = Queue::new(),
            serial_number: String<126> = String::new(),
            usb_bus: Option<UsbBusAllocator<UdpBus>> = None,
    ])]
    fn init(cx: init::Context) -> (Shared, Local) {
        let alternate_port = cx.device.PIOA.odsr.read().bits() & (1 << 12) != 0;
        let mut mpu = cx.core.MPU;
        mpu::configure(&mut mpu);
        let (wdt, mut clocks, chip, mut tc0_chs, rtt, gpio_ports, efc0) =
            kiibohd_atsam4s::initial_init(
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
                !cfg!(feature = "sram-qualification"),
            );

        // Setup pins
        let mut pins = Pins::new(gpio_ports, &cx.device.MATRIX);
        if alternate_port {
            pins.usb_mux.set_high().unwrap();
        } else {
            pins.usb_mux.set_low().unwrap();
        }
        let delay_ms = || cortex_m::asm::delay(MCU_FREQ / 1000);
        pins.issi_sdb.set_low().unwrap();
        pins.issi_reset.set_low().unwrap();
        delay_ms();
        pins.issi_reset.set_high().unwrap();
        delay_ms();
        pins.issi_reset.set_low().unwrap();
        delay_ms();
        pins.issi_sdb.set_high().unwrap();
        delay_ms();
        delay_ms();
        led::clear_bus(&mut pins.issi0_sda, &mut pins.issi0_scl);
        led::clear_bus(&mut pins.issi1_sda, &mut pins.issi1_scl);
        pins.issi_sdb.set_low().unwrap();

        let twi0 = Twi0::new(
            cx.device.TWI0,
            clocks.peripheral_clocks.twi_0.into_enabled_clock(),
            (
                pins.issi0_sda.into_peripheral_function_a(&cx.device.MATRIX),
                pins.issi0_scl.into_peripheral_function_a(&cx.device.MATRIX),
            ),
            ::fugit::RateExtU32::kHz(100),
        )
        .unwrap();
        let twi1 = Twi1::new(
            cx.device.TWI1,
            clocks.peripheral_clocks.twi_1.into_enabled_clock(),
            (
                pins.issi1_sda.into_peripheral_function_a(&cx.device.MATRIX),
                pins.issi1_scl.into_peripheral_function_a(&cx.device.MATRIX),
            ),
            ::fugit::RateExtU32::kHz(100),
        )
        .unwrap();
        // These PDC channels are serviced exclusively by the RTIC TWI handlers.
        let twi0 = unsafe { twi0.into_pdc_async() };
        let twi1 = unsafe { twi1.into_pdc_async() };

        // Select the peripheral-clock glitch filter for the matrix sense pins.
        // Each pin belongs to PIOA and is exclusively owned by the matrix.
        const SENSE_MASK: u32 =
            (1 << 26) | (1 << 25) | (1 << 24) | (1 << 13) | (1 << 14) | (1 << 31);
        let sense_port = unsafe { &*atsam4_hal::pac::PIOA::ptr() };
        unsafe {
            sense_port.ifscdr.write_with_zero(|w| w.bits(SENSE_MASK));
            sense_port.ifer.write_with_zero(|w| w.bits(SENSE_MASK));
        }

        // Setup Keyscanning Matrix
        let matrix = Matrix::new(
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
            ],
            [
                pins.sense1.downgrade(),
                pins.sense2.downgrade(),
                pins.sense3.downgrade(),
                pins.sense4.downgrade(),
                pins.sense5.downgrade(),
                pins.sense6.downgrade(),
            ],
        );
        let tcc0 = &mut tc0_chs.ch0;
        tcc0.clock_input(TCC0_DIV);
        tcc0.start(::fugit::TimerDurationU32::<TCC0_FREQ>::micros(
            SCAN_PERIOD_US,
        ));
        tcc0.enable_interrupt();

        // Setup kll-core
        let loop_condition_lookup = kll::LOOP_CONDITION_LOOKUP;

        // Load datastructures into kll-core
        let layer_lookup = LayerLookup::new(
            kll::LAYER_LOOKUP,
            kll::TRIGGER_GUIDES,
            kll::RESULT_GUIDES,
            kll::TRIGGER_RESULT_MAPPING,
            loop_condition_lookup,
        );

        // Initialize LayerState for kll-core
        let layer_state = LayerState::new(layer_lookup, 0);

        // Setup USB + HID-IO interface
        let (usb_state_producer, _usb_state_consumer) = cx.local.usb_state_queue.split();
        let usb_state = UsbDeviceState::Default;
        let (
            usb_dev,
            usb_hid,
            mut hidio_intf,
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
            GEMINI_IDENTITY,
            true,
        );

        hidio_intf
            .mut_interface()
            .led_buffer
            .truncate(2 * is31fl3733::CHANNELS);

        // LED Frame Timer
        let mut tcc1 = tc0_chs.ch1;
        tcc1.clock_input(TCC1_DIV);
        tcc1.start(::fugit::TimerDurationU32::<TCC1_FREQ>::millis(u32::from(
            factory_lighting::DEFAULT_FRAME_MS,
        ))); // 17 ms -> ~60 fps (16.6667 ms)
        defmt::trace!("TCC1 started - LED Frame Scheduling");
        tcc1.enable_interrupt();

        // Initialize the 1 kHz SysTick monotonic timer
        Systick::start(cx.core.SYST, MCU_FREQ);
        defmt::trace!("Systick (Monotonic) started");

        let mut lighting = FactoryLighting::default();
        #[cfg(not(feature = "sram-qualification"))]
        let mut lighting_store = {
            unsafe extern "C" {
                static mut __gemini_lighting_settings: [u32; 8192 / 4];
            }
            // This linker-reserved region is exclusively owned by the LED task.
            let start = &raw mut __gemini_lighting_settings;
            let region = unsafe { &mut *start };
            Some(LightingStore::new(atsam4_hal::efc::Efc::new(efc0, region)))
        };
        #[cfg(feature = "sram-qualification")]
        let mut lighting_store: Option<LightingStore<atsam4_hal::efc::Efc>> = {
            let _ = efc0;
            None
        };
        if let Some(store) = lighting_store.as_mut() {
            match store.load() {
                Ok(Some(bytes)) => lighting.restore(bytes),
                Ok(None) => {}
                Err(_) => defmt::warn!("Could not load Gemini lighting settings"),
            }
        }

        // Manufacturing test data buffer
        (
            Shared {
                hidio_intf,
                layer_state,
                storage_request: None,
                lighting_actions: Deque::new(),
                frame_period_ms: lighting.frame_ms,
                protocol_request: None,
                lock_leds: 0,
                active_layers: 0,
                port_switch: false,
                matrix,
                usb_dev,
                usb_hid,
            },
            Local {
                backup: cx.device.GPBR,
                ctrl_producer,
                debug_led: pins.debug_led,
                led0: led::Controller::new(Is31fl3733::new(
                    twi0,
                    0x50,
                    GLOBAL_CURRENT,
                    Sync::Master,
                )),
                led1: led::Controller::new(Is31fl3733::new(
                    twi1,
                    0x50,
                    GLOBAL_CURRENT,
                    Sync::Slave,
                )),
                led_shutdown: pins.issi_sdb,
                led_reset: pins.issi_reset,
                lighting,
                lighting_store,
                active_frame_period_ms: factory_lighting::DEFAULT_FRAME_MS,
                led_test_start: None,
                led_enabled: false,
                kbd_led_consumer,
                kbd_producer,
                mouse_producer,
                rtt,
                tcc0: tc0_chs.ch0,
                tcc1,
                usb_state,
                usb_mux: pins.usb_mux,
                usb_ports: UsbPorts::new(0),
                //usb_state_consumer,
                usb_state_producer,
                wdt,
            },
        )
    }

    /// Timer task (TC0)
    /// - Keyscanning Task (Uses tcc0)
    ///   High-priority scheduled tasks as consistency is more important than speed for scanning
    ///   key states
    ///   Scans one strobe at a time
    #[task(priority = 13, binds = TC0, local = [
        tcc0,
    ], shared = [
        hidio_intf,
        layer_state,
        matrix,
    ])]
    fn tc0(cx: tc0::Context) {
        let hidio_intf = cx.shared.hidio_intf;
        let layer_state = cx.shared.layer_state;
        let matrix = cx.shared.matrix;

        // Check for keyscanning interrupt (tcc0)
        (hidio_intf, layer_state, matrix).lock(|hidio_intf, layer_state, matrix| {
            if !cx.local.tcc0.clear_interrupt_flags() {
                return;
            }
            let (events, process_macros) = matrix.scan(Systick::now().as_ticks());
            for event in events.into_iter().flatten() {
                if layer_state
                    .process_trigger::<MAX_LAYER_LOOKUP_SIZE>(event)
                    .is_err()
                {
                    defmt::warn!("Gemini switch trigger queue full");
                }
                if hidio_intf
                    .process_event(HidIoEvent::TriggerEvent(event))
                    .is_err()
                {
                    defmt::warn!("Gemini HID-IO switch event queue full");
                }
            }

            // If a full matrix scanning cycle has finished, process macros
            if process_macros && macro_process::spawn().is_err() {
                defmt::warn!("Could not schedule macro_process");
            }
        });
    }

    /// Timer task (TC1)
    /// - LED frame scheduling (Uses tcc1)
    ///   Schedules a lower priority task which is skipped if the previous frame is still
    ///   processing
    #[task(priority = 13, binds = TC1, local = [
        tcc1, active_frame_period_ms,
    ], shared = [frame_period_ms])]
    fn tc1(mut cx: tc1::Context) {
        // Check for LED frame scheduling interrupt
        if cx.local.tcc1.clear_interrupt_flags() {
            let period = cx.shared.frame_period_ms.lock(|period| *period);
            if period != *cx.local.active_frame_period_ms {
                cx.local
                    .tcc1
                    .start(::fugit::TimerDurationU32::<TCC1_FREQ>::millis(u32::from(
                        period,
                    )));
                *cx.local.active_frame_period_ms = period;
            }
            // Attempt to schedule LED frame
            if led_frame_process::spawn().is_err() {
                defmt::warn!("Unable to schedule frame...FPS unstable");
            }
        }
    }

    /// Activity tick
    /// Used visually determine MCU status
    #[task(priority = 1, binds = RTT, local = [
        debug_led,
        rtt,
        wdt,
    ], shared = [])]
    fn rtt(cx: rtt::Context) {
        cx.local.rtt.clear_interrupt_flags();

        // Feed watchdog
        cx.local.wdt.feed();

        // Blink debug led
        // TODO: Remove (or use feature flag)
        cx.local.debug_led.toggle().ok();
    }

    /// LED Frame Processing Task
    /// Handles each LED frame, triggered at a constant rate.
    /// Frames are skipped if the previous frame is still processing.
    #[task(
        priority = 8,
        shared = [matrix, active_layers, usb_dev, lock_leds, hidio_intf, storage_request, frame_period_ms, lighting_actions],
        local = [led0, led1, led_shutdown, led_reset, lighting, lighting_store, led_test_start, led_enabled]
    )]
    async fn led_frame_process(mut cx: led_frame_process::Context) {
        let mut actions = cx.shared.lighting_actions.lock(core::mem::take);
        while let Some(action) = actions.pop_front() {
            cx.local.lighting.apply(action);
        }
        let (press, release) = cx
            .shared
            .matrix
            .lock(|matrix| (matrix.press_ms, matrix.release_ms));
        cx.local.lighting.press_ms = press;
        cx.local.lighting.release_ms = release;
        if let Some(request) = cx.shared.storage_request.lock(Option::take) {
            match (request, cx.local.lighting_store.as_mut()) {
                (StorageOperation::Defaults, _) => cx.local.lighting.reset(),
                (StorageOperation::Load, Some(store)) => match store.load() {
                    Ok(Some(bytes)) => cx.local.lighting.restore(bytes),
                    Ok(None) => {}
                    Err(_) => defmt::warn!("Could not load Gemini lighting settings"),
                },
                (StorageOperation::Save, Some(store)) => {
                    if store.save(cx.local.lighting.encode()).is_err() {
                        defmt::warn!("Could not save Gemini lighting settings");
                    }
                }
                _ => {}
            }
            cx.shared.matrix.lock(|matrix| {
                matrix.press_ms = cx.local.lighting.press_ms;
                matrix.release_ms = cx.local.lighting.release_ms;
            });
        }
        cx.shared
            .frame_period_ms
            .lock(|period| *period = cx.local.lighting.frame_ms);
        if cx.shared.usb_dev.lock(|usb| usb.state()) != UsbDeviceState::Configured {
            if *cx.local.led_enabled {
                cx.local.led_shutdown.set_low().unwrap();
                cx.local.led0.invalidate();
                cx.local.led1.invalidate();
                *cx.local.led_enabled = false;
            }
            *cx.local.led_test_start = None;
            return;
        }
        if !*cx.local.led_enabled {
            cx.local.led_shutdown.set_high().unwrap();
            Systick::delay(2_u32.millis()).await;
            *cx.local.led_enabled = true;
        }
        use kiibohd_atsam4s::kiibohd_hid_io::h0021::args::Control;

        let (control, hard_reset, soft_reset, direct_frame) = cx.shared.hidio_intf.lock(|hidio| {
            let interface = hidio.mut_interface();
            let control = interface.led_control.control;
            let hard_reset = core::mem::take(&mut interface.led_control.hard_reset);
            let soft_reset = core::mem::take(&mut interface.led_control.soft_reset);
            let next = core::mem::take(&mut interface.led_control.next_frame);
            let direct_frame =
                if control == Control::EnableStart || (control == Control::EnablePause && next) {
                    let mut frames = [[0; is31fl3733::CHANNELS]; 2];
                    for (frame, pixels) in frames.iter_mut().zip(
                        interface
                            .led_buffer
                            .as_chunks::<{ is31fl3733::CHANNELS }>()
                            .0,
                    ) {
                        frame.copy_from_slice(pixels);
                    }
                    Some(frames)
                } else {
                    None
                };
            (control, hard_reset, soft_reset, direct_frame)
        });
        if hard_reset {
            cx.local.led_shutdown.set_low().unwrap();
            cx.local.led_reset.set_high().unwrap();
            Systick::delay(1_u32.millis()).await;
            cx.local.led_reset.set_low().unwrap();
            cx.local.led_shutdown.set_high().unwrap();
            Systick::delay(2_u32.millis()).await;
        }
        if hard_reset || soft_reset {
            cx.local.led0.invalidate();
            cx.local.led1.invalidate();
        }

        let (short, open, visual_test) = cx.shared.hidio_intf.lock(|hidio| {
            let config = &mut hidio.mut_interface().manufacturing_config;
            (
                core::mem::take(&mut config.led_short_test),
                core::mem::take(&mut config.led_open_test),
                config.led_test_sequence,
            )
        });
        if short || open {
            let (left, right) = join(cx.local.led0.diagnose(), cx.local.led1.diagnose()).await;
            cx.shared.hidio_intf.lock(|hidio| {
                for (enabled, short_test, kind) in [
                    (short, true, h0051::args::LedTestSequence::LedShortTest),
                    (
                        open,
                        false,
                        h0051::args::LedTestSequence::LedOpenCircuitTest,
                    ),
                ] {
                    if enabled {
                        report_led_diagnostics(hidio, kind, short_test, [&left, &right]);
                    }
                }
            });
            cortex_m::peripheral::NVIC::pend(atsam4_hal::pac::Interrupt::UDP);
        }

        let [left, right] = if visual_test {
            let now = Systick::now().as_ticks();
            let start = *cx.local.led_test_start.get_or_insert(now);
            let color = (now.wrapping_sub(start) / 1000) % 4;
            let mut test = cx.local.lighting.lights;
            test.mode = gemini::lighting::Mode::Test;
            test.locks = 0;
            test.frames(color * (128 << 8))
        } else {
            *cx.local.led_test_start = None;
            match (control, direct_frame) {
                (Control::Disable, _) => {
                    cx.local.lighting.lights.locks = cx.shared.lock_leds.lock(|locks| *locks);
                    cx.local
                        .lighting
                        .set_layers(cx.shared.active_layers.lock(|layers| *layers));
                    let frames = cx.local.lighting.frames();
                    cx.local.lighting.advance();
                    frames
                }
                (_, Some(frames)) => frames,
                (_, None) if hard_reset || soft_reset => [[0; is31fl3733::CHANNELS]; 2],
                (_, None) => return,
            }
        };
        let (_left_ok, _right_ok) =
            join(cx.local.led0.update(&left), cx.local.led1.update(&right)).await;
        #[cfg(feature = "sram-qualification")]
        for (counter, ok) in GEMINI_LED_FRAMES.iter().zip([_left_ok, _right_ok]) {
            if ok {
                counter.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    fn report_led_diagnostics(
        hidio: &mut kiibohd_atsam4s::HidioCommandInterface,
        kind: h0051::args::LedTestSequence,
        short: bool,
        results: [&Option<is31fl3733::Faults>; 2],
    ) {
        let mut data =
            kiibohd_atsam4s::heapless::Vec::<u8, { kiibohd_hid_io::MESSAGE_LEN - 4 }>::new();
        for (id, result) in results.into_iter().enumerate() {
            let mask = match result {
                Some(faults) if short => &faults.short[..],
                Some(faults) => &faults.open[..],
                None => &[],
            };
            // An empty entry reports a bus error separately from a clean all-zero mask.
            data.extend_from_slice(&[id as u8, mask.len() as u8])
                .unwrap();
            data.extend_from_slice(mask).unwrap();
        }
        if hidio
            .h0051_manufacturingres(h0051::Cmd {
                command: h0051::Command::LedTestSequence,
                argument: h0051::Argument { raw: kind as u16 },
                data,
            })
            .is_err()
        {
            defmt::warn!("Could not queue LED manufacturing result");
        }
    }

    /// Macro Processing Task
    /// Handles incoming key scan triggers and turns them into results (actions and hid events)
    /// Has a lower priority than keyscanning to schedule around it.
    #[task(priority = 10, local = [
        ctrl_producer,
        kbd_led_consumer,
        kbd_producer,
        mouse_producer,
    ], shared = [
        hidio_intf,
        layer_state,
        lock_leds,
        storage_request,
        lighting_actions,
        protocol_request,
        active_layers,
        port_switch,
        matrix,
    ])]
    async fn macro_process(mut cx: macro_process::Context) {
        let mut storage = None;
        let mut lighting = Vec::<factory_lighting::Action, 16>::new();
        let mut protocol = None;
        let mut flash = false;
        use kiibohd_atsam4s::terminal::Command;
        let terminal = cx
            .shared
            .hidio_intf
            .lock(|hidio| hidio.mut_interface().terminal_command.take());
        match terminal {
            Some(Command::Debounce { press, release }) => cx.shared.matrix.lock(|matrix| {
                matrix.press_ms = press;
                matrix.release_ms = release;
            }),
            Some(Command::DebounceStatus) => {
                use core::fmt::Write;
                let (press, release) = cx
                    .shared
                    .matrix
                    .lock(|matrix| (matrix.press_ms, matrix.release_ms));
                cx.shared.hidio_intf.lock(|hidio| {
                    let mut output = String::new();
                    let _ = writeln!(output, "debounce {press} {release}");
                    let _ = hidio.h0034_terminalout(kiibohd_hid_io::h0034::Cmd { output }, true);
                });
                cortex_m::peripheral::NVIC::pend(atsam4_hal::pac::Interrupt::UDP);
            }
            Some(Command::PortSwap) => cx.shared.port_switch.lock(|request| *request = true),
            None => {}
        }
        let mut active_layers = cx.shared.active_layers.lock(|layers| *layers);
        (cx.shared.layer_state, cx.shared.matrix).lock(|layer_state, matrix| {
            // Query HID LED Events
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

            // Process macros
            kiibohd_atsam4s::macro_process_task::<CSIZE, MSIZE, _>(
                cx.local.ctrl_producer,
                cx.local.kbd_producer,
                cx.local.mouse_producer,
                layer_state,
                &mut LogicalMatrix(matrix),
                |action, layers| {
                    let lighting_action = match action {
                        CapabilityRun::LayerState {
                            state,
                            layer,
                            layer_state,
                        } => {
                            let active = match state {
                                CapabilityEvent::Initial => true,
                                CapabilityEvent::Last => false,
                                _ => return false,
                            };
                            let transition = layers.set_layer_flag(layer, layer_state, active);
                            if transition == TriggerEvent::None {
                                return false;
                            }
                            if active {
                                active_layers |= 1 << layer;
                            } else {
                                active_layers &= !(1 << layer);
                            }
                            if layers
                                .process_trigger::<MAX_LAYER_LOOKUP_SIZE>(transition)
                                .is_err()
                            {
                                defmt::warn!("Could not queue KLL layer transition");
                                return false;
                            }
                            return true;
                        }
                        CapabilityRun::McuFlashMode {
                            state: CapabilityEvent::Initial,
                        } => {
                            flash = true;
                            return false;
                        }
                        CapabilityRun::StorageControl {
                            state: CapabilityEvent::Initial,
                            operation,
                        } => {
                            storage = Some(operation);
                            return false;
                        }
                        CapabilityRun::HidProtocol {
                            state: CapabilityEvent::Initial,
                            mode,
                        } => {
                            protocol = Some(mode);
                            return false;
                        }
                        CapabilityRun::PixelLedControl {
                            state: CapabilityEvent::Initial,
                            mode,
                            amount,
                        } => factory_lighting::Action::Led(mode, amount),
                        CapabilityRun::PixelAnimationControl {
                            state: CapabilityEvent::Initial,
                            mode,
                        } => factory_lighting::Action::Animate(mode),
                        CapabilityRun::PixelGammaControl {
                            state: CapabilityEvent::Initial,
                            mode,
                        } => factory_lighting::Action::Gamma(mode),
                        CapabilityRun::Rotate {
                            state: CapabilityEvent::Initial,
                            index,
                            increment,
                        } => factory_lighting::Action::Rotate(index, increment),
                        _ => return false,
                    };
                    if lighting.push(lighting_action).is_err() {
                        defmt::warn!("Gemini lighting action queue full");
                    }
                    false
                },
            );
        });

        cx.shared
            .active_layers
            .lock(|layers| *layers = active_layers);
        if !lighting.is_empty() {
            cx.shared.lighting_actions.lock(|queue| {
                for action in lighting {
                    if queue.push_back(action).is_err() {
                        defmt::warn!("Gemini lighting frame queue full");
                        break;
                    }
                }
            });
        }
        if storage.is_some() {
            cx.shared.storage_request.lock(|pending| *pending = storage);
        }
        if protocol.is_some() {
            cx.shared
                .protocol_request
                .lock(|pending| *pending = protocol);
        }
        if flash {
            let _ = enter_dfu::spawn();
        }

        // Schedule USB processing
        if usb_process::spawn().is_err() {
            defmt::warn!("Could not schedule usb_process");
        }
    }

    /// USB Outgoing Events Task
    /// Sends outgoing USB HID events generated by the macro_process task
    /// Has a lower priority than keyscanning to schedule around it.
    #[task(priority = 11, local = [
        usb_state,
        usb_state_producer,
        usb_mux,
        usb_ports,
    ], shared = [
        usb_dev,
        usb_hid,
        protocol_request,
        port_switch,
        matrix,
    ])]
    async fn usb_process(mut cx: usb_process::Context) {
        let protocol = cx.shared.protocol_request.lock(Option::take);
        let wake_requested = cx.shared.matrix.lock(Matrix::take_wake_request);
        if cx.shared.port_switch.lock(core::mem::take) {
            cx.local.usb_ports.request_switch(Systick::now().as_ticks());
        }
        let usb_dev = cx.shared.usb_dev;
        let usb_hid = cx.shared.usb_hid;
        (usb_hid, usb_dev).lock(|usb_hid, usb_dev| {
            let has_host = matches!(
                usb_dev.state(),
                UsbDeviceState::Configured | UsbDeviceState::Suspend
            );
            if cx
                .local
                .usb_ports
                .should_switch(Systick::now().as_ticks(), has_host)
            {
                cx.local.usb_mux.toggle().unwrap();
                usb_dev.force_reset().unwrap();
            }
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
            kiibohd_atsam4s::usb_process_task_with_wake(
                usb_dev,
                usb_hid,
                cx.local.usb_state,
                cx.local.usb_state_producer,
                Some(wake_requested),
            );
        });
    }

    /// ISSI I2C0 Interrupt
    #[task(priority = 12, binds = TWI0)]
    fn twi0(_: twi0::Context) {
        pdc::on_twi0_interrupt();
    }

    /// ISSI I2C1 Interrupt
    #[task(priority = 12, binds = TWI1)]
    fn twi1(_: twi1::Context) {
        pdc::on_twi1_interrupt();
    }

    #[task(priority = 9, local = [backup])]
    async fn enter_dfu(cx: enter_dfu::Context) {
        // Allow the host to receive the HID-IO acknowledgement before reset.
        Systick::delay(50_u32.millis()).await;
        let marker = *b"\xff\x00\x7fRESET TO LOADER\x7f\x00\xff\x00\x00\x00";
        for (register, word) in cx.local.backup.gpbr.iter().zip(marker.as_chunks::<4>().0) {
            let bits = u32::from_le_bytes(*word);
            unsafe { register.write_with_zero(|w| w.bits(bits)) };
        }
        cortex_m::peripheral::SCB::sys_reset();
    }

    /// USB Device Interupt
    #[task(priority = 14, binds = UDP, shared = [
        hidio_intf,
        usb_dev,
        usb_hid,
    ])]
    fn udp(cx: udp::Context) {
        let usb_dev = cx.shared.usb_dev;
        let usb_hid = cx.shared.usb_hid;
        let hidio_intf = cx.shared.hidio_intf;

        // Poll USB endpoints
        (usb_dev, usb_hid, hidio_intf).lock(|usb_dev, usb_hid, hidio_intf| {
            kiibohd_atsam4s::udp_irq(usb_dev, usb_hid, hidio_intf);
            if hidio_intf.mut_interface().take_flash_request() {
                let _ = enter_dfu::spawn();
            }
        });
    }
}
