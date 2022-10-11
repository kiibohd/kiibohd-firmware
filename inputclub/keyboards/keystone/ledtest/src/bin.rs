// Copyright 2021-2022 Jacob Alexander
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

#![no_std]
#![no_main]

mod constants;

use cortex_m_rt::exception;

// ----- RTIC -----

// RTIC requires that unused interrupts are declared in an extern block when
// using software tasks; these free interrupts will be used to dispatch the
// software tasks.
#[rtic::app(device = keystone_ledtest::hal::pac, peripherals = true, dispatchers = [UART1, USART0, USART1, SSC, PWM, ACC, TWI0, TWI1])]
mod app {
    use crate::constants::*;
    use core::fmt::Write;
    use dwt_systick_monotonic::*;
    use fugit::{HertzU32 as Hertz, RateExtU32};
    use heapless::String;
    use is31fl3743b::Is31fl3743b;
    use is31fl3743b::Is31fl3743bAtsam4Dma;

    use keystone_ledtest::{
        hal::{
            self,
            chipid::ChipId,
            clock::{ClockController, MainClock, SlowClock},
            efc::Efc,
            gpio::*,
            pdc::{ReadDma, ReadDmaPaused, ReadWriteDmaLen, RxDma, RxTxDma, Transfer, W},
            prelude::*,
            spi::{SpiMaster, SpiPayload, SpiU8, Variable},
            watchdog::Watchdog,
            OutputPin, ToggleableOutputPin,
        },
        Pins,
    };

    // ----- Types -----

    type RealTimeTimer = keystone_ledtest::hal::rtt::RealTimeTimer<RTT_PRESCALER, false>;
    type SpiTransferRxTx = Transfer<
        W,
        (
            &'static mut [u32; SPI_RX_BUF_SIZE],
            &'static mut [u32; SPI_TX_BUF_SIZE],
        ),
        RxTxDma<SpiPayload<Variable, u32>>,
    >;
    type SpiParkedDma = (
        SpiMaster<u32>,
        &'static mut [u32; SPI_RX_BUF_SIZE],
        &'static mut [u32; SPI_TX_BUF_SIZE],
    );

    #[monotonic(binds = SysTick, default = true)]
    type DwtMono = DwtSystick<MCU_FREQ>;

    // ----- Structs -----

    //
    // Shared resources used by tasks/interrupts
    //
    #[shared]
    struct Shared {
        //issi: Is31fl3743b<SpiU8>,
        //spi: SpiMaster<SpiU8>,
        issi: Is31fl3743bAtsam4Dma<ISSI_DRIVER_CHIPS, ISSI_DRIVER_QUEUE_SIZE>,
        spi: Option<SpiParkedDma>,
        spi_rxtx: Option<SpiTransferRxTx>,
    }

    //
    // Local resources, static mut variables, no locking necessary
    // (e.g. can be initialized in init and used in 1 other task function)
    //
    #[local]
    struct Local {
        debug_led: Pa15<Output<PushPull>>,
        rtt: RealTimeTimer,
        wdt: Watchdog,
    }

    //
    // Initialization
    //
    #[init(
        local = [
            serial_number: String<126> = String::new(),
            spi_tx_buf: [u32; SPI_TX_BUF_SIZE] = [0; SPI_TX_BUF_SIZE],
            spi_rx_buf: [u32; SPI_RX_BUF_SIZE] = [0; SPI_RX_BUF_SIZE],
    ])]
    fn init(mut cx: init::Context) -> (Shared, Local, init::Monotonics) {
        defmt::info!(">>>> Initializing <<<<");

        // Show processor registers
        defmt::trace!("MSP: {:#010x}", cortex_m::register::msp::read());
        defmt::trace!("PSP: {:#010x}", cortex_m::register::psp::read());

        // Determine which chip is running
        let chip = ChipId::new(cx.device.CHIPID);
        defmt::info!("MCU: {:?}", chip.model());

        // Setup main and slow clocks
        defmt::trace!("Clock initialization");
        let clocks = ClockController::new(
            cx.device.PMC,
            &cx.device.SUPC,
            &cx.device.EFC0,
            MainClock::Crystal12Mhz,
            SlowClock::RcOscillator32Khz,
        );

        // Setup gpios
        defmt::trace!("GPIO initialization");
        let gpio_ports = Ports::new(
            (
                cx.device.PIOA,
                clocks.peripheral_clocks.pio_a.into_enabled_clock(),
            ),
            (
                cx.device.PIOB,
                clocks.peripheral_clocks.pio_b.into_enabled_clock(),
            ),
        );
        let mut pins = Pins::new(gpio_ports, &cx.device.MATRIX);

        // Prepare watchdog to be fed
        let mut wdt = Watchdog::new(cx.device.WDT);
        wdt.feed();
        defmt::trace!("Watchdog first feed");

        // Setup flash controller (needed for unique id)
        let efc = Efc::new(cx.device.EFC0, unsafe { &mut FLASH_CONFIG });
        // Retrieve unique id and format it for the USB descriptor
        let uid = efc.read_unique_id().unwrap();
        write!(
            cx.local.serial_number,
            "{:x}{:x}{:x}{:x}",
            uid[0], uid[1], uid[2], uid[3]
        )
        .unwrap();
        defmt::info!("UID: {}", cx.local.serial_number);

        // Setup SPI Master
        defmt::trace!("SPI ISSI Driver initialization");
        let wdrbt = false; // Wait data read before transfer enabled
        let llb = false; // Local loopback
                         // Cycles to delay between consecutive transfers
        let dlybct = 0; // No delay
                        // SpiU8 can be used as we're only using 8-bit SPI
                        /*
                        let mut spi = SpiMaster::<SpiU8>::new(
                            cx.device.SPI,
                            clocks.peripheral_clocks.spi.into_enabled_clock(),
                            pins.spi_miso,
                            pins.spi_mosi,
                            pins.spi_sck,
                            hal::spi::PeripheralSelectMode::Fixed,
                            wdrbt,
                            llb,
                            dlybct,
                        );
                        */

        let mut spi = SpiMaster::<u32>::new(
            cx.device.SPI,
            clocks.peripheral_clocks.spi.into_enabled_clock(),
            pins.spi_miso,
            pins.spi_mosi,
            pins.spi_sck,
            hal::spi::PeripheralSelectMode::Variable,
            wdrbt,
            llb,
            dlybct,
        );

        // Setup CS0 channel
        let mode = hal::spi::spi::MODE_3;
        let csa = hal::spi::ChipSelectActive::ActiveAfterTransfer;
        let bits = hal::spi::BitWidth::Width8Bit;
        let baud: Hertz = 12_u32.MHz(); // 12 MHz
                                        // Cycles to delay from CS to first valid SPCK
        let dlybs = 0; // Half an SPCK clock period
        let cs_settings = hal::spi::ChipSelectSettings::new(mode, csa, bits, baud, dlybs, dlybct);
        for i in 0..ISSI_DRIVER_CHIPS {
            spi.cs_setup(i as u8, cs_settings.clone()).unwrap();
        }
        spi.enable_txbufe_interrupt();

        // Setup SPI with pdc
        let spi = spi.with_pdc_rxtx();

        // Setup ISSI LED Driver
        let issi_default_brightness = 255; // TODO compile-time configuration + flash default
        let issi_default_enable = true; // TODO compile-time configuration + flash default
        let mut issi = Is31fl3743bAtsam4Dma::<ISSI_DRIVER_CHIPS, ISSI_DRIVER_QUEUE_SIZE>::new(
            ISSI_DRIVER_CS_LAYOUT,
            issi_default_brightness,
            issi_default_enable,
        );
        // Start ISSI LED Driver initialization
        issi.reset().unwrap(); // Queue reset DMA transaction

        /*
        for chip in issi.pwm_page_buf() {
            chip.iter_mut().for_each(|e| *e = 255);
        }
        for chip in issi.scaling_page_buf() {
            chip.iter_mut().for_each(|e| *e = 255);
        }
        issi.scaling().unwrap(); // Queue scaling default
        issi.pwm().unwrap(); // Queue pwm default
        */

        let (rx_len, tx_len) = issi.tx_function(cx.local.spi_tx_buf).unwrap();
        let spi_rxtx = spi.read_write_len(cx.local.spi_rx_buf, rx_len, cx.local.spi_tx_buf, tx_len);

        /*
        let issi = Is31fl3743b::new(issi_default_brightness, issi_default_enable);

        // Reset chip 0
        spi.cs_select(0).unwrap();
        issi.reset(&mut spi, deassert_cs, false).unwrap();

        // Reset chip 1
        spi.cs_select(1).unwrap();
        issi.reset(&mut spi, deassert_cs, false).unwrap();
        */

        // Disable ISSI hardware shutdown
        pins.debug_led.set_high().ok();

        // Schedule open detect and short detect tasks
        short_detect_setup::spawn().unwrap();
        open_detect_setup::spawn_after(1_000_000_u32.micros()).unwrap();

        // Setup secondary timer (used for watchdog, activity led and sleep related functionality)
        let mut rtt = RealTimeTimer::new(cx.device.RTT);
        rtt.start(500_000u32.micros());
        rtt.enable_alarm_interrupt();
        defmt::trace!("RTT Timer started");

        // Initialize tickless monotonic timer
        let mono = DwtSystick::new(&mut cx.core.DCB, cx.core.DWT, cx.core.SYST, MCU_FREQ);
        defmt::trace!("DwtSystick (Monotonic) started");

        (
            //Shared { issi, spi },
            Shared {
                issi,
                spi: None,
                spi_rxtx: Some(spi_rxtx),
            },
            Local {
                debug_led: pins.debug_led,
                rtt,
                wdt,
            },
            init::Monotonics(mono),
        )
    }

    /// Instead of controlling CS using GPIO pins
    /// we use lastxfer to deassert CS after each transfer.
    /// This is unfortunately not part of embedded-hal so we need to implement it ourselves.
    fn deassert_cs(spi: &mut SpiMaster<SpiU8>) {
        spi.lastxfer(true);
    }

    /// Open detect setup
    #[task(shared = [issi, spi, spi_rxtx])]
    fn open_detect_setup(mut cx: open_detect_setup::Context) {
        /*
        (cx.shared.issi, cx.shared.spi).lock(|issi, spi| {
            // Open detect setup
            //issi.open_detect_setup(spi, deassert_cs).unwrap();

            issi.open_circuit_detect_setup().unwrap();
            detect_results::spawn_after(1000_u32.micros()).unwrap();
        });
        */
        (cx.shared.issi, cx.shared.spi).lock(|issi, spi_periph| {
            issi.open_circuit_detect_setup().unwrap();

            // Enable SPI DMA to update frame
            (cx.shared.spi_rxtx).lock(|spi_rxtx| {
                // We only need to re-enable DMA if the queue was previously empty and "parked"
                if let Some((mut spi, rx_buf, tx_buf)) = spi_periph.take() {
                    spi.enable_txbufe_interrupt();
                    let spi = spi.with_pdc_rxtx();
                    // Look for issi event queue
                    if let Ok((rx_len, tx_len)) = issi.tx_function(tx_buf) {
                        spi_rxtx.replace(spi.read_write_len(rx_buf, rx_len, tx_buf, tx_len));
                    } else {
                        // Nothing to do (repark dma)
                        let mut spi = spi.revert();
                        spi.disable_txbufe_interrupt();
                        spi_periph.replace((spi, rx_buf, tx_buf));
                    }
                }
            });
            detect_results::spawn_after(1000_u32.micros()).unwrap();
        });
    }

    /// Short detect setup
    #[task(shared = [issi, spi, spi_rxtx])]
    fn short_detect_setup(cx: short_detect_setup::Context) {
        /*
        (cx.shared.issi, cx.shared.spi).lock(|issi, spi| {
            // Open detect setup
            issi.short_detect_setup(spi, deassert_cs).unwrap();
            detect_results::spawn_after(1000_u32.micros()).unwrap();
        });
        */
    }

    /// Detect results
    #[task(shared = [issi, spi, spi_rxtx])]
    fn detect_results(mut cx: detect_results::Context) {
        defmt::info!("Detect results");
        (cx.shared.issi, cx.shared.spi).lock(|issi, spi_periph| {
            /*
                issi.detect_finalize(spi, deassert_cs).unwrap();
                issi.reset(spi_periph, deassert_cs, false).unwrap();
            */
            issi.open_circuit_detect_read().unwrap();

            // Enable SPI DMA to update frame
            (cx.shared.spi_rxtx).lock(|spi_rxtx| {
                // We only need to re-enable DMA if the queue was previously empty and "parked"
                if let Some((mut spi, rx_buf, tx_buf)) = spi_periph.take() {
                    spi.enable_txbufe_interrupt();
                    let spi = spi.with_pdc_rxtx();
                    // Look for issi event queue
                    if let Ok((rx_len, tx_len)) = issi.tx_function(tx_buf) {
                        spi_rxtx.replace(spi.read_write_len(rx_buf, rx_len, tx_buf, tx_len));
                    } else {
                        // Nothing to do (repark dma)
                        let mut spi = spi.revert();
                        spi.disable_txbufe_interrupt();
                        spi_periph.replace((spi, rx_buf, tx_buf));
                    }
                }
            });
        });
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
        //cx.local.debug_led.toggle().ok();
    }
    /// SPI Interrupt
    #[task(priority = 12, binds = SPI, shared = [
        issi,
        spi,
        spi_rxtx,
    ])]
    fn spi(cx: spi::Context) {
        let issi = cx.shared.issi;
        let spi_periph = cx.shared.spi;
        let spi_rxtx = cx.shared.spi_rxtx;

        (spi_periph, spi_rxtx, issi).lock(|spi_periph, spi_rxtx, issi| {
            // Retrieve DMA buffer
            if let Some(spi_buf) = spi_rxtx.take() {
                let ((rx_buf, tx_buf), spi) = spi_buf.wait();

                // Process Rx buffer if applicable
                issi.rx_function(rx_buf).unwrap();

                // Prepare the next DMA transaction
                if let Ok((rx_len, tx_len)) = issi.tx_function(tx_buf) {
                    spi_rxtx.replace(spi.read_write_len(rx_buf, rx_len, tx_buf, tx_len));
                } else {
                    // Disable PDC
                    let mut spi = spi.revert();
                    spi.disable_txbufe_interrupt();

                    // No more transactions ready, park spi peripheral and buffers
                    spi_periph.replace((spi, rx_buf, tx_buf));
                }
            }
        });
    }
}

#[exception]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    panic!("HardFault!");
}

defmt::timestamp!("{=u64} us", {
    atsam4_hal::timer::DwtTimer::<{ constants::MCU_FREQ }>::now()
        / ((constants::MCU_FREQ / 1_000_000) as u64)
});

// same panicking *behavior* as `panic-probe` but doesn't print a panic message
// this prevents the panic message being printed *twice* when `defmt::panic` is invoked
#[defmt::panic_handler]
fn panic() -> ! {
    cortex_m::asm::udf()
}

/// Terminates the application and makes `probe-run` exit with exit-code = 0
pub fn exit() -> ! {
    loop {
        cortex_m::asm::bkpt();
    }
}
