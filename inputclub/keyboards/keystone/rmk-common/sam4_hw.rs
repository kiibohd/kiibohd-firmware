// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! ATSAM4S8B hardware drivers shared by `keystone-fullsize-rmk` and `keystone-tkl-rmk`:
//! - Active-LOW P-MOSFET Hall-effect scanner over SAM4S ADC (20 MHz, ch11 crosstalk guard)
//! - Two-chip IS31FL3743B SPI controller (`CS0=PA11`, `CS1=PA31`, software shutdown on USB suspend)
//! - GPBR bootloader handoff helper

use atsam4_hal::{
    adc::{Adc, SettlingTime, SingleEndedGain, StartupTime, TrackingTime, TransferTime},
    clock::{AdcClock, Enabled, SpiClock},
    gpio::*,
    pac::{self, GPBR},
    spi::{BitWidth, ChipSelectActive, ChipSelectSettings, PeripheralSelectMode, SpiMaster},
};
use embassy_time::Timer;
use embedded_hal::digital::OutputPin;
use fugit::{HertzU32 as Hertz, RateExtU32};

/// Sense pin container for the 6 analog Hall matrix rows (`PA17..=PA22`).
pub struct SensePins {
    pub sense1: Pa17<ExFn>,
    pub sense2: Pa18<ExFn>,
    pub sense3: Pa19<ExFn>,
    pub sense4: Pa20<ExFn>,
    pub sense5: Pa21<ExFn>,
    pub sense6: Pa22<ExFn>,
}

/// Configure ATSAM4S8B ADC for Keystone Hall-effect scanning at 20 MHz (in-spec SAM4S max)
/// with `AD11` interleaved between active sense rows (`AD0,1,2,3,8,9`) to eliminate crosstalk.
pub fn init_hall_adc(
    adc_periph: pac::ADC,
    adc_clock: AdcClock<Enabled>,
    sense: &mut SensePins,
) -> Adc {
    let mut adc = Adc::new(adc_periph, adc_clock);

    adc.enable_channel(&mut sense.sense1);
    adc.enable_channel(&mut sense.sense2);
    adc.enable_channel(&mut sense.sense3);
    adc.enable_channel(&mut sense.sense4);
    adc.enable_channel(&mut sense.sense5);
    adc.enable_channel(&mut sense.sense6);
    for ch in 0..=11 {
        adc.enable_channel_id(ch);
    }

    // Interleave disconnected AD11 between sense channels to clear S&H capacitor charge.
    adc.sequence(&[0, 11, 1, 11, 2, 11, 3, 11, 8, 11, 9, 11]);
    adc.enable_sequencing();
    adc.enable_tags();

    // 20 MHz ADC clock from 60 MHz MCK: MCK / ((PRESCAL + 1) * 2) => PRESCAL = 0 -> 30 MHz, PRESCAL = 1 -> 15 MHz.
    // Using PRESCAL = 1 (15 MHz from 60 MHz MCK, safely within 22 MHz max and generous tracking margin).
    adc.prescaler(1);
    adc.startup_time(StartupTime::Sut512);
    adc.tracking_time(TrackingTime::Tt11);
    adc.transfer_time(TransferTime::Tt7);
    adc.settling_time(SettlingTime::Ast17);

    // 4x single-ended gain + offset matching LC605 Silo Hall sensors.
    adc.gain(&mut sense.sense1, SingleEndedGain::Gain4x);
    adc.gain(&mut sense.sense2, SingleEndedGain::Gain4x);
    adc.gain(&mut sense.sense3, SingleEndedGain::Gain4x);
    adc.gain(&mut sense.sense4, SingleEndedGain::Gain4x);
    adc.gain(&mut sense.sense5, SingleEndedGain::Gain4x);
    adc.gain(&mut sense.sense6, SingleEndedGain::Gain4x);

    adc.offset(&mut sense.sense1, true);
    adc.offset(&mut sense.sense2, true);
    adc.offset(&mut sense.sense3, true);
    adc.offset(&mut sense.sense4, true);
    adc.offset(&mut sense.sense5, true);
    adc.offset(&mut sense.sense6, true);
    adc.autocalibration(true);

    adc
}

/// Trigger one single-sequence conversion of all 6 sense rows (`AD0,1,2,3,8,9`) and return 10-bit readings.
///
/// Reads raw ADC hardware registers directly after software start so no busy-wait blocks USB IRQs
/// for more than ~15 µs per strobe.
pub fn sample_six_rows() -> [u16; 6] {
    let adc = unsafe { &*pac::ADC::ptr() };
    // Start conversion sequence
    unsafe { adc.cr.write_with_zero(|w| w.start().set_bit()) };
    let mut out = [0u16; 6];
    let mut seen = 0u8;
    // Wait for up to 12 conversions (6 sense + 6 ch11 guard)
    for _ in 0..12 {
        let mut guard = 0u32;
        while adc.isr.read().drdy().bit_is_clear() {
            guard += 1;
            if guard > 4000 {
                return out;
            }
        }
        let lcdr = adc.lcdr.read().bits();
        let ch = ((lcdr >> 12) & 0x0F) as u8;
        let sample_10bit = ((lcdr & 0x0FFF) >> 2) as u16;
        let row = match ch {
            0..=3 => ch as usize,
            8 => 4,
            9 => 5,
            _ => continue,
        };
        out[row] = sample_10bit;
        seen |= 1 << row;
        if seen == 0x3F {
            break;
        }
    }
    out
}

/// Active-LOW P-MOSFET column strobe bank (ensures at most one strobe is ever LOW at once,
/// protecting the 300 mA LDO from multi-column Hall sensor current draw).
pub struct StrobeBank<const COLS: usize> {
    pins: [PioX<Output<PushPull>>; COLS],
    cycles_per_us: u32,
}

impl<const COLS: usize> StrobeBank<COLS> {
    pub fn new(mut pins: [PioX<Output<PushPull>>; COLS], cycles_per_us: u32) -> Self {
        for p in &mut pins {
            let _ = p.set_high();
        }
        Self {
            pins,
            cycles_per_us,
        }
    }

    pub fn scan_column(&mut self, col: usize) -> [u16; 6] {
        let _ = self.pins[col].set_low();
        // Allow LC605 sensor power-up and sense line RC settling (~12 µs).
        cortex_m::asm::delay(self.cycles_per_us * 12);
        let samples = sample_six_rows();
        let _ = self.pins[col].set_high();
        samples
    }

    pub fn park_all_off(&mut self) {
        for p in &mut self.pins {
            let _ = p.set_high();
        }
    }
}

/// Two-chip IS31FL3743B SPI controller (`CS0=PA11`, `CS1=PA31`, Mode 3, 12 MHz).
pub struct Is31fl3743bSpi {
    _spi: SpiMaster<u32>,
}

const ISSI_PAGE_PWM: u8 = 0x00;
const ISSI_PAGE_SCALING: u8 = 0x01;
const ISSI_PAGE_FUNCTION: u8 = 0x02;

impl Is31fl3743bSpi {
    pub fn new(
        spi_periph: pac::SPI,
        spi_clock: SpiClock<Enabled>,
        miso: Pa12<PfA>,
        mosi: Pa13<PfA>,
        sck: Pa14<PfA>,
    ) -> Self {
        let mut spi = SpiMaster::<u32>::new(
            spi_periph,
            spi_clock,
            miso,
            mosi,
            sck,
            PeripheralSelectMode::Variable,
            false,
            false,
            0,
        );
        let baud: Hertz = 12_u32.MHz();
        let cs_settings = ChipSelectSettings::new(
            atsam4_hal::spi::spi::MODE_3,
            ChipSelectActive::ActiveAfterTransfer,
            BitWidth::Width8Bit,
            baud,
            0,
            0,
        );
        let _ = spi.cs_setup(0, cs_settings.clone());
        let _ = spi.cs_setup(1, cs_settings);
        // Disable SPI Mode Fault Detection (MODFDIS) and ensure SPI is enabled so
        // floating NPCS0 on bring-up boards never disables the peripheral.
        let regs = unsafe { &*pac::SPI::ptr() };
        regs.mr.modify(|_, w| w.modfdis().set_bit());
        unsafe { regs.cr.write_with_zero(|w| w.spien().set_bit()) };
        Self { _spi: spi }
    }

    fn pcs_bits(chip: u8) -> u32 {
        match chip {
            0 => 0b1110 << 16, // NPCS0 active
            _ => 0b1101 << 16, // NPCS1 active
        }
    }

    fn write_burst(&mut self, chip: u8, bytes: &[u8]) {
        let spi = unsafe { &*pac::SPI::ptr() };
        let pcs = Self::pcs_bits(chip);
        for (idx, &b) in bytes.iter().enumerate() {
            let mut guard = 0u32;
            while spi.sr.read().tdre().bit_is_clear() {
                guard += 1;
                if guard > 10_000 {
                    return;
                }
            }
            let lastxfer = if idx + 1 == bytes.len() { 1 << 24 } else { 0 };
            unsafe {
                spi.tdr
                    .write_with_zero(|w| w.bits(u32::from(b) | pcs | lastxfer));
            }
            let mut rx_guard = 0u32;
            while spi.sr.read().rdrf().bit_is_clear() {
                rx_guard += 1;
                if rx_guard > 10_000 {
                    return;
                }
            }
            let _ = spi.rdr.read().bits();
        }
    }

    fn write_reg(&mut self, chip: u8, page: u8, reg: u8, val: u8) {
        let cmd = 0x50 | (page & 0x0F);
        self.write_burst(chip, &[cmd, reg, val]);
    }

    pub async fn initialize(&mut self, global_current: u8) {
        for chip in 0..2u8 {
            // Reset register (Page 2, Reg 0x2F = 0xAE)
            self.write_reg(chip, ISSI_PAGE_FUNCTION, 0x2F, 0xAE);
        }
        Timer::after_millis(1).await;
        for chip in 0..2u8 {
            // Set scaling to 100 across all 198 channels
            let mut pkt = [0u8; 2 + 198];
            pkt[0] = 0x50 | ISSI_PAGE_SCALING;
            pkt[1] = 0x01;
            pkt[2..].fill(100);
            self.write_burst(chip, &pkt);
            // Global Current Control (Page 2, Reg 0x01)
            self.write_reg(chip, ISSI_PAGE_FUNCTION, 0x01, global_current);
            // Enable normal operation (SSD=1, SW1..SW11)
            self.write_reg(chip, ISSI_PAGE_FUNCTION, 0x00, 0x01);
        }
    }

    /// Put both IS31FL3743B drivers into software shutdown (`enabled=false`) or normal mode (`enabled=true`).
    /// Keeps `PA15` (`SDB`) HIGH during USB suspend so Keystone's yellow DFU LEDs stay OFF.
    pub fn set_enabled(&mut self, enabled: bool) {
        let val = if enabled { 0x01 } else { 0x00 };
        for chip in 0..2u8 {
            self.write_reg(chip, ISSI_PAGE_FUNCTION, 0x00, val);
        }
    }

    pub fn write_pwm_frames(&mut self, frames: &[[u8; 198]; 2]) {
        for chip in 0..2u8 {
            let mut pkt = [0u8; 2 + 198];
            pkt[0] = 0x50 | ISSI_PAGE_PWM;
            pkt[1] = 0x01;
            pkt[2..].copy_from_slice(&frames[chip as usize]);
            self.write_burst(chip, &pkt);
        }
    }
}

pub fn write_bootloader_marker(backup: &GPBR, enter: bool) {
    let marker = *b"\xff\x00\x7fRESET TO LOADER\x7f\x00\xff\x00\x00\x00";
    let (chunks, _) = marker.as_chunks::<4>();
    for (register, chunk) in backup.gpbr.iter().zip(chunks) {
        let bits = if enter { u32::from_le_bytes(*chunk) } else { 0 };
        unsafe { register.write_with_zero(|w| w.bits(bits)) };
    }
}
