// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Factory diagnostics & flashing-station verification helpers (`no_std`, host-testable).
//!
//! Validates:
//! - Hall-effect baseline & level-check ranges across all 115 (Fullsize) or 94 (TKL) switches
//! - IS31FL3743B 2×32-byte open/short register bitmasks (`0x0051` after 2 ms AN-107 settle)
//! - Board identity (`KeystoneVariant`, `PhysicalLayout` from `PA29`/`PA30`, DFU PID match)

use crate::board_map::{
    KeystoneVariant, PhysicalLayout, FULLSIZE_LEDS, INDICATOR_BOTTOM_LED3, INDICATOR_TOP_LED2,
    TKL_LEDS,
};

pub const HALL_FACTORY_MIN_RAW: u16 = 120;
pub const HALL_FACTORY_MAX_RAW: u16 = 920;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LedFaultTarget {
    Key(u8),
    IndicatorTopLed2,
    IndicatorBottomLed3,
    UnmappedChannel { chip: u8, channel: u16 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FactoryDiagnosticSummary {
    pub variant: KeystoneVariant,
    pub layout: PhysicalLayout,
    pub hall_checked: u16,
    pub hall_failed: u16,
    pub led_open_faults: u16,
    pub led_short_faults: u16,
}

impl FactoryDiagnosticSummary {
    pub const fn passed(&self) -> bool {
        self.hall_checked == self.variant.max_scancode()
            && self.hall_failed == 0
            && self.led_open_faults == 0
            && self.led_short_faults == 0
            && !matches!(self.layout, PhysicalLayout::Unknown)
    }
}

/// Evaluate resting 10-bit ADC samples (`(scancode, raw_10bit)`) for factory pass/fail.
/// Writes failing scancodes into `failed_out` and returns `(checked, failed_count)`.
pub fn evaluate_hall_factory_levels(samples: &[(u8, u16)], failed_out: &mut [u8]) -> (u16, u16) {
    let mut checked = 0u16;
    let mut failed = 0u16;
    for &(scancode, raw) in samples {
        if scancode == 0 {
            continue;
        }
        checked += 1;
        if !(HALL_FACTORY_MIN_RAW..=HALL_FACTORY_MAX_RAW).contains(&raw) {
            if (failed as usize) < failed_out.len() {
                failed_out[failed as usize] = scancode;
            }
            failed += 1;
        }
    }
    (checked, failed)
}

/// Map an IS31FL3743B `(chip, channel_0_to_197)` fault bit back to a Keystone key or indicator LED.
pub fn identify_led_channel(variant: KeystoneVariant, chip: u8, channel: u16) -> LedFaultTarget {
    if chip == INDICATOR_TOP_LED2.0
        && (INDICATOR_TOP_LED2.1..INDICATOR_TOP_LED2.1 + 3).contains(&channel)
    {
        return LedFaultTarget::IndicatorTopLed2;
    }
    if chip == INDICATOR_BOTTOM_LED3.0
        && (INDICATOR_BOTTOM_LED3.1..INDICATOR_BOTTOM_LED3.1 + 3).contains(&channel)
    {
        return LedFaultTarget::IndicatorBottomLed3;
    }
    let table = match variant {
        KeystoneVariant::Fullsize => FULLSIZE_LEDS,
        KeystoneVariant::Tkl => TKL_LEDS,
    };
    for led in table {
        if led.chip == chip && (led.offset..led.offset + 3).contains(&channel) {
            return LedFaultTarget::Key(led.scancode);
        }
    }
    LedFaultTarget::UnmappedChannel { chip, channel }
}

/// Decode two 32-byte IS31FL3743B open or short bitmaps (chip 0 and chip 1) into failing LEDs,
/// ignoring unpopulated channels (where no RGB LED is fitted on the PCB).
pub fn decode_issi_fault_bitmap(
    variant: KeystoneVariant,
    raw_chips: &[[u8; 32]; 2],
    faults_out: &mut [LedFaultTarget],
) -> u16 {
    let mut count = 0u16;
    for (chip_idx, bitmap) in raw_chips.iter().enumerate() {
        for channel in 0..198u16 {
            let byte = bitmap[(channel / 8) as usize];
            if (byte & (1 << (channel % 8))) != 0 {
                let target = identify_led_channel(variant, chip_idx as u8, channel);
                if matches!(target, LedFaultTarget::UnmappedChannel { .. }) {
                    continue;
                }
                if (count as usize) < faults_out.len() {
                    faults_out[count as usize] = target;
                }
                count += 1;
            }
        }
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clean_factory_board_passes_and_injected_faults_are_pinpointed() {
        let mut tkl_samples = [(0u8, 0u16); 94];
        for i in 0..94 {
            tkl_samples[i] = ((i + 1) as u8, 512);
        }
        let mut failed_keys = [0u8; 16];
        let (checked, failed) = evaluate_hall_factory_levels(&tkl_samples, &mut failed_keys);
        assert_eq!((checked, failed), (94, 0));

        let clean_led = [[0u8; 32]; 2];
        let mut led_faults = [LedFaultTarget::IndicatorTopLed2; 8];
        let open_n = decode_issi_fault_bitmap(KeystoneVariant::Tkl, &clean_led, &mut led_faults);
        assert_eq!(open_n, 0);

        let summary = FactoryDiagnosticSummary {
            variant: KeystoneVariant::Tkl,
            layout: PhysicalLayout::Ansi,
            hall_checked: checked,
            hall_failed: failed,
            led_open_faults: open_n,
            led_short_faults: 0,
        };
        assert!(summary.passed());

        // Inject a missing Hall sensor on S13 (raw=5) and saturated on S42 (raw=1020)
        tkl_samples[12].1 = 5;
        tkl_samples[41].1 = 1020;
        let (_, bad_n) = evaluate_hall_factory_levels(&tkl_samples, &mut failed_keys);
        assert_eq!(bad_n, 2);
        assert_eq!(&failed_keys[..2], &[13, 42]);

        // Inject an LED open fault on S1 Esc (chip 0, offset 15..17 -> bit 16 = green)
        // and on indicator LED2 (chip 0, offset 33 -> bit 33)
        let mut faulty_led = [[0u8; 32]; 2];
        faulty_led[0][16 / 8] |= 1 << (16 % 8);
        faulty_led[0][33 / 8] |= 1 << (33 % 8);
        let faults = decode_issi_fault_bitmap(KeystoneVariant::Tkl, &faulty_led, &mut led_faults);
        assert_eq!(faults, 2);
        assert_eq!(led_faults[0], LedFaultTarget::Key(1));
        assert_eq!(led_faults[1], LedFaultTarget::IndicatorTopLed2);
    }
}
