// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Keystone board-map adapters over `kiibohd-diagnostics` (`kiibohd-core`).

pub use kiibohd_diagnostics::*;

use crate::board_map::{
    FULLSIZE_LEDS, INDICATOR_BOTTOM_LED3, INDICATOR_TOP_LED2, KeystoneVariant, TKL_LEDS,
};

const KEYSTONE_INDICATORS: [IndicatorDescriptor; 2] = [
    IndicatorDescriptor {
        id: 2,
        chip: INDICATOR_TOP_LED2.0,
        offset: INDICATOR_TOP_LED2.1,
        width: 3,
    },
    IndicatorDescriptor {
        id: 3,
        chip: INDICATOR_BOTTOM_LED3.0,
        offset: INDICATOR_BOTTOM_LED3.1,
        width: 3,
    },
];

/// Map an IS31FL3743B `(chip, channel_0_to_197)` fault bit back to a Keystone key or indicator LED.
pub fn identify_keystone_led_channel(
    variant: KeystoneVariant,
    chip: u8,
    channel: u16,
) -> LedFaultTarget {
    if let target @ LedFaultTarget::Indicator(_) =
        identify_led_channel(&[], &KEYSTONE_INDICATORS, chip, channel)
    {
        return target;
    }
    let table = match variant {
        KeystoneVariant::Fullsize => FULLSIZE_LEDS,
        KeystoneVariant::Tkl => TKL_LEDS,
    };
    for led in table {
        if led.chip == chip && (led.offset..led.offset + 3).contains(&channel) {
            return LedFaultTarget::Key(u16::from(led.scancode));
        }
    }
    LedFaultTarget::UnmappedChannel { chip, channel }
}

/// Decode two 32-byte IS31FL3743B open or short bitmaps (chip 0 and chip 1) into failing Keystone
/// LED targets, ignoring unpopulated PCB channels.
pub fn decode_keystone_issi_faults(
    variant: KeystoneVariant,
    raw_chips: &[[u8; 32]; 2],
    faults_out: &mut [LedFaultTarget],
) -> u16 {
    let mut count = 0u16;
    for (chip_idx, bitmap) in raw_chips.iter().enumerate() {
        for channel in 0..198u16 {
            let byte = bitmap[(channel / 8) as usize];
            if (byte & (1 << (channel % 8))) != 0 {
                let target = identify_keystone_led_channel(variant, chip_idx as u8, channel);
                if matches!(target, LedFaultTarget::UnmappedChannel { .. }) {
                    continue;
                }
                if (count as usize) < faults_out.len() {
                    faults_out[count as usize] = target;
                }
                count = count.saturating_add(1);
            }
        }
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keystone_issi_fault_adapter_maps_keys_and_indicators() {
        let mut faulty_led = [[0u8; 32]; 2];
        // Unmapped channel (chip 1, ch 197) -> ignored; S1 Esc (ch 16) -> Key(1); Indicator LED2 (ch 33) -> Indicator(2)
        faulty_led[1][197 / 8] |= 1 << (197 % 8);
        faulty_led[0][16 / 8] |= 1 << (16 % 8);
        faulty_led[0][33 / 8] |= 1 << (33 % 8);

        let mut out = [LedFaultTarget::Indicator(0); 4];
        let n = decode_keystone_issi_faults(KeystoneVariant::Tkl, &faulty_led, &mut out);
        assert_eq!(n, 2);
        assert_eq!(out[0], LedFaultTarget::Key(1));
        assert_eq!(out[1], LedFaultTarget::Indicator(2));
        assert_eq!(
            identify_keystone_led_channel(KeystoneVariant::Fullsize, 0, 51),
            LedFaultTarget::Indicator(3)
        );
    }
}
