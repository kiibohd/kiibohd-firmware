// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! VialRGB v1 effect control responder for Keystone RMK (compatible with `common/sam4-rmk/sam4_usb.rs`).

use crate::lighting::{BRIGHTNESS_LIMIT, Lighting, Mode};

pub const REPORT_SIZE: usize = 32;

pub fn is_request(report: &[u8]) -> bool {
    report.len() == REPORT_SIZE
        && matches!(
            (report[0], report[1]),
            (0x08, 0x40..=0x42) | (0x07, 0x41) | (0x09, _)
        )
}

pub fn respond(report: &mut [u8; REPORT_SIZE], lighting: &mut Lighting) {
    let mode = u16::from_le_bytes([report[2], report[3]]);
    match (report[0], report[1]) {
        (0x08, 0x40) => report[2..5].copy_from_slice(&[1, 0, BRIGHTNESS_LIMIT]),
        (0x08, 0x41) => {
            report[2..4].copy_from_slice(&lighting.mode.vial_id().to_le_bytes());
            report[4] = lighting.speed;
            report[5] = lighting.hue;
            report[6] = lighting.saturation;
            report[7] = lighting.brightness;
        }
        (0x08, 0x42) => {
            report[2..].fill(0xff);
            let effects = Mode::VIAL_IDS.iter().copied().filter(|&id| id > mode);
            for (slot, id) in report[2..].as_chunks_mut::<2>().0.iter_mut().zip(effects) {
                slot.copy_from_slice(&id.to_le_bytes());
            }
        }
        (0x07, 0x41) => {
            if let Some(mode) = Mode::from_vial(mode) {
                lighting.select_from_vial(mode, report[4], report[5], report[6], report[7]);
            } else {
                report[0] = 0xff;
            }
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vial_rgb_enumerates_and_round_trips_keystone_effects() {
        let mut lighting = Lighting::default();
        let mut report = [0u8; REPORT_SIZE];
        report[..4].copy_from_slice(&[0x08, 0x42, 0, 0]);
        assert!(is_request(&report));
        respond(&mut report, &mut lighting);
        assert_eq!(&report[2..8], &[1, 0, 2, 0, 14, 0]);

        report[..8].copy_from_slice(&[0x07, 0x41, 1, 0, 80, 120, 200, 180]);
        respond(&mut report, &mut lighting);
        assert_eq!(lighting.mode, Mode::Solid);
        assert_eq!(
            (
                lighting.speed,
                lighting.hue,
                lighting.saturation,
                lighting.brightness
            ),
            (80, 120, 200, 180)
        );
    }
}
