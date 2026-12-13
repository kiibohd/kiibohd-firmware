//! VialRGB v1 effect controls. The stock GUI has a fixed list of effect names.

use crate::lighting::{BRIGHTNESS_LIMIT, Lighting, Mode};

pub const REPORT_SIZE: usize = 32;

/// The Vial transport leaves unsupported lighting replies as request echoes.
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
                *slot = id.to_le_bytes();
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
    fn reports_supported_effects_in_id_order() {
        let mut lighting = Lighting::default();
        let mut report = [0; REPORT_SIZE];
        report[..4].copy_from_slice(&[8, 0x42, 6, 0]);
        assert!(is_request(&report));
        respond(&mut report, &mut lighting);
        assert_eq!(&report[2..10], &[14, 0, 26, 0, 27, 0, 28, 0]);
        assert!(report[10..].iter().all(|&byte| byte == 0xff));
    }

    #[test]
    fn lighting_round_trips_and_rejects_unknown_modes() {
        let mut lighting = Lighting::default();
        let mut report = [0; REPORT_SIZE];
        report[..8].copy_from_slice(&[7, 0x41, 28, 0, 33, 44, 55, 255]);
        respond(&mut report, &mut lighting);
        report[..2].copy_from_slice(&[8, 0x41]);
        respond(&mut report, &mut lighting);
        assert_eq!(&report[2..8], &[28, 0, 33, 44, 55, BRIGHTNESS_LIMIT]);

        report[..4].copy_from_slice(&[7, 0x41, 250, 0]);
        respond(&mut report, &mut lighting);
        assert_eq!(report[0], 0xff);
        assert_eq!(lighting.mode, Mode::Kira);
    }
}
