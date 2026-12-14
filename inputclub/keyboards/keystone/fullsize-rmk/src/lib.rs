#![no_std]

pub mod layout;

#[path = "../../rmk-common/hall_pipeline.rs"]
pub mod hall_pipeline;
#[path = "../../rmk-common/hid_io.rs"]
pub mod hid_io;
#[path = "../../rmk-common/lighting.rs"]
pub mod lighting;
#[path = "../../rmk-common/vial_rgb.rs"]
pub mod vial_rgb;

#[cfg(feature = "firmware")]
#[path = "../../rmk-common/sam4_hw.rs"]
pub mod sam4_hw;

pub const BOARD_NAME: &str = "Keystone FS";

#[cfg(test)]
mod tests {
    use super::layout::*;
    use keystone_core::board_map::{KeystoneVariant, led_for_scancode};

    #[test]
    fn fullsize_matrix_and_scancodes_match_verified_board_map() {
        assert_eq!(ROWS, 6);
        assert_eq!(COLS, 22);
        assert_eq!(SWITCH_REMAP.len(), 132);
        let mut seen = [false; 116];
        let mut count = 0usize;
        for col in 0..COLS {
            for row in 0..ROWS {
                let sc = SCANCODES[row][col];
                assert_eq!(sc, SWITCH_REMAP[col * ROWS + row]);
                if sc != 0 {
                    assert!(sc <= 115);
                    assert!(!seen[usize::from(sc)], "duplicate scancode S{sc}");
                    seen[usize::from(sc)] = true;
                    assert!(led_for_scancode(KeystoneVariant::Fullsize, sc).is_some());
                    count += 1;
                }
            }
        }
        assert_eq!(count, 115);
        // Spot check Esc (S1), Space (S104), and Numpad Dot (S115)
        assert_eq!(USAGES[0][0], 0x29); // Esc
        assert_eq!(USAGES[5][6], 0x2c); // Space
        assert_eq!(USAGES[5][20], 0x63); // P.
    }
}
