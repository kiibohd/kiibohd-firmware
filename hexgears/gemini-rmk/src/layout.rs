//! Electrical matrix positions from the factory Gemini Dusk/Dawn scan map.
//! Factory mapping by Jacob Alexander, 2015–2020.
pub const ROWS: usize = 6;
pub const COLS: usize = 19;
pub const FN_USAGE: u8 = 0xff;
pub const USAGES: [[u8; COLS]; ROWS] = [
    [
        0x29, 0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x00, 0x46,
        0x81, 0x80, 0x00, 0x00,
    ],
    [
        0x35, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x2d, 0x2e, 0x2a, 0x49,
        0x4a, 0x4b, 0x00, 0x00,
    ],
    [
        0x2b, 0x14, 0x1a, 0x08, 0x15, 0x17, 0x1c, 0x18, 0x0c, 0x12, 0x13, 0x2f, 0x30, 0x31, 0x4c,
        0x4d, 0x4e, 0x00, 0x00,
    ],
    [
        0x39, 0x04, 0x16, 0x07, 0x09, 0x0a, 0x0b, 0x0d, 0x0e, 0x0f, 0x33, 0x34, 0x00, 0x28, 0x00,
        0x00, 0x00, 0x00, 0x00,
    ],
    [
        0xe1, 0x00, 0x1d, 0x1b, 0x06, 0x19, 0x05, 0x11, 0x10, 0x36, 0x37, 0x38, 0x00, 0xe5, 0x00,
        0x52, 0x00, 0x00, 0x00,
    ],
    [
        0xe0, 0xe3, 0xe2, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 0xe6, 0x65, 0x00, 0xff, 0xe4, 0x50,
        0x51, 0x4f, 0x00, 0x00,
    ],
];

// Pixel order matches the driver channel table. Values use zero-based scan positions.
pub const KEY_SCANS: [u8; 87] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 16, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28,
    29, 30, 31, 32, 33, 34, 35, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54,
    57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 70, 76, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87,
    89, 91, 95, 96, 97, 100, 104, 105, 107, 108, 109, 110, 111,
];

pub fn key_position(pixel: usize) -> (u8, u8) {
    let scan = KEY_SCANS[pixel];
    (scan / COLS as u8, scan % COLS as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_preserves_factory_matrix_and_extra_keys() {
        assert_eq!(
            USAGES.iter().flatten().filter(|&&usage| usage != 0).count(),
            87
        );
        assert_eq!(&USAGES[0][13..], &[0, 0x46, 0x81, 0x80, 0, 0]);
        let mut seen = [[false; COLS]; ROWS];
        for pixel in 0..KEY_SCANS.len() {
            let (row, col) = key_position(pixel);
            let (row, col) = (usize::from(row), usize::from(col));
            assert_ne!(USAGES[row][col], 0);
            assert!(!seen[row][col]);
            seen[row][col] = true;
        }
        assert_eq!(USAGES[3][0], 0x39);
        assert_eq!(
            &USAGES[5][9..17],
            &[0xe6, 0x65, 0, FN_USAGE, 0xe4, 0x50, 0x51, 0x4f]
        );
    }
}
