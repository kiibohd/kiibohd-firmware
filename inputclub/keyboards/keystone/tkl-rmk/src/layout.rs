// Auto-verified from Keystone KLL scancode_map.kll & board SWITCH_REMAP.
pub const ROWS: usize = 6;
pub const COLS: usize = 18;
pub const MSIZE: usize = ROWS * COLS;
pub const FN_LAYER1: u8 = 0xF1;
pub const FN_LAYER2: u8 = 0xF2;
pub const FN_LAYER3: u8 = 0xF3;
pub const FN_LAYER4: u8 = 0xF4;

/// Physical column-major scancode remap (`SWITCH_REMAP[col * 6 + row]`, 0 = unpopulated).
pub const SWITCH_REMAP: [u8; MSIZE] = [
    1, 17, 35, 52, 66, 81, 0, 18, 36, 0, 67, 82, 2, 19, 37, 53, 68, 83, 3, 20, 38, 54, 69, 84, 4,
    21, 39, 55, 70, 0, 5, 22, 40, 56, 71, 0, 0, 23, 41, 57, 72, 85, 6, 24, 42, 58, 73, 86, 7, 25,
    43, 59, 74, 0, 8, 26, 44, 60, 75, 87, 9, 27, 45, 61, 76, 88, 10, 28, 46, 62, 77, 89, 11, 29,
    47, 63, 0, 0, 12, 30, 0, 64, 78, 90, 13, 31, 48, 65, 79, 91, 14, 32, 49, 0, 0, 92, 15, 33, 50,
    0, 80, 93, 16, 34, 51, 0, 0, 94,
];

/// Row-major logical 1-based scancodes (`SCANCODES[row][col]`).
pub const SCANCODES: [[u8; COLS]; ROWS] = [
    [1, 0, 2, 3, 4, 5, 0, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16],
    [
        17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34,
    ],
    [
        35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 0, 48, 49, 50, 51,
    ],
    [
        52, 0, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 0, 0, 0,
    ],
    [
        66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 0, 78, 79, 0, 80, 0,
    ],
    [
        81, 82, 83, 84, 0, 0, 85, 86, 0, 87, 88, 89, 0, 90, 91, 92, 93, 94,
    ],
];

/// Row-major USB HID usages (`USAGES[row][col]`, 0xF1..=0xF4 = Layer 1..4).
pub const USAGES: [[u8; COLS]; ROWS] = [
    [
        0x29, 0x00, 0x3a, 0x3b, 0x3c, 0x3d, 0x00, 0x3e, 0x3f, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45,
        0x46, 0x47, 0x48,
    ],
    [
        0x35, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x2d, 0x2e, 0x00, 0x2a,
        0x49, 0x4a, 0x4b,
    ],
    [
        0x2b, 0x14, 0x1a, 0x08, 0x15, 0x17, 0x1c, 0x18, 0x0c, 0x12, 0x13, 0x2f, 0x30, 0x00, 0x31,
        0x4c, 0x4d, 0x4e,
    ],
    [
        0x39, 0x00, 0x04, 0x16, 0x07, 0x09, 0x0a, 0x0b, 0x0d, 0x0e, 0x0f, 0x33, 0x34, 0x00, 0x28,
        0x00, 0x00, 0x00,
    ],
    [
        0xe1, 0x00, 0x1d, 0x1b, 0x06, 0x19, 0x05, 0x11, 0x10, 0x36, 0x37, 0x38, 0x00, 0xe5, 0x00,
        0x00, 0x52, 0x00,
    ],
    [
        0xe0, 0xe3, 0xe2, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 0xe6, 0xe7, 0x00, 0x65, 0xe4,
        0x50, 0x51, 0x4f,
    ],
];
