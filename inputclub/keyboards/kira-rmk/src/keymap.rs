// Factory US key bindings, indexed by electrical row and column.
use rmk::types::{
    action::{Action, KeyAction},
    combo::Combo as ComboConfig,
    keycode::{ConsumerKey, HidKeyCode, KeyCode, SystemControlKey},
};
use rmk::{config::BehaviorConfig, keyboard::combo::Combo};

pub const ROWS: usize = 6;
pub const COLS: usize = 19;
pub const LAYERS: usize = 4;

const USAGES: [[u8; COLS]; ROWS] = [
    [
        0x29, 0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x4c,
        0x4a, 0x4d, 0x4b, 0x4e,
    ],
    [
        0x35, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x2d, 0x2e, 0x2a, 0x00,
        0x53, 0x54, 0x55, 0x56,
    ],
    [
        0x2b, 0x14, 0x1a, 0x08, 0x15, 0x17, 0x1c, 0x18, 0x0c, 0x12, 0x13, 0x2f, 0x30, 0x31, 0x00,
        0x5f, 0x60, 0x61, 0x57,
    ],
    [
        0x39, 0x04, 0x16, 0x07, 0x09, 0x0a, 0x0b, 0x0d, 0x0e, 0x0f, 0x33, 0x34, 0x00, 0x28, 0x00,
        0x5c, 0x5d, 0x5e, 0x00,
    ],
    [
        0xe1, 0x1d, 0x1b, 0x06, 0x19, 0x05, 0x11, 0x10, 0x36, 0x37, 0x38, 0x00, 0x00, 0xe5, 0x52,
        0x59, 0x5a, 0x5b, 0x58,
    ],
    [
        0xe0, 0xe3, 0xe2, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 0xe6, 0xe4, 0x00, 0x00, 0x50, 0x51,
        0x4f, 0x62, 0x63, 0x00,
    ],
];

pub const fn default_keymap() -> [[[KeyAction; COLS]; ROWS]; LAYERS] {
    let mut layers = [[[KeyAction::Transparent; COLS]; ROWS]; LAYERS];
    let mut row = 0;
    while row < ROWS {
        let mut col = 0;
        while col < COLS {
            let usage = USAGES[row][col];
            layers[0][row][col] = if usage == 0 {
                KeyAction::No
            } else {
                key(usage)
            };
            layers[1][row][col] = control(usage);
            layers[2][row][col] = lighting(usage);
            col += 1;
        }
        row += 1;
    }
    layers
}

#[inline(never)]
pub fn factory_combos(behavior: &mut BehaviorConfig) {
    for (index, modifier) in [0xe5, 0xe6].into_iter().enumerate() {
        behavior.combo.combos[index] = Some(Combo::new(ComboConfig::new(
            [key(0xe4), key(modifier)],
            KeyAction::Single(Action::LayerOn((index + 1) as u8)),
            None,
        )));
    }
}

const fn key(usage: u8) -> KeyAction {
    let code = match HidKeyCode::from_repr(usage) {
        Some(code) => code,
        None => HidKeyCode::No,
    };
    KeyAction::Single(Action::Key(KeyCode::Hid(code)))
}

const fn user(code: u8) -> KeyAction {
    KeyAction::Single(Action::User(code))
}

const fn control(usage: u8) -> KeyAction {
    use ConsumerKey::*;
    let consumer = match usage {
        0x29 => return user(6), // Esc: DFU
        0x3e => BrightnessUp,
        0x3f => BrightnessDown,
        0x40 => {
            return KeyAction::Single(Action::Key(KeyCode::SystemControl(
                SystemControlKey::WakeUp,
            )));
        }
        0x41 => {
            return KeyAction::Single(Action::Key(KeyCode::SystemControl(SystemControlKey::Sleep)));
        }
        0x4a => VolumeDecrement,
        0x4d => VolumeIncrement,
        0x4b => PlayPause,
        0x4e => Mute,
        0x53 => PrevTrack,
        0x54 => NextTrack,
        0x55 => Rewind,
        0x56 => FastForward,
        0x06 => Calculator,
        0x08 => Eject,
        0x09 => LocalBrowser,
        0x0c => Home,
        0x1e..=0x26 => return key(0x87 + usage - 0x1e),
        0x59..=0x61 => return key(0x90 + usage - 0x59),
        0x04 => return key(0x65), // Application
        0x10 => return key(0x76), // Menu
        0x13 => return key(0x48), // Pause
        0x16 => return key(0x47), // Scroll Lock
        0x1d => return key(0x64), // ISO backslash
        _ => return KeyAction::Transparent,
    };
    KeyAction::Single(Action::Key(KeyCode::Consumer(consumer)))
}

const fn lighting(usage: u8) -> KeyAction {
    match usage {
        0x29 => user(7),         // Reset effects
        0x2e => user(8),         // Brightness up
        0x2d => user(9),         // Brightness down
        0x46 | 0x4a => user(10), // Print/Home: on/resume
        0x4c => user(11),        // Delete: off
        0x4d => user(12),        // End: pause
        0x4b => user(13),        // Speed up
        0x4e => user(14),        // Speed down
        0x31 => user(15),        // Gamma
        0x3a => user(16),        // F1: key palette
        0x3b => user(17),        // F2: underglow palette
        0x40 => user(18),        // F7: cycle effects
        0x58 => user(19),        // Keypad Enter: LED test
        _ => KeyAction::Transparent,
    }
}
