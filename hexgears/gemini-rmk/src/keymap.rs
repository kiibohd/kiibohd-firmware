pub use gemini_rmk::layout::{COLS, ROWS};
use gemini_rmk::layout::{FN_USAGE, USAGES};
use rmk::types::{
    action::{Action, KeyAction},
    keycode::{ConsumerKey, HidKeyCode, KeyCode, SystemControlKey},
};

pub const LAYERS: usize = 4;

pub const fn default_keymap() -> [[[KeyAction; COLS]; ROWS]; LAYERS] {
    let mut layers = [[[KeyAction::Transparent; COLS]; ROWS]; LAYERS];
    let mut row = 0;
    while row < ROWS {
        let mut col = 0;
        while col < COLS {
            let usage = USAGES[row][col];
            layers[0][row][col] = match usage {
                0 => KeyAction::No,
                FN_USAGE => KeyAction::Single(Action::LayerOn(1)),
                0x81 => consumer(ConsumerKey::VolumeDecrement),
                0x80 => consumer(ConsumerKey::VolumeIncrement),
                _ => key(usage),
            };
            layers[1][row][col] = control(usage);
            layers[2][row][col] = lighting(usage);
            col += 1;
        }
        row += 1;
    }
    layers
}

const fn key(usage: u8) -> KeyAction {
    let code = match HidKeyCode::from_repr(usage) {
        Some(code) => code,
        None => HidKeyCode::No,
    };
    KeyAction::Single(Action::Key(KeyCode::Hid(code)))
}

const fn consumer(key: ConsumerKey) -> KeyAction {
    KeyAction::Single(Action::Key(KeyCode::Consumer(key)))
}

const fn system(key: SystemControlKey) -> KeyAction {
    KeyAction::Single(Action::Key(KeyCode::SystemControl(key)))
}

const fn user(code: u8) -> KeyAction {
    KeyAction::Single(Action::User(code))
}

const fn control(usage: u8) -> KeyAction {
    use ConsumerKey::*;
    match usage {
        0x29 => user(6),
        0xe5 => KeyAction::Single(Action::LayerOn(2)),
        0x46 => consumer(PrevTrack),
        0x80 => consumer(NextTrack),
        0x81 => consumer(PlayPause),
        0x49 => consumer(Mute),
        0x4b => consumer(Rewind),
        0x4e => consumer(FastForward),
        0x3e => consumer(BrightnessUp),
        0x3f => consumer(BrightnessDown),
        0x36 => system(SystemControlKey::WakeUp),
        0x37 => system(SystemControlKey::Sleep),
        0x1e..=0x26 => key(0x87 + usage - 0x1e),
        0x14 => key(0x90), // Q/W/R/T/Y/U/O/[ ] -> LANG1–LANG9
        0x1a => key(0x91),
        0x15 => key(0x92),
        0x17 => key(0x93),
        0x1c => key(0x94),
        0x18 => key(0x95),
        0x12 => key(0x96),
        0x2f => key(0x97),
        0x30 => key(0x98),
        0x04 => key(0x65),
        0x06 => consumer(Calculator),
        0x08 => consumer(Eject),
        0x09 => consumer(LocalBrowser),
        0x0c => consumer(Home),
        0x10 => key(0x76),
        0x13 | 0x4d => key(0x48),
        0x16 | 0x4c => key(0x47),
        0x1d => key(0x64),
        _ => KeyAction::Transparent,
    }
}

const fn lighting(usage: u8) -> KeyAction {
    match usage {
        0x29 => user(7),
        0x2e => user(8),
        0x2d => user(9),
        0x49 | 0x4a => user(10),
        0x4c => user(11),
        0x4d => user(12),
        0x4b => user(13),
        0x4e => user(14),
        0x31 => user(15),
        0x3a => user(16),
        0x3b => user(17),
        0x40 => user(18),
        0x2a => user(19),
        0x52 => user(2),
        0x51 => user(3),
        0x4f => user(4),
        0x50 => user(5),
        _ => KeyAction::Transparent,
    }
}
