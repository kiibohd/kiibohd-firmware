pub use keystone_fullsize_rmk::layout::{
    COLS, FN_LAYER1, FN_LAYER2, FN_LAYER3, FN_LAYER4, ROWS, USAGES,
};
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
                FN_LAYER1 => KeyAction::Single(Action::LayerOn(1)),
                FN_LAYER2 => KeyAction::Single(Action::LayerOn(2)),
                FN_LAYER3 => KeyAction::Single(Action::LayerOn(3)),
                FN_LAYER4 => KeyAction::Single(Action::LayerOn(1)),
                _ => key(usage),
            };
            layers[1][row][col] = fn_layer(usage);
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

const fn fn_layer(usage: u8) -> KeyAction {
    use ConsumerKey::*;
    match usage {
        0x29 => user(0), // Fn+Esc -> DFU
        0x3a => user(1), // Fn+F1 -> RGB Effect
        0x3b => user(2), // Fn+F2 -> RGB Brighter
        0x3c => user(3), // Fn+F3 -> RGB Dimmer
        0x3d => user(4), // Fn+F4 -> RGB Pause
        0x3e => user(5), // Fn+F5 -> RGB Off
        0x3f => user(6), // Fn+F6 -> Built-in Audio Mute toggle
        0x40 => user(7), // Fn+F7 -> Built-in Audio Preset cycle
        0x41 => consumer(PrevTrack),
        0x42 => consumer(PlayPause),
        0x43 => consumer(NextTrack),
        0x44 => consumer(Mute),
        0x45 => consumer(VolumeDecrement),
        0x46 => consumer(VolumeIncrement),
        0x48 => system(SystemControlKey::Sleep),
        _ => KeyAction::Transparent,
    }
}
