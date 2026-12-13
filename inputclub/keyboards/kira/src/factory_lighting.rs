use crate::lighting_controls as controls;

pub use controls::{Action, DEFAULT_FRAME_MS, apply};

use crate::{lighting::Lighting, lighting_store::SETTINGS_LENGTH};
const RENDERER_SETTINGS_LEN: usize = SETTINGS_LENGTH - 1;
use controls::MIN_FRAME_MS;

pub fn encode(lighting: Lighting, frame_ms: u8) -> [u8; SETTINGS_LENGTH] {
    let mut record = [0; SETTINGS_LENGTH];
    record[..RENDERER_SETTINGS_LEN].copy_from_slice(&lighting.settings());
    record[RENDERER_SETTINGS_LEN] = frame_ms;
    record
}

pub fn restore(lighting: &mut Lighting, frame_ms: &mut u8, record: [u8; SETTINGS_LENGTH]) {
    lighting.restore_settings(&record[..RENDERER_SETTINGS_LEN]);
    let saved = record[RENDERER_SETTINGS_LEN];
    *frame_ms = if saved >= MIN_FRAME_MS {
        saved
    } else {
        DEFAULT_FRAME_MS
    };
}

#[cfg(test)]
#[path = "factory_lighting_tests.rs"]
mod tests;
