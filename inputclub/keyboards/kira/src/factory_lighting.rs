use kll_core::pixel::{AnimationControl, GammaControl, LedControl};

use crate::lighting::{BRIGHTNESS_LIMIT, Lighting};
use crate::lighting_store::SETTINGS_LENGTH;

pub const DEFAULT_FRAME_MS: u8 = 12;
const MIN_FRAME_MS: u8 = 5;
const RENDERER_SETTINGS_LEN: usize = SETTINGS_LENGTH - 1;

#[derive(Clone, Copy)]
pub enum Action {
    Led(LedControl, u8),
    Animate(AnimationControl),
    Gamma(GammaControl),
}

pub fn apply(action: Action, lighting: &mut Lighting, phase: &mut u32, frame_ms: &mut u8) {
    match action {
        Action::Gamma(GammaControl::Disable) => lighting.set_gamma(false),
        Action::Gamma(GammaControl::Enable) => lighting.set_gamma(true),
        Action::Gamma(GammaControl::Toggle) => lighting.apply_action(15),
        Action::Animate(AnimationControl::Forward) => lighting.paused = false,
        Action::Animate(AnimationControl::Pause) => lighting.paused = true,
        Action::Animate(AnimationControl::PauseResume) => lighting.paused = !lighting.paused,
        Action::Animate(AnimationControl::Reset) => {
            *phase = 0;
            lighting.paused = false;
        }
        // The remaining C animation controls need the KLL pixel buffer.
        Action::Animate(_) => {}
        Action::Led(mode, amount) => {
            let brightness = ((u16::from(amount) * u16::from(BRIGHTNESS_LIMIT) + 127) / 255) as u8;
            match mode {
                LedControl::BrightnessDecrease => {
                    lighting.apply_action(10);
                    lighting.brightness = lighting.brightness.saturating_sub(brightness);
                }
                LedControl::BrightnessIncrease => {
                    lighting.apply_action(10);
                    lighting.brightness = lighting
                        .brightness
                        .saturating_add(brightness)
                        .min(BRIGHTNESS_LIMIT);
                }
                LedControl::BrightnessSet => {
                    lighting.apply_action(10);
                    lighting.brightness = brightness;
                }
                LedControl::BrightnessDefault => {
                    lighting.brightness = Lighting::default().brightness
                }
                LedControl::EnableLeds => lighting.apply_action(10),
                LedControl::DisableLeds => lighting.apply_action(11),
                LedControl::ToggleLeds if lighting.mode == crate::lighting::Mode::Off => {
                    lighting.apply_action(10)
                }
                LedControl::ToggleLeds => lighting.apply_action(11),
                LedControl::FpsSet => *frame_ms = amount.max(MIN_FRAME_MS),
                LedControl::FpsIncrease => {
                    *frame_ms = frame_ms.saturating_sub(amount).max(MIN_FRAME_MS)
                }
                LedControl::FpsDecrease => *frame_ms = frame_ms.saturating_add(amount),
                LedControl::FpsDefault => *frame_ms = DEFAULT_FRAME_MS,
            }
        }
    }
}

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
