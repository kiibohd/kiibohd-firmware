// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! IS31FL3743B lighting renderer for Keystone RMK, sharing verified board maps
//! (`[Blue, Green, Red]` channel order + `LED2`/`LED3` indicator overlays) and
//! VialRGB v1 effect compatibility.

use keystone_core::board_map::{
    FULLSIZE_LEDS, INDICATOR_BOTTOM_LED3, INDICATOR_TOP_LED2, KeystoneVariant, TKL_LEDS,
};

pub const CHANNELS: usize = 198;
pub const BRIGHTNESS_LIMIT: u8 = 255;

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Mode {
    Off,
    Solid,
    #[default]
    Rainbow,
    Breathing,
}

impl Mode {
    pub const VIAL_IDS: [u16; 4] = [0, 1, 2, 14];

    pub const fn vial_id(self) -> u16 {
        match self {
            Self::Off => 0,
            Self::Solid => 1,
            Self::Breathing => 2,
            Self::Rainbow => 14,
        }
    }

    pub const fn from_vial(id: u16) -> Option<Self> {
        match id {
            0 => Some(Self::Off),
            1 => Some(Self::Solid),
            2 => Some(Self::Breathing),
            14 => Some(Self::Rainbow),
            _ => None,
        }
    }

    pub const fn next(self) -> Self {
        match self {
            Self::Rainbow => Self::Solid,
            Self::Solid => Self::Breathing,
            Self::Breathing => Self::Off,
            Self::Off => Self::Rainbow,
        }
    }
}

/// VialRGB + Keystone indicator lighting state.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Lighting {
    pub mode: Mode,
    pub speed: u8,
    pub hue: u8,
    pub saturation: u8,
    pub brightness: u8,
    pub paused: bool,
    pub locks: u8,
    pub active_layer: u8,
}

impl Default for Lighting {
    fn default() -> Self {
        Self {
            mode: Mode::Rainbow,
            speed: 96,
            hue: 0,
            saturation: 255,
            brightness: 160,
            paused: false,
            locks: 0,
            active_layer: 0,
        }
    }
}

impl Lighting {
    pub fn select_from_vial(
        &mut self,
        mode: Mode,
        speed: u8,
        hue: u8,
        saturation: u8,
        brightness: u8,
    ) {
        self.mode = mode;
        self.speed = speed;
        self.hue = hue;
        self.saturation = saturation;
        self.brightness = brightness;
    }

    pub fn apply_action(&mut self, action: u8) {
        match action {
            1 => self.mode = self.mode.next(),
            2 => self.brightness = self.brightness.saturating_add(24),
            3 => self.brightness = self.brightness.saturating_sub(24),
            4 => self.paused = !self.paused,
            5 => self.mode = Mode::Off,
            _ => {}
        }
    }

    pub fn settings(&self) -> [u8; 6] {
        [
            self.mode.vial_id() as u8,
            self.speed,
            self.hue,
            self.saturation,
            self.brightness,
            u8::from(self.paused),
        ]
    }

    pub fn restore_settings(&mut self, bytes: &[u8]) {
        if bytes.len() < 6 {
            return;
        }
        if let Some(mode) = Mode::from_vial(u16::from(bytes[0])) {
            self.mode = mode;
        }
        self.speed = bytes[1];
        self.hue = bytes[2];
        self.saturation = bytes[3];
        self.brightness = bytes[4];
        self.paused = bytes[5] != 0;
    }

    /// Render both IS31FL3743B chip PWM pages (`[Blue, Green, Red]` channel order).
    pub fn render(&self, variant: KeystoneVariant, phase: u32) -> [[u8; CHANNELS]; 2] {
        let mut chips = [[0u8; CHANNELS]; 2];
        let table = match variant {
            KeystoneVariant::Fullsize => FULLSIZE_LEDS,
            KeystoneVariant::Tkl => TKL_LEDS,
        };

        for led in table {
            let (r, g, b) = match self.mode {
                Mode::Off => (0, 0, 0),
                Mode::Solid => hsv_to_rgb(self.hue, self.saturation, self.brightness),
                Mode::Breathing => {
                    let wave = triangle_wave(((phase >> 4) & 0xFF) as u8);
                    let val = ((u16::from(self.brightness) * u16::from(wave)) / 255) as u8;
                    hsv_to_rgb(self.hue, self.saturation, val)
                }
                Mode::Rainbow => {
                    let spatial = ((u32::from(led.x_tenth_mm) / 22) + (phase >> 5)) as u8;
                    hsv_to_rgb(
                        spatial.wrapping_add(self.hue),
                        self.saturation,
                        self.brightness,
                    )
                }
            };
            led.write_rgb(&mut chips, r, g, b);
        }

        self.overlay_indicators(&mut chips);
        chips
    }

    /// Overlay dedicated hardware indicator LEDs (`LED2` host lock LEDs, `LED3` active layer)
    /// on top of either normal effects or an active HID-IO movie frame.
    pub fn overlay_indicators(&self, chips: &mut [[u8; CHANNELS]; 2]) {
        let (r, g, b) = lock_rgb(self.locks);
        write_indicator(chips, INDICATOR_TOP_LED2, r, g, b);

        let (lr, lg, lb) = if self.active_layer > 0 {
            (0, 96, 128)
        } else {
            (0, 0, 0)
        };
        write_indicator(chips, INDICATOR_BOTTOM_LED3, lr, lg, lb);
    }
}

fn write_indicator(chips: &mut [[u8; CHANNELS]; 2], pos: (u8, u16), r: u8, g: u8, b: u8) {
    let chip = pos.0 as usize;
    let off = pos.1 as usize;
    if chip < 2 && off + 2 < CHANNELS {
        chips[chip][off] = b;
        chips[chip][off + 1] = g;
        chips[chip][off + 2] = r;
    }
}

fn lock_rgb(locks: u8) -> (u8, u8, u8) {
    let num = (locks & 0x01) != 0;
    let caps = (locks & 0x02) != 0;
    let scroll = (locks & 0x04) != 0;
    let r = if caps { 160 } else { 0 };
    let g = if caps || num { 160 } else { 0 };
    let b = if caps || scroll { 160 } else { 0 };
    (r, g, b)
}

fn triangle_wave(t: u8) -> u8 {
    if t < 128 {
        t.saturating_mul(2)
    } else {
        (255 - t).saturating_mul(2)
    }
}

pub fn hsv_to_rgb(h: u8, s: u8, v: u8) -> (u8, u8, u8) {
    if s == 0 {
        return (v, v, v);
    }
    let region = h / 43;
    let rem = (h - region * 43) as u16 * 6;
    let p = ((u16::from(v) * (255 - u16::from(s))) >> 8) as u8;
    let q = ((u16::from(v) * (255 - ((u16::from(s) * rem) >> 8))) >> 8) as u8;
    let t = ((u16::from(v) * (255 - ((u16::from(s) * (255 - rem)) >> 8))) >> 8) as u8;
    match region {
        0 => (v, t, p),
        1 => (q, v, p),
        2 => (p, v, t),
        3 => (p, q, v),
        4 => (t, p, v),
        _ => (v, p, q),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn renders_bgr_channels_and_preserves_lock_indicator_overlay() {
        let mut l = Lighting::default();
        l.mode = Mode::Solid;
        l.hue = 0; // Pure red
        l.saturation = 255;
        l.brightness = 200;
        l.locks = 0x02; // CapsLock

        let chips = l.render(KeystoneVariant::Fullsize, 0);
        // S1 (Esc) is chip 0, offset 15 -> [B, G, R]
        assert_eq!(chips[0][15], 0);
        assert_eq!(chips[0][16], 0);
        assert_eq!(chips[0][17], 200);
        // LED2 top indicator (0, 33) shows CapsLock white [160, 160, 160]
        assert_eq!(&chips[0][33..36], &[160, 160, 160]);
        // LED3 bottom indicator (0, 51) is off on layer 0
        assert_eq!(&chips[0][51..54], &[0, 0, 0]);
    }

    #[test]
    fn off_mode_blanks_keys_while_keeping_lock_leds_visible() {
        let mut l = Lighting::default();
        l.mode = Mode::Off;
        l.locks = 0x01; // NumLock -> green
        let chips = l.render(KeystoneVariant::Tkl, 1234);
        assert_eq!(&chips[0][15..18], &[0, 0, 0]);
        assert_eq!(&chips[0][33..36], &[0, 160, 0]);
    }
}
