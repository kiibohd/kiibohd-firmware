//! Gemini factory animation playback, fade groups and settings.
use crate::{
    led_map::{KEY_X, KEYS, LOCKS, TEST_PIXELS, UNDERGLOW, UNDERGLOW_X, WAVES},
    lighting::{BRIGHTNESS_LIMIT, CHANNELS, Lighting, Mode},
    lighting_store::SETTINGS_LENGTH,
};
use kll_core::pixel::AnimationControl;

use crate::lighting_controls as controls;
pub use controls::DEFAULT_FRAME_MS;
use controls::MIN_FRAME_MS;

mod data {
    include!(concat!(env!("OUT_DIR"), "/factory_data.rs"));
}

#[derive(Clone, Copy)]
pub enum Action {
    Led(kll_core::pixel::LedControl, u8),
    Animate(AnimationControl),
    Gamma(kll_core::pixel::GammaControl),
    Rotate(u8, i8),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Fade {
    periods: [u8; 4],
    brightness: u8,
    frame: u32,
}

impl Fade {
    const fn new(brightness: u8) -> Self {
        Self {
            periods: [0; 4],
            brightness,
            frame: 0,
        }
    }

    fn bounds(period: u8) -> (u32, u32) {
        const EXPONENTS: [(u8, u8); 16] = [
            (0, 0),
            (0, 4),
            (0, 5),
            (0, 6),
            (0, 7),
            (0, 8),
            (0, 9),
            (0, 10),
            (0, 11),
            (0, 12),
            (5, 6),
            (6, 7),
            (7, 8),
            (8, 9),
            (9, 10),
            (10, 11),
        ];
        let (start, end) = EXPONENTS[usize::from(period)];
        ((1 << start) - 1, 1 << end)
    }

    fn level(self) -> u8 {
        let lengths = self.periods.map(|period| {
            let (start, end) = Self::bounds(period);
            end - start
        });
        let mut position = self.frame % lengths.iter().sum::<u32>();
        for (stage, (period, length)) in self.periods.into_iter().zip(lengths).enumerate() {
            if position >= length {
                position -= length;
                continue;
            }
            let (start, end) = Self::bounds(period);
            return match stage {
                0 if period != 0 => ((start + position) * 255 / end) as u8,
                2 if period != 0 => ((end - position) * 255 / end) as u8,
                3 if self.periods[2] != 0 => {
                    let (start, end) = Self::bounds(self.periods[2]);
                    (start * 255 / end) as u8
                }
                _ => 255,
            };
        }
        unreachable!()
    }
}

#[derive(Clone, Copy)]
pub struct FactoryLighting {
    pub lights: Lighting,
    pub frame_ms: u8,
    pub press_ms: u8,
    pub release_ms: u8,
    palette: [u8; 2],
    fade_cursor: [u8; 4],
    fade: [Fade; 4],
    phase: u32,
    active_layers: u8,
}

impl Default for FactoryLighting {
    fn default() -> Self {
        Self {
            lights: Lighting::default(),
            frame_ms: DEFAULT_FRAME_MS,
            press_ms: crate::matrix::DEFAULT_DEBOUNCE_MS,
            release_ms: crate::matrix::DEFAULT_DEBOUNCE_MS,
            palette: [0; 2],
            fade_cursor: [0; 4],
            fade: [Fade::new(255), Fade::new(255), Fade::new(0), Fade::new(0)],
            phase: 0,
            active_layers: 0,
        }
    }
}

impl FactoryLighting {
    pub fn reset(&mut self) {
        let locks = self.lights.locks;
        let active_layers = self.active_layers;
        *self = Self::default();
        self.lights.locks = locks;
        self.active_layers = active_layers;
    }

    pub fn set_layers(&mut self, layers: u8) {
        self.active_layers = layers;
    }

    pub fn apply(&mut self, action: Action) {
        let direct = match action {
            Action::Led(mode, amount) => controls::Action::Led(mode, amount),
            Action::Gamma(mode) => controls::Action::Gamma(mode),
            Action::Animate(AnimationControl::Reset) => {
                self.phase = 0;
                self.palette = [0; 2];
                self.frame_ms = DEFAULT_FRAME_MS;
                self.lights.paused = false;
                return;
            }
            Action::Animate(mode) => controls::Action::Animate(mode),
            Action::Rotate(index, amount) => {
                self.rotate(index, amount);
                return;
            }
        };
        controls::apply(
            direct,
            &mut self.lights,
            &mut self.phase,
            &mut self.frame_ms,
        );
    }

    fn rotate(&mut self, index: u8, amount: i8) {
        let advance = |current: u8, len: usize| {
            (i16::from(current) + i16::from(amount)).rem_euclid(len as i16) as u8
        };
        match index {
            0 | 1 => {
                let palette = &mut self.palette[usize::from(index)];
                *palette = advance(*palette, data::PALETTE.len() + 1);
            }
            2 | 3 | 5 => {
                let (zone, options) = match index {
                    2 => (0, data::KEY_FADE),
                    3 => (1, data::UNDERGLOW_FADE),
                    _ => (3, data::LAYER_FADE),
                };
                let next = advance(self.fade_cursor[zone], options.len());
                self.fade_cursor[zone] = next;
                self.fade[zone].periods = options[usize::from(next)];
                self.fade[zone].frame = 0;
            }
            6 => {
                let mode = WAVES.iter().position(|&mode| mode == self.lights.mode);
                self.lights.mode =
                    WAVES[usize::from(mode.map_or(0, |i| advance(i as u8, WAVES.len())))];
                self.lights.paused = false;
                self.palette = [0; 2];
                self.phase = 0;
            }
            7 => {
                self.lights.mode = Mode::Test;
                self.lights.paused = false;
                self.phase = 0;
            }
            8 | 9 => {
                let profile = &mut self.fade[usize::from(index - 8)];
                profile.brightness = profile
                    .brightness
                    .saturating_add_signed(amount.saturating_mul(15));
            }
            _ => {}
        }
    }

    pub fn encode(&self) -> [u8; SETTINGS_LENGTH] {
        let mut record = [0; SETTINGS_LENGTH];
        record[..14].copy_from_slice(&self.lights.settings());
        if self.lights.mode == Mode::Test {
            record[1] = u8::MAX;
        }
        record[14..19].copy_from_slice(&[
            self.frame_ms,
            self.press_ms,
            self.release_ms,
            self.palette[0],
            self.palette[1],
        ]);
        record[19..23].copy_from_slice(&self.fade_cursor);
        for (index, fade) in self.fade.iter().enumerate() {
            record[23 + index * 4..27 + index * 4].copy_from_slice(&fade.periods);
            record[39 + index] = fade.brightness;
        }
        record
    }

    pub fn restore(&mut self, mut record: [u8; SETTINGS_LENGTH]) {
        self.reset();
        let lamp_test = record[1] == u8::MAX;
        if lamp_test {
            record[1] = self.lights.mode.vial_id() as u8;
        }
        self.lights.restore_settings(&record[..14]);
        if lamp_test {
            self.lights.mode = Mode::Test;
        }
        self.frame_ms = record[14].max(MIN_FRAME_MS);
        self.press_ms = record[15].clamp(1, 50);
        self.release_ms = record[16].clamp(1, 50);
        self.palette = [record[17].min(20), record[18].min(20)];
        let limits = [
            data::KEY_FADE.len(),
            data::UNDERGLOW_FADE.len(),
            1,
            data::LAYER_FADE.len(),
        ];
        for (index, fade) in self.fade.iter_mut().enumerate() {
            self.fade_cursor[index] = record[19 + index].min((limits[index] - 1) as u8);
            fade.periods = core::array::from_fn(|offset| record[23 + index * 4 + offset].min(15));
            fade.brightness = record[39 + index];
        }
    }

    pub fn frames(&self) -> [[u8; CHANNELS]; 2] {
        let mut frames = [[0; CHANNELS]; 2];
        if self.lights.mode == Mode::Off {
            self.render_locks(&mut frames);
            return frames;
        }
        let levels = self.fade.map(Fade::level);
        let gamma = self.lights.settings()[7] != 0;
        let scale = |value: u8, profile: usize| {
            let fade = self.fade[profile];
            let linear = u32::from(value) * u32::from(fade.brightness) / 255;
            let corrected = if gamma {
                data::GAMMA[linear as usize]
            } else {
                linear as u8
            };
            (u32::from(corrected) * u32::from(levels[profile]) * u32::from(self.lights.brightness)
                / (255 * u32::from(BRIGHTNESS_LIMIT))) as u8
        };
        if self.lights.mode == Mode::Test {
            for pixel in TEST_PIXELS.unwrap_or_default() {
                set_pixel(
                    &mut frames,
                    pixel,
                    self.color(0, 0).map(|value| scale(value, 0)),
                );
            }
        } else {
            let layer = if self.active_layers & (1 << 2) != 0 {
                2
            } else {
                usize::from(self.active_layers & (1 << 1) != 0)
            };
            for (index, (pixel, &x)) in KEYS.iter().zip(KEY_X.iter()).enumerate() {
                let code = crate::layout::KEY_SCANS[index] + 1;
                let profile = if layer != 0 && data::LAYER_KEYS[layer] & (1_u128 << code) == 0 {
                    3
                } else {
                    0
                };
                set_pixel(
                    &mut frames,
                    pixel,
                    self.color(0, x).map(|value| scale(value, profile)),
                );
            }
            for (pixel, &x) in UNDERGLOW.iter().zip(UNDERGLOW_X.iter()) {
                set_pixel(
                    &mut frames,
                    pixel,
                    self.color(1, x).map(|value| scale(value, 1)),
                );
            }
        }
        self.render_locks(&mut frames);
        frames
    }

    fn render_locks(&self, frames: &mut [[u8; CHANNELS]; 2]) {
        for &(bit, pixel) in LOCKS {
            if self.lights.locks & (1 << bit) != 0 {
                set_pixel(frames, &pixel, [155; 3]);
            }
        }
    }

    pub fn advance(&mut self) {
        if !self.lights.paused {
            self.phase = self.phase.wrapping_add(1);
        }
        for profile in &mut self.fade {
            profile.frame = profile.frame.wrapping_add(1);
        }
    }

    fn color(&self, zone: usize, x: u8) -> [u8; 3] {
        let wave = match self.lights.mode {
            Mode::Test => {
                return data::TEST_COLORS[(self.phase as usize / 256) % data::TEST_COLORS.len()];
            }
            Mode::Off => return [0; 3],
            Mode::Solid | Mode::Orange => {
                return if zone == 0 {
                    self.lights.keys
                } else {
                    self.lights.underglow
                };
            }
            Mode::Miami => data::MIAMI,
            Mode::Pastel => data::PASTEL,
            Mode::Rainbow => data::RAINBOW,
            Mode::Kira => data::KIRA,
        };
        if let Some(&color) = self.palette[zone]
            .checked_sub(1)
            .and_then(|index| data::PALETTE.get(index as usize))
        {
            return color;
        }
        let frame = (self.phase as usize / 4) % wave.len();
        sample(wave[frame], x)
    }
}

fn sample(stops: &[(i16, [u8; 3])], x: u8) -> [u8; 3] {
    let position = i32::from(x) * 100;
    for pair in stops.windows(2) {
        let [(left, a), (right, b)] = pair else {
            unreachable!()
        };
        let left = i32::from(*left) * 255;
        let right = i32::from(*right) * 255;
        if position <= right {
            let span = right - left;
            let offset = (position - left).max(0);
            return core::array::from_fn(|i| {
                ((i32::from(a[i]) * (span - offset) + i32::from(b[i]) * offset) / span) as u8
            });
        }
    }
    stops.last().unwrap().1
}

fn set_pixel(frames: &mut [[u8; CHANNELS]; 2], pixel: &[usize; 3], color: [u8; 3]) {
    for (&channel, value) in pixel.iter().zip(color) {
        frames[channel / CHANNELS][channel % CHANNELS] = value;
    }
}
