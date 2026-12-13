use embedded_hal_async::i2c::I2c;

use crate::{DEFAULT_MODE, led_map};

pub const CHANNELS: usize = 192;
pub const BRIGHTNESS_LIMIT: u8 = 96;
const LOCK_PWM: u8 = 155;
const ADDRESS: u8 = 0x50;
const CONTROL_PAGE: u8 = 0;
const PWM_PAGE: u8 = 1;
const FUNCTION_PAGE: u8 = 3;

// VialRGB's stock GUI exposes these fixed IDs. The wave variants use the
// palettes and each board's factory LED coordinates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u16)]
pub enum Mode {
    Off = 0,
    Solid = 2,
    Orange = 6,
    Rainbow = 14,
    Pastel = 26,
    Miami = 27,
    Kira = 28,
    Test,
}

impl Mode {
    pub const VIAL_IDS: &'static [u16] = led_map::VIAL_IDS;

    pub fn from_vial(id: u16) -> Option<Self> {
        if !Self::VIAL_IDS.contains(&id) {
            return None;
        }
        Some(match id {
            0 => Self::Off,
            2 => Self::Solid,
            6 => Self::Orange,
            14 => Self::Rainbow,
            26 => Self::Pastel,
            27 => Self::Miami,
            28 => Self::Kira,
            _ => return None,
        })
    }

    pub fn vial_id(self) -> u16 {
        if self == Self::Test {
            Self::Solid as u16
        } else {
            self as u16
        }
    }
}

const FACTORY_COLORS: [[u8; 3]; 20] = [
    [193, 45, 29],
    [238, 109, 40],
    [224, 158, 59],
    [229, 201, 67],
    [30, 184, 109],
    [0, 179, 166],
    [32, 130, 198],
    [67, 84, 193],
    [113, 28, 158],
    [205, 59, 112],
    [184, 52, 62],
    [40, 255, 40],
    [255, 255, 40],
    [255, 40, 40],
    [127, 40, 255],
    [40, 40, 255],
    [255, 80, 0],
    [239, 10, 129],
    [129, 10, 239],
    [10, 60, 255],
];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Lighting {
    /// Per-zone RGB values in 0..=255, scaled to the board's PWM limit.
    pub keys: [u8; 3],
    pub underglow: [u8; 3],
    /// Standard USB LED output bits for Num, Caps, and Scroll Lock.
    pub locks: u8,
    pub mode: Mode,
    pub speed: u8,
    pub hue: u8,
    pub saturation: u8,
    pub brightness: u8,
    pub paused: bool,
    last_mode: Mode,
    gamma: bool,
    palettes: [usize; 2],
}

impl Default for Lighting {
    fn default() -> Self {
        Self {
            keys: [48; 3],
            underglow: [0, 20, 64],
            locks: 0,
            mode: DEFAULT_MODE,
            speed: 128,
            hue: 0,
            saturation: 0,
            brightness: BRIGHTNESS_LIMIT,
            paused: false,
            last_mode: DEFAULT_MODE,
            gamma: led_map::GAMMA_DEFAULT,
            palettes: [0; 2],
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
        if mode == Mode::Off && self.mode != Mode::Off {
            self.last_mode = self.mode;
        }
        self.mode = mode;
        self.speed = speed;
        self.hue = hue;
        self.saturation = saturation;
        self.brightness = brightness.min(BRIGHTNESS_LIMIT);
        self.paused = false;
        if mode == Mode::Solid {
            let color = hsv(hue, saturation);
            self.keys = color;
            self.underglow = color;
        }
    }

    pub fn settings(self) -> [u8; 14] {
        [
            1,
            self.mode.vial_id() as u8,
            self.last_mode.vial_id() as u8,
            self.speed,
            self.hue,
            self.saturation,
            self.brightness,
            u8::from(self.gamma),
            self.keys[0],
            self.keys[1],
            self.keys[2],
            self.underglow[0],
            self.underglow[1],
            self.underglow[2],
        ]
    }

    pub fn restore_settings(&mut self, bytes: &[u8]) {
        if let [
            1,
            mode,
            last,
            speed,
            hue,
            saturation,
            brightness,
            gamma,
            kr,
            kg,
            kb,
            ur,
            ug,
            ub,
        ] = *bytes
            && let (Some(mode), Some(last_mode)) = (
                Mode::from_vial(u16::from(mode)),
                Mode::from_vial(u16::from(last)),
            )
            && brightness <= BRIGHTNESS_LIMIT
            && gamma <= 1
        {
            *self = Self {
                mode,
                last_mode,
                speed,
                hue,
                saturation,
                brightness,
                gamma: gamma == 1,
                keys: [kr, kg, kb],
                underglow: [ur, ug, ub],
                locks: self.locks,
                ..Self::default()
            };
        }
    }

    pub fn apply_action(&mut self, action: u8) {
        let defaults = Self::default();
        match action {
            0..=5 => {
                self.mode = Mode::Solid;
                match action {
                    0 => self.keys = toggle(self.keys, defaults.keys),
                    1 => self.underglow = toggle(self.underglow, defaults.underglow),
                    2 => self.keys = self.keys.map(|value| value.saturating_add(16)),
                    3 => self.keys = self.keys.map(|value| value.saturating_sub(16)),
                    4 => self.underglow = self.underglow.map(|value| value.saturating_add(16)),
                    5 => self.underglow = self.underglow.map(|value| value.saturating_sub(16)),
                    _ => unreachable!(),
                }
            }
            7 => {
                *self = Self {
                    locks: self.locks,
                    ..defaults
                }
            }
            8 => self.brightness = self.brightness.saturating_add(6).min(BRIGHTNESS_LIMIT),
            9 => self.brightness = self.brightness.saturating_sub(6),
            10 => {
                if self.mode == Mode::Off {
                    self.mode = self.last_mode;
                }
                self.paused = false;
            }
            11 => {
                if self.mode != Mode::Off {
                    self.last_mode = self.mode;
                    self.mode = Mode::Off;
                }
            }
            12 => self.paused = true,
            13 => self.speed = self.speed.saturating_add(16),
            14 => self.speed = self.speed.saturating_sub(16),
            15 => self.set_gamma(!self.gamma),
            16..=17 => {
                let zone = usize::from(action - 16);
                let color = FACTORY_COLORS[self.palettes[zone]];
                self.palettes[zone] = (self.palettes[zone] + 1) % FACTORY_COLORS.len();
                if zone == 0 {
                    self.keys = color;
                } else {
                    self.underglow = color;
                }
                self.mode = Mode::Solid;
            }
            18 => {
                let next = led_map::WAVES
                    .iter()
                    .position(|&wave| wave == self.mode)
                    .map_or(0, |index| (index + 1) % led_map::WAVES.len());
                self.mode = led_map::WAVES[next];
                self.paused = false;
            }
            19 => {
                self.mode = Mode::Test;
                self.paused = false;
            }
            _ => {}
        }
    }

    pub fn set_gamma(&mut self, enabled: bool) {
        self.gamma = enabled;
    }

    pub fn frames(self, phase: u32) -> [[u8; CHANNELS]; 2] {
        self.frames_filtered(phase, |_| true)
    }

    /// Filter key backlighting by pixel index, leaving the underglow and indicators intact.
    pub fn frames_filtered(
        self,
        phase: u32,
        key_visible: impl Fn(usize) -> bool,
    ) -> [[u8; CHANNELS]; 2] {
        let mut frames = [[0; CHANNELS]; 2];
        let scale = |value| {
            let value = u16::from(value);
            let value = if self.gamma {
                value * value / 255
            } else {
                value
            };
            (value * u16::from(self.brightness) / 255) as u8
        };
        let phase = phase >> 8;
        for (zone, (pixels, positions, solid)) in [
            (&led_map::KEYS[..], &led_map::KEY_X[..], self.keys),
            (
                &led_map::UNDERGLOW[..],
                &led_map::UNDERGLOW_X[..],
                self.underglow,
            ),
        ]
        .into_iter()
        .enumerate()
        {
            for (index, (pixel, &x)) in pixels.iter().zip(positions).enumerate() {
                if zone == 0 && !key_visible(index) {
                    continue;
                }
                let offset = x.wrapping_sub(phase as u8);
                let color = match self.mode {
                    Mode::Off => [0; 3],
                    Mode::Solid => solid,
                    Mode::Orange => {
                        if phase < 128 {
                            mix([0; 3], [255; 3], (phase * 2) as u8)
                        } else {
                            mix(
                                [255; 3],
                                FACTORY_COLORS[16],
                                (phase - 128).saturating_mul(2).min(255) as u8,
                            )
                        }
                    }
                    Mode::Rainbow => wave(
                        &[
                            [0, 255, 0],
                            [255, 255, 0],
                            [255, 0, 0],
                            [127, 0, 255],
                            [0, 0, 255],
                        ],
                        offset,
                    ),
                    Mode::Pastel => wave(&FACTORY_COLORS[11..16], offset),
                    Mode::Miami => wave(
                        &[
                            [0, 255, 0],
                            [255, 255, 0],
                            [255, 255, 255],
                            [127, 0, 255],
                            [0, 0, 255],
                        ],
                        offset,
                    ),
                    Mode::Kira => wave(&FACTORY_COLORS[16..], offset),
                    Mode::Test => test_color(phase),
                };
                set_pixel(&mut frames, pixel, color.map(scale));
            }
        }

        if self.mode == Mode::Test
            && let Some(pixels) = led_map::TEST_PIXELS
        {
            frames = [[0; CHANNELS]; 2];
            for pixel in pixels {
                set_pixel(&mut frames, pixel, test_color(phase).map(scale));
            }
        }
        for &(bit, pixel) in led_map::LOCKS {
            if self.locks & (1 << bit) != 0 {
                set_pixel(&mut frames, &pixel, [LOCK_PWM; 3]);
            }
        }
        frames
    }
}

fn test_color(phase: u32) -> [u8; 3] {
    [[255; 3], [255, 0, 0], [0, 255, 0], [0, 0, 255]][(phase as usize / 128) % 4]
}

fn toggle(color: [u8; 3], default: [u8; 3]) -> [u8; 3] {
    if color == [0; 3] { default } else { [0; 3] }
}

fn mix(start: [u8; 3], end: [u8; 3], amount: u8) -> [u8; 3] {
    let amount = u16::from(amount);
    core::array::from_fn(|i| {
        ((u16::from(start[i]) * (255 - amount) + u16::from(end[i]) * amount) / 255) as u8
    })
}

fn wave(palette: &[[u8; 3]], offset: u8) -> [u8; 3] {
    let column = usize::from(offset) * palette.len();
    mix(
        palette[column >> 8],
        palette[((column >> 8) + 1) % palette.len()],
        column as u8,
    )
}

fn hsv(hue: u8, saturation: u8) -> [u8; 3] {
    const HUES: [[u8; 3]; 6] = [
        [255, 0, 0],
        [255, 255, 0],
        [0, 255, 0],
        [0, 255, 255],
        [0, 0, 255],
        [255, 0, 255],
    ];
    mix([255; 3], wave(&HUES, hue), saturation)
}

fn set_pixel(frames: &mut [[u8; CHANNELS]; 2], pixel: &[usize; 3], color: [u8; 3]) {
    for (&channel, value) in pixel.iter().zip(color) {
        frames[channel / CHANNELS][channel % CHANNELS] = value;
    }
}

#[derive(Clone, Copy)]
pub enum Sync {
    Master,
    Slave,
}

pub async fn initialize<I: I2c>(bus: &mut I, sync: Sync) -> Result<(), I::Error> {
    page(bus, FUNCTION_PAGE).await?;
    bus.write(ADDRESS, &[0, 0]).await?;
    bus.write(ADDRESS, &[1, led_map::GLOBAL_CURRENT]).await?;
    bus.write(ADDRESS, &[0x0f, 7]).await?;
    bus.write(ADDRESS, &[0x10, 7]).await?;

    page(bus, CONTROL_PAGE).await?;
    let mut enable = [0xff; 1 + CHANNELS / 8];
    enable[0] = 0;
    bus.write(ADDRESS, &enable).await?;
    write_pwm(bus, &[0; CHANNELS]).await?;

    page(bus, FUNCTION_PAGE).await?;
    let mode = match sync {
        Sync::Master => 0x41,
        Sync::Slave => 0x81,
    };
    bus.write(ADDRESS, &[0, mode]).await
}

pub async fn write_pwm<I: I2c>(bus: &mut I, frame: &[u8; CHANNELS]) -> Result<(), I::Error> {
    let mut packet = [0; 1 + CHANNELS];
    packet[1..].copy_from_slice(frame);
    page(bus, PWM_PAGE).await?;
    bus.write(ADDRESS, &packet).await
}

async fn page<I: I2c>(bus: &mut I, page: u8) -> Result<(), I::Error> {
    bus.write(ADDRESS, &[0xfe, 0xc5]).await?;
    bus.write(ADDRESS, &[0xfd, page]).await
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use core::task::{Context, Poll, Waker};
    use embedded_hal_async::i2c::{ErrorKind, ErrorType, Operation};
    use std::vec::Vec;

    fn pixel(frames: &[[u8; CHANNELS]; 2], channels: [usize; 3]) -> [u8; 3] {
        channels.map(|ch| frames[ch / CHANNELS][ch % CHANNELS])
    }

    #[test]
    fn mapped_channels_are_unique_and_coordinates_cover_both_zones() {
        assert_eq!(led_map::KEYS.len(), led_map::KEY_X.len());
        assert_eq!(led_map::UNDERGLOW.len(), led_map::UNDERGLOW_X.len());
        let mut seen = [false; CHANNELS * 2];
        for pixels in [led_map::KEYS.as_slice(), led_map::UNDERGLOW.as_slice()] {
            for channels in pixels {
                for &channel in channels {
                    assert!(!seen[channel]);
                    seen[channel] = true;
                }
            }
        }
        for &(_, channels) in led_map::LOCKS {
            assert!(channels.into_iter().all(|ch| ch < seen.len()));
        }
    }

    #[test]
    fn independent_rgb_zones_and_usb_indicators() {
        let mut lights = Lighting {
            keys: [255, 0, 0],
            underglow: [0, 255, 0],
            mode: Mode::Solid,
            ..Lighting::default()
        };
        let frames = lights.frames(0);
        assert_eq!(pixel(&frames, led_map::KEYS[0]), [BRIGHTNESS_LIMIT, 0, 0]);
        assert_eq!(
            pixel(&frames, led_map::UNDERGLOW[0]),
            [0, BRIGHTNESS_LIMIT, 0]
        );
        for &(bit, channels) in led_map::LOCKS {
            lights.locks = 1 << bit;
            assert_eq!(pixel(&lights.frames(0), channels), [LOCK_PWM; 3]);
        }
    }

    #[test]
    fn layer_highlight_filters_keys_without_affecting_underglow_or_locks() {
        let (bit, channels) = led_map::LOCKS[0];
        let lights = Lighting {
            keys: [255, 0, 0],
            underglow: [0, 255, 0],
            locks: 1 << bit,
            mode: Mode::Solid,
            ..Lighting::default()
        };
        let frames = lights.frames_filtered(0, |index| index == 0);
        assert_eq!(pixel(&frames, led_map::KEYS[0]), [BRIGHTNESS_LIMIT, 0, 0]);
        assert_eq!(pixel(&frames, led_map::KEYS[1]), [0; 3]);
        assert_eq!(
            pixel(&frames, led_map::UNDERGLOW[0]),
            [0, BRIGHTNESS_LIMIT, 0]
        );
        assert_eq!(pixel(&frames, channels), [LOCK_PWM; 3]);
    }

    #[test]
    fn startup_and_lighting_reset_select_factory_wave() {
        let mut lights = Lighting::default();
        assert_eq!(lights.mode, DEFAULT_MODE);
        assert_ne!(lights.frames(0), lights.frames(128 << 8));
        lights.apply_action(11);
        lights.apply_action(10);
        assert_eq!(lights.mode, DEFAULT_MODE);
        lights.select_from_vial(Mode::Solid, 20, 40, 60, 80);
        lights.apply_action(7);
        assert_eq!(lights, Lighting::default());
    }

    #[test]
    fn factory_effects_move_and_keep_lock_indicators_host_controlled() {
        let mut lights = Lighting {
            mode: Mode::Solid,
            ..Lighting::default()
        };
        let (bit, channels) = led_map::LOCKS[0];
        lights.locks = 1 << bit;
        let mut starts = Vec::new();
        for &mode in led_map::WAVES {
            lights.apply_action(18);
            assert_eq!(lights.mode, mode);
            let initial = lights.frames(0);
            let next = lights.frames(100 << 8);
            assert_ne!(initial, next);
            assert_eq!(pixel(&initial, channels), [LOCK_PWM; 3]);
            assert_eq!(pixel(&next, channels), [LOCK_PWM; 3]);
            assert!(!starts.contains(&initial));
            starts.push(initial);
        }
        lights.apply_action(19);
        assert_ne!(lights.frames(0), lights.frames(128 << 8));
        lights.apply_action(12);
        assert!(lights.paused);
        lights.apply_action(11);
        lights.locks = 0;
        assert!(
            lights
                .frames(0)
                .iter()
                .flatten()
                .all(|&channel| channel == 0)
        );
        lights.apply_action(10);
        assert_eq!(lights.mode, Mode::Test);
    }

    #[test]
    fn lighting_preferences_round_trip_without_overwriting_locks() {
        let mut lights = Lighting::default();
        for action in 0..=19 {
            lights.apply_action(action);
        }
        lights.select_from_vial(Mode::Miami, 35, 9, 3, 27);
        let encoded = lights.settings();
        let mut restored = Lighting {
            locks: 3,
            ..Lighting::default()
        };
        restored.restore_settings(&encoded);
        assert_eq!(restored.settings(), encoded);
        assert_eq!(restored.locks, 3);
        restored.restore_settings(&[99; 14]);
        assert_eq!(restored.settings(), encoded);

        restored.select_from_vial(Mode::Solid, 10, 0, 255, 40);
        assert_eq!(restored.keys, [255, 0, 0]);
        assert_eq!(pixel(&restored.frames(0), led_map::KEYS[0]), [40, 0, 0]);
        restored.select_from_vial(Mode::Off, 10, 0, 255, 40);
        restored.apply_action(10);
        assert_eq!(restored.mode, Mode::Solid);
    }

    #[derive(Default)]
    struct Bus {
        writes: Vec<Vec<u8>>,
        fail_at: Option<usize>,
    }

    impl ErrorType for Bus {
        type Error = ErrorKind;
    }

    impl I2c for Bus {
        async fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            assert_eq!(address, ADDRESS);
            for operation in operations {
                let Operation::Write(bytes) = operation else {
                    panic!("unexpected read")
                };
                if self.fail_at == Some(self.writes.len()) {
                    return Err(ErrorKind::Bus);
                }
                self.writes.push(bytes.to_vec());
            }
            Ok(())
        }
    }

    fn ready<T>(future: impl Future<Output = T>) -> T {
        match core::pin::pin!(future).poll(&mut Context::from_waker(Waker::noop())) {
            Poll::Ready(value) => value,
            Poll::Pending => panic!("mock I2C should be ready"),
        }
    }

    #[test]
    fn initialize_unlocks_each_page_and_enables_only_after_blank_frame() {
        for (sync, config) in [(Sync::Master, 0x41), (Sync::Slave, 0x81)] {
            let mut bus = Bus::default();
            assert_eq!(ready(initialize(&mut bus, sync)), Ok(()));
            assert_eq!(bus.writes.len(), 15);
            for (index, page) in [(0, 3), (6, 0), (9, 1), (12, 3)] {
                assert_eq!(bus.writes[index], [0xfe, 0xc5]);
                assert_eq!(bus.writes[index + 1], [0xfd, page]);
            }
            assert_eq!(bus.writes[2], [0, 0]);
            assert_eq!(bus.writes[3], [1, led_map::GLOBAL_CURRENT]);
            assert_eq!(bus.writes[8].len(), 25);
            assert!(bus.writes[8][1..].iter().all(|&byte| byte == 0xff));
            assert_eq!(bus.writes[11], [0; 193]);
            assert_eq!(bus.writes[14], [0, config]);
        }
    }

    #[test]
    fn writes_one_full_frame_and_reports_bus_errors() {
        let mut bus = Bus::default();
        assert_eq!(ready(write_pwm(&mut bus, &[0x79; CHANNELS])), Ok(()));
        assert_eq!(bus.writes[2][0], 0);
        assert_eq!(bus.writes[2][1..], [0x79; CHANNELS]);
        let mut bus = Bus {
            fail_at: Some(1),
            ..Default::default()
        };
        assert_eq!(
            ready(initialize(&mut bus, Sync::Master)),
            Err(ErrorKind::Bus)
        );
        assert_eq!(bus.writes.len(), 1);
    }
}
