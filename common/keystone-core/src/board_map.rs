// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Verified schematic board maps for Keystone Fullsize and TKL (`kiibohd/pcb-next`).
//!
//! Shared by both RTIC and RMK firmware targets so switch IDs, IS31FL3743B
//! `[Blue, Green, Red]` channel offsets, indicator LEDs (`LED2`/`LED3`), and
//! PCB layout straps (`PA29`/`PA30`) stay in lockstep.

/// Board size variant.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum KeystoneVariant {
    Fullsize = 1,
    Tkl = 2,
}

impl KeystoneVariant {
    pub const fn max_scancode(self) -> u16 {
        match self {
            Self::Fullsize => 115,
            Self::Tkl => 94,
        }
    }

    pub const fn columns(self) -> usize {
        match self {
            Self::Fullsize => 22,
            Self::Tkl => 18,
        }
    }

    pub const fn dfu_pid(self) -> u16 {
        match self {
            Self::Fullsize => 0x0026,
            Self::Tkl => 0x0028,
        }
    }

    pub const fn runtime_pid(self) -> u16 {
        match self {
            Self::Fullsize => 0x0027,
            Self::Tkl => 0x0029,
        }
    }
}

/// Physical layout detected from PCB 0-ohm straps `PA29` (`cfg1`) and `PA30` (`cfg2`).
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PhysicalLayout {
    Ansi = 0,
    Iso = 1,
    Jis = 2,
    Unknown = 3,
}

impl PhysicalLayout {
    /// Decode `PA29` (`cfg1`) and `PA30` (`cfg2`) strap levels per `kiibohd/pcb-next`.
    pub const fn from_straps(cfg1_high: bool, cfg2_high: bool) -> Self {
        match (cfg1_high, cfg2_high) {
            (false, false) => Self::Ansi,
            (false, true) => Self::Iso,
            (true, false) => Self::Jis,
            (true, true) => Self::Unknown,
        }
    }
}

/// Dedicated RGB indicator LEDs between Esc and F1 (`U1` / chip 0).
pub const INDICATOR_TOP_LED2: (u8, u16) = (0, 33);
pub const INDICATOR_BOTTOM_LED3: (u8, u16) = (0, 51);

/// Per-key IS31FL3743B channel mapping (`[Blue, Green, Red]` starting at `offset`)
/// and physical PCB center coordinates (in tenths of a millimeter).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LedChannel {
    pub scancode: u8,
    pub chip: u8,
    pub offset: u16,
    pub x_tenth_mm: u16,
    pub y_tenth_mm: u16,
}

impl LedChannel {
    /// Write `(r, g, b)` into the two-chip IS31FL3743B `[Blue, Green, Red]` PWM buffers.
    pub fn write_rgb(&self, chips: &mut [[u8; 198]; 2], r: u8, g: u8, b: u8) {
        let chip = self.chip as usize;
        let off = self.offset as usize;
        if chip < 2 && off + 2 < 198 {
            chips[chip][off] = b;
            chips[chip][off + 1] = g;
            chips[chip][off + 2] = r;
        }
    }
}

/// Fullsize IS31FL3743B per-key LED table (`S1..S115`), verified from `Keystone/keystone.xml` + PCB.
pub const FULLSIZE_LEDS: &[LedChannel] = &[
    LedChannel {
        scancode: 1,
        chip: 0,
        offset: 15,
        x_tenth_mm: 406,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 2,
        chip: 0,
        offset: 69,
        x_tenth_mm: 787,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 3,
        chip: 0,
        offset: 87,
        x_tenth_mm: 977,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 4,
        chip: 0,
        offset: 105,
        x_tenth_mm: 1168,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 5,
        chip: 0,
        offset: 123,
        x_tenth_mm: 1358,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 6,
        chip: 0,
        offset: 141,
        x_tenth_mm: 1644,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 7,
        chip: 0,
        offset: 159,
        x_tenth_mm: 1834,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 8,
        chip: 0,
        offset: 177,
        x_tenth_mm: 2025,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 9,
        chip: 0,
        offset: 195,
        x_tenth_mm: 2215,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 10,
        chip: 1,
        offset: 15,
        x_tenth_mm: 2501,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 11,
        chip: 1,
        offset: 33,
        x_tenth_mm: 2692,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 12,
        chip: 1,
        offset: 51,
        x_tenth_mm: 2882,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 13,
        chip: 1,
        offset: 69,
        x_tenth_mm: 3073,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 14,
        chip: 1,
        offset: 87,
        x_tenth_mm: 3358,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 15,
        chip: 1,
        offset: 105,
        x_tenth_mm: 3549,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 16,
        chip: 1,
        offset: 123,
        x_tenth_mm: 3739,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 17,
        chip: 1,
        offset: 141,
        x_tenth_mm: 4025,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 18,
        chip: 1,
        offset: 159,
        x_tenth_mm: 4216,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 19,
        chip: 1,
        offset: 177,
        x_tenth_mm: 4406,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 20,
        chip: 1,
        offset: 195,
        x_tenth_mm: 4597,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 21,
        chip: 0,
        offset: 12,
        x_tenth_mm: 406,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 22,
        chip: 0,
        offset: 30,
        x_tenth_mm: 596,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 23,
        chip: 0,
        offset: 48,
        x_tenth_mm: 787,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 24,
        chip: 0,
        offset: 66,
        x_tenth_mm: 977,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 25,
        chip: 0,
        offset: 84,
        x_tenth_mm: 1168,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 26,
        chip: 0,
        offset: 102,
        x_tenth_mm: 1358,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 27,
        chip: 0,
        offset: 120,
        x_tenth_mm: 1549,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 28,
        chip: 0,
        offset: 138,
        x_tenth_mm: 1739,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 29,
        chip: 0,
        offset: 156,
        x_tenth_mm: 1930,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 30,
        chip: 0,
        offset: 174,
        x_tenth_mm: 2120,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 31,
        chip: 0,
        offset: 192,
        x_tenth_mm: 2311,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 32,
        chip: 1,
        offset: 12,
        x_tenth_mm: 2501,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 33,
        chip: 1,
        offset: 30,
        x_tenth_mm: 2692,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 34,
        chip: 1,
        offset: 48,
        x_tenth_mm: 2882,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 35,
        chip: 1,
        offset: 66,
        x_tenth_mm: 2977,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 36,
        chip: 1,
        offset: 84,
        x_tenth_mm: 3358,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 37,
        chip: 1,
        offset: 102,
        x_tenth_mm: 3549,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 38,
        chip: 1,
        offset: 120,
        x_tenth_mm: 3739,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 39,
        chip: 1,
        offset: 138,
        x_tenth_mm: 4025,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 40,
        chip: 1,
        offset: 156,
        x_tenth_mm: 4216,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 41,
        chip: 1,
        offset: 174,
        x_tenth_mm: 4406,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 42,
        chip: 1,
        offset: 192,
        x_tenth_mm: 4597,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 43,
        chip: 0,
        offset: 9,
        x_tenth_mm: 453,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 44,
        chip: 0,
        offset: 27,
        x_tenth_mm: 691,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 45,
        chip: 0,
        offset: 45,
        x_tenth_mm: 882,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 46,
        chip: 0,
        offset: 63,
        x_tenth_mm: 1072,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 47,
        chip: 0,
        offset: 81,
        x_tenth_mm: 1263,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 48,
        chip: 0,
        offset: 99,
        x_tenth_mm: 1453,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 49,
        chip: 0,
        offset: 117,
        x_tenth_mm: 1644,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 50,
        chip: 0,
        offset: 135,
        x_tenth_mm: 1834,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 51,
        chip: 0,
        offset: 153,
        x_tenth_mm: 2025,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 52,
        chip: 0,
        offset: 171,
        x_tenth_mm: 2215,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 53,
        chip: 0,
        offset: 189,
        x_tenth_mm: 2406,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 54,
        chip: 1,
        offset: 9,
        x_tenth_mm: 2596,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 55,
        chip: 1,
        offset: 27,
        x_tenth_mm: 2787,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 56,
        chip: 1,
        offset: 63,
        x_tenth_mm: 3025,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 57,
        chip: 1,
        offset: 81,
        x_tenth_mm: 3358,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 58,
        chip: 1,
        offset: 99,
        x_tenth_mm: 3549,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 59,
        chip: 1,
        offset: 117,
        x_tenth_mm: 3739,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 60,
        chip: 1,
        offset: 135,
        x_tenth_mm: 4025,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 61,
        chip: 1,
        offset: 153,
        x_tenth_mm: 4216,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 62,
        chip: 1,
        offset: 171,
        x_tenth_mm: 4406,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 63,
        chip: 1,
        offset: 189,
        x_tenth_mm: 4597,
        y_tenth_mm: 1014,
    },
    LedChannel {
        scancode: 64,
        chip: 0,
        offset: 6,
        x_tenth_mm: 477,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 65,
        chip: 0,
        offset: 42,
        x_tenth_mm: 739,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 66,
        chip: 0,
        offset: 60,
        x_tenth_mm: 929,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 67,
        chip: 0,
        offset: 78,
        x_tenth_mm: 1120,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 68,
        chip: 0,
        offset: 96,
        x_tenth_mm: 1311,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 69,
        chip: 0,
        offset: 114,
        x_tenth_mm: 1501,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 70,
        chip: 0,
        offset: 132,
        x_tenth_mm: 1692,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 71,
        chip: 0,
        offset: 150,
        x_tenth_mm: 1882,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 72,
        chip: 0,
        offset: 168,
        x_tenth_mm: 2072,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 73,
        chip: 0,
        offset: 186,
        x_tenth_mm: 2263,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 74,
        chip: 1,
        offset: 6,
        x_tenth_mm: 2453,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 75,
        chip: 1,
        offset: 24,
        x_tenth_mm: 2644,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 76,
        chip: 1,
        offset: 42,
        x_tenth_mm: 2834,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 77,
        chip: 1,
        offset: 60,
        x_tenth_mm: 2954,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 78,
        chip: 1,
        offset: 132,
        x_tenth_mm: 4025,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 79,
        chip: 1,
        offset: 150,
        x_tenth_mm: 4216,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 80,
        chip: 1,
        offset: 168,
        x_tenth_mm: 4406,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 81,
        chip: 0,
        offset: 3,
        x_tenth_mm: 525,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 82,
        chip: 0,
        offset: 21,
        x_tenth_mm: 620,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 83,
        chip: 0,
        offset: 39,
        x_tenth_mm: 834,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 84,
        chip: 0,
        offset: 57,
        x_tenth_mm: 1025,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 85,
        chip: 0,
        offset: 75,
        x_tenth_mm: 1215,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 86,
        chip: 0,
        offset: 93,
        x_tenth_mm: 1406,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 87,
        chip: 0,
        offset: 111,
        x_tenth_mm: 1596,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 88,
        chip: 0,
        offset: 129,
        x_tenth_mm: 1787,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 89,
        chip: 0,
        offset: 147,
        x_tenth_mm: 1977,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 90,
        chip: 0,
        offset: 165,
        x_tenth_mm: 2168,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 91,
        chip: 0,
        offset: 183,
        x_tenth_mm: 2358,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 92,
        chip: 1,
        offset: 3,
        x_tenth_mm: 2549,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 93,
        chip: 1,
        offset: 39,
        x_tenth_mm: 2739,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 94,
        chip: 1,
        offset: 57,
        x_tenth_mm: 2906,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 95,
        chip: 1,
        offset: 93,
        x_tenth_mm: 3549,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 96,
        chip: 1,
        offset: 129,
        x_tenth_mm: 4025,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 97,
        chip: 1,
        offset: 147,
        x_tenth_mm: 4216,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 98,
        chip: 1,
        offset: 165,
        x_tenth_mm: 4406,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 99,
        chip: 1,
        offset: 183,
        x_tenth_mm: 4597,
        y_tenth_mm: 1395,
    },
    LedChannel {
        scancode: 100,
        chip: 0,
        offset: 0,
        x_tenth_mm: 429,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 101,
        chip: 0,
        offset: 18,
        x_tenth_mm: 668,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 102,
        chip: 0,
        offset: 36,
        x_tenth_mm: 906,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 103,
        chip: 0,
        offset: 54,
        x_tenth_mm: 1144,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 104,
        chip: 0,
        offset: 108,
        x_tenth_mm: 1620,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 105,
        chip: 0,
        offset: 126,
        x_tenth_mm: 1834,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 106,
        chip: 0,
        offset: 162,
        x_tenth_mm: 2096,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 107,
        chip: 0,
        offset: 180,
        x_tenth_mm: 2334,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 108,
        chip: 1,
        offset: 0,
        x_tenth_mm: 2572,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 109,
        chip: 1,
        offset: 36,
        x_tenth_mm: 2811,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 110,
        chip: 1,
        offset: 54,
        x_tenth_mm: 3049,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 111,
        chip: 1,
        offset: 72,
        x_tenth_mm: 3358,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 112,
        chip: 1,
        offset: 90,
        x_tenth_mm: 3549,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 113,
        chip: 1,
        offset: 108,
        x_tenth_mm: 3739,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 114,
        chip: 1,
        offset: 126,
        x_tenth_mm: 4120,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 115,
        chip: 1,
        offset: 162,
        x_tenth_mm: 4406,
        y_tenth_mm: 1490,
    },
];

/// TKL IS31FL3743B per-key LED table (`S1..S94`), verified from `KeystoneTKL/keystoneTKL.xml` + PCB.
pub const TKL_LEDS: &[LedChannel] = &[
    LedChannel {
        scancode: 1,
        chip: 0,
        offset: 15,
        x_tenth_mm: 406,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 2,
        chip: 0,
        offset: 69,
        x_tenth_mm: 787,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 3,
        chip: 0,
        offset: 87,
        x_tenth_mm: 977,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 4,
        chip: 0,
        offset: 105,
        x_tenth_mm: 1168,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 5,
        chip: 0,
        offset: 123,
        x_tenth_mm: 1358,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 6,
        chip: 0,
        offset: 141,
        x_tenth_mm: 1644,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 7,
        chip: 0,
        offset: 159,
        x_tenth_mm: 1834,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 8,
        chip: 0,
        offset: 177,
        x_tenth_mm: 2025,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 9,
        chip: 0,
        offset: 195,
        x_tenth_mm: 2215,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 10,
        chip: 1,
        offset: 15,
        x_tenth_mm: 2501,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 11,
        chip: 1,
        offset: 33,
        x_tenth_mm: 2692,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 12,
        chip: 1,
        offset: 51,
        x_tenth_mm: 2882,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 13,
        chip: 1,
        offset: 69,
        x_tenth_mm: 3073,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 14,
        chip: 1,
        offset: 87,
        x_tenth_mm: 3358,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 15,
        chip: 1,
        offset: 105,
        x_tenth_mm: 3549,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 16,
        chip: 1,
        offset: 123,
        x_tenth_mm: 3739,
        y_tenth_mm: 442,
    },
    LedChannel {
        scancode: 17,
        chip: 0,
        offset: 12,
        x_tenth_mm: 406,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 18,
        chip: 0,
        offset: 30,
        x_tenth_mm: 596,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 19,
        chip: 0,
        offset: 48,
        x_tenth_mm: 787,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 20,
        chip: 0,
        offset: 66,
        x_tenth_mm: 977,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 21,
        chip: 0,
        offset: 84,
        x_tenth_mm: 1168,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 22,
        chip: 0,
        offset: 102,
        x_tenth_mm: 1358,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 23,
        chip: 0,
        offset: 120,
        x_tenth_mm: 1549,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 24,
        chip: 0,
        offset: 138,
        x_tenth_mm: 1739,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 25,
        chip: 0,
        offset: 156,
        x_tenth_mm: 1930,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 26,
        chip: 0,
        offset: 174,
        x_tenth_mm: 2120,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 27,
        chip: 0,
        offset: 192,
        x_tenth_mm: 2311,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 28,
        chip: 1,
        offset: 12,
        x_tenth_mm: 2501,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 29,
        chip: 1,
        offset: 30,
        x_tenth_mm: 2692,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 30,
        chip: 1,
        offset: 48,
        x_tenth_mm: 2882,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 31,
        chip: 1,
        offset: 66,
        x_tenth_mm: 2977,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 32,
        chip: 1,
        offset: 84,
        x_tenth_mm: 3358,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 33,
        chip: 1,
        offset: 102,
        x_tenth_mm: 3549,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 34,
        chip: 1,
        offset: 120,
        x_tenth_mm: 3739,
        y_tenth_mm: 728,
    },
    LedChannel {
        scancode: 35,
        chip: 0,
        offset: 9,
        x_tenth_mm: 453,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 36,
        chip: 0,
        offset: 27,
        x_tenth_mm: 691,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 37,
        chip: 0,
        offset: 45,
        x_tenth_mm: 882,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 38,
        chip: 0,
        offset: 63,
        x_tenth_mm: 1072,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 39,
        chip: 0,
        offset: 81,
        x_tenth_mm: 1263,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 40,
        chip: 0,
        offset: 99,
        x_tenth_mm: 1453,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 41,
        chip: 0,
        offset: 117,
        x_tenth_mm: 1644,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 42,
        chip: 0,
        offset: 135,
        x_tenth_mm: 1834,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 43,
        chip: 0,
        offset: 153,
        x_tenth_mm: 2025,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 44,
        chip: 0,
        offset: 171,
        x_tenth_mm: 2215,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 45,
        chip: 0,
        offset: 189,
        x_tenth_mm: 2406,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 46,
        chip: 1,
        offset: 9,
        x_tenth_mm: 2596,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 47,
        chip: 1,
        offset: 27,
        x_tenth_mm: 2787,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 48,
        chip: 1,
        offset: 63,
        x_tenth_mm: 3025,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 49,
        chip: 1,
        offset: 81,
        x_tenth_mm: 3358,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 50,
        chip: 1,
        offset: 99,
        x_tenth_mm: 3549,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 51,
        chip: 1,
        offset: 117,
        x_tenth_mm: 3739,
        y_tenth_mm: 919,
    },
    LedChannel {
        scancode: 52,
        chip: 0,
        offset: 6,
        x_tenth_mm: 477,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 53,
        chip: 0,
        offset: 42,
        x_tenth_mm: 739,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 54,
        chip: 0,
        offset: 60,
        x_tenth_mm: 929,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 55,
        chip: 0,
        offset: 78,
        x_tenth_mm: 1120,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 56,
        chip: 0,
        offset: 96,
        x_tenth_mm: 1311,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 57,
        chip: 0,
        offset: 114,
        x_tenth_mm: 1501,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 58,
        chip: 0,
        offset: 132,
        x_tenth_mm: 1692,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 59,
        chip: 0,
        offset: 150,
        x_tenth_mm: 1882,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 60,
        chip: 0,
        offset: 168,
        x_tenth_mm: 2072,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 61,
        chip: 0,
        offset: 186,
        x_tenth_mm: 2263,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 62,
        chip: 1,
        offset: 6,
        x_tenth_mm: 2453,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 63,
        chip: 1,
        offset: 24,
        x_tenth_mm: 2644,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 64,
        chip: 1,
        offset: 42,
        x_tenth_mm: 2834,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 65,
        chip: 1,
        offset: 60,
        x_tenth_mm: 2954,
        y_tenth_mm: 1109,
    },
    LedChannel {
        scancode: 66,
        chip: 0,
        offset: 3,
        x_tenth_mm: 525,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 67,
        chip: 0,
        offset: 21,
        x_tenth_mm: 620,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 68,
        chip: 0,
        offset: 39,
        x_tenth_mm: 834,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 69,
        chip: 0,
        offset: 57,
        x_tenth_mm: 1025,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 70,
        chip: 0,
        offset: 75,
        x_tenth_mm: 1215,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 71,
        chip: 0,
        offset: 93,
        x_tenth_mm: 1406,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 72,
        chip: 0,
        offset: 111,
        x_tenth_mm: 1596,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 73,
        chip: 0,
        offset: 129,
        x_tenth_mm: 1787,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 74,
        chip: 0,
        offset: 147,
        x_tenth_mm: 1977,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 75,
        chip: 0,
        offset: 165,
        x_tenth_mm: 2168,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 76,
        chip: 0,
        offset: 183,
        x_tenth_mm: 2358,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 77,
        chip: 1,
        offset: 3,
        x_tenth_mm: 2549,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 78,
        chip: 1,
        offset: 39,
        x_tenth_mm: 2739,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 79,
        chip: 1,
        offset: 57,
        x_tenth_mm: 2906,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 80,
        chip: 1,
        offset: 93,
        x_tenth_mm: 3549,
        y_tenth_mm: 1300,
    },
    LedChannel {
        scancode: 81,
        chip: 0,
        offset: 0,
        x_tenth_mm: 429,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 82,
        chip: 0,
        offset: 18,
        x_tenth_mm: 668,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 83,
        chip: 0,
        offset: 36,
        x_tenth_mm: 906,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 84,
        chip: 0,
        offset: 54,
        x_tenth_mm: 1144,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 85,
        chip: 0,
        offset: 108,
        x_tenth_mm: 1620,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 86,
        chip: 0,
        offset: 126,
        x_tenth_mm: 1834,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 87,
        chip: 0,
        offset: 162,
        x_tenth_mm: 2096,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 88,
        chip: 0,
        offset: 180,
        x_tenth_mm: 2334,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 89,
        chip: 1,
        offset: 0,
        x_tenth_mm: 2572,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 90,
        chip: 1,
        offset: 36,
        x_tenth_mm: 2811,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 91,
        chip: 1,
        offset: 54,
        x_tenth_mm: 3049,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 92,
        chip: 1,
        offset: 72,
        x_tenth_mm: 3358,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 93,
        chip: 1,
        offset: 90,
        x_tenth_mm: 3549,
        y_tenth_mm: 1490,
    },
    LedChannel {
        scancode: 94,
        chip: 1,
        offset: 108,
        x_tenth_mm: 3739,
        y_tenth_mm: 1490,
    },
];

/// Lookup LED channel by 1-based scancode for the given variant.
pub fn led_for_scancode(variant: KeystoneVariant, scancode: u8) -> Option<&'static LedChannel> {
    let table = match variant {
        KeystoneVariant::Fullsize => FULLSIZE_LEDS,
        KeystoneVariant::Tkl => TKL_LEDS,
    };
    if scancode == 0 || usize::from(scancode) > table.len() {
        return None;
    }
    let entry = &table[usize::from(scancode - 1)];
    if entry.scancode == scancode {
        Some(entry)
    } else {
        table.iter().find(|e| e.scancode == scancode)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straps_decode_ansi_iso_jis() {
        assert_eq!(
            PhysicalLayout::from_straps(false, false),
            PhysicalLayout::Ansi
        );
        assert_eq!(
            PhysicalLayout::from_straps(false, true),
            PhysicalLayout::Iso
        );
        assert_eq!(
            PhysicalLayout::from_straps(true, false),
            PhysicalLayout::Jis
        );
        assert_eq!(
            PhysicalLayout::from_straps(true, true),
            PhysicalLayout::Unknown
        );
    }

    #[test]
    fn led_tables_are_complete_unique_and_avoid_indicators() {
        for (variant, table) in [
            (KeystoneVariant::Fullsize, FULLSIZE_LEDS),
            (KeystoneVariant::Tkl, TKL_LEDS),
        ] {
            assert_eq!(table.len(), variant.max_scancode() as usize);
            for (idx, entry) in table.iter().enumerate() {
                assert_eq!(entry.scancode as usize, idx + 1);
                assert!(entry.chip < 2);
                assert!(entry.offset + 2 < 198);
                assert_ne!((entry.chip, entry.offset), INDICATOR_TOP_LED2);
                assert_ne!((entry.chip, entry.offset), INDICATOR_BOTTOM_LED3);
                assert_eq!(led_for_scancode(variant, entry.scancode), Some(entry));
            }
        }
    }

    #[test]
    fn write_rgb_uses_hardware_bgr_channel_order() {
        let mut chips = [[0u8; 198]; 2];
        let esc = led_for_scancode(KeystoneVariant::Fullsize, 1).unwrap();
        esc.write_rgb(&mut chips, 0x11, 0x22, 0x33);
        assert_eq!(chips[0][15], 0x33); // Blue
        assert_eq!(chips[0][16], 0x22); // Green
        assert_eq!(chips[0][17], 0x11); // Red
    }
}
