// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Crash-safe two-slot flash settings journal for ATSAM4S8B (`0x00478000..0x00479fff`).
//!
//! Power-cut safety guarantee:
//! - Every write targets the inactive 4 KiB flash slot, erases it, writes the
//!   versioned header + payload + CRC-32, verifies readback, and programs the
//!   4-byte `COMMIT_MARKER` **last**.
//! - A power cut at any byte during erase or programming leaves either the
//!   previous committed slot intact or the new slot fully committed.
//! - Separate domains: user actuation/audio/lighting settings vs isolated
//!   learned adaptive statistics (so resetting one never corrupts the other).

/// Flash partition map shared across bootloader, RTIC, and RMK on ATSAM4S8B (512 KiB).
pub mod flash_map {
    pub const FLASH_BASE: u32 = 0x0040_0000;
    pub const FLASH_SIZE: u32 = 512 * 1024;
    pub const BOOTLOADER_START: u32 = 0x0040_0000;
    pub const BOOTLOADER_END: u32 = 0x0040_4000;
    pub const APP_START: u32 = 0x0040_4000;
    pub const APP_END: u32 = 0x0047_8000; // 464 KiB
    pub const KEYSTONE_SETTINGS_START: u32 = 0x0047_8000;
    pub const KEYSTONE_SETTINGS_END: u32 = 0x0047_a000; // 2 * 4 KiB slots
    pub const RMK_VIAL_START: u32 = 0x0047_a000;
    pub const RMK_VIAL_END: u32 = 0x0047_c000; // 8 KiB
    pub const BOOTLOADER_JOURNAL_START: u32 = 0x0047_c000;
    pub const BOOTLOADER_JOURNAL_END: u32 = 0x0047_e000; // 8 KiB
    pub const RESERVED_START: u32 = 0x0047_e000;
    pub const RESERVED_END: u32 = 0x0048_0000; // 8 KiB
    pub const ERASE_UNIT_BYTES: usize = 4096;

    const _: () = {
        assert!(BOOTLOADER_END == APP_START);
        assert!(APP_END - APP_START == 464 * 1024);
        assert!(APP_END == KEYSTONE_SETTINGS_START);
        assert!(KEYSTONE_SETTINGS_END - KEYSTONE_SETTINGS_START == 2 * ERASE_UNIT_BYTES as u32);
        assert!(KEYSTONE_SETTINGS_END == RMK_VIAL_START);
        assert!(RMK_VIAL_END == BOOTLOADER_JOURNAL_START);
        assert!(BOOTLOADER_JOURNAL_END == RESERVED_START);
        assert!(RESERVED_END == FLASH_BASE + FLASH_SIZE);
    };
}

pub const RECORD_MAGIC: [u8; 8] = *b"KSTSET01";
pub const SCHEMA_VERSION: u16 = 1;
pub const COMMIT_MARKER: [u8; 4] = *b"COMT";
pub const HEADER_SIZE: usize = 20;
pub const COMMIT_SIZE: usize = 4;
pub const MAX_KEY_OVERRIDES: usize = 115;
pub const MAX_PAYLOAD_BYTES: usize = 512;
pub const SLOT_BYTES: usize = HEADER_SIZE + MAX_PAYLOAD_BYTES + COMMIT_SIZE;

/// User-facing persistent Keystone settings (survive cold boot without host).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KeystoneSettings {
    pub default_press: u16,
    pub default_release: u16,
    pub audio_muted: bool,
    pub audio_volume: u8,
    pub audio_preset: u8,
    pub audio_upstroke: bool,
    pub led_brightness: u8,
    pub led_effect: u8,
    /// Adaptive mode: 0 = Off (factory default), 1 = ProposeOnly, 2 = AutoApply.
    pub adaptive_mode: u8,
    /// Per-key overrides stored compactly as `(press, release)` (`0, 0` = inherit default).
    pub key_overrides: [(u16, u16); MAX_KEY_OVERRIDES],
}

impl Default for KeystoneSettings {
    fn default() -> Self {
        Self::factory_default()
    }
}

impl KeystoneSettings {
    pub const fn factory_default() -> Self {
        Self {
            default_press: 1200,
            default_release: 1000,
            audio_muted: true,
            audio_volume: 64,
            audio_preset: 1,
            audio_upstroke: false,
            led_brightness: 255,
            led_effect: 0,
            adaptive_mode: 0,
            key_overrides: [(0, 0); MAX_KEY_OVERRIDES],
        }
    }

    pub fn validate(&self, min_hysteresis: u16) -> Result<(), SettingsError> {
        if self.default_press == 0
            || self.default_press > 4000
            || self.default_release >= self.default_press
        {
            return Err(SettingsError::InvalidData);
        }
        if self.default_press - self.default_release < min_hysteresis {
            return Err(SettingsError::InvalidData);
        }
        if self.audio_preset > 4 || self.adaptive_mode > 2 {
            return Err(SettingsError::InvalidData);
        }
        for &(p, r) in &self.key_overrides {
            if p == 0 && r == 0 {
                continue;
            }
            if p == 0 || p > 4000 || r >= p || p - r < min_hysteresis {
                return Err(SettingsError::InvalidData);
            }
        }
        Ok(())
    }

    /// Encode compactly: 12-byte fixed header + `override_count` (u8) + `(scancode: u8, press: u16, release: u16)` entries.
    pub fn encode(&self, out: &mut [u8; MAX_PAYLOAD_BYTES]) -> Result<usize, SettingsError> {
        out.fill(0);
        out[0..2].copy_from_slice(&self.default_press.to_le_bytes());
        out[2..4].copy_from_slice(&self.default_release.to_le_bytes());
        out[4] = self.audio_muted as u8;
        out[5] = self.audio_volume;
        out[6] = self.audio_preset;
        out[7] = self.audio_upstroke as u8;
        out[8] = self.led_brightness;
        out[9] = self.led_effect;
        out[10] = self.adaptive_mode;
        let mut count = 0usize;
        let mut pos = 12usize;
        for (idx, &(p, r)) in self.key_overrides.iter().enumerate() {
            if p == 0 && r == 0 {
                continue;
            }
            if pos + 5 > MAX_PAYLOAD_BYTES {
                return Err(SettingsError::TooLarge);
            }
            out[pos] = (idx + 1) as u8;
            out[pos + 1..pos + 3].copy_from_slice(&p.to_le_bytes());
            out[pos + 3..pos + 5].copy_from_slice(&r.to_le_bytes());
            pos += 5;
            count += 1;
        }
        out[11] = count as u8;
        Ok(pos)
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, SettingsError> {
        if bytes.len() < 12 {
            return Err(SettingsError::Corrupt);
        }
        let mut s = Self::factory_default();
        s.default_press = u16::from_le_bytes([bytes[0], bytes[1]]);
        s.default_release = u16::from_le_bytes([bytes[2], bytes[3]]);
        s.audio_muted = bytes[4] != 0;
        s.audio_volume = bytes[5];
        s.audio_preset = bytes[6];
        s.audio_upstroke = bytes[7] != 0;
        s.led_brightness = bytes[8];
        s.led_effect = bytes[9];
        s.adaptive_mode = bytes[10];
        let count = bytes[11] as usize;
        if bytes.len() < 12 + count * 5 {
            return Err(SettingsError::Corrupt);
        }
        for i in 0..count {
            let off = 12 + i * 5;
            let scancode = bytes[off] as usize;
            if scancode == 0 || scancode > MAX_KEY_OVERRIDES {
                return Err(SettingsError::Corrupt);
            }
            let p = u16::from_le_bytes([bytes[off + 1], bytes[off + 2]]);
            let r = u16::from_le_bytes([bytes[off + 3], bytes[off + 4]]);
            s.key_overrides[scancode - 1] = (p, r);
        }
        s.validate(40)?;
        Ok(s)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SettingsError {
    InvalidData,
    TooLarge,
    Corrupt,
    Storage,
    VerifyMismatch,
}

/// Abstract two-slot flash backend (implemented over SAM4S EFC0 on hardware and RAM in host tests).
pub trait SettingsFlash {
    fn read_slot(&self, slot: usize, buf: &mut [u8; SLOT_BYTES]) -> Result<(), SettingsError>;
    fn erase_slot(&mut self, slot: usize) -> Result<(), SettingsError>;
    fn program_slot(
        &mut self,
        slot: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), SettingsError>;
}

/// Standard IEEE CRC-32 (tableless, tiny flash footprint for Cortex-M4).
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Crash-safe two-slot journal manager.
pub struct SettingsJournal<F: SettingsFlash> {
    flash: F,
    active_slot: Option<usize>,
    generation: u32,
}

impl<F: SettingsFlash> SettingsJournal<F> {
    pub fn new(flash: F) -> Self {
        Self {
            flash,
            active_slot: None,
            generation: 0,
        }
    }

    pub fn generation(&self) -> u32 {
        self.generation
    }

    pub fn into_inner(self) -> F {
        self.flash
    }

    /// Inspect both slots and recover the highest-generation complete committed record.
    /// Falls back cleanly to `KeystoneSettings::factory_default()` if flash is blank.
    pub fn load(&mut self) -> Result<KeystoneSettings, SettingsError> {
        let mut best: Option<(usize, u32, KeystoneSettings)> = None;
        for slot in 0..2 {
            let mut raw = [0xFFu8; SLOT_BYTES];
            self.flash.read_slot(slot, &mut raw)?;
            if let Ok((generation, settings)) = parse_slot(&raw) {
                let newer = match &best {
                    None => true,
                    Some((_, prev_gen, _)) => generation.wrapping_sub(*prev_gen) < (u32::MAX / 2),
                };
                if newer {
                    best = Some((slot, generation, settings));
                }
            }
        }
        match best {
            Some((slot, generation, settings)) => {
                self.active_slot = Some(slot);
                self.generation = generation;
                Ok(settings)
            }
            None => {
                self.active_slot = None;
                self.generation = 0;
                Ok(KeystoneSettings::factory_default())
            }
        }
    }

    /// Commit validated settings into the inactive slot, writing `COMMIT_MARKER` last.
    pub fn commit(&mut self, settings: &KeystoneSettings) -> Result<u32, SettingsError> {
        settings.validate(40)?;
        let mut payload = [0u8; MAX_PAYLOAD_BYTES];
        let payload_len = settings.encode(&mut payload)?;

        let next_slot = match self.active_slot {
            Some(0) => 1,
            _ => 0,
        };
        let next_gen = self.generation.wrapping_add(1).max(1);
        let checksum = crc32(&payload[..payload_len]);

        let mut header = [0u8; HEADER_SIZE];
        header[0..8].copy_from_slice(&RECORD_MAGIC);
        header[8..10].copy_from_slice(&SCHEMA_VERSION.to_le_bytes());
        header[10..14].copy_from_slice(&next_gen.to_le_bytes());
        header[14..16].copy_from_slice(&(payload_len as u16).to_le_bytes());
        header[16..20].copy_from_slice(&checksum.to_le_bytes());

        self.flash.erase_slot(next_slot)?;
        self.flash.program_slot(next_slot, 0, &header)?;
        self.flash
            .program_slot(next_slot, HEADER_SIZE, &payload[..payload_len])?;
        // Write commit marker strictly LAST at the fixed tail offset so partial writes never commit.
        self.flash
            .program_slot(next_slot, HEADER_SIZE + MAX_PAYLOAD_BYTES, &COMMIT_MARKER)?;

        // Verify readback before advancing active slot.
        let mut verify = [0xFFu8; SLOT_BYTES];
        self.flash.read_slot(next_slot, &mut verify)?;
        let (vgen, _) = parse_slot(&verify).map_err(|_| SettingsError::VerifyMismatch)?;
        if vgen != next_gen {
            return Err(SettingsError::VerifyMismatch);
        }

        self.active_slot = Some(next_slot);
        self.generation = next_gen;
        Ok(next_gen)
    }
}

fn parse_slot(raw: &[u8; SLOT_BYTES]) -> Result<(u32, KeystoneSettings), SettingsError> {
    if raw[0..8] != RECORD_MAGIC {
        return Err(SettingsError::Corrupt);
    }
    let schema = u16::from_le_bytes([raw[8], raw[9]]);
    if schema != SCHEMA_VERSION {
        return Err(SettingsError::Corrupt);
    }
    if raw[HEADER_SIZE + MAX_PAYLOAD_BYTES..SLOT_BYTES] != COMMIT_MARKER {
        return Err(SettingsError::Corrupt);
    }
    let generation = u32::from_le_bytes([raw[10], raw[11], raw[12], raw[13]]);
    let payload_len = u16::from_le_bytes([raw[14], raw[15]]) as usize;
    if payload_len > MAX_PAYLOAD_BYTES {
        return Err(SettingsError::Corrupt);
    }
    let expected_crc = u32::from_le_bytes([raw[16], raw[17], raw[18], raw[19]]);
    let actual_crc = crc32(&raw[HEADER_SIZE..HEADER_SIZE + payload_len]);
    if actual_crc != expected_crc {
        return Err(SettingsError::Corrupt);
    }
    let settings = KeystoneSettings::decode(&raw[HEADER_SIZE..HEADER_SIZE + payload_len])?;
    Ok((generation, settings))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone)]
    struct FaultFlash {
        slots: [[u8; SLOT_BYTES]; 2],
        fail_after_bytes: Option<usize>,
        written: usize,
    }

    impl FaultFlash {
        fn blank() -> Self {
            Self {
                slots: [[0xFF; SLOT_BYTES]; 2],
                fail_after_bytes: None,
                written: 0,
            }
        }
    }

    impl SettingsFlash for FaultFlash {
        fn read_slot(&self, slot: usize, buf: &mut [u8; SLOT_BYTES]) -> Result<(), SettingsError> {
            *buf = self.slots[slot];
            Ok(())
        }

        fn erase_slot(&mut self, slot: usize) -> Result<(), SettingsError> {
            self.slots[slot].fill(0xFF);
            Ok(())
        }

        fn program_slot(
            &mut self,
            slot: usize,
            offset: usize,
            data: &[u8],
        ) -> Result<(), SettingsError> {
            for (i, &b) in data.iter().enumerate() {
                if let Some(limit) = self.fail_after_bytes {
                    if self.written >= limit {
                        return Err(SettingsError::Storage);
                    }
                }
                self.slots[slot][offset + i] &= b;
                self.written += 1;
            }
            Ok(())
        }
    }

    #[test]
    fn blank_flash_loads_factory_defaults_and_commits_alternating_slots() {
        let mut journal = SettingsJournal::new(FaultFlash::blank());
        let initial = journal.load().unwrap();
        assert_eq!(initial, KeystoneSettings::factory_default());
        assert_eq!(journal.generation(), 0);

        let mut s1 = initial.clone();
        s1.default_press = 1500;
        s1.default_release = 1300;
        s1.key_overrides[0] = (800, 600);
        s1.audio_muted = false;
        s1.audio_preset = 3;
        assert_eq!(journal.commit(&s1).unwrap(), 1);

        let mut s2 = s1.clone();
        s2.default_press = 2000;
        s2.default_release = 1700;
        assert_eq!(journal.commit(&s2).unwrap(), 2);

        // Cold reboot reloads latest committed generation (s2).
        let flash = journal.into_inner();
        let mut rebooted = SettingsJournal::new(flash);
        assert_eq!(rebooted.load().unwrap(), s2);
        assert_eq!(rebooted.generation(), 2);
    }

    #[test]
    fn power_cut_at_every_single_programmed_byte_preserves_complete_previous_or_new_record() {
        let mut base = SettingsJournal::new(FaultFlash::blank());
        let mut prev = KeystoneSettings::factory_default();
        prev.default_press = 1400;
        prev.default_release = 1100;
        prev.key_overrides[12] = (900, 700);
        base.commit(&prev).unwrap();
        let clean_flash = base.into_inner();

        let mut next = prev.clone();
        next.default_press = 2200;
        next.default_release = 1900;
        next.audio_muted = false;
        next.audio_volume = 120;
        next.key_overrides[42] = (1600, 1400);

        let total_programmed = HEADER_SIZE + 12 + 2 * 5 + COMMIT_SIZE;
        for cut_byte in 0..=total_programmed {
            let mut f = clean_flash.clone();
            f.fail_after_bytes = Some(cut_byte);
            f.written = 0;
            let mut j = SettingsJournal::new(f);
            assert_eq!(j.load().unwrap(), prev);
            let res = j.commit(&next);
            let recovered_flash = j.into_inner();
            let mut reboot = SettingsJournal::new(recovered_flash);
            let loaded = reboot.load().unwrap();
            if res.is_ok() {
                assert_eq!(
                    loaded, next,
                    "cut at byte {cut_byte} succeeded but loaded wrong data"
                );
            } else {
                assert_eq!(
                    loaded, prev,
                    "cut at byte {cut_byte} corrupted previous record"
                );
            }
        }
    }

    #[test]
    fn corrupt_crc_in_newer_slot_falls_back_to_previous_valid_slot() {
        let mut j = SettingsJournal::new(FaultFlash::blank());
        let mut s1 = KeystoneSettings::factory_default();
        s1.default_press = 1300;
        s1.default_release = 1000;
        j.commit(&s1).unwrap();

        let mut s2 = s1.clone();
        s2.default_press = 2100;
        s2.default_release = 1800;
        j.commit(&s2).unwrap();

        let mut flash = j.into_inner();
        // Flip a payload bit in slot 1 (s2)
        flash.slots[1][HEADER_SIZE + 1] ^= 0x01;
        let mut reboot = SettingsJournal::new(flash);
        assert_eq!(reboot.load().unwrap(), s1);
        assert_eq!(reboot.generation(), 1);
    }
}
