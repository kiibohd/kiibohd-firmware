// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Firmware-side HID-IO command handler (`0x0060..0x0065`) matching the
//! `hid-io-protocol::keystone` wire contract and golden vectors.

use crate::board_map::{KeystoneVariant, PhysicalLayout};
use crate::settings::{KeystoneSettings, SettingsError, SettingsFlash, SettingsJournal};
use heapless::Vec;

pub const PROTOCOL_VERSION: u8 = 1;
pub const SCHEMA_VERSION: u8 = 1;
pub const MAX_SUBSCRIBED_KEYS: usize = 12;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RuntimeKind {
    Rtic = 1,
    Rmk = 2,
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Ok = 0x00,
    UnsupportedVersion = 0x01,
    InvalidParameter = 0x02,
    OutOfRange = 0x03,
    InsufficientHysteresis = 0x04,
    NotSupported = 0x05,
    Busy = 0x06,
    StorageError = 0x07,
    InvalidSession = 0x08,
}

pub mod flags {
    pub const MANUAL_ACTUATION: u32 = 1 << 0;
    pub const DEPTH_CROSSINGS: u32 = 1 << 1;
    pub const PEAK_INTENT: u32 = 1 << 2;
    pub const TELEMETRY_STREAM: u32 = 1 << 3;
    pub const AUDIO_SOUNDS: u32 = 1 << 4;
    pub const ADAPTIVE_TYPING: u32 = 1 << 5;
    pub const RGB_MOVIES: u32 = 1 << 6;
    pub const SIGNED_DFU_HANDOFF: u32 = 1 << 7;
    pub const VIAL_DYNAMIC_KEYMAP: u32 = 1 << 8;
    pub const AUDIO_HOST_STREAM: u32 = 1 << 9;
}

/// `0x0065` Audio control and host-streamed PCM subcommands.
pub mod audio_subcmd {
    pub const GET_STATE: u8 = 0x01;
    pub const SET_CONFIG: u8 = 0x02;
    pub const PREVIEW: u8 = 0x03;
    pub const STREAM_START: u8 = 0x04;
    pub const STREAM_CHUNK: u8 = 0x05;
    pub const STREAM_STOP: u8 = 0x06;
    pub const STREAM_STATUS: u8 = 0x07;
}

pub const MAX_AUDIO_STREAM_CHUNK_BYTES: usize = 48;

/// Actions requested of the runtime (RTIC or RMK) by a processed HID-IO command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HostAction {
    None,
    ApplySettings,
    CommitSettings,
    PreviewAudio { preset: u8 },
    RecalibrateAll,
    RecalibrateKey { scancode: u16 },
    EnterDfu,
}

/// Shared stateful HID-IO responder for Keystone RTIC and RMK.
pub struct KeystoneHostState {
    pub variant: KeystoneVariant,
    pub layout: PhysicalLayout,
    pub runtime: RuntimeKind,
    pub audio_populated: bool,
    pub active: KeystoneSettings,
    pub staged: KeystoneSettings,
    pub generation: u32,
    pub telemetry_epoch: u16,
    pub telemetry_seq: u16,
    pub telemetry_drops: u16,
    pub need_snapshot: bool,
    pub subscribed: Vec<u16, MAX_SUBSCRIBED_KEYS>,
    pub mcu_temp_current: u16,
    pub mcu_temp_min: u16,
    pub mcu_temp_max: u16,
    pub unhealthy_keys: u16,
}

impl KeystoneHostState {
    pub fn new(
        variant: KeystoneVariant,
        layout: PhysicalLayout,
        runtime: RuntimeKind,
        audio_populated: bool,
        initial: KeystoneSettings,
        generation: u32,
    ) -> Self {
        Self {
            variant,
            layout,
            runtime,
            audio_populated,
            staged: initial.clone(),
            active: initial,
            generation,
            telemetry_epoch: 1,
            telemetry_seq: 0,
            telemetry_drops: 0,
            need_snapshot: false,
            subscribed: Vec::new(),
            mcu_temp_current: 0,
            mcu_temp_min: u16::MAX,
            mcu_temp_max: 0,
            unhealthy_keys: 0,
        }
    }

    pub fn feature_flags(&self) -> u32 {
        let mut f = flags::MANUAL_ACTUATION
            | flags::DEPTH_CROSSINGS
            | flags::PEAK_INTENT
            | flags::TELEMETRY_STREAM
            | flags::ADAPTIVE_TYPING
            | flags::RGB_MOVIES
            | flags::SIGNED_DFU_HANDOFF;
        if self.audio_populated {
            f |= flags::AUDIO_SOUNDS | flags::AUDIO_HOST_STREAM;
        }
        if self.runtime == RuntimeKind::Rmk {
            f |= flags::VIAL_DYNAMIC_KEYMAP;
        }
        f
    }

    /// Process an incoming HID-IO command (`cmd_id`, `payload`), writing the response into `reply`.
    pub fn handle<F: SettingsFlash>(
        &mut self,
        cmd_id: u16,
        payload: &[u8],
        reply: &mut [u8],
        journal: Option<&mut SettingsJournal<F>>,
    ) -> (usize, HostAction) {
        self.handle_with_audio(cmd_id, payload, reply, None, journal)
    }

    /// Process an incoming HID-IO command with direct access to the live `AudioEngine` so host
    /// applications can stream arbitrary PCM audio clips/events via `0x0065` (`StreamStart`/`Chunk`/`Stop`/`Status`).
    pub fn handle_with_audio<F: SettingsFlash>(
        &mut self,
        cmd_id: u16,
        payload: &[u8],
        reply: &mut [u8],
        audio: Option<&mut kiibohd_audio::AudioEngine>,
        journal: Option<&mut SettingsJournal<F>>,
    ) -> (usize, HostAction) {
        match cmd_id {
            0x0060 => self.handle_capabilities(payload, reply),
            0x0061 => self.handle_health(payload, reply),
            0x0062 => self.handle_settings(payload, reply, journal),
            0x0063 => self.handle_telemetry_ctrl(payload, reply),
            0x0065 => self.handle_audio(payload, reply, audio),
            0x0016 => {
                reply[0] = 0;
                reply[1] = 0;
                (2, HostAction::EnterDfu)
            }
            _ => {
                reply[0] = Status::NotSupported as u8;
                (1, HostAction::None)
            }
        }
    }

    fn handle_capabilities(&self, payload: &[u8], reply: &mut [u8]) -> (usize, HostAction) {
        if payload.is_empty() || payload[0] != PROTOCOL_VERSION {
            reply[0] = Status::UnsupportedVersion as u8;
            reply[1] = PROTOCOL_VERSION;
            return (2, HostAction::None);
        }
        reply[0] = Status::Ok as u8;
        reply[1] = PROTOCOL_VERSION;
        reply[2] = SCHEMA_VERSION;
        reply[3] = self.variant as u8;
        reply[4] = self.layout as u8;
        reply[5] = self.runtime as u8;
        reply[6..8].copy_from_slice(&1u16.to_le_bytes()); // switch_map_rev
        reply[8..10].copy_from_slice(&self.variant.max_scancode().to_le_bytes());
        reply[10..12].copy_from_slice(&4000u16.to_le_bytes());
        reply[12..14].copy_from_slice(&40u16.to_le_bytes());
        reply[14] = MAX_SUBSCRIBED_KEYS as u8;
        reply[15] = if self.audio_populated { 4 } else { 0 };
        reply[16..20].copy_from_slice(&self.feature_flags().to_le_bytes());
        reply[20..22].copy_from_slice(&self.variant.dfu_pid().to_le_bytes());
        reply[22..24].copy_from_slice(&0u16.to_le_bytes());
        (24, HostAction::None)
    }

    fn handle_health(&self, payload: &[u8], reply: &mut [u8]) -> (usize, HostAction) {
        if payload.len() < 2 || payload[0] != PROTOCOL_VERSION {
            reply[0] = Status::UnsupportedVersion as u8;
            return (1, HostAction::None);
        }
        match payload[1] {
            0x01 => {
                // Summary health read
                reply[0] = Status::Ok as u8;
                reply[1..3].copy_from_slice(&self.unhealthy_keys.to_le_bytes());
                reply[3..5].copy_from_slice(&self.mcu_temp_current.to_le_bytes());
                reply[5..7].copy_from_slice(&self.mcu_temp_min.to_le_bytes());
                reply[7..9].copy_from_slice(&self.mcu_temp_max.to_le_bytes());
                (9, HostAction::None)
            }
            0x02 => {
                // Recalibrate all
                reply[0] = Status::Ok as u8;
                (1, HostAction::RecalibrateAll)
            }
            0x03 if payload.len() >= 4 => {
                let sw = u16::from_le_bytes([payload[2], payload[3]]);
                if sw == 0 || sw > self.variant.max_scancode() {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                reply[0] = Status::Ok as u8;
                (1, HostAction::RecalibrateKey { scancode: sw })
            }
            _ => {
                reply[0] = Status::InvalidParameter as u8;
                (1, HostAction::None)
            }
        }
    }

    fn handle_settings<F: SettingsFlash>(
        &mut self,
        payload: &[u8],
        reply: &mut [u8],
        journal: Option<&mut SettingsJournal<F>>,
    ) -> (usize, HostAction) {
        if payload.len() < 2 {
            reply[0] = Status::InvalidParameter as u8;
            return (1, HostAction::None);
        }
        if payload[0] != PROTOCOL_VERSION {
            reply[0] = Status::UnsupportedVersion as u8;
            return (1, HostAction::None);
        }
        match payload[1] {
            0x01 => {
                // ReadActive
                reply[0] = Status::Ok as u8;
                reply[1..3].copy_from_slice(&self.active.default_press.to_le_bytes());
                reply[3..5].copy_from_slice(&self.active.default_release.to_le_bytes());
                reply[5] = self.active.audio_muted as u8;
                reply[6] = self.active.audio_volume;
                reply[7] = self.active.audio_preset;
                reply[8] = self.active.adaptive_mode;
                reply[9..13].copy_from_slice(&self.generation.to_le_bytes());
                (13, HostAction::None)
            }
            0x02 if payload.len() >= 6 => {
                // StageDefaultThresholds
                let press = u16::from_le_bytes([payload[2], payload[3]]);
                let release = u16::from_le_bytes([payload[4], payload[5]]);
                if let Err(st) = validate_pair(press, release) {
                    reply[0] = st as u8;
                    return (1, HostAction::None);
                }
                self.staged.default_press = press;
                self.staged.default_release = release;
                reply[0] = Status::Ok as u8;
                (1, HostAction::None)
            }
            0x03 if payload.len() >= 8 => {
                // StageKeyOverride(scancode: u16, press: u16, release: u16)
                let sw = u16::from_le_bytes([payload[2], payload[3]]);
                let press = u16::from_le_bytes([payload[4], payload[5]]);
                let release = u16::from_le_bytes([payload[6], payload[7]]);
                if sw == 0 || sw > self.variant.max_scancode() {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                if let Err(st) = validate_pair(press, release) {
                    reply[0] = st as u8;
                    return (1, HostAction::None);
                }
                self.staged.key_overrides[usize::from(sw - 1)] = (press, release);
                reply[0] = Status::Ok as u8;
                (1, HostAction::None)
            }
            0x04 if payload.len() >= 4 => {
                // ClearKeyOverride(scancode: u16)
                let sw = u16::from_le_bytes([payload[2], payload[3]]);
                if sw == 0 || sw > self.variant.max_scancode() {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                self.staged.key_overrides[usize::from(sw - 1)] = (0, 0);
                reply[0] = Status::Ok as u8;
                (1, HostAction::None)
            }
            0x05 if payload.len() >= 6 => {
                // StageAudioConfig(muted, volume, preset, upstroke)
                if payload[4] > 4 {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                self.staged.audio_muted = payload[2] != 0;
                self.staged.audio_volume = payload[3];
                self.staged.audio_preset = payload[4];
                self.staged.audio_upstroke = payload[5] != 0;
                reply[0] = Status::Ok as u8;
                (1, HostAction::None)
            }
            0x06 if payload.len() >= 3 => {
                // StageAdaptiveMode(mode: 0..=2)
                if payload[2] > 2 {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                self.staged.adaptive_mode = payload[2];
                reply[0] = Status::Ok as u8;
                (1, HostAction::None)
            }
            0x10 => {
                // Validate
                reply[0] = match self.staged.validate(40) {
                    Ok(()) => Status::Ok as u8,
                    Err(_) => Status::InvalidParameter as u8,
                };
                (1, HostAction::None)
            }
            0x11 => {
                // Apply (volatile, does not touch flash)
                if self.staged.validate(40).is_err() {
                    reply[0] = Status::InvalidParameter as u8;
                    return (1, HostAction::None);
                }
                self.active = self.staged.clone();
                reply[0] = Status::Ok as u8;
                (1, HostAction::ApplySettings)
            }
            0x12 => {
                // Commit (apply + write crash-safe journal slot)
                if self.staged.validate(40).is_err() {
                    reply[0] = Status::InvalidParameter as u8;
                    return (1, HostAction::None);
                }
                if let Some(j) = journal {
                    match j.commit(&self.staged) {
                        Ok(generation) => {
                            self.generation = generation;
                            self.active = self.staged.clone();
                            reply[0] = Status::Ok as u8;
                            reply[1..5].copy_from_slice(&generation.to_le_bytes());
                            (5, HostAction::ApplySettings)
                        }
                        Err(SettingsError::InvalidData) => {
                            reply[0] = Status::InvalidParameter as u8;
                            (1, HostAction::None)
                        }
                        Err(_) => {
                            reply[0] = Status::StorageError as u8;
                            (1, HostAction::None)
                        }
                    }
                } else {
                    self.generation = self.generation.wrapping_add(1).max(1);
                    self.active = self.staged.clone();
                    reply[0] = Status::Ok as u8;
                    reply[1..5].copy_from_slice(&self.generation.to_le_bytes());
                    (5, HostAction::CommitSettings)
                }
            }
            0x13 => {
                // Cancel
                self.staged = self.active.clone();
                reply[0] = Status::Ok as u8;
                (1, HostAction::None)
            }
            0x14 if payload.len() >= 3 => {
                // ResetScope (1=UserSettings, 2=AdaptiveStats, 3=Calibration, 4=All)
                match payload[2] {
                    1 | 4 => {
                        self.staged = KeystoneSettings::factory_default();
                        self.active = self.staged.clone();
                        reply[0] = Status::Ok as u8;
                        (1, HostAction::CommitSettings)
                    }
                    2 => {
                        self.staged.adaptive_mode = 0;
                        self.active.adaptive_mode = 0;
                        reply[0] = Status::Ok as u8;
                        (1, HostAction::ApplySettings)
                    }
                    3 => {
                        reply[0] = Status::Ok as u8;
                        (1, HostAction::RecalibrateAll)
                    }
                    _ => {
                        reply[0] = Status::InvalidParameter as u8;
                        (1, HostAction::None)
                    }
                }
            }
            _ => {
                reply[0] = Status::InvalidParameter as u8;
                (1, HostAction::None)
            }
        }
    }

    fn handle_telemetry_ctrl(&mut self, payload: &[u8], reply: &mut [u8]) -> (usize, HostAction) {
        if payload.len() < 2 || payload[0] != PROTOCOL_VERSION {
            reply[0] = Status::UnsupportedVersion as u8;
            return (1, HostAction::None);
        }
        let count = payload[1] as usize;
        if count > MAX_SUBSCRIBED_KEYS || payload.len() < 2 + count * 2 {
            reply[0] = Status::OutOfRange as u8;
            return (1, HostAction::None);
        }
        self.subscribed.clear();
        for i in 0..count {
            let sw = u16::from_le_bytes([payload[2 + i * 2], payload[3 + i * 2]]);
            if sw == 0 || sw > self.variant.max_scancode() {
                self.subscribed.clear();
                reply[0] = Status::OutOfRange as u8;
                return (1, HostAction::None);
            }
            let _ = self.subscribed.push(sw);
        }
        self.telemetry_epoch = self.telemetry_epoch.wrapping_add(1);
        self.telemetry_seq = 0;
        self.telemetry_drops = 0;
        self.need_snapshot = !self.subscribed.is_empty();
        reply[0] = Status::Ok as u8;
        reply[1..3].copy_from_slice(&self.telemetry_epoch.to_le_bytes());
        (3, HostAction::None)
    }

    fn handle_audio(
        &mut self,
        payload: &[u8],
        reply: &mut [u8],
        audio: Option<&mut kiibohd_audio::AudioEngine>,
    ) -> (usize, HostAction) {
        use kiibohd_audio::{AudioStreamError, AudioStreamFormat};
        if payload.len() < 2 || payload[0] != PROTOCOL_VERSION {
            reply[0] = Status::UnsupportedVersion as u8;
            return (1, HostAction::None);
        }
        if !self.audio_populated {
            reply[0] = Status::NotSupported as u8;
            return (1, HostAction::None);
        }
        match payload[1] {
            audio_subcmd::GET_STATE => {
                reply[0] = Status::Ok as u8;
                reply[1] = self.active.audio_muted as u8;
                reply[2] = self.active.audio_volume;
                reply[3] = self.active.audio_preset;
                (4, HostAction::None)
            }
            audio_subcmd::SET_CONFIG if payload.len() >= 5 => {
                if payload[4] > 4 {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                self.active.audio_muted = payload[2] != 0;
                self.active.audio_volume = payload[3];
                self.active.audio_preset = payload[4];
                self.staged.audio_muted = self.active.audio_muted;
                self.staged.audio_volume = self.active.audio_volume;
                self.staged.audio_preset = self.active.audio_preset;
                reply[0] = Status::Ok as u8;
                (1, HostAction::ApplySettings)
            }
            audio_subcmd::PREVIEW if payload.len() >= 3 => {
                if payload[2] > 4 {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                reply[0] = Status::Ok as u8;
                (1, HostAction::PreviewAudio { preset: payload[2] })
            }
            audio_subcmd::STREAM_START if payload.len() >= 6 => {
                let Some(eng) = audio else {
                    reply[0] = Status::NotSupported as u8;
                    return (1, HostAction::None);
                };
                let rate = u16::from_le_bytes([payload[2], payload[3]]);
                let Some(fmt) = AudioStreamFormat::from_u8(payload[4]) else {
                    reply[0] = Status::InvalidParameter as u8;
                    return (1, HostAction::None);
                };
                match eng.start_host_stream(rate, fmt, payload[5]) {
                    Ok(()) => reply[0] = Status::Ok as u8,
                    Err(AudioStreamError::UnsupportedSampleRate) => {
                        reply[0] = Status::OutOfRange as u8;
                    }
                    Err(AudioStreamError::Suspended) => {
                        reply[0] = Status::Busy as u8;
                    }
                }
                (1, HostAction::None)
            }
            audio_subcmd::STREAM_CHUNK if payload.len() > 2 => {
                let Some(eng) = audio else {
                    reply[0] = Status::NotSupported as u8;
                    return (1, HostAction::None);
                };
                if !eng.host_stream_status().active {
                    reply[0] = Status::InvalidSession as u8;
                    return (1, HostAction::None);
                }
                let data = &payload[2..];
                if data.len() > MAX_AUDIO_STREAM_CHUNK_BYTES {
                    reply[0] = Status::OutOfRange as u8;
                    return (1, HostAction::None);
                }
                let accepted = eng.push_host_audio(data) as u16;
                let free = eng.host_stream_status().free_bytes;
                reply[0] = Status::Ok as u8;
                reply[1..3].copy_from_slice(&accepted.to_le_bytes());
                reply[3..5].copy_from_slice(&free.to_le_bytes());
                (5, HostAction::None)
            }
            audio_subcmd::STREAM_STOP => {
                let Some(eng) = audio else {
                    reply[0] = Status::NotSupported as u8;
                    return (1, HostAction::None);
                };
                eng.stop_host_stream();
                reply[0] = Status::Ok as u8;
                (1, HostAction::None)
            }
            audio_subcmd::STREAM_STATUS => {
                let Some(eng) = audio else {
                    reply[0] = Status::NotSupported as u8;
                    return (1, HostAction::None);
                };
                let st = eng.host_stream_status();
                reply[0] = Status::Ok as u8;
                reply[1] = st.active as u8;
                reply[2..4].copy_from_slice(&st.sample_rate_hz.to_le_bytes());
                reply[4] = st.format as u8;
                reply[5] = st.gain;
                reply[6..8].copy_from_slice(&st.queued_bytes.to_le_bytes());
                reply[8..10].copy_from_slice(&st.free_bytes.to_le_bytes());
                (10, HostAction::None)
            }
            _ => {
                reply[0] = Status::InvalidParameter as u8;
                (1, HostAction::None)
            }
        }
    }

    /// Encode a 64-byte-bounded `0x0064` telemetry frame for subscribed keys.
    pub fn build_telemetry_frame(
        &mut self,
        device_time_ms: u32,
        travel_lookup: impl Fn(u16) -> u16,
        out: &mut [u8; 64],
    ) -> Option<usize> {
        if self.subscribed.is_empty() {
            return None;
        }
        let flags = if self.need_snapshot {
            self.need_snapshot = false;
            1u8 // FULL_SNAPSHOT
        } else {
            2u8 // DELTA
        };
        let seq = self.telemetry_seq;
        self.telemetry_seq = self.telemetry_seq.wrapping_add(1);

        out[0..2].copy_from_slice(&self.telemetry_epoch.to_le_bytes());
        out[2..4].copy_from_slice(&seq.to_le_bytes());
        out[4..8].copy_from_slice(&device_time_ms.to_le_bytes());
        out[8] = flags;
        out[9] = self.subscribed.len() as u8;
        out[10..12].copy_from_slice(&self.telemetry_drops.to_le_bytes());
        for (i, &sw) in self.subscribed.iter().enumerate() {
            let off = 12 + i * 4;
            out[off..off + 2].copy_from_slice(&sw.to_le_bytes());
            out[off + 2..off + 4].copy_from_slice(&travel_lookup(sw).to_le_bytes());
        }
        Some(12 + self.subscribed.len() * 4)
    }

    pub fn note_telemetry_drop(&mut self) {
        self.telemetry_drops = self.telemetry_drops.saturating_add(1);
        self.need_snapshot = true;
    }
}

fn validate_pair(press: u16, release: u16) -> Result<(), Status> {
    if press == 0 || press > 4000 || release >= press {
        return Err(Status::OutOfRange);
    }
    if press - release < 40 {
        return Err(Status::InsufficientHysteresis);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::SLOT_BYTES;

    struct RamFlash([[u8; SLOT_BYTES]; 2]);
    impl SettingsFlash for RamFlash {
        fn read_slot(&self, slot: usize, buf: &mut [u8; SLOT_BYTES]) -> Result<(), SettingsError> {
            *buf = self.0[slot];
            Ok(())
        }
        fn erase_slot(&mut self, slot: usize) -> Result<(), SettingsError> {
            self.0[slot].fill(0xFF);
            Ok(())
        }
        fn program_slot(
            &mut self,
            slot: usize,
            offset: usize,
            data: &[u8],
        ) -> Result<(), SettingsError> {
            self.0[slot][offset..offset + data.len()].copy_from_slice(data);
            Ok(())
        }
    }

    #[test]
    fn capabilities_reply_matches_hid_io_protocol_golden_vector() {
        let mut state = KeystoneHostState::new(
            KeystoneVariant::Fullsize,
            PhysicalLayout::Ansi,
            RuntimeKind::Rmk,
            true,
            KeystoneSettings::factory_default(),
            0,
        );
        let mut reply = [0u8; 64];
        let (n, action) = state.handle::<RamFlash>(0x0060, &[1], &mut reply, None);
        assert_eq!(action, HostAction::None);
        assert_eq!(n, 24);
        // Exact golden vector from spec/keystone-protocol.md
        let expected: [u8; 24] = [
            0x00, 0x01, 0x01, 0x01, 0x00, 0x02, 0x01, 0x00, 0x73, 0x00, 0xa0, 0x0f, 0x28, 0x00,
            0x0c, 0x04, 0xff, 0x03, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00,
        ];
        assert_eq!(&reply[..24], &expected);
    }

    #[test]
    fn host_audio_stream_commands_drive_audio_engine_and_report_status() {
        let mut state = KeystoneHostState::new(
            KeystoneVariant::Fullsize,
            PhysicalLayout::Ansi,
            RuntimeKind::Rmk,
            true,
            KeystoneSettings::factory_default(),
            0,
        );
        let mut audio = kiibohd_audio::AudioEngine::default();
        let mut reply = [0u8; 64];

        // Chunk before StreamStart -> InvalidSession
        let (n, _) = state.handle_with_audio::<RamFlash>(
            0x0065,
            &[1, audio_subcmd::STREAM_CHUNK, 128, 220],
            &mut reply,
            Some(&mut audio),
            None,
        );
        assert_eq!((n, reply[0]), (1, Status::InvalidSession as u8));

        // Start 11.025 kHz unsigned 8-bit stream
        let rate = 11_025u16.to_le_bytes();
        let (n, _) = state.handle_with_audio::<RamFlash>(
            0x0065,
            &[1, audio_subcmd::STREAM_START, rate[0], rate[1], 1, 200],
            &mut reply,
            Some(&mut audio),
            None,
        );
        assert_eq!((n, reply[0]), (1, Status::Ok as u8));

        // Push 32 bytes of PCM audio
        let mut pkt = [0u8; 34];
        pkt[0] = 1;
        pkt[1] = audio_subcmd::STREAM_CHUNK;
        pkt[2..].fill(210);
        let (n, _) =
            state.handle_with_audio::<RamFlash>(0x0065, &pkt, &mut reply, Some(&mut audio), None);
        assert_eq!((n, reply[0]), (5, Status::Ok as u8));
        assert_eq!(u16::from_le_bytes([reply[1], reply[2]]), 32);

        // Query status & render live DAC output
        let (n, _) = state.handle_with_audio::<RamFlash>(
            0x0065,
            &[1, audio_subcmd::STREAM_STATUS],
            &mut reply,
            Some(&mut audio),
            None,
        );
        assert_eq!((n, reply[0], reply[1]), (10, Status::Ok as u8, 1));
        assert_eq!(u16::from_le_bytes([reply[6], reply[7]]), 32);
        let mut dac_buf = [0u16; 128];
        assert!(audio.render_block(&mut dac_buf));

        // Stop stream cleanly
        let (n, _) = state.handle_with_audio::<RamFlash>(
            0x0065,
            &[1, audio_subcmd::STREAM_STOP],
            &mut reply,
            Some(&mut audio),
            None,
        );
        assert_eq!((n, reply[0]), (1, Status::Ok as u8));
        assert!(!audio.host_stream_status().active);
    }

    #[test]
    fn settings_commit_persists_to_journal_and_telemetry_recovers_after_drop() {
        let mut journal = SettingsJournal::new(RamFlash([[0xFF; SLOT_BYTES]; 2]));
        let loaded = journal.load().unwrap();
        let mut state = KeystoneHostState::new(
            KeystoneVariant::Tkl,
            PhysicalLayout::Iso,
            RuntimeKind::Rtic,
            false,
            loaded,
            journal.generation(),
        );
        let mut reply = [0u8; 64];

        // Audio unpopulated returns NotSupported
        let (n, _) = state.handle(0x0065, &[1, 0x01], &mut reply, Some(&mut journal));
        assert_eq!((n, reply[0]), (1, Status::NotSupported as u8));

        // Stage override for S13 + commit to journal
        let (n, _) = state.handle(
            0x0062,
            &[1, 0x03, 13, 0, 0x20, 0x03, 0x58, 0x02], // S13: press=800, release=600
            &mut reply,
            Some(&mut journal),
        );
        assert_eq!((n, reply[0]), (1, Status::Ok as u8));
        let (n, act) = state.handle(0x0062, &[1, 0x12], &mut reply, Some(&mut journal));
        assert_eq!(
            (n, reply[0], act),
            (5, Status::Ok as u8, HostAction::ApplySettings)
        );
        assert_eq!(u32::from_le_bytes(reply[1..5].try_into().unwrap()), 1);

        // Subscribe to S1 & S13, build snapshot, drop, verify next frame forces FULL_SNAPSHOT
        let (n, _) = state.handle(0x0063, &[1, 2, 1, 0, 13, 0], &mut reply, Some(&mut journal));
        assert_eq!((n, reply[0]), (3, Status::Ok as u8));
        let mut frame = [0u8; 64];
        assert_eq!(
            state.build_telemetry_frame(100, |sw| sw * 100, &mut frame),
            Some(20)
        );
        assert_eq!(frame[8], 1); // FULL_SNAPSHOT
        assert_eq!(
            state.build_telemetry_frame(101, |sw| sw * 100, &mut frame),
            Some(20)
        );
        assert_eq!(frame[8], 2); // DELTA
        state.note_telemetry_drop();
        assert_eq!(
            state.build_telemetry_frame(102, |sw| sw * 100, &mut frame),
            Some(20)
        );
        assert_eq!(frame[8], 1); // FULL_SNAPSHOT recovery
        assert_eq!(u16::from_le_bytes([frame[10], frame[11]]), 1);
    }

    #[test]
    fn validates_all_error_paths_cancel_reset_scopes_health_audio_and_dfu() {
        let mut state = KeystoneHostState::new(
            KeystoneVariant::Fullsize,
            PhysicalLayout::Ansi,
            RuntimeKind::Rmk,
            true,
            KeystoneSettings::factory_default(),
            0,
        );
        let mut reply = [0u8; 64];

        // Unknown command ID -> NotSupported
        assert_eq!(
            state.handle::<RamFlash>(0x9999, &[], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(reply[0], Status::NotSupported as u8);

        // Bad protocol version on capabilities, health, settings, telemetry, audio
        assert_eq!(
            state.handle::<RamFlash>(0x0060, &[99], &mut reply, None).0,
            2
        );
        assert_eq!(reply[0], Status::UnsupportedVersion as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0061, &[99, 1], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::UnsupportedVersion as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[99, 1], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::UnsupportedVersion as u8);
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1], &mut reply, None).0,
            1
        );
        assert_eq!(reply[0], Status::InvalidParameter as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0063, &[99, 0], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::UnsupportedVersion as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0065, &[99, 1], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::UnsupportedVersion as u8);

        // Health summary, recalibrate all, recalibrate single key (valid + out-of-range + bad op)
        assert_eq!(
            state.handle::<RamFlash>(0x0061, &[1, 0x01], &mut reply, None),
            (9, HostAction::None)
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(
            state.handle::<RamFlash>(0x0061, &[1, 0x02], &mut reply, None),
            (1, HostAction::RecalibrateAll)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0061, &[1, 0x03, 1, 0], &mut reply, None),
            (1, HostAction::RecalibrateKey { scancode: 1 })
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0061, &[1, 0x03, 0, 0], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state.handle::<RamFlash>(0x0061, &[1, 0x99], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(reply[0], Status::InvalidParameter as u8);

        // Settings read, stage default (ok + hysteresis error + out-of-range), clear override, audio, adaptive, validate, apply, cancel, commit without journal, reset scopes
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x01], &mut reply, None)
                .0,
            13
        );
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x02, 100, 0, 90, 0], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::InsufficientHysteresis as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x02, 0, 0, 0, 0], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x02, 0xDC, 0x05, 0xB0, 0x04], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(
                    0x0062,
                    &[1, 0x03, 0, 0, 0xDC, 0x05, 0xB0, 0x04],
                    &mut reply,
                    None
                )
                .0,
            1
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x03, 1, 0, 100, 0, 90, 0], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::InsufficientHysteresis as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x04, 1, 0], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x04, 0, 0], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x05, 0, 128, 3, 1], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x05, 0, 128, 9, 1], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x06, 1], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x06, 9], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0062, &[1, 0x10], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0x11], &mut reply, None),
            (1, HostAction::ApplySettings)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0x13], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0x12], &mut reply, None),
            (5, HostAction::CommitSettings)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0x14, 2], &mut reply, None),
            (1, HostAction::ApplySettings)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0x14, 3], &mut reply, None),
            (1, HostAction::RecalibrateAll)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0x14, 1], &mut reply, None),
            (1, HostAction::CommitSettings)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0x14, 99], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(reply[0], Status::InvalidParameter as u8);
        assert_eq!(
            state.handle::<RamFlash>(0x0062, &[1, 0xFE], &mut reply, None),
            (1, HostAction::None)
        );

        // Telemetry invalid count & out-of-range scancode + empty frame returns None
        assert_eq!(
            state
                .handle::<RamFlash>(0x0063, &[1, 20], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state
                .handle::<RamFlash>(0x0063, &[1, 1, 200, 0], &mut reply, None)
                .0,
            1
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        let mut frame = [0u8; 64];
        assert_eq!(state.build_telemetry_frame(0, |_| 0, &mut frame), None);

        // Audio read / set / preview / invalid + DFU 0x0016
        assert_eq!(
            state.handle::<RamFlash>(0x0065, &[1, 0x01], &mut reply, None),
            (4, HostAction::None)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0065, &[1, 0x02, 0, 100, 2], &mut reply, None),
            (1, HostAction::ApplySettings)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0065, &[1, 0x02, 0, 100, 9], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(
            state.handle::<RamFlash>(0x0065, &[1, 0x03, 4], &mut reply, None),
            (1, HostAction::PreviewAudio { preset: 4 })
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0065, &[1, 0x03, 9], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0065, &[1, 0x99], &mut reply, None),
            (1, HostAction::None)
        );
        assert_eq!(
            state.handle::<RamFlash>(0x0016, &[], &mut reply, None),
            (2, HostAction::EnterDfu)
        );
    }
}
