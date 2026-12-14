// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Generic `no_std` HID-IO backlit movie session and double-buffered frame compositor
//! (`0x0070 MovieCapabilities`, `0x0071 MovieSession`, `0x0072 MovieChunk`, `0x0073 MoviePresent`).
//!
//! Works across every backlit keyboard topology:
//! - Full per-key RGB matrices (Keystone FS/TKL, Kira, Gemini, K-Type)
//! - Per-key monochrome matrices (WhiteFox, Infinity 60% LED)
//! - Multi-zone RGB / underglow
//! - Global dimming channels (Infinity ErgoDox)

use crate::board_map::{KeystoneVariant, FULLSIZE_LEDS, TKL_LEDS};
use crate::protocol::Status;

pub const MOVIE_PROTOCOL_VERSION: u8 = 1;
pub const MAX_MOVIE_PIXELS: usize = 128;
pub const MAX_CHUNK_BYTES: usize = 48; // 16 RGB pixels per 64-byte HID-IO report
pub const DEFAULT_TIMEOUT_MS: u32 = 2_000;
pub const MIN_TIMEOUT_MS: u32 = 250;
pub const MAX_TIMEOUT_MS: u32 = 30_000;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BacklightTopology {
    RgbMatrix = 1,
    ZoneRgb = 2,
    MonoMatrix = 3,
    GlobalDimming = 4,
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PixelFormat {
    Rgb8 = 1,
    Mono8 = 2,
}

impl PixelFormat {
    pub const fn bytes_per_pixel(self) -> usize {
        match self {
            Self::Rgb8 => 3,
            Self::Mono8 => 1,
        }
    }
}

/// Static capabilities advertised by a backlit board via `0x0070`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MovieCapabilities {
    pub topology: BacklightTopology,
    pub format: PixelFormat,
    pub pixel_count: u16,
    pub max_fps: u8,
    pub max_chunk_bytes: u8,
}

impl MovieCapabilities {
    pub const fn for_keystone(variant: KeystoneVariant) -> Self {
        Self {
            topology: BacklightTopology::RgbMatrix,
            format: PixelFormat::Rgb8,
            pixel_count: variant.max_scancode(),
            max_fps: 60,
            max_chunk_bytes: MAX_CHUNK_BYTES as u8,
        }
    }
}

/// Convert RGB8 to BT.601 monochrome luminance (`0..=255`).
#[inline]
pub const fn rgb_to_luma(r: u8, g: u8, b: u8) -> u8 {
    (((r as u32) * 77 + (g as u32) * 150 + (b as u32) * 29) >> 8) as u8
}

/// Scale a channel by an 8-bit brightness cap (`0..=255`).
#[inline]
pub const fn scale_u8(val: u8, cap: u8) -> u8 {
    (((val as u16) * (cap as u16) + 127) / 255) as u8
}

/// Double-buffered movie receiver and session state machine.
pub struct MovieCompositor {
    pub caps: MovieCapabilities,
    active: bool,
    session_id: u16,
    brightness_cap: u8,
    timeout_ms: u32,
    last_activity_ms: u32,
    staging_frame_id: Option<u16>,
    staged_pixels: u16,
    last_presented_frame_id: Option<u16>,
    staging: [[u8; 3]; MAX_MOVIE_PIXELS],
    presented: [[u8; 3]; MAX_MOVIE_PIXELS],
    frames_presented: u32,
    chunks_rejected: u32,
}

impl MovieCompositor {
    pub const fn new(caps: MovieCapabilities) -> Self {
        Self {
            caps,
            active: false,
            session_id: 0,
            brightness_cap: 255,
            timeout_ms: DEFAULT_TIMEOUT_MS,
            last_activity_ms: 0,
            staging_frame_id: None,
            staged_pixels: 0,
            last_presented_frame_id: None,
            staging: [[0; 3]; MAX_MOVIE_PIXELS],
            presented: [[0; 3]; MAX_MOVIE_PIXELS],
            frames_presented: 0,
            chunks_rejected: 0,
        }
    }

    pub fn is_active(&self) -> bool {
        self.active
    }

    pub fn session_id(&self) -> u16 {
        self.session_id
    }

    pub fn frames_presented(&self) -> u32 {
        self.frames_presented
    }

    pub fn chunks_rejected(&self) -> u32 {
        self.chunks_rejected
    }

    /// Expire an idle movie session cleanly so normal board lighting resumes automatically.
    pub fn tick(&mut self, now_ms: u32) -> bool {
        if self.active && now_ms.wrapping_sub(self.last_activity_ms) >= self.timeout_ms {
            self.stop_internal();
            return true;
        }
        false
    }

    /// Abort movie playback immediately on USB Suspend, disconnect, or DFU entry.
    pub fn on_suspend_or_dfu(&mut self) {
        self.stop_internal();
    }

    fn stop_internal(&mut self) {
        self.active = false;
        self.staging_frame_id = None;
        self.staged_pixels = 0;
        self.last_presented_frame_id = None;
    }

    /// Dispatch a movie HID-IO command (`0x0070..=0x0073`), returning reply length written to `reply`.
    pub fn handle(&mut self, cmd_id: u16, payload: &[u8], now_ms: u32, reply: &mut [u8]) -> usize {
        match cmd_id {
            0x0070 => self.handle_capabilities(payload, reply),
            0x0071 => self.handle_session(payload, now_ms, reply),
            0x0072 => self.handle_chunk(payload, now_ms, reply),
            0x0073 => self.handle_present(payload, now_ms, reply),
            _ => {
                reply[0] = Status::NotSupported as u8;
                1
            }
        }
    }

    fn handle_capabilities(&self, payload: &[u8], reply: &mut [u8]) -> usize {
        if payload.first().copied() != Some(MOVIE_PROTOCOL_VERSION) {
            reply[0] = Status::UnsupportedVersion as u8;
            reply[1] = MOVIE_PROTOCOL_VERSION;
            return 2;
        }
        reply[0] = Status::Ok as u8;
        reply[1] = MOVIE_PROTOCOL_VERSION;
        reply[2] = self.caps.topology as u8;
        reply[3] = self.caps.format as u8;
        reply[4..6].copy_from_slice(&self.caps.pixel_count.to_le_bytes());
        reply[6] = self.caps.max_fps;
        reply[7] = self.caps.max_chunk_bytes;
        8
    }

    /// `0x0071 MovieSession`:
    /// - `[ver, 0x01, timeout_lo, timeout_hi, brightness_cap]` -> Start (replies `[Ok, sid_lo, sid_hi]`)
    /// - `[ver, 0x02, sid_lo, sid_hi]` -> Stop
    /// - `[ver, 0x03, sid_lo, sid_hi]` -> Heartbeat
    fn handle_session(&mut self, payload: &[u8], now_ms: u32, reply: &mut [u8]) -> usize {
        if payload.len() < 2 || payload[0] != MOVIE_PROTOCOL_VERSION {
            reply[0] = Status::UnsupportedVersion as u8;
            return 1;
        }
        match payload[1] {
            0x01 => {
                let req_timeout = if payload.len() >= 4 {
                    u32::from(u16::from_le_bytes([payload[2], payload[3]]))
                } else {
                    DEFAULT_TIMEOUT_MS
                };
                let cap = payload.get(4).copied().unwrap_or(255);
                self.timeout_ms = req_timeout.clamp(MIN_TIMEOUT_MS, MAX_TIMEOUT_MS);
                self.brightness_cap = cap;
                self.session_id = self.session_id.wrapping_add(1).max(1);
                self.active = true;
                self.last_activity_ms = now_ms;
                self.staging_frame_id = None;
                self.staged_pixels = 0;
                self.last_presented_frame_id = None;
                self.staging = [[0; 3]; MAX_MOVIE_PIXELS];
                self.presented = [[0; 3]; MAX_MOVIE_PIXELS];
                reply[0] = Status::Ok as u8;
                reply[1..3].copy_from_slice(&self.session_id.to_le_bytes());
                3
            }
            0x02 if payload.len() >= 4 => {
                let sid = u16::from_le_bytes([payload[2], payload[3]]);
                if !self.active || sid != self.session_id {
                    reply[0] = Status::InvalidParameter as u8;
                    return 1;
                }
                self.stop_internal();
                reply[0] = Status::Ok as u8;
                1
            }
            0x03 if payload.len() >= 4 => {
                let sid = u16::from_le_bytes([payload[2], payload[3]]);
                if !self.active || sid != self.session_id {
                    reply[0] = Status::InvalidParameter as u8;
                    return 1;
                }
                self.last_activity_ms = now_ms;
                reply[0] = Status::Ok as u8;
                1
            }
            _ => {
                reply[0] = Status::InvalidParameter as u8;
                1
            }
        }
    }

    /// `0x0072 MovieChunk`:
    /// `[ver, sid_lo, sid_hi, frame_lo, frame_hi, start_lo, start_hi, count, fmt, data...]`
    fn handle_chunk(&mut self, payload: &[u8], now_ms: u32, reply: &mut [u8]) -> usize {
        if payload.len() < 9 || payload[0] != MOVIE_PROTOCOL_VERSION {
            self.chunks_rejected = self.chunks_rejected.saturating_add(1);
            reply[0] = Status::InvalidParameter as u8;
            return 1;
        }
        let sid = u16::from_le_bytes([payload[1], payload[2]]);
        if !self.active || sid != self.session_id {
            self.chunks_rejected = self.chunks_rejected.saturating_add(1);
            reply[0] = Status::InvalidParameter as u8;
            return 1;
        }
        let frame_id = u16::from_le_bytes([payload[3], payload[4]]);
        let start = u16::from_le_bytes([payload[5], payload[6]]) as usize;
        let count = payload[7] as usize;
        let fmt = match payload[8] {
            1 => PixelFormat::Rgb8,
            2 => PixelFormat::Mono8,
            _ => {
                self.chunks_rejected = self.chunks_rejected.saturating_add(1);
                reply[0] = Status::InvalidParameter as u8;
                return 1;
            }
        };

        let max_px = (self.caps.pixel_count as usize).min(MAX_MOVIE_PIXELS);
        let bpp = fmt.bytes_per_pixel();
        let data = &payload[9..];
        if count == 0
            || start.saturating_add(count) > max_px
            || data.len() < count * bpp
            || data.len() > self.caps.max_chunk_bytes as usize
        {
            self.chunks_rejected = self.chunks_rejected.saturating_add(1);
            reply[0] = Status::OutOfRange as u8;
            return 1;
        }

        // Start staging a new frame when frame_id changes.
        if self.staging_frame_id != Some(frame_id) {
            self.staging_frame_id = Some(frame_id);
            self.staged_pixels = 0;
        }

        for i in 0..count {
            let rgb = match fmt {
                PixelFormat::Rgb8 => [data[i * 3], data[i * 3 + 1], data[i * 3 + 2]],
                PixelFormat::Mono8 => {
                    let y = data[i];
                    [y, y, y]
                }
            };
            self.staging[start + i] = rgb;
        }
        self.staged_pixels = self.staged_pixels.saturating_add(count as u16);
        self.last_activity_ms = now_ms;
        reply[0] = Status::Ok as u8;
        1
    }

    /// `0x0073 MoviePresent`: `[ver, sid_lo, sid_hi, frame_lo, frame_hi]`
    fn handle_present(&mut self, payload: &[u8], now_ms: u32, reply: &mut [u8]) -> usize {
        if payload.len() < 5 || payload[0] != MOVIE_PROTOCOL_VERSION {
            reply[0] = Status::InvalidParameter as u8;
            return 1;
        }
        let sid = u16::from_le_bytes([payload[1], payload[2]]);
        let frame_id = u16::from_le_bytes([payload[3], payload[4]]);
        if !self.active || sid != self.session_id {
            reply[0] = Status::InvalidParameter as u8;
            return 1;
        }
        // Reject stale or duplicate presents without tearing the currently displayed frame.
        if self.staging_frame_id != Some(frame_id) || self.staged_pixels == 0 {
            reply[0] = Status::InvalidParameter as u8;
            return 1;
        }
        if self.last_presented_frame_id == Some(frame_id) {
            reply[0] = Status::Ok as u8;
            return 1;
        }

        let max_px = (self.caps.pixel_count as usize).min(MAX_MOVIE_PIXELS);
        let cap = self.brightness_cap;
        for i in 0..max_px {
            let [r, g, b] = self.staging[i];
            self.presented[i] = [scale_u8(r, cap), scale_u8(g, cap), scale_u8(b, cap)];
        }
        self.last_presented_frame_id = Some(frame_id);
        self.frames_presented = self.frames_presented.saturating_add(1);
        self.last_activity_ms = now_ms;
        reply[0] = Status::Ok as u8;
        1
    }

    /// Render the currently presented movie frame into two-chip Keystone IS31FL3743B `[B, G, R]` buffers.
    pub fn render_keystone(&self, variant: KeystoneVariant, chips: &mut [[u8; 198]; 2]) {
        let table = match variant {
            KeystoneVariant::Fullsize => FULLSIZE_LEDS,
            KeystoneVariant::Tkl => TKL_LEDS,
        };
        for (idx, led) in table.iter().enumerate() {
            if idx < MAX_MOVIE_PIXELS {
                let [r, g, b] = self.presented[idx];
                led.write_rgb(chips, r, g, b);
            }
        }
    }

    /// Render the currently presented movie frame as 8-bit monochrome luminance values (for MonoMatrix/GlobalDimming).
    pub fn render_mono(&self, out: &mut [u8]) {
        let n = out
            .len()
            .min(self.caps.pixel_count as usize)
            .min(MAX_MOVIE_PIXELS);
        for (dst, &[r, g, b]) in out[..n].iter_mut().zip(self.presented[..n].iter()) {
            *dst = rgb_to_luma(r, g, b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn session_chunk_present_and_timeout_restore_work_atomically() {
        let mut comp = MovieCompositor::new(MovieCapabilities::for_keystone(KeystoneVariant::Tkl));
        let mut reply = [0u8; 16];

        // 0x0070 capabilities
        let n = comp.handle(0x0070, &[1], 0, &mut reply);
        assert_eq!(n, 8);
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(u16::from_le_bytes([reply[4], reply[5]]), 94);

        // 0x0071 start session with 500 ms timeout and ~50% brightness cap (128)
        let n = comp.handle(0x0071, &[1, 0x01, 0xF4, 0x01, 128], 100, &mut reply);
        assert_eq!((n, reply[0]), (3, Status::Ok as u8));
        let sid = u16::from_le_bytes([reply[1], reply[2]]);
        assert!(comp.is_active());

        // 0x0072 chunk for frame 1, pixels 0..2: pure red, pure blue
        let mut chunk = [0u8; 15];
        chunk[0] = 1;
        chunk[1..3].copy_from_slice(&sid.to_le_bytes());
        chunk[3..5].copy_from_slice(&1u16.to_le_bytes());
        chunk[5..7].copy_from_slice(&0u16.to_le_bytes());
        chunk[7] = 2;
        chunk[8] = PixelFormat::Rgb8 as u8;
        chunk[9..15].copy_from_slice(&[255, 0, 0, 0, 0, 255]);
        assert_eq!(comp.handle(0x0072, &chunk, 110, &mut reply), 1);
        assert_eq!(reply[0], Status::Ok as u8);

        // Before Present, presented buffer is still black (atomic double-buffer)
        let mut chips = [[0u8; 198]; 2];
        comp.render_keystone(KeystoneVariant::Tkl, &mut chips);
        assert_eq!(&chips[0][15..18], &[0, 0, 0]);

        // 0x0073 present frame 1 -> applies brightness cap (128/255) into hardware [B, G, R]
        let mut pres = [1, 0, 0, 1, 0];
        pres[1..3].copy_from_slice(&sid.to_le_bytes());
        assert_eq!(comp.handle(0x0073, &pres, 120, &mut reply), 1);
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(comp.frames_presented(), 1);

        comp.render_keystone(KeystoneVariant::Tkl, &mut chips);
        // S1 (Esc, chip 0 off 15): red=128 -> [B=0, G=0, R=128]
        assert_eq!(&chips[0][15..18], &[0, 0, 128]);
        // S2 (F1, chip 0 off 69): blue=128 -> [B=128, G=0, R=0]
        assert_eq!(&chips[0][69..72], &[128, 0, 0]);

        // Idle timeout at t=620 ms (>= 120 + 500) ends movie session cleanly
        assert!(!comp.tick(619));
        assert!(comp.tick(620));
        assert!(!comp.is_active());
    }

    #[test]
    fn rejects_out_of_bounds_chunks_and_converts_rgb_to_mono_luminance() {
        let caps = MovieCapabilities {
            topology: BacklightTopology::MonoMatrix,
            format: PixelFormat::Mono8,
            pixel_count: 68,
            max_fps: 30,
            max_chunk_bytes: 48,
        };
        let mut comp = MovieCompositor::new(caps);
        let mut reply = [0u8; 16];
        comp.handle(0x0071, &[1, 0x01, 0xE8, 0x03, 255], 0, &mut reply);
        let sid = u16::from_le_bytes([reply[1], reply[2]]);

        // Out-of-bounds start=67, count=2 (>68) must be rejected cleanly
        let bad = [1, sid as u8, (sid >> 8) as u8, 1, 0, 67, 0, 2, 2, 100, 100];
        comp.handle(0x0072, &bad, 10, &mut reply);
        assert_eq!(reply[0], Status::OutOfRange as u8);
        assert_eq!(comp.chunks_rejected(), 1);

        // Valid RGB8 chunk onto a MonoMatrix converts to BT.601 luminance
        let good = [
            1,
            sid as u8,
            (sid >> 8) as u8,
            1,
            0,
            0,
            0,
            1,
            1,
            255,
            255,
            255,
        ];
        comp.handle(0x0072, &good, 15, &mut reply);
        assert_eq!(reply[0], Status::Ok as u8);
        comp.handle(
            0x0073,
            &[1, sid as u8, (sid >> 8) as u8, 1, 0],
            20,
            &mut reply,
        );
        let mut mono = [0u8; 4];
        comp.render_mono(&mut mono);
        assert_eq!(mono[0], 255);
        assert_eq!(mono[1], 0);

        // Duplicate present is idempotent, heartbeat extends session, stop & suspend terminate cleanly
        comp.handle(
            0x0073,
            &[1, sid as u8, (sid >> 8) as u8, 1, 0],
            25,
            &mut reply,
        );
        assert_eq!(reply[0], Status::Ok as u8);
        comp.handle(
            0x0071,
            &[1, 0x03, sid as u8, (sid >> 8) as u8],
            30,
            &mut reply,
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert_eq!(comp.session_id(), sid);
        comp.handle(
            0x0071,
            &[1, 0x02, sid as u8, (sid >> 8) as u8],
            35,
            &mut reply,
        );
        assert_eq!(reply[0], Status::Ok as u8);
        assert!(!comp.is_active());
        // Stop again when inactive -> InvalidParameter; bad version -> UnsupportedVersion
        comp.handle(
            0x0071,
            &[1, 0x02, sid as u8, (sid >> 8) as u8],
            40,
            &mut reply,
        );
        assert_eq!(reply[0], Status::InvalidParameter as u8);
        comp.handle(0x0070, &[99], 40, &mut reply);
        assert_eq!(reply[0], Status::UnsupportedVersion as u8);
        comp.handle(0x9999, &[], 40, &mut reply);
        assert_eq!(reply[0], Status::NotSupported as u8);
        comp.on_suspend_or_dfu();
        assert!(!comp.is_active());
    }
}
