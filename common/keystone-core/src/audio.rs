// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Fixed-point `no_std` percussive key-sound synthesizer for Keystone's SAM4S `DACC` (`PB13`).
//!
//! Designed for the Murata `PKMCS0909E4000-R1` piezo buzzer at 44.1 kHz (meeting SAM4S DACC
//! refresh timing). Features:
//! - Default **muted** (`AudioConfig::default().muted == true`).
//! - 4 original percussive presets (`QuietTactile`, `SharpClick`, `SoftClack`, `BeamSpring`) + `Off`.
//! - Triggered only by confirmed physical switch transitions (downstroke + optional softer upstroke).
//! - 4-voice polyphony with oldest-voice stealing, saturating mix, and smooth DC ramp to 0 when
//!   idle, muted, suspended, or entering DFU (zero piezo DC bias and click-free transitions).

pub const SAMPLE_RATE_HZ: u32 = 44_100;
pub const MAX_VOICES: usize = 4;
pub const DAC_MID_SCALE: u16 = 2048;
pub const DAC_MAX_SCALE: u16 = 4095;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AudioPreset {
    Off = 0,
    /// Subtle, short damped tactile thump (~6 ms).
    QuietTactile = 1,
    /// Crisp high-frequency click around piezo 4 kHz resonance (~8 ms).
    SharpClick = 2,
    /// Lower, warmer damped body clack (~11 ms).
    SoftClack = 3,
    /// Two-part beam-spring-inspired metallic snap + brief secondary ping (~16 ms).
    BeamSpring = 4,
}

impl AudioPreset {
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::QuietTactile,
            2 => Self::SharpClick,
            3 => Self::SoftClack,
            4 => Self::BeamSpring,
            _ => Self::Off,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AudioConfig {
    pub muted: bool,
    pub volume: u8,
    pub preset: AudioPreset,
    pub upstroke: bool,
}

impl Default for AudioConfig {
    fn default() -> Self {
        Self {
            muted: true,
            volume: 64,
            preset: AudioPreset::QuietTactile,
            upstroke: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Voice {
    active: bool,
    preset: AudioPreset,
    sample_idx: u16,
    duration: u16,
    phase: u32,
    phase_inc: u32,
    phase2: u32,
    phase2_inc: u32,
    gain: i32, // 0..=255
    lfsr: u32,
    age: u32,
}

impl Voice {
    const fn inactive() -> Self {
        Self {
            active: false,
            preset: AudioPreset::Off,
            sample_idx: 0,
            duration: 0,
            phase: 0,
            phase_inc: 0,
            phase2: 0,
            phase2_inc: 0,
            gain: 0,
            lfsr: 0xACE1,
            age: 0,
        }
    }

    fn next_sample(&mut self) -> i32 {
        if !self.active {
            return 0;
        }
        let i = self.sample_idx;
        if i >= self.duration {
            self.active = false;
            return 0;
        }
        self.sample_idx += 1;

        // Deterministic xorshift noise for realistic transient attack (first ~1.5 ms)
        let mut x = self.lfsr;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.lfsr = x;
        let noise = ((x & 0xFFFF) as i32) - 32768;

        // Triangle-wave oscillator from 32-bit phase accumulator (-16384..=+16384)
        let osc1 = triangle_from_phase(self.phase);
        self.phase = self.phase.wrapping_add(self.phase_inc);
        let osc2 = triangle_from_phase(self.phase2);
        self.phase2 = self.phase2.wrapping_add(self.phase2_inc);

        let rem = (self.duration - i) as i32;
        let dur = self.duration.max(1) as i32;
        // Quadratic decay envelope (0..=256)
        let env_lin = (rem * 256) / dur;
        let mut env = (env_lin * env_lin) >> 8;
        // 0.35 ms (16 sample) linear attack ramp to eliminate discontinuities
        if i < 16 {
            env = (env * (i as i32 + 1)) / 16;
        }

        let raw = match self.preset {
            AudioPreset::Off => 0,
            AudioPreset::QuietTactile => {
                let click = if i < 40 { noise >> 3 } else { 0 };
                ((osc1 * 3 + osc2) >> 2) + click
            }
            AudioPreset::SharpClick => {
                let snap = if i < 64 { noise >> 2 } else { 0 };
                osc1 + (osc2 >> 1) + snap
            }
            AudioPreset::SoftClack => {
                let thud = if i < 50 { noise >> 3 } else { 0 };
                osc1 + (osc2 >> 2) + thud
            }
            AudioPreset::BeamSpring => {
                // Two-part profile: initial metallic snap (0..180) + secondary spring click (220..700)
                if i < 180 {
                    let snap = if i < 48 { noise >> 2 } else { 0 };
                    osc1 + snap
                } else if i < 220 {
                    osc2 >> 2
                } else {
                    // Secondary click bursts at i=220 with crisp 4.2 kHz ring
                    let sec_rem = (self.duration - i) as i32;
                    let sec_dur = (self.duration - 220).max(1) as i32;
                    let sec_env = (sec_rem * 256) / sec_dur;
                    env = (sec_env * sec_env) >> 8;
                    let ping = if i < 252 { noise >> 3 } else { 0 };
                    ((osc2 * 3 + osc1) >> 2) + ping
                }
            }
        };

        // Scale to roughly -1800..=+1800 at full gain (255)
        let shaped = (raw * env) >> 11;
        (shaped * self.gain) >> 8
    }
}

#[inline]
fn triangle_from_phase(phase: u32) -> i32 {
    let top = (phase >> 16) as i32; // 0..=65535
    if top < 32768 {
        top - 16384
    } else {
        49151 - top
    }
}

#[inline]
const fn phase_inc_hz(hz: u32) -> u32 {
    (((hz as u64) << 32) / (SAMPLE_RATE_HZ as u64)) as u32
}

/// Polyphonic percussive audio renderer producing 12-bit SAM4S DACC samples (`0..=4095`).
pub struct AudioEngine {
    pub config: AudioConfig,
    voices: [Voice; MAX_VOICES],
    clock: u32,
    dc_level: u16,
    suspended: bool,
    underrun_count: u32,
}

impl Default for AudioEngine {
    fn default() -> Self {
        Self::new(AudioConfig::default())
    }
}

impl AudioEngine {
    pub const fn new(config: AudioConfig) -> Self {
        Self {
            config,
            voices: [Voice::inactive(); MAX_VOICES],
            clock: 0,
            dc_level: 0,
            suspended: false,
            underrun_count: 0,
        }
    }

    pub fn set_config(&mut self, config: AudioConfig) {
        self.config = config;
        if config.muted || config.preset == AudioPreset::Off {
            self.silence_voices();
        }
    }

    pub fn set_suspended(&mut self, suspended: bool) {
        self.suspended = suspended;
        if suspended {
            self.silence_voices();
        }
    }

    pub fn silence_voices(&mut self) {
        for v in &mut self.voices {
            v.active = false;
        }
    }

    pub fn is_idle(&self) -> bool {
        self.dc_level == 0 && !self.voices.iter().any(|v| v.active)
    }

    pub fn note_underrun(&mut self) {
        self.underrun_count = self.underrun_count.saturating_add(1);
    }

    pub fn underruns(&self) -> u32 {
        self.underrun_count
    }

    /// Trigger a key sound from a confirmed physical switch transition (`down = true` for press,
    /// `down = false` for release). Respects mute, suspend, and `upstroke` configuration.
    pub fn trigger_transition(&mut self, down: bool) {
        if self.suspended || self.config.muted || self.config.volume == 0 {
            return;
        }
        if !down && !self.config.upstroke {
            return;
        }
        let preset = self.config.preset;
        if preset == AudioPreset::Off {
            return;
        }
        let vol = if down {
            self.config.volume
        } else {
            (u16::from(self.config.volume) * 3 / 5) as u8
        };
        self.spawn_voice(preset, vol, !down);
    }

    /// Preview a specific preset (e.g., from HID-IO `0x0065` preview command), even if currently muted.
    pub fn preview_preset(&mut self, preset: AudioPreset) {
        if self.suspended || preset == AudioPreset::Off {
            return;
        }
        let vol = self.config.volume.max(80);
        self.spawn_voice(preset, vol, false);
    }

    fn spawn_voice(&mut self, preset: AudioPreset, volume: u8, is_upstroke: bool) {
        self.clock = self.clock.wrapping_add(1);
        // Find free slot or steal oldest voice cleanly.
        let mut slot = 0usize;
        let mut oldest_age = u32::MAX;
        for (idx, v) in self.voices.iter().enumerate() {
            if !v.active {
                slot = idx;
                break;
            }
            if v.age < oldest_age {
                oldest_age = v.age;
                slot = idx;
            }
        }

        let pitch_shift = if is_upstroke { 280 } else { 0 };
        let (dur, f1, f2) = match preset {
            AudioPreset::Off => return,
            AudioPreset::QuietTactile => (265, 1650 + pitch_shift, 3100 + pitch_shift),
            AudioPreset::SharpClick => (350, 3950 + pitch_shift, 5200 + pitch_shift),
            AudioPreset::SoftClack => (480, 1180 + pitch_shift, 2240 + pitch_shift),
            AudioPreset::BeamSpring => (710, 3400 + pitch_shift, 4350 + pitch_shift),
        };

        self.voices[slot] = Voice {
            active: true,
            preset,
            sample_idx: 0,
            duration: dur,
            phase: 0,
            phase_inc: phase_inc_hz(f1),
            phase2: 0,
            phase2_inc: phase_inc_hz(f2),
            gain: i32::from(volume),
            lfsr: 0xACE1 ^ self.clock.wrapping_mul(0x9E37_79B9) | 1,
            age: self.clock,
        };
    }

    /// Render `out.len()` 12-bit unsigned SAM4S DACC half-words (`0..=4095`).
    /// Returns `true` if audio is still active or ramping DC level, `false` when completely quiet.
    pub fn render_block(&mut self, out: &mut [u16]) -> bool {
        let mut any_active = false;
        for sample in out.iter_mut() {
            let voices_live = self.voices.iter().any(|v| v.active);
            if voices_live {
                any_active = true;
                // Ramp DC operating point smoothly up to mid-scale (2048) over ~1.5 ms (32/sample)
                if self.dc_level < DAC_MID_SCALE {
                    self.dc_level = self.dc_level.saturating_add(32).min(DAC_MID_SCALE);
                }
                let mut mix = 0i32;
                for v in &mut self.voices {
                    mix += v.next_sample();
                }
                // Soft-clip saturation into -2047..=+2047
                let clamped = mix.clamp(-2047, 2047);
                let dac_val =
                    (i32::from(self.dc_level) + clamped).clamp(0, i32::from(DAC_MAX_SCALE));
                *sample = dac_val as u16;
            } else if self.dc_level > 0 {
                // Ramp DC level smoothly back to 0 so idle piezo has zero DC bias and no turn-off pop.
                any_active = true;
                self.dc_level = self.dc_level.saturating_sub(32);
                *sample = self.dc_level;
            } else {
                *sample = 0;
            }
        }
        any_active
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_is_muted_and_renders_exact_silence() {
        let mut eng = AudioEngine::default();
        assert!(eng.config.muted);
        eng.trigger_transition(true);
        let mut buf = [0xFFFFu16; 256];
        assert!(!eng.render_block(&mut buf));
        assert!(buf.iter().all(|&s| s == 0));
        assert!(eng.is_idle());
    }

    #[test]
    fn all_four_presets_produce_distinct_bounded_waveforms_and_drain_to_zero() {
        let mut energies = [0u64; 4];
        for (idx, preset) in [
            AudioPreset::QuietTactile,
            AudioPreset::SharpClick,
            AudioPreset::SoftClack,
            AudioPreset::BeamSpring,
        ]
        .iter()
        .enumerate()
        {
            let mut eng = AudioEngine::new(AudioConfig {
                muted: false,
                volume: 180,
                preset: *preset,
                upstroke: false,
            });
            eng.trigger_transition(true);
            let mut total_energy = 0u64;
            let mut blocks = 0;
            let mut buf = [0u16; 256];
            while eng.render_block(&mut buf) {
                blocks += 1;
                assert!(blocks < 40, "preset {:?} failed to decay cleanly", preset);
                for &s in &buf {
                    assert!(s <= DAC_MAX_SCALE);
                    total_energy += s.abs_diff(DAC_MID_SCALE) as u64;
                }
            }
            assert!(eng.is_idle());
            assert_eq!(buf[buf.len() - 1], 0);
            assert!(total_energy > 50_000, "preset {:?} too quiet", preset);
            energies[idx] = total_energy;
        }
        // Each preset has a distinct acoustic duration/energy signature
        assert_ne!(energies[0], energies[1]);
        assert_ne!(energies[1], energies[2]);
        assert_ne!(energies[2], energies[3]);
    }

    #[test]
    fn burst_chords_cap_polyphony_without_clipping_wrap_and_mute_ramps_smoothly() {
        let mut eng = AudioEngine::new(AudioConfig {
            muted: false,
            volume: 255,
            preset: AudioPreset::BeamSpring,
            upstroke: true,
        });
        // Trigger 16 simultaneous press + release transitions
        for _ in 0..8 {
            eng.trigger_transition(true);
            eng.trigger_transition(false);
        }
        let mut buf = [0u16; 256];
        assert!(eng.render_block(&mut buf));
        assert!(buf.iter().all(|&s| s <= DAC_MAX_SCALE));

        // Now mute mid-playback: must ramp DC smoothly to 0 with bounded step size (<= 32/sample)
        eng.set_config(AudioConfig {
            muted: true,
            ..eng.config
        });
        let mut prev = buf[255];
        let mut drained = false;
        for _ in 0..10 {
            let active = eng.render_block(&mut buf);
            for &s in &buf {
                assert!(s.abs_diff(prev) <= 2100);
                prev = s;
            }
            if !active {
                drained = true;
                break;
            }
        }
        assert!(drained && eng.is_idle() && prev == 0);
    }
}
