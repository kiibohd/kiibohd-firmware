// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Shared `no_std`, host-testable Hall-effect actuation & analog intent pipeline
//! for Keystone RMK firmware (`fullsize-rmk` and `tkl-rmk`).

use keystone_core::settings::KeystoneSettings;

pub const FULL_TRAVEL: u16 = 4000;
pub const MIN_HYSTERESIS: u16 = 40;
/// Raw 10-bit ADC bounds considered healthy for LC605 + 4x gain + offset.
pub const HEALTH_MIN_RAW: u16 = 16;
pub const HEALTH_MAX_RAW: u16 = 1008;
/// Initial samples collected per switch to establish resting baseline.
pub const CALIBRATION_SAMPLES: u8 = 8;

/// Sensor health bitmask per key (mirrors `kiibohd-hall-effect::pipeline::SensorHealth`).
pub mod health {
    pub const OK: u8 = 0;
    pub const NOT_CALIBRATED: u8 = 1 << 0;
    pub const SATURATED: u8 = 1 << 1;
    pub const MISSING: u8 = 1 << 2;
}

/// Digital vs analog-intent action ownership policy for a key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActionOwnership {
    /// Emit normal digital key press/release alongside any analog intent events.
    CoexistWithDigital,
    /// Suppress normal digital press/release because an analog depth/peak binding owns the key.
    ConsumeDigital,
}

/// Optional analog depth/peak intent binding for a key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnalogIntentBinding {
    None,
    /// Fires when key travel crosses `threshold` downward.
    DownCrossing {
        threshold: u16,
        action_id: u8,
    },
    /// Fires on release if peak travel during the stroke exceeded `min_peak`.
    PeakOnRelease {
        min_peak: u16,
        action_id: u8,
    },
}

/// Output produced when a single ADC sample is ingested for `(row, col)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KeyScanUpdate {
    /// Optional digital press (`true`) or release (`false`) event for RMK.
    pub digital_change: Option<bool>,
    /// Optional physical press/release transition (for DACC audio / telemetry).
    pub physical_transition: Option<bool>,
    /// Optional analog intent action ID triggered on this scan.
    pub intent_action: Option<u8>,
    /// Current normalized travel (`0..=4000`).
    pub travel: u16,
}

#[derive(Clone, Copy, Debug)]
struct KeyChannel {
    baseline: u16,
    span: u16,
    cal_count: u8,
    cal_acc: u32,
    travel: u16,
    peak_travel: u16,
    pressed: bool,
    crossing_fired: bool,
    health: u8,
    ownership: ActionOwnership,
    binding: AnalogIntentBinding,
}

impl KeyChannel {
    const fn new() -> Self {
        Self {
            baseline: 0,
            span: 240,
            cal_count: 0,
            cal_acc: 0,
            travel: 0,
            peak_travel: 0,
            pressed: false,
            crossing_fired: false,
            health: health::NOT_CALIBRATED,
            ownership: ActionOwnership::CoexistWithDigital,
            binding: AnalogIntentBinding::None,
        }
    }

    fn reset_calibration(&mut self) {
        self.baseline = 0;
        self.span = 240;
        self.cal_count = 0;
        self.cal_acc = 0;
        self.travel = 0;
        self.peak_travel = 0;
        self.crossing_fired = false;
        self.health = health::NOT_CALIBRATED;
    }
}

/// Complete Hall-effect matrix state for a Keystone board (`MSIZE` = `6 * COLS`).
pub struct HallPipeline<const MSIZE: usize> {
    keys: [KeyChannel; MSIZE],
    active_settings: KeystoneSettings,
    pending_settings: Option<KeystoneSettings>,
    unhealthy_count: u16,
}

impl<const MSIZE: usize> HallPipeline<MSIZE> {
    pub fn new(initial: KeystoneSettings) -> Self {
        Self {
            keys: [KeyChannel::new(); MSIZE],
            active_settings: initial,
            pending_settings: None,
            unhealthy_count: MSIZE as u16,
        }
    }

    /// Stage new settings to be promoted atomically at the next full-matrix scan boundary.
    pub fn stage_settings(&mut self, next: KeystoneSettings) {
        self.pending_settings = Some(next);
    }

    /// Promote any pending threshold/settings update cleanly at scan boundary (strobe 0).
    pub fn apply_scan_boundary(&mut self) {
        if let Some(next) = self.pending_settings.take() {
            self.active_settings = next;
        }
    }

    pub fn set_analog_binding(
        &mut self,
        index: usize,
        ownership: ActionOwnership,
        binding: AnalogIntentBinding,
    ) {
        if let Some(ch) = self.keys.get_mut(index) {
            ch.ownership = ownership;
            ch.binding = binding;
        }
    }

    pub fn recalibrate_all(&mut self) {
        for ch in &mut self.keys {
            ch.reset_calibration();
        }
        self.unhealthy_count = MSIZE as u16;
    }

    pub fn recalibrate_index(&mut self, index: usize) {
        if let Some(ch) = self.keys.get_mut(index) {
            if ch.health == health::OK {
                self.unhealthy_count = self.unhealthy_count.saturating_add(1);
            }
            ch.reset_calibration();
        }
    }

    pub fn unhealthy_keys(&self) -> u16 {
        self.unhealthy_count
    }

    pub fn travel_at(&self, index: usize) -> u16 {
        self.keys.get(index).map_or(0, |k| k.travel)
    }

    pub fn health_at(&self, index: usize) -> u8 {
        self.keys.get(index).map_or(health::MISSING, |k| k.health)
    }

    pub fn thresholds_for(&self, scancode: u8) -> (u16, u16) {
        if scancode > 0
            && let Some(&(p, r)) = self
                .active_settings
                .key_overrides
                .get(usize::from(scancode - 1))
            && p > 0
            && p > r
            && p - r >= MIN_HYSTERESIS
        {
            return (p, r);
        }
        (
            self.active_settings.default_press,
            self.active_settings.default_release,
        )
    }

    /// Ingest one 10-bit ADC reading (`0..=1023`) for physical matrix `index` and logical `scancode`.
    pub fn record(&mut self, index: usize, scancode: u8, raw_10bit: u16) -> KeyScanUpdate {
        if index >= MSIZE || scancode == 0 {
            return KeyScanUpdate {
                digital_change: None,
                physical_transition: None,
                intent_action: None,
                travel: 0,
            };
        }
        let (press_th, release_th) = self.thresholds_for(scancode);
        let ch = &mut self.keys[index];
        let prev_healthy = ch.health == health::OK;

        // Fault detection: rail-clamped or missing sensors never generate stuck keys.
        if !(HEALTH_MIN_RAW..=HEALTH_MAX_RAW).contains(&raw_10bit) {
            ch.health = if raw_10bit < HEALTH_MIN_RAW {
                health::MISSING
            } else {
                health::SATURATED
            };
            if prev_healthy {
                self.unhealthy_count = self.unhealthy_count.saturating_add(1);
            }
            ch.travel = 0;
            ch.peak_travel = 0;
            ch.crossing_fired = false;
            if ch.pressed {
                ch.pressed = false;
                let digital =
                    (ch.ownership == ActionOwnership::CoexistWithDigital).then_some(false);
                return KeyScanUpdate {
                    digital_change: digital,
                    physical_transition: Some(false),
                    intent_action: None,
                    travel: 0,
                };
            }
            return KeyScanUpdate {
                digital_change: None,
                physical_transition: None,
                intent_action: None,
                travel: 0,
            };
        }

        // Initial resting baseline calibration.
        if ch.cal_count < CALIBRATION_SAMPLES {
            ch.cal_acc += u32::from(raw_10bit);
            ch.cal_count += 1;
            if ch.cal_count == CALIBRATION_SAMPLES {
                ch.baseline = (ch.cal_acc / u32::from(CALIBRATION_SAMPLES)) as u16;
                ch.health = health::OK;
                if !prev_healthy {
                    self.unhealthy_count = self.unhealthy_count.saturating_sub(1);
                }
            }
            return KeyScanUpdate {
                digital_change: None,
                physical_transition: None,
                intent_action: None,
                travel: 0,
            };
        }

        if ch.health != health::OK {
            ch.health = health::OK;
            self.unhealthy_count = self.unhealthy_count.saturating_sub(1);
        }

        // Convert deflection from baseline into 0..=4000 normalized travel.
        let delta = raw_10bit.abs_diff(ch.baseline);
        if delta > ch.span {
            ch.span = delta;
        }
        let travel = ((u32::from(delta) * u32::from(FULL_TRAVEL)) / u32::from(ch.span.max(1)))
            .min(u32::from(FULL_TRAVEL)) as u16;
        ch.travel = travel;

        let mut physical_transition = None;
        let mut digital_change = None;
        let mut intent_action = None;

        if !ch.pressed && travel >= press_th {
            ch.pressed = true;
            ch.peak_travel = travel;
            physical_transition = Some(true);
            if ch.ownership == ActionOwnership::CoexistWithDigital {
                digital_change = Some(true);
            }
        } else if ch.pressed {
            if travel > ch.peak_travel {
                ch.peak_travel = travel;
            }
            if travel <= release_th {
                ch.pressed = false;
                physical_transition = Some(false);
                if ch.ownership == ActionOwnership::CoexistWithDigital {
                    digital_change = Some(false);
                }
                if let AnalogIntentBinding::PeakOnRelease {
                    min_peak,
                    action_id,
                } = ch.binding
                    && ch.peak_travel >= min_peak
                {
                    intent_action = Some(action_id);
                }
                ch.peak_travel = 0;
                ch.crossing_fired = false;
            }
        }

        if let AnalogIntentBinding::DownCrossing {
            threshold,
            action_id,
        } = ch.binding
        {
            if !ch.crossing_fired && travel >= threshold {
                ch.crossing_fired = true;
                intent_action = Some(action_id);
            } else if ch.crossing_fired && travel <= threshold.saturating_sub(MIN_HYSTERESIS) {
                ch.crossing_fired = false;
            }
        }

        KeyScanUpdate {
            digital_change,
            physical_transition,
            intent_action,
            travel,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn calibrate_key<const N: usize>(
        pipe: &mut HallPipeline<N>,
        index: usize,
        scancode: u8,
        rest: u16,
    ) {
        for _ in 0..CALIBRATION_SAMPLES {
            let out = pipe.record(index, scancode, rest);
            assert_eq!(out.digital_change, None);
        }
        assert_eq!(pipe.health_at(index), health::OK);
    }

    #[test]
    fn calibrates_actuates_with_hysteresis_and_applies_settings_at_scan_boundary() {
        let mut pipe = HallPipeline::<12>::new(KeystoneSettings::factory_default());
        calibrate_key(&mut pipe, 0, 1, 500);

        // Default press = 1200, release = 1000 over initial span 240 => delta 72 => travel 1200.
        assert_eq!(pipe.record(0, 1, 571).digital_change, None);
        let press = pipe.record(0, 1, 572);
        assert_eq!(press.digital_change, Some(true));
        assert_eq!(press.physical_transition, Some(true));

        // Inside hysteresis band (1000 < travel < 1200): stays pressed.
        assert_eq!(pipe.record(0, 1, 565).digital_change, None);
        // Below release threshold: releases cleanly.
        let rel = pipe.record(0, 1, 555);
        assert_eq!(rel.digital_change, Some(false));

        // Stage tighter per-key override for S1: press=600, release=400.
        let mut next = KeystoneSettings::factory_default();
        next.key_overrides[0] = (600, 400);
        pipe.stage_settings(next);
        // Before scan boundary, old threshold still applies.
        assert_eq!(pipe.record(0, 1, 540).digital_change, None);
        // After scan boundary, new override activates cleanly.
        pipe.apply_scan_boundary();
        assert_eq!(pipe.record(0, 1, 540).digital_change, Some(true));
    }

    #[test]
    fn faulted_sensor_releases_held_key_and_suppresses_output() {
        let mut pipe = HallPipeline::<6>::new(KeystoneSettings::factory_default());
        calibrate_key(&mut pipe, 0, 1, 500);
        assert_eq!(pipe.record(0, 1, 600).digital_change, Some(true));

        // Sudden rail fault (saturated) must force release so key never sticks.
        let fault = pipe.record(0, 1, 1023);
        assert_eq!(fault.digital_change, Some(false));
        assert_eq!(pipe.health_at(0), health::SATURATED);
        assert_eq!(pipe.record(0, 1, 1023).digital_change, None);
    }

    #[test]
    fn consume_digital_ownership_and_peak_intent_work_deterministically() {
        let mut pipe = HallPipeline::<6>::new(KeystoneSettings::factory_default());
        calibrate_key(&mut pipe, 2, 3, 500);
        pipe.set_analog_binding(
            2,
            ActionOwnership::ConsumeDigital,
            AnalogIntentBinding::PeakOnRelease {
                min_peak: 2500,
                action_id: 9,
            },
        );
        // Deep press suppresses digital key event.
        let p = pipe.record(2, 3, 700);
        assert_eq!(p.digital_change, None);
        assert_eq!(p.physical_transition, Some(true));
        // Release emits PeakOnRelease intent action 9.
        let r = pipe.record(2, 3, 500);
        assert_eq!(r.digital_change, None);
        assert_eq!(r.intent_action, Some(9));
    }
}
