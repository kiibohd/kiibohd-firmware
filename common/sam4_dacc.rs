// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! SAM4S `DACC` (`PB13` / `DAC0`) + `TC0 Ch2` (`TRGSEL3`, 44.1 kHz) + PDC ping-pong driver.
//!
//! Shared across Keystone RTIC and RMK targets. Uses hardware-paced `TC0 Ch2` waveform output
//! (`TIOA2`) to trigger 12-bit half-word PDC transfers with zero CPU jitter, and cleanly
//! drains/disables PDC when idle, muted, suspended, or entering DFU.

use super::sam4_pac as pac;
use core::sync::atomic::{AtomicU32, Ordering};
use keystone_core::audio::{AudioEngine, SAMPLE_RATE_HZ};

pub const AUDIO_BLOCK_SAMPLES: usize = 256; // ~5.8 ms at 44.1 kHz

/// Live diagnostic counter tracking completed DACC PDC buffers (observable over SWD / HID-IO).
#[unsafe(no_mangle)]
pub static DACC_BLOCKS_SENT: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
pub static DACC_UNDERRUNS: AtomicU32 = AtomicU32::new(0);

/// Double-buffered SAM4S DACC PDC driver.
pub struct Sam4DaccAudio {
    buffers: [[u16; AUDIO_BLOCK_SAMPLES]; 2],
    next_buf: usize,
    running: bool,
}

impl Sam4DaccAudio {
    pub const fn new() -> Self {
        Self {
            buffers: [[0u16; AUDIO_BLOCK_SAMPLES]; 2],
            next_buf: 0,
            running: false,
        }
    }

    /// Initialize `TC0 Ch2` at 44.1 kHz (`TIOA2` square wave trigger) and `DACC` channel 0 (`PB13`).
    ///
    /// `mck_hz` is the active SAM4S Master Clock frequency (60 MHz in RMK, 120 MHz in RTIC).
    pub fn init(&mut self, mck_hz: u32) {
        let pmc = unsafe { &*pac::PMC::ptr() };
        let tc0 = unsafe { &*pac::TC0::ptr() };
        let dacc = unsafe { &*pac::DACC::ptr() };

        // Enable peripheral clocks for TC2 (ID 25) and DACC (ID 30).
        unsafe {
            pmc.pmc_pcer0
                .write_with_zero(|w| w.bits((1 << 25) | (1 << 30)));
        }

        // Configure TC0 Channel 2 in waveform UP_RC mode with TIMER_CLOCK1 (MCK / 2).
        // Toggle internal TIOA2 (SET on RA = RC/2, CLEAR on RC) to generate 44.1 kHz rising edges.
        let tc_clk = mck_hz / 2;
        let rc = (tc_clk / SAMPLE_RATE_HZ).saturating_sub(1).max(2);
        let ra = (rc / 2).max(1);
        unsafe {
            tc0.ccr2.write_with_zero(|w| w.clkdis().set_bit());
            // TCCLKS=0 (MCK/2), WAVSEL=2 (UP_RC), WAVE=1, ACPA=1 (SET), ACPC=2 (CLEAR)
            let cmr2 = (2u32 << 13) | (1u32 << 15) | (1u32 << 16) | (2u32 << 18);
            // TC0_CMR2 is at offset 0x84 in TC0 register block.
            core::ptr::write_volatile((pac::TC0::ptr() as *mut u8).add(0x84) as *mut u32, cmr2);
            tc0.ra2.write_with_zero(|w| w.bits(ra));
            tc0.rc2.write_with_zero(|w| w.bits(rc));
            tc0.ccr2
                .write_with_zero(|w| w.clken().set_bit().swtrg().set_bit());
        }

        // Reset and configure DACC for Channel 0 (PB13 / DAC0), hardware triggered by TC0 Ch2 (TRGSEL=3).
        // Startup = 38 (2432 periods = 40.5 us at 60 MHz), Refresh = 1, Half-word (16-bit) mode.
        unsafe {
            dacc.cr.write_with_zero(|w| w.swrst().set_bit());
            dacc.ptcr.write_with_zero(|w| w.txtdis().set_bit());
            dacc.tcr.write_with_zero(|w| w.bits(0));
            dacc.tncr.write_with_zero(|w| w.bits(0));

            let mr = 1u32 // TRGEN = 1 (hardware trigger)
                | (3u32 << 1) // TRGSEL = 3 (TIO output of TC0 Channel 2), WORD = 0 (half-word)
                | (1u32 << 8) // REFRESH = 1, USER_SEL = 0 (Channel 0)
                | (38u32 << 24); // STARTUP = 38 (40.53 us @ 60 MHz)
            dacc.mr.write_with_zero(|w| w.bits(mr));

            // Slew/bias current matching controller-next DAC reference: IBCTLCH0=3, IBCTLDACCORE=3.
            dacc.acr
                .write_with_zero(|w| w.bits((0x03u32) | (0x03u32 << 8)));

            // Enable DACC Channel 0 and park at 0 (no DC bias across piezo).
            dacc.cher.write_with_zero(|w| w.ch0().set_bit());
            dacc.cdr.write_with_zero(|w| w.bits(0));
        }

        self.running = false;
    }

    /// Service the DACC PDC ping-pong queue. Call periodically (every 1-4 ms) or from `DACC` IRQ.
    /// Non-blocking: queues up to two 256-sample (~5.8 ms) buffers into `TPR/TCR` and `TNPR/TNCR`.
    pub fn poll(&mut self, engine: &mut AudioEngine) {
        let dacc = unsafe { &*pac::DACC::ptr() };

        // If engine is completely quiet and both PDC registers are drained, stop PDC cleanly.
        let tcr = dacc.tcr.read().bits();
        let tncr = dacc.tncr.read().bits();
        if engine.is_idle() {
            if self.running && tcr == 0 && tncr == 0 {
                unsafe {
                    dacc.ptcr.write_with_zero(|w| w.txtdis().set_bit());
                    dacc.cdr.write_with_zero(|w| w.bits(0));
                }
                self.running = false;
            }
            return;
        }

        // Detect underrun if we were already running and both PDC counters emptied.
        if self.running && tcr == 0 && tncr == 0 {
            engine.note_underrun();
            DACC_UNDERRUNS.fetch_add(1, Ordering::Relaxed);
        }

        // Fill primary PDC slot if empty.
        if tcr == 0 {
            let idx = self.next_buf;
            self.next_buf ^= 1;
            let active = engine.render_block(&mut self.buffers[idx]);
            if active || self.running {
                let ptr = self.buffers[idx].as_ptr() as u32;
                let len = AUDIO_BLOCK_SAMPLES as u32;
                unsafe {
                    dacc.tpr.write_with_zero(|w| w.bits(ptr));
                    dacc.tcr.write_with_zero(|w| w.bits(len));
                    dacc.ptcr.write_with_zero(|w| w.txten().set_bit());
                }
                DACC_BLOCKS_SENT.fetch_add(1, Ordering::Relaxed);
                self.running = true;
            }
        }

        // Fill secondary ("next") PDC slot if empty and audio is still active.
        if dacc.tncr.read().bits() == 0 && !engine.is_idle() {
            let idx = self.next_buf;
            self.next_buf ^= 1;
            if engine.render_block(&mut self.buffers[idx]) {
                let ptr = self.buffers[idx].as_ptr() as u32;
                let len = AUDIO_BLOCK_SAMPLES as u32;
                unsafe {
                    dacc.tnpr.write_with_zero(|w| w.bits(ptr));
                    dacc.tncr.write_with_zero(|w| w.bits(len));
                    dacc.ptcr.write_with_zero(|w| w.txten().set_bit());
                }
                DACC_BLOCKS_SENT.fetch_add(1, Ordering::Relaxed);
                self.running = true;
            }
        }
    }

    /// Immediately stop PDC and park DAC output at 0 (used on USB suspend and DFU entry).
    pub fn silence_now(&mut self, engine: &mut AudioEngine) {
        engine.silence_voices();
        let dacc = unsafe { &*pac::DACC::ptr() };
        unsafe {
            dacc.ptcr.write_with_zero(|w| w.txtdis().set_bit());
            dacc.tcr.write_with_zero(|w| w.bits(0));
            dacc.tncr.write_with_zero(|w| w.bits(0));
            dacc.cdr.write_with_zero(|w| w.bits(0));
        }
        self.running = false;
    }

    #[allow(dead_code)]
    pub fn blocks_sent() -> u32 {
        DACC_BLOCKS_SENT.load(Ordering::Relaxed)
    }
}
