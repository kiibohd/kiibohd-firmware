use embedded_hal::digital::OutputPin;
use embedded_hal_async::i2c::I2c;
use is31fl3733::{CHANNELS, Faults, Is31fl3733, MASK_BYTES};

use crate::{MCU_FREQ, Systick};
use rtic_monotonics::systick::prelude::*;

/// Recover a transfer interrupted by a warm reset before selecting TWI mode.
pub fn clear_bus(sda: &mut impl OutputPin, scl: &mut impl OutputPin) {
    let delay = || cortex_m::asm::delay(MCU_FREQ / 50_000);
    sda.set_high().ok();
    scl.set_high().ok();
    delay();
    for _ in 0..9 {
        scl.set_low().ok();
        delay();
        scl.set_high().ok();
        delay();
    }
    scl.set_low().ok();
    sda.set_low().ok();
    delay();
    scl.set_high().ok();
    delay();
    sda.set_high().ok();
    delay();
}

struct DiagnosticDelay;

impl embedded_hal_async::delay::DelayNs for DiagnosticDelay {
    async fn delay_ns(&mut self, ns: u32) {
        Systick::delay(ns.div_ceil(1_000_000).millis()).await;
    }
}

pub struct Controller<T> {
    driver: Is31fl3733<T>,
    initialized: bool,
}

impl<T: I2c> Controller<T> {
    pub fn new(driver: Is31fl3733<T>) -> Self {
        Self {
            driver,
            initialized: false,
        }
    }

    pub fn invalidate(&mut self) {
        self.initialized = false;
    }

    pub async fn diagnose(&mut self) -> Option<Faults> {
        let transfer = async {
            if !self.initialized {
                self.driver.initialize(&[0xff; MASK_BYTES]).await?;
            }
            self.driver.detect_faults(&mut DiagnosticDelay).await
        };
        let result = Systick::timeout_after(75_u32.millis(), transfer)
            .await
            .ok()
            .and_then(Result::ok);
        self.initialized = result.is_some();
        result
    }

    pub async fn update(&mut self, frame: &[u8; CHANNELS]) -> bool {
        let transfer = async {
            if !self.initialized {
                self.driver.initialize(&[0xff; MASK_BYTES]).await?;
            }
            self.driver.write_pwm(frame).await
        };
        self.initialized = matches!(
            Systick::timeout_after(50_u32.millis(), transfer).await,
            Ok(Ok(()))
        );
        self.initialized
    }
}
