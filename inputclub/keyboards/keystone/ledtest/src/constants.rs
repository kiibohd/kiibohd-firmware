// Copyright 2021-2022 Jacob Alexander
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

// ----- Flash Config -----

pub const FLASH_CONFIG_SIZE: usize = 524288 / core::mem::size_of::<u32>();
extern "C" {
    #[link_name = "_flash"]
    pub static mut FLASH_CONFIG: [u32; FLASH_CONFIG_SIZE];
}

// ----- Constants -----

// General clock frequencies
pub const MCU_FREQ: u32 = 120_000_000;

// RTT frequency calculations
pub const RTT_PRESCALER: usize = 4; // Most accurate than evenly counts seconds

pub const ISSI_DRIVER_CHANNELS: usize = 198;
pub const ISSI_DRIVER_CHIPS: usize = 2;
pub const ISSI_DRIVER_QUEUE_SIZE: usize = 5;
pub const ISSI_DRIVER_CS_LAYOUT: [u8; ISSI_DRIVER_CHIPS] = [0, 1];
// Must be 256 or less, or a power of 2; e.g. 512 due limitations with embedded-dma
// Actual value should be -> ISSI_DRIVER_CHIPS * 198 (e.g. 396);
// Size is determined by the largest SPI tx transaction
pub const SPI_TX_BUF_SIZE: usize = 512;
// Size is determined by the largest SPI rx transaction
pub const SPI_RX_BUF_SIZE: usize = (32 + 2) * ISSI_DRIVER_CHIPS;
