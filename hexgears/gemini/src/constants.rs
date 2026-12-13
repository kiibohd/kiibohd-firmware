// Copyright 2021-2022 Jacob Alexander
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

use const_env::env_item;

// ----- Constants -----

pub const CSIZE: usize = 19; // Number of columns
pub const RSIZE: usize = 6; // Number of rows
pub const MSIZE: usize = RSIZE * CSIZE; // Total matrix size

pub const SCAN_PERIOD_US: u32 = 1000 / CSIZE as u32; // Scan all strobes within 1 ms (1000 Hz) for USB

#[env_item]
pub const VERGEN_GIT_SEMVER: &str = "N/A";
#[env_item]
pub const VERGEN_GIT_COMMIT_COUNT: &str = "0";

#[env_item]
const VID: u16 = 0x308f;
#[env_item]
const PID: u16 = 0x0015;
#[env_item]
const USB_MANUFACTURER: &str = "Input Club";
#[env_item]
const USB_PRODUCT: &str = "Gemini Dusk/Dawn";
#[env_item]
const HIDIO_DEVICE_NAME: &str = "Gemini Dusk/Dawn";
#[env_item]
const HIDIO_DEVICE_VENDOR: &str = "Input Club";
#[env_item]
const HIDIO_FIRMWARE_NAME: &str = "kiibohd-firmware";

pub const GEMINI_IDENTITY: kiibohd_atsam4s::BoardIdentity = kiibohd_atsam4s::BoardIdentity {
    vid: VID,
    pid: PID,
    manufacturer: USB_MANUFACTURER,
    product: USB_PRODUCT,
    hidio_name: HIDIO_DEVICE_NAME,
    hidio_vendor: HIDIO_DEVICE_VENDOR,
    hidio_firmware: HIDIO_FIRMWARE_NAME,
    terminal_controls: true,
};
