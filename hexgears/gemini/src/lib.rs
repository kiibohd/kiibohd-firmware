// Copyright 2021-2022 Jacob Alexander
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

#![no_std]

use atsam4_hal::{define_pin_map, gpio::*};
use paste::paste;

#[path = "../../gemini-rmk/src/led_map.rs"]
pub mod led_map;
/// Gemini lamp coordinates and factory effect renderer shared with the RMK build.
#[path = "../../../common/sam4-rmk/lighting.rs"]
pub mod lighting;

const DEFAULT_MODE: lighting::Mode = lighting::Mode::Rainbow;

/// [AUTO GENERATED]
pub mod kll {
    //#![allow(clippy::all)]
    include!(concat!(env!("OUT_DIR"), "/generated_kll.rs"));
}

define_pin_map! {
    struct Pins,

    // Debug LED
    pin debug_led = b0<Output<PushPull>, into_push_pull_output>,

    // Sense
    pin sense1 = a26<Input<PullDown>, into_pull_down_input>,
    pin sense2 = a25<Input<PullDown>, into_pull_down_input>,
    pin sense3 = a24<Input<PullDown>, into_pull_down_input>,
    pin sense4 = a13<Input<PullDown>, into_pull_down_input>,
    pin sense5 = a14<Input<PullDown>, into_pull_down_input>,
    pin sense6 = a31<Input<PullDown>, into_pull_down_input>,

    // Strobe
    pin strobe1 = b1<Output<PushPull>, into_push_pull_output>,
    pin strobe2 = b2<Output<PushPull>, into_push_pull_output>,
    pin strobe3 = b3<Output<PushPull>, into_push_pull_output>,
    pin strobe4 = a18<Output<PushPull>, into_push_pull_output>,
    pin strobe5 = a19<Output<PushPull>, into_push_pull_output>,
    pin strobe6 = a23<Output<PushPull>, into_push_pull_output>,
    pin strobe7 = a20<Output<PushPull>, into_push_pull_output>,
    pin strobe8 = a11<Output<PushPull>, into_push_pull_output>,
    pin strobe9 = a8<Output<PushPull>, into_push_pull_output>,
    pin strobe10 = a7<Output<PushPull>, into_push_pull_output>,
    pin strobe11 = a6<Output<PushPull>, into_push_pull_output>,
    pin strobe12 = a5<Output<PushPull>, into_push_pull_output>,
    pin strobe13 = a27<Output<PushPull>, into_push_pull_output>,
    pin strobe14 = a28<Output<PushPull>, into_push_pull_output>,
    pin strobe15 = a29<Output<PushPull>, into_push_pull_output>,
    pin strobe16 = a30<Output<PushPull>, into_push_pull_output>,
    pin strobe17 = a2<Output<PushPull>, into_push_pull_output>,
    pin strobe18 = a1<Output<PushPull>, into_push_pull_output>,
    pin strobe19 = a0<Output<PushPull>, into_push_pull_output>,

    // Gemini USB connector multiplexer
    pin usb_mux = a12<Output<PushPull>, into_push_pull_output>,

    // ISSI
    pin issi_sdb = a15<Output<PushPull>, into_push_pull_output>,
    pin issi_reset = a17<Output<PushPull>, into_push_pull_output>,
    pin issi_intb = a16<Input<PullDown>, into_pull_down_input>,
    pin issi0_sda = a3<Output<OpenDrain>, into_open_drain_output>,
    pin issi0_scl = a4<Output<OpenDrain>, into_open_drain_output>,
    pin issi1_sda = b4<Output<OpenDrain>, into_open_drain_output>,
    pin issi1_scl = b5<Output<OpenDrain>, into_open_drain_output>,

    // Serial Console (UART1)
    pin uart0_rx = a9<PfA, into_peripheral_function_a>,
    pin uart0_tx = a10<PfA, into_peripheral_function_a>,

    // USB (UDP)
    pin udp_ddm = b10<SysFn, into_system_function>,
    pin udp_ddp = b11<SysFn, into_system_function>,
}

pub mod factory_lighting;
#[path = "../../../common/sam4-rtic/lighting_controls.rs"]
mod lighting_controls;
pub const LIGHTING_SETTINGS_LENGTH: usize = 43;
const LIGHTING_RECORD_LENGTH: usize = 64;
const LIGHTING_SETTINGS_MAGIC: [u8; 4] = *b"GEM1";

#[path = "../../../common/sam4-rmk/debounce.rs"]
mod debounce;
#[path = "../../gemini-rmk/src/layout.rs"]
pub mod layout;
#[path = "../../../common/sam4-rtic/lighting_store.rs"]
pub mod lighting_store;
pub mod matrix;
#[path = "../../../common/sam4-rmk/usb_ports.rs"]
pub mod usb_ports;
