#![no_std]

#[path = "../../../common/sam4-rmk/debounce.rs"]
pub mod debounce;
#[path = "../../../common/sam4-rmk/hid_io.rs"]
pub mod hid_io;
#[path = "../../../common/sam4-rmk/lighting.rs"]
pub mod lighting;
#[path = "../../../common/sam4-rmk/vial_rgb.rs"]
pub mod vial_rgb;

mod led_map;

const BOARD_NAME: &str = "Gemini Dusk/Dawn";
const DEFAULT_MODE: lighting::Mode = lighting::Mode::Rainbow;

pub mod layout;
#[path = "../../../common/sam4-rmk/usb_ports.rs"]
pub mod usb_ports;
