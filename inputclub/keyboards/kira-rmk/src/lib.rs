#![no_std]

#[path = "../../../../common/sam4-rmk/debounce.rs"]
pub mod debounce;
#[path = "../../../../common/sam4-rmk/hid_io.rs"]
pub mod hid_io;
#[path = "../../../../common/sam4-rmk/lighting.rs"]
pub mod lighting;
#[path = "../../../../common/sam4-rmk/vial_rgb.rs"]
pub mod vial_rgb;

mod led_map;

const BOARD_NAME: &str = "Kira";
const DEFAULT_MODE: lighting::Mode = lighting::Mode::Kira;
