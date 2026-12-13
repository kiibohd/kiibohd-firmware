#![no_std]
#![no_main]

#[cfg(not(feature = "led"))]
#[path = "../../infinity/src/board.rs"]
mod board;
#[cfg(feature = "led")]
#[path = "../../infinity/src/board-led.rs"]
mod board;
#[path = "../../../../common/mk20/embassy_usb.rs"]
mod mk20_usb;
#[path = "../../../../common/mk20/startup.rs"]
mod startup;

#[path = "../../../../common/mk20/rmk.rs"]
mod firmware;
