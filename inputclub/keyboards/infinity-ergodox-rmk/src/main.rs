#![no_std]
#![no_main]

#[cfg(not(feature = "right"))]
#[path = "../../infinity-ergodox/src/left.rs"]
mod board;
#[cfg(feature = "right")]
#[path = "../../infinity-ergodox/src/right.rs"]
mod board;
#[path = "../../../../common/mk20/embassy_usb.rs"]
mod mk20_usb;
#[path = "../../../../common/mk20/startup.rs"]
mod startup;

#[path = "../../../../common/mk20/rmk.rs"]
mod firmware;
