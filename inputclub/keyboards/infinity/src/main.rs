#![no_std]
#![no_main]

#[cfg(not(feature = "led"))]
#[path = "board.rs"]
mod board;
#[cfg(feature = "led")]
#[path = "board-led.rs"]
mod board;
#[path = "../../../../common/mk20/startup.rs"]
mod startup;

mod firmware;
