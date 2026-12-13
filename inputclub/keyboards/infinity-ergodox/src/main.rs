#![no_std]
#![no_main]

#[cfg(not(feature = "right"))]
#[path = "left.rs"]
mod board;
#[cfg(feature = "right")]
#[path = "right.rs"]
mod board;
#[path = "../../../../common/mk20/startup.rs"]
mod startup;

#[allow(dead_code)]
mod layout {
    include!(concat!(env!("OUT_DIR"), "/generated_kll.rs"));
}

#[path = "../../../../common/mk20/rtic.rs"]
mod firmware;
