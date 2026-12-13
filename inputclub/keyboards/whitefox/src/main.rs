#![no_std]
#![no_main]

#[path = "board.rs"]
mod board;
#[path = "../../../../common/mk20/startup.rs"]
mod startup;

#[allow(dead_code)]
mod layout {
    include!(concat!(env!("OUT_DIR"), "/generated_kll.rs"));
}

#[path = "../../../../common/mk20/rtic.rs"]
mod firmware;
