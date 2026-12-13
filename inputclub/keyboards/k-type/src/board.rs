//! Production K-Type matrix, from kiibohd/controller Scan/K-Type/scancode_map.kll.
use mk20dx_hal::{
    gpio::{AnyPin, Input, Output, PullDown, PushPull},
    pac,
    prelude::*,
};

pub const ROWS: usize = 10;
pub const COLS: usize = 10;
pub const VID: u16 = 0x308f;
pub const PID: u16 = 0x0011;
pub const NAME: &str = "K-Type";
pub const MANUFACTURER: &str = "Input Club";

pub type Sense = AnyPin<Input<PullDown>>;
pub type Strobe = AnyPin<Output<PushPull>>;

pub fn matrix_pins(
    sim: &pac::Sim,
    portb: pac::Portb,
    ptb: pac::Ptb,
    portc: pac::Portc,
    ptc: pac::Ptc,
    portd: pac::Portd,
    ptd: pac::Ptd,
) -> ([Sense; ROWS], [Strobe; COLS]) {
    let b = portb.split(ptb, sim);
    let c = portc.split(ptc, sim);
    let d = portd.split(ptd, sim);
    let sense = [
        d.pd5.into_pull_down_input().erase(),
        d.pd6.into_pull_down_input().erase(),
        d.pd7.into_pull_down_input().erase(),
        c.pc1.into_pull_down_input().erase(),
        c.pc2.into_pull_down_input().erase(),
        c.pc3.into_pull_down_input().erase(),
        c.pc4.into_pull_down_input().erase(),
        c.pc5.into_pull_down_input().erase(),
        c.pc6.into_pull_down_input().erase(),
        c.pc7.into_pull_down_input().erase(),
    ];
    let strobe = [
        b.pb2.into_push_pull_output().erase(),
        b.pb3.into_push_pull_output().erase(),
        b.pb18.into_push_pull_output().erase(),
        b.pb19.into_push_pull_output().erase(),
        c.pc0.into_push_pull_output().erase(),
        c.pc8.into_push_pull_output().erase(),
        c.pc9.into_push_pull_output().erase(),
        d.pd0.into_push_pull_output().erase(),
        d.pd1.into_push_pull_output().erase(),
        d.pd4.into_push_pull_output().erase(),
    ];
    (sense, strobe)
}

#[allow(unused_macros)]
macro_rules! osc {
    ($dp:ident) => {
        $dp.osc
    };
}
pub(crate) use osc;

macro_rules! configure_matrix {
    ($dp:ident) => {
        crate::board::matrix_pins(
            &$dp.sim, $dp.portb, $dp.ptb, $dp.portc, $dp.ptc, $dp.portd, $dp.ptd,
        )
    };
}
pub(crate) use configure_matrix;

#[allow(dead_code)]
pub const MCU: &str = "MK20DX256";
#[allow(dead_code)]
pub const VIAL_ID: &[u8; 8] = b"KType001";
#[allow(dead_code)]
pub const VIAL_UNLOCK: &[(u8, u8)] = &[(0, 0), (8, 4)];
