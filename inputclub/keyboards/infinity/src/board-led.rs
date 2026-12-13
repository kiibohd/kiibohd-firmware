//! Matrix wiring from kiibohd/controller Scan/Infinity_60_LED/scancode_map.kll.
use mk20dx_hal::{
    gpio::{AnyPin, Input, Output, PullDown, PushPull},
    pac,
    prelude::*,
};
pub const ROWS: usize = 7;
pub const COLS: usize = 9;
pub const VID: u16 = 0x308f;
pub const PID: u16 = 0x000d;
pub const NAME: &str = "Infinity 60% LED Standard";
pub const MANUFACTURER: &str = "Input Club";
pub type Sense = AnyPin<Input<PullDown>>;
pub type Strobe = AnyPin<Output<PushPull>>;
pub fn matrix_pins(
    sim: &pac::Sim,
    portc: pac::Portc,
    ptc: pac::Ptc,
    portd: pac::Portd,
    ptd: pac::Ptd,
) -> ([Sense; ROWS], [Strobe; COLS]) {
    let c = portc.split(ptc, sim);
    let d = portd.split(ptd, sim);
    let sense = [
        d.pd1.into_pull_down_input().erase(),
        d.pd2.into_pull_down_input().erase(),
        d.pd3.into_pull_down_input().erase(),
        d.pd4.into_pull_down_input().erase(),
        d.pd5.into_pull_down_input().erase(),
        d.pd6.into_pull_down_input().erase(),
        d.pd7.into_pull_down_input().erase(),
    ];
    let strobe = [
        c.pc0.into_push_pull_output().erase(),
        c.pc1.into_push_pull_output().erase(),
        c.pc2.into_push_pull_output().erase(),
        c.pc3.into_push_pull_output().erase(),
        c.pc4.into_push_pull_output().erase(),
        c.pc5.into_push_pull_output().erase(),
        c.pc6.into_push_pull_output().erase(),
        c.pc7.into_push_pull_output().erase(),
        d.pd0.into_push_pull_output().erase(),
    ];
    (sense, strobe)
}
macro_rules! osc {
    ($dp:ident) => {
        $dp.osc0
    };
}
pub(crate) use osc;
macro_rules! configure_matrix {
    ($dp:ident) => {
        crate::board::matrix_pins(&$dp.sim, $dp.portc, $dp.ptc, $dp.portd, $dp.ptd)
    };
}
pub(crate) use configure_matrix;
#[allow(dead_code)]
pub const MCU: &str = "MK20DX128";
#[allow(dead_code)]
pub const VIAL_ID: &[u8; 8] = b"IC60LED1";
#[allow(dead_code)]
pub const VIAL_UNLOCK: &[(u8, u8)] = &[(0, 0), (6, 6)];
