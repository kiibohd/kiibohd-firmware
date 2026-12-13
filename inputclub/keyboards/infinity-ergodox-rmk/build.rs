#[path = "../../../common/mk20/build_rmk.rs"]
mod mk20;

fn main() {
    let memory = "memory-d7.x";
    #[cfg(not(feature = "right"))]
    mk20::build(
        "../infinity-ergodox/scancode_map.kll",
        memory,
        "Infinity ErgoDox Left",
        0x308f,
        0x0004,
        5,
        9,
        &[9, 18, 27, 36, 45],
    );
    #[cfg(feature = "right")]
    mk20::build(
        "../infinity-ergodox/scancode_map-right.kll",
        memory,
        "Infinity ErgoDox Right",
        0x308f,
        0x0025,
        5,
        9,
        &[9, 18, 27, 36, 45],
    );
}
