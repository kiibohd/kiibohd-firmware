#[path = "../../../common/mk20/build_rmk.rs"]
mod mk20;

fn main() {
    let memory = if cfg!(feature = "rust-loader") {
        "memory-d5.x"
    } else {
        "memory-d5-legacy.x"
    };
    #[cfg(not(feature = "led"))]
    mk20::build(
        "../infinity/scancode_map.kll",
        memory,
        "Infinity 60% Standard",
        0x308f,
        0x0002,
        7,
        9,
        &[15, 29, 42, 55, 63],
    );
    #[cfg(feature = "led")]
    mk20::build(
        "../infinity/scancode_map-led.kll",
        memory,
        "Infinity 60% LED Standard",
        0x308f,
        0x000d,
        7,
        9,
        &[15, 29, 42, 55, 63],
    );
}
