#[path = "../../../common/mk20/build_rmk.rs"]
mod mk20;

fn main() {
    mk20::build(
        "../k-type/scancode_map.kll",
        "memory-d7.x",
        "K-Type",
        0x308f,
        0x0011,
        10,
        10,
        &[16, 35, 53, 67, 84, 95],
    );
}
