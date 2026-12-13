#[path = "../../../common/mk20/build_rmk.rs"]
mod mk20;

fn main() {
    let memory = "memory-d7.x";
    mk20::build(
        "../whitefox/scancode_map.kll",
        memory,
        "WhiteFox",
        0x308f,
        0x000a,
        8,
        9,
        &[16, 31, 46, 61, 71],
    );
}
