#[path = "../../../common/mk20/build_rtic.rs"]
mod mk20;

fn main() {
    let memory = "memory-d7.x";
    mk20::build(memory, "scancode_map.kll");
}
