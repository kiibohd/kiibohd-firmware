#[path = "../../../common/mk20/build_rtic.rs"]
mod mk20;

fn main() {
    mk20::build("memory-d7.x", "scancode_map.kll");
}
