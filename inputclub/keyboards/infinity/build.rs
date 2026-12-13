#[path = "../../../common/mk20/default_usages.rs"]
mod default_usages;

use std::{env, fs, path::PathBuf};

fn main() {
    let memory = if cfg!(feature = "rust-loader") {
        "../../../common/mk20/memory-d5.x"
    } else {
        "../../../common/mk20/memory-d5-legacy.x"
    };
    let source = if cfg!(feature = "led") {
        "scancode_map-led.kll"
    } else {
        "scancode_map.kll"
    };
    let layouts = "../../../common/layouts/base/base.json";
    for path in [memory, layouts, source] {
        println!("cargo:rerun-if-changed={path}");
    }
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy(memory, out.join("memory.x")).unwrap();
    let usages = default_usages::read(source, layouts, 7, 9);
    fs::write(out.join("usages.rs"), format!("{usages:?}")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg=-Tlink.x");
}
