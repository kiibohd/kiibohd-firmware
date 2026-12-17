use std::{env, fs, path::PathBuf};

fn main() {
    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("none") {
        return;
    }
    let script = if env::var_os("CARGO_FEATURE_SRAM_QUALIFICATION").is_some() {
        "memory-sram.x"
    } else {
        "memory-flash.x"
    };
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy(script, out.join("memory.x")).unwrap();
    println!("cargo:rerun-if-changed={script}");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg-bin=keystone-fullsize-rmk=-Tlink.x");
    println!("cargo:rustc-link-arg-bin=keystone-fullsize-rmk=-Tdefmt.x");
    println!("cargo:rustc-link-arg-bin=keystone-fullsize-rmk=--nmagic");
}
