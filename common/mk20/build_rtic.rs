use kll_compiler::{emitters::kllcore::KllCoreData, Layouts};
use std::{env, fs, path::PathBuf};

pub fn build(memory: &str, source: &str) {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let common = PathBuf::from("../../../common");
    let mem = common.join("mk20").join(memory);
    fs::copy(&mem, out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg=-Tlink.x");
    println!("cargo:rerun-if-changed={}", mem.display());
    println!("cargo:rerun-if-changed={source}");
    let layouts_path = common.join("layouts");
    assert!(
        layouts_path.join("base/base.json").is_file(),
        "Initialize the common/layouts submodule"
    );
    println!(
        "cargo:rerun-if-changed={}",
        layouts_path.join("base/base.json").display()
    );
    let mut layouts = Layouts::from_dir(layouts_path);
    let text = fs::read_to_string(source).unwrap();
    let mut layers = [kll_compiler::parse(&text).unwrap().into_struct()];
    KllCoreData::try_new(&mut layers, &mut layouts)
        .unwrap()
        .rust(&out.join("generated_kll.rs"))
        .unwrap();
}
