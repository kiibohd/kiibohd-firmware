use std::{env, fs, io::Write, path::PathBuf};

use serde_json::{Value, json};
use xz2::write::XzEncoder;

pub fn build(
    source: &str,
    memory: &str,
    name: &str,
    vid: u16,
    pid: u16,
    row_count: usize,
    col_count: usize,
    row_ends: &[usize],
) {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let memory = format!("../../../common/mk20/{memory}");
    let layouts = "../../../common/layouts/base/base.json";
    for file in [memory.as_str(), layouts, source] {
        println!("cargo:rerun-if-changed={file}");
    }
    fs::copy(memory, out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg=-Tlink.x");

    let aliases: Value = serde_json::from_slice(&fs::read(layouts).unwrap()).unwrap();
    let mut usages = vec![vec![0_u8; col_count]; row_count];
    for line in fs::read_to_string(source).unwrap().lines() {
        let Some((scan, result)) = line.split_once(" : U\"") else {
            continue;
        };
        let index = usize::from_str_radix(scan.strip_prefix("S0x").unwrap(), 16).unwrap() - 1;
        let alias = result.strip_suffix("\";").unwrap();
        let code = aliases["from_hid_keyboard"][alias]
            .as_str()
            .unwrap_or_else(|| panic!("Unknown HID alias {alias}"));
        assert_eq!(
            usages[index / col_count][index % col_count],
            0,
            "Duplicate scan code"
        );
        usages[index / col_count][index % col_count] =
            u8::from_str_radix(code.trim_start_matches("0x"), 16).unwrap();
    }
    assert!(usages.iter().flatten().any(|usage| *usage != 0));
    fs::write(out.join("usages.rs"), format!("{usages:?}")).unwrap();

    // The ranges follow the physical rows in the factory K-Type scan map.
    let mut rows = Vec::new();
    let mut start = 1;
    for &end in row_ends {
        let row: Vec<_> = (start..=end)
            .filter(|index| usages[(index - 1) / col_count][(index - 1) % col_count] != 0)
            .map(|index| format!("{},{}", (index - 1) / col_count, (index - 1) % col_count))
            .collect();
        rows.push(row);
        start = end + 1;
    }
    let definition = json!({
        "name": name, "vendorId": format!("0x{vid:04X}"), "productId": format!("0x{pid:04X}"),
        "matrix": { "rows": row_count, "cols": col_count }, "layouts": { "keymap": rows }
    });
    let mut encoder = XzEncoder::new(Vec::new(), 6);
    encoder
        .write_all(&serde_json::to_vec(&definition).unwrap())
        .unwrap();
    fs::write(out.join("vial.json.xz"), encoder.finish().unwrap()).unwrap();
}
