use std::fs;

pub fn read(source: &str, layouts: &str, row_count: usize, col_count: usize) -> Vec<Vec<u8>> {
    let aliases: serde_json::Value = serde_json::from_slice(&fs::read(layouts).unwrap()).unwrap();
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
    usages
}
