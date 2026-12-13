use std::{fs, path::Path};

use kll_compiler::emitters::kllcore::{KllCoreData, resolve_layers_with_layout};

mod factory_data;
#[allow(dead_code)]
#[path = "../../common/build.rs"]
mod shared;

fn main() {
    shared::build(|files, basemap, _, out, mut layouts| {
        const CHORD: &str = "factory-chords.kll";
        const CONTROL: &str = "layer.1.kll";
        const LIGHTING: &str = "factory-lighting-controls.kll";
        for file in [CHORD, CONTROL, LIGHTING] {
            println!("cargo:rerun-if-changed={file}");
        }
        let default = fs::read_to_string(Path::new(CHORD)).unwrap();
        let control = fs::read_to_string(Path::new(CONTROL)).unwrap();
        let lighting = fs::read_to_string(Path::new(LIGHTING)).unwrap();
        let mut layers = resolve_layers_with_layout(
            &files.get_file(&basemap),
            &kll_compiler::parse(&default).unwrap().into_struct(),
            &[
                kll_compiler::parse(&control).unwrap().into_struct(),
                kll_compiler::parse(&lighting).unwrap().into_struct(),
            ],
            &layouts.get_layout("base/base.json"),
        )
        .expect("resolve the Gemini factory layers against its matrix map");
        let data = KllCoreData::try_new(&mut layers, &mut layouts).expect("compile Gemini KLL");
        let mut layer_keys = [0_u128; 3];
        for &(layer, kind, scan) in data.layer_lookup_hash.keys() {
            if kind == 1 && scan < 128 {
                layer_keys[usize::from(layer)] |= 1_u128 << scan;
            }
        }
        data.rust(&out).unwrap();
        factory_data::generate(out.parent().unwrap(), layer_keys);
    });
}
