use std::{fs, path::Path};

use kll_compiler::emitters::kllcore::{KllCoreData, resolve_layers_with_layout};

#[allow(dead_code)]
#[path = "../../../common/build.rs"]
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
        .expect("resolve the Kira factory layers against its matrix map");
        KllCoreData::new(&mut layers, &mut layouts)
            .rust(&out)
            .unwrap();
    });
}
