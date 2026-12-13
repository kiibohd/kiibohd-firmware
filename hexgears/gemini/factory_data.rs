//! Compile the board's existing factory KLL frame and fade tables into flash.
use std::{collections::BTreeMap, fmt::Write, fs, path::Path};

pub fn generate(dir: &Path, layer_keys: [u128; 3]) {
    let base = fs::read_to_string("layer.0.kll").expect("factory animation source");
    let controls = fs::read_to_string("layer.2.kll").expect("factory lighting controls");
    println!("cargo:rerun-if-changed=layer.0.kll");
    println!("cargo:rerun-if-changed=layer.2.kll");
    let mut output = String::new();
    writeln!(output, "pub const LAYER_KEYS: [u128; 3] = {layer_keys:?};").unwrap();

    for (name, mode) in [
        ("miami_wave", "MIAMI"),
        ("rainbow_wave", "RAINBOW"),
        ("pastel_wave", "PASTEL"),
        ("kira_wave", "KIRA"),
    ] {
        let frames = frames(&base, name);
        writeln!(output, "pub static {mode}: &[&[(i16, [u8; 3])]] = &[").unwrap();
        let mut previous = None;
        for pos in 1..=*frames.last_key_value().unwrap().0 {
            if let Some(frame) = frames.get(&pos) {
                previous = Some(*frame);
            }
            let stops: Vec<_> = previous
                .unwrap()
                .split("P[c:")
                .skip(1)
                .map(|stop| {
                    let (percent, rest) = stop.split_once("%]").unwrap();
                    let (rgb, _) = rest
                        .trim()
                        .strip_prefix('(')
                        .unwrap()
                        .split_once(')')
                        .unwrap();
                    (percent.parse::<i16>().unwrap(), color(rgb))
                })
                .collect();
            assert!(stops.len() >= 2 && stops.windows(2).all(|pair| pair[0].0 < pair[1].0));
            writeln!(output, "    &{stops:?},").unwrap();
        }
        writeln!(output, "];").unwrap();
    }
    let palette: Vec<_> = frames(&base, "keys_only_rotation")
        .into_values()
        .map(|frame| {
            let (_, channels) = frame.split_once('(').unwrap();
            color(channels.split_once(')').unwrap().0)
        })
        .collect();
    assert_eq!(palette.len(), 20);
    writeln!(output, "pub const PALETTE: &[[u8; 3]] = &{palette:?};").unwrap();
    let test: Vec<_> = frames(&base, "test_animation")
        .into_values()
        .map(|frame| {
            let (_, channels) = frame.split_once('(').unwrap();
            color(channels.split_once(')').unwrap().0)
        })
        .collect();
    assert_eq!(test.len(), 4);
    writeln!(output, "pub const TEST_COLORS: &[[u8; 3]] = &{test:?};").unwrap();

    for (rotation, name) in [(2, "KEY_FADE"), (3, "UNDERGLOW_FADE"), (5, "LAYER_FADE")] {
        let prefix = format!("T[21,{rotation}](");
        let mut presets = BTreeMap::new();
        for line in controls
            .lines()
            .filter_map(|line| line.trim().strip_prefix(&prefix))
        {
            let (position, actions) = line.split_once(')').unwrap();
            let periods: Vec<u8> = actions
                .split("fade_set(")
                .skip(1)
                .map(|call| {
                    let (args, _) = call.split_once(')').unwrap();
                    args.split(',').nth(2).unwrap().trim().parse().unwrap()
                })
                .collect();
            let period: [u8; 4] = periods.try_into().unwrap();
            presets.insert(position.parse::<usize>().unwrap(), period);
        }
        assert!(presets.keys().copied().eq(0..presets.len()));
        let presets: Vec<_> = presets.into_values().collect();
        writeln!(output, "pub const {name}: &[[u8; 4]] = &{presets:?};").unwrap();
    }
    let gamma: Vec<_> = (0..=255)
        .map(|channel| ((f64::from(channel) / 255.0).powf(2.2) * 255.0).round() as u8)
        .collect();
    writeln!(output, "pub const GAMMA: &[u8; 256] = &{gamma:?};").unwrap();
    fs::write(dir.join("factory_data.rs"), output).unwrap();
}

fn frames<'a>(source: &'a str, name: &str) -> BTreeMap<usize, &'a str> {
    let prefix = format!("A[{name},");
    source
        .lines()
        .filter_map(|line| {
            let line = line.trim().strip_prefix(&prefix)?;
            let (position, frame) = line.split_once(']').unwrap();
            let frame = frame
                .trim()
                .strip_prefix("<=")
                .unwrap()
                .split_once(';')
                .unwrap()
                .0;
            Some((position.trim().parse().unwrap(), frame.trim()))
        })
        .collect()
}

fn color(text: &str) -> [u8; 3] {
    let values: Vec<_> = text
        .split(',')
        .map(|number| {
            let number = number.trim();
            number
                .strip_prefix("0x")
                .map_or_else(|| number.parse(), |hex| u8::from_str_radix(hex, 16))
                .unwrap()
        })
        .collect();
    values.try_into().unwrap()
}
