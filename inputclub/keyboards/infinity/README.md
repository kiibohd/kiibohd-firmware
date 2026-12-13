# Infinity 60% MK20 port

The RTIC and [RMK](../infinity-rmk) builds support the Standard plate on the
original Infinity 60% and Infinity 60% LED. They use the original matrix
wiring, standard keymap and USB IDs from
[the C base maps](https://github.com/kiibohd/controller/tree/master/Scan/Infinity_60)
and [the C LED base maps](https://github.com/kiibohd/controller/tree/master/Scan/Infinity_60_LED).

The default link address is the historical Infinity application start at
`0x1000`. Add `--features rust-loader` for the 8 KiB Rust development
bootloader's application address at `0x2000`. This also reserves the final
1 KiB commit sector. Check the actual factory loader on your unit before
flashing. Select the LED PCB with `--features led`, or use
`--features led,rust-loader` to combine both settings.

RTIC uses a compact static base keymap to fit the 16 KiB RAM target. RMK
uses two layers and smaller optional behavior tables. Initialize the
layout submodule and install the Cortex-M4 Rust target before building.

```sh
cargo +nightly build --locked --release --target thumbv7em-none-eabi \
  --manifest-path inputclub/keyboards/infinity/Cargo.toml
KEYBOARD_TOML_PATH="$PWD/inputclub/keyboards/infinity-rmk/keyboard.toml" \
  cargo +stable build --locked --release --target thumbv7em-none-eabi \
  --manifest-path inputclub/keyboards/infinity-rmk/Cargo.toml
```

These are initial USB keyboard builds. Factory function layers, alternate
plate maps, IS31FL3731 backlighting, lock indicators, persistent Vial
settings, and physical keyboard qualification are pending.
