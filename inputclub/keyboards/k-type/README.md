# K-Type MK20 port

This draft provides RTIC/KLL and [RMK/Vial](../k-type-rmk) builds for the
MK20DX256VLH7. Both use the production strobe and sense wiring and base
keymap from [the C K-Type scan map](https://github.com/kiibohd/controller/blob/master/Scan/K-Type/scancode_map.kll).
The factory USB VID and PID are preserved. The Rust applications link at
`0x2000` and reserve the final 2 KiB for the Rust recovery loader.

Initialize the repository submodules and install the Rust
`thumbv7em-none-eabi` target for the toolchains below. Build from the
repository root.

```sh
cargo +nightly build --locked --release --target thumbv7em-none-eabi \
  --manifest-path inputclub/keyboards/k-type/Cargo.toml
cargo +stable build --locked --release --target thumbv7em-none-eabi \
  --manifest-path inputclub/keyboards/k-type-rmk/Cargo.toml
```

RTIC uses the Kiibohd HID and KLL crates. RMK exposes Boot and NKRO keyboard
reports, Vial and HID-IO. Vial changes are held in RAM in this draft.
HID-IO on RMK provides discovery, echo, and the factory-compatible DFU
request. Release qualification must verify USB interfaces, boot protocol,
NKRO, suspend and wake, DFU handoff, and the complete physical switch map
on a K-Type.

The factory RGB effects, lock LEDs, USB port switching, UART link, factory
function layers, persistent Vial remaps, and switch-debounce adjustment
are pending. There has been no K-Type hardware validation.
