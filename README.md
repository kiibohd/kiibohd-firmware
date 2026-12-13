# Kiibohd Firmware

[![Rust Linux](https://github.com/kiibohd/kiibohd-firmware/actions/workflows/rust_linux.yml/badge.svg)](https://github.com/kiibohd/kiibohd-firmware/actions/workflows/rust_linux.yml)

Rust successor to the [kiibohd-controller](https://github.com/kiibohd/controller) firmware.

Each keyboard has it's own directory.

* [common](common) - Common files used in all projects.
* [hexgears](hexgears) - Hexgears device firmware.
* [inputclub](inputclub) - Input Club device firmware.


The RTIC builds include [Kira](inputclub/keyboards/kira) and [Gemini Dusk/Dawn](hexgears/gemini), with factory KLL layouts and board-specific qualification guides.

The RMK builds have their own build and hardware qualification guides for [Kira](inputclub/keyboards/kira-rmk) and [Gemini Dusk/Dawn](hexgears/gemini-rmk).

### RTIC keyboard macros

Comma-separated keyboard results send a distinct tap for each usage, including repeated keypad digits. A macro releases only its own modifier hold, so a modifier held by another mapping stays active. These fixes apply to the Rust RTIC builds. The original C controller firmware is unchanged.

To qualify the behavior on hardware, use a test copy of the board's KLL map with a repeated keypad sequence and a Shift chord followed by a separate letter.

```kll
U"F1" : U"P0", U"P1", U"P3", U"P3";
U"F2" : U"LShift" + U"A", U"B";
U"F3" : U"RShift" + U"A", U"B";
```

In a USB capture, check for a keypad 3 release between its two presses. Hold physical Right Shift while triggering F2 and F3 separately. In both cases Right Shift must stay set until you release it. Check both Boot and NKRO report modes.

See the original reports for [repeated keys](https://github.com/kiibohd/kll-spec/issues/6) and [modifier holds](https://github.com/kiibohd/kll-spec/issues/1).

## Environment Setup

After cloning, run this command from the repository root to fetch the HID usage
layouts required by the RTIC KLL build scripts.

```sh
git submodule update --init -- common/layouts
```

To build you'll need the following tools installed:
```bash
rustup install nightly
rustup default nightly
rustup target add thumbv7em-none-eabi
rustup component add llvm-tools-preview
cargo install cargo-binutils cargo-make flip-link probe-run
cargo install probe-rs-tools --locked
```

It is recommended to default to the nightly compile as there are many experimental features used in dependencies.
You can also add +nightly instead (e.g. `cargo +nightly build`).

The legacy workspace locks `usbd-hid-descriptors` to 0.6.1 because
`usbd-hid-macros` 0.6.0 uses an API removed from newer descriptor releases.
When refreshing the lockfile, keep that version with
`cargo update -p usbd-hid-descriptors --precise 0.6.1` until the legacy USB stack
is upgraded. RTIC builds share a pinned Kiibohd Core KLL compiler and use
its library without the CLI dependencies. Kira RMK uses the same HID-IO framing
crate without its legacy command stack or KLL. RMK provides its USB and Vial
transport.

**NOTE**: It is recommended to use Linux, macOS or WSL for development. Cygwin and native Windows builds are not supported currently.


## Top-Level Build Commands

These commands are useful when testing changes across multiple devices.

**NOTE**: These devices generally require +nightly to build correctly if not enabled by default.

```bash
cargo make check
cargo make fmt
cargo make fmt-check
cargo make clippy
cargo make doc

# Runs check, fmt-check, doc and clippy
cargo make sanity

# Builds debug binaries for all crates
cargo make build

# Builds release .dfu.bin for all crates
cargo make bin-dfu

# Flashes binary using dfu-util (if supported by keyboard)
cargo make flash
```

The commands are used by GitHub Actions to verify changes.
Don't try to use `cargo build` at the top-level as each device (keyboard) is compiled for a specific arch target.


## Debugging

You can run binaries directly from cargo (provided you have the necessary debugging cable: TODO Link).

```bash
cd hexgears/gemini # Or any other device
cargo make run
```

### GDB

To use gdb you'll need a few things:

- `cargo install defmt-print`
- openocd >= 0.11.0 (needed for RTT support)
- nc (netcat)
- Comment out this section in `Cargo.toml` (otherwise gdb isn't as useful).
```toml
[profile.dev]
codegen-units = 1
debug = 2
debug-assertions = true # <-
incremental = false
opt-level = 3 # <-
overflow-checks = true # <-
```

To start openocd GDB server (this will also rebuild firmware).
```bash
cd hexgears/gemini # Or any other device
cargo make gdb-server
```

Then to load up a gdb client (from the cli):
```bash
cd hexgears/gemini # Same device as you are trying to debug
cargo make gdb-client
```
You can also connect using another gdb client using localhost:3333

A useful command to run in gdb is:
```
monitor soft_reset_halt
```
which soft reset the processor and halt at the beginning so you can load any breakpoints you want before continuing.


## License

Licensed under either of

 * Apache License, Version 2.0, ([LICENSE-APACHE](LICENSE-APACHE) or http://www.apache.org/licenses/LICENSE-2.0)
 * MIT license ([LICENSE-MIT](LICENSE-MIT) or http://opensource.org/licenses/MIT)

at your option.


### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any
additional terms or conditions.
