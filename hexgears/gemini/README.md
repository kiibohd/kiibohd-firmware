# Hexgears Gemini Dusk/Dawn RTIC firmware

This SAM4S8B build uses RTIC, the factory KLL layout and the shared Kiibohd USB
stack. The [original C build][c-gemini] supplies the reference matrix, Fn
layers, LED mapping and animation data. The [Gemini RMK build](../gemini-rmk)
has a separate Vial layout and settings area. The USB manufacturer string is
`Hexgears`.

## Factory controls

- **Fn** opens the control layer. **Fn + Right Shift** opens the lighting
  layer. The control layer includes media, display brightness, sleep and wake,
  international and language keys, and **Fn + Esc** to enter DFU.
- **Fn + F1/F2/F3** toggles rollover, selects Boot, or selects NKRO. The two
  dedicated volume keys emit both keyboard-page and consumer-page reports.
- **Fn + F10/F11/F12** restores defaults, loads, or saves settings. The
  settings journal stores brightness, animation speed, the mode and palettes,
  fade settings, and separate press/release debounce thresholds.
- On the lighting layer, **F1/F2** rotate key and underglow palettes,
  **F3/F4/F6** rotate their factory fade presets and the inactive-layer fade
  preset, and **F7** cycles Rainbow, Miami, Pastel and Kira Wave. Rainbow is
  the factory startup effect. **Backspace** starts the two-pixel lamp test.
  The remaining lighting keys are documented in
  [the factory bindings](factory-lighting-controls.kll).
- Caps Lock and Delete show the host's Caps Lock and Scroll Lock states.
  Both IS31FL3733 controllers support HID-IO direct frames and LED diagnostics.
  Lighting powers down on USB suspend. A new key press can request remote wake
  when the host enables it.

The HID-IO terminal accepts `debounce`, `debounce <ms>`,
`debounce <press-ms> <release-ms>`, and `portUSB`. Debounce defaults to 6 ms
per edge and accepts 1–50 ms. Send `debounce` to read both thresholds.
`portUSB` switches to the other connector after acknowledging the request.
At startup the firmware starts on the bootloader-selected connector and
probes both until a host configures the device. A suspended host retains its
connector. The C firmware's wider serial debug CLI has no RTIC equivalent.

The flash build starts at `0x00404000` for the original Gemini bootloader.
Bootloader PID is `308f:0014`, and the application PID is `308f:0015`. The RTIC
journal reserves `0x00478000–0x00479fff`. RTIC settings have their own format,
so save your preferred settings again after migrating. Builds tagged
`gemini-v*` produce a DFU artifact through Rust Linux CI.

## Build and host coverage

From the workspace root, with the layout submodule initialized:

```sh
cargo +nightly --config common/cargo/config_atsam4s8b.toml build \
  --locked --release --target thumbv7em-none-eabi -p gemini
generated=$(find target/thumbv7em-none-eabi -path '*/build/gemini*/out/generated_kll.rs' -print -quit)
hexgears/gemini/tools/test_host.sh "$generated"
```

Install the nightly `llvm-tools-preview` component for coverage. The host
runner uses the same generated KLL and factory animation data as the target.
CI requires at least 80% line coverage per module for the scanner, debounce,
factory rendering, lighting controls, settings journal, terminal parsing and
USB connector selection. Physical interrupts, USB transfers and LED buses
are qualified on hardware.

## Hardware qualification

Gemini hardware validation is pending. Use the factory loader and a backup
for the first flash, or build the volatile-settings SRAM image for SWD:

```sh
CARGO_PROFILE_RELEASE_OPT_LEVEL=z \
CARGO_TARGET_THUMBV7EM_NONE_EABI_RUSTFLAGS='-C link-arg=-Tlink.x -C link-arg=-Tdefmt.x -C link-arg=--nmagic -Zlocation-detail=none -Zfmt-debug=none' \
cargo +nightly build --locked --release --target thumbv7em-none-eabi \
  -p gemini --features sram-qualification
```

Load the SRAM ELF through SWD and read the two `GEMINI_LED_FRAMES` counters
twice with USB configured to confirm that both PWM buses make progress. The
[shared USB qualifier](../../inputclub/keyboards/kira/tools/qualify_usb.py)
requires read/write access to the selected Linux USB device node.

```sh
python3 inputclub/keyboards/kira/tools/qualify_usb.py \
  /sys/bus/usb/devices/3-1 --board gemini --keys --controls --debounce --led-diagnostics
```

Then qualify the remaining physical behavior before tagging a release.

1. Cold-boot on each USB connector. Check enumeration, host suspend and
   remote wake, at least two suspend/resume cycles, and switching with
   `portUSB` when the other connector is attached.
2. Check all 87 key positions. Hold seven keys together, exercise both Fn
   layers, and verify fast taps and held-key release. Adjust press and release
   debounce with a switch that chatters, then restore the original settings.
3. Compare the four waves and fade controls visually with the C firmware.
   Check independent key and underglow palettes, layer highlights, Caps Lock
   and Scroll Lock, the two-pixel lamp test and suspend blanking.
4. Save distinct lighting and debounce settings, power-cycle, and confirm
   they reload. Check the defaults and load bindings independently.
5. Rerun the USB qualifier with `--dfu` and confirm that the original loader
   enumerates. From the board directory build the suffixed image with
   `cargo make bin-dfu-release`, then use
   `dfu-util -d 308f:0014 -a 0 -D ../../target/gemini-release.dfu.bin`.
   Cold-boot and rerun qualification over USB.

[c-gemini]: https://github.com/kiibohd/controller/blob/master/Keyboards/geminiduskdawn.bash

## License

Licensed under either of

 * Apache License, Version 2.0, ([LICENSE-APACHE](LICENSE-APACHE) or http://www.apache.org/licenses/LICENSE-2.0)
 * MIT license ([LICENSE-MIT](LICENSE-MIT) or http://opensource.org/licenses/MIT)

at your option.


### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any
additional terms or conditions.
