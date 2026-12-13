# Input Club Kira Firmware

See the top-level README.md for general build instructions.

For the RMK build and Kira hardware qualification, see the
[Kira RMK firmware](../kira-rmk/README.md).


## RTIC port and feature parity

Use the [original C Kira build configuration][c-kira] and its KLL layers as the
behavioral reference. This build keeps RTIC for matrix, USB, and lighting
scheduling. The application starts at `0x00404000` and can occupy 464 KiB. RTIC lighting
settings use two 4 KiB sectors at `0x00478000–0x00479fff`, below the RMK settings
and the bootloader journal. RTIC release images stop before these sectors.
A larger image from another firmware can overwrite them.

| Area | Qualification required for parity |
| --- | --- |
| Matrix | Check every switch position, overlapping keys, held keys during layer changes, and the bottom-row false-trigger regression. Measure press and release debounce with both healthy and worn switches. |
| Factory keymap | Exercise both right-modifier layer chords, modifier suppression and release, fall-through, international and language keys, and media, system, and display-brightness commands. |
| USB and HID-IO | Check Boot and NKRO reports, seven-key rollover, mode switching, consumer and system reports, lock outputs, HID-IO discovery and supported commands, suspend and resume, and remote wake with and without permission. |
| Factory lighting | Compare startup, Kira Wave, Miami, rainbow, pastel, orange fade, solid color and test patterns. Check key and underglow controls, lock indicators, layer highlights, fade profiles, pause, power limits, and suspend. |
| Settings and diagnostics | Check save, load, defaults, cold-boot restoration, and LED open/short diagnostics on both controllers. |
| Signed DFU | Enter DFU from a factory chord and HID-IO, install a signed image accepted by the production loader, boot it after power removal, and check rejection of corrupt and older images. |

The RTIC port is in progress. It submits PWM frames to both IS31FL3733
controllers with TWI PDC, uses the Kira Wave renderer at startup, and drives the
lock LEDs from USB reports. Right Ctrl + Right Shift activates the factory
Control layer from `layer.1.kll`. F10 restores lighting defaults in memory, F11
loads saved settings, and F12 saves. The store verifies each new record while
retaining the previous record in the other sector. SRAM qualification leaves
flash settings untouched. Right Ctrl + Right Alt activates the direct factory
Lighting controls for brightness, lighting on/off, animation pause/resume/reset,
frame period, and gamma. Saved settings include the frame period. The remaining
Lighting-layer bindings require the KLL animation tables, preset rotation, and
fade engine.

### CPU memory protection

Kira enables the Cortex-M4 MPU at startup. A 32-byte no-access region guards
the low end of the main stack. SRAM is execute-never in 16 KiB subregions that
contain neither the application's SRAM-resident code nor initialized data
containing the HAL's RAM-resident flash routines. PDC/DMA accesses are outside
the CPU MPU's enforcement.

### Running the hardware smoke test

Load the RTIC binary onto the board or use an SRAM qualification build over
SWD. On Linux, pass the USB device's sysfs directory to the smoke test.
The process needs read/write access to Kira's usbfs node for transfers.

```sh
python3 inputclub/keyboards/kira/tools/qualify_usb.py /sys/bus/usb/devices/3-1 --descriptors-only
python3 inputclub/keyboards/kira/tools/qualify_usb.py /sys/bus/usb/devices/3-1 --keys --dfu
```

`--keys` checks a Boot-mode press and release and seven simultaneous keys in
one NKRO report. `--dfu` checks that Kira acknowledges HID-IO FlashMode and
re-enumerates as `308f:0012`. Omit `--dfu` to keep the application running.

Use `--led-diagnostics` to request the IS31FL3733 open and short masks over
HID-IO. The test prints a 24-byte mask per controller and fails if a bus does
not return a mask. An empty result is a transfer failure. A full mask of zeros
means the controller reported no faults. The manufacturing LED sequence command
also cycles white, red, green, and blue until disabled.

For SRAM qualification, build with nightly and the normal linker instead of
flip-link. From the workspace root run the following command.

```sh
CARGO_PROFILE_RELEASE_OPT_LEVEL=z \
CARGO_TARGET_THUMBV7EM_NONE_EABI_RUSTFLAGS='-C link-arg=-Tlink.x -C link-arg=-Tdefmt.x -C link-arg=--nmagic -Zlocation-detail=none -Zfmt-debug=none' \
cargo +nightly build --locked --release --target thumbv7em-none-eabi \
  -p kira96 --bin kira --features sram-qualification
```

Use the [Kira SRAM loader](../kira-rmk/tools/load-sram.sh) with the resulting
ELF and the SWD probe identifier. The SRAM build exposes the number of
completed PWM frames for TWI0 and TWI1 as two 32-bit counters at
`KIRA_LED_FRAMES`. Read them twice over SWD after USB configuration to see
whether both buses make progress.

End-to-end behavioral parity and the per-crate 80% production-line coverage requirement remain release gates.

[c-kira]: https://github.com/kiibohd/controller/blob/master/Keyboards/kira.bash

## License

Licensed under either of

 * Apache License, Version 2.0, ([LICENSE-APACHE](LICENSE-APACHE) or http://www.apache.org/licenses/LICENSE-2.0)
 * MIT license ([LICENSE-MIT](LICENSE-MIT) or http://opensource.org/licenses/MIT)

at your option.


### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any
additional terms or conditions.
