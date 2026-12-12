# Input Club Kira Firmware

See the top-level README.md for general build instructions.

For the RMK build and Kira hardware qualification, see the
[Kira RMK firmware](../kira-rmk/README.md).


## RTIC port and feature parity

Use the [original C Kira build configuration][c-kira] and its KLL layers as the
behavioral reference. This build keeps RTIC for matrix, USB, and lighting
scheduling. The application starts at `0x00404000` and can occupy 472 KiB.
The regions above it are reserved for application settings and bootloader metadata.

| Area | Qualification required for parity |
| --- | --- |
| Matrix | Check every switch position, overlapping keys, held keys during layer changes, and the bottom-row false-trigger regression. Measure press and release debounce with both healthy and worn switches. |
| Factory keymap | Exercise both right-modifier layer chords, modifier suppression and release, fall-through, international and language keys, and media, system, and display-brightness commands. |
| USB and HID-IO | Check Boot and NKRO reports, seven-key rollover, mode switching, consumer and system reports, lock outputs, HID-IO discovery and supported commands, suspend and resume, and remote wake with and without permission. |
| Factory lighting | Compare startup, Kira Wave, Miami, rainbow, pastel, orange fade, solid color and test patterns. Check key and underglow controls, lock indicators, layer highlights, fade profiles, pause, power limits, and suspend. |
| Settings and diagnostics | Check save, load, defaults, cold-boot restoration, and LED open/short diagnostics on both controllers. |
| Signed DFU | Enter DFU from a factory chord and HID-IO, install a signed image accepted by the production loader, boot it after power removal, and check rejection of corrupt and older images. |

The RTIC port is in progress. The optimized ARM build and matrix mapping unit
test are available. End-to-end parity and the per-crate 80% production-line
coverage requirement remain release gates.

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
