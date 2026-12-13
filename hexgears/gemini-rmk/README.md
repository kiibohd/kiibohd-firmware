# Gemini Dusk/Dawn RMK

This experimental build targets the Hexgears Gemini Dusk/Dawn with an ATSAM4S8B. It uses the published `atsam4-hal` 0.6.0 and the same RMK fork and USB transport as Kira. USB provides an eight-byte Boot keyboard report, NKRO in Report protocol, consumer and system reports, Vial, and HID-IO. The 6×19 electrical matrix has 87 populated positions. The USB manufacturer string is `Hexgears`.

The original firmware sources are the [Gemini scan and LED map](https://github.com/kiibohd/controller/tree/master/Scan/Gemini_Dusk_Dawn), [factory layout and animations](https://github.com/kiibohd/controller/tree/master/kll/kll/layouts/geminiduskdawn), and [Gemini factory loader](https://github.com/kiibohd/controller/blob/master/Bootloader/Devices/Gemini_Dusk_Dawn.c).

## Factory controls

The dedicated **Fn** key opens the control layer. Fn + Right Shift opens the lighting layer. Vial exposes four layers and uses **Escape + Space** for unlock. The two dedicated volume keys send native consumer reports. The control layer includes playback, brightness, Sleep/Wake, international and language keys, and **Fn + Escape** to enter DFU.

The lighting layer provides brightness, speed, pause/resume, gamma, individual zone palette controls, and the original two-pixel lamp-test locations on Backspace. F7 cycles the four factory waves. Fn layers highlight keys with explicit actions in the live Vial keymap. The Caps Lock and Delete key LEDs show host Caps Lock and Scroll Lock. Gemini has no dedicated Num Lock lamp.

Rainbow Wave starts on a clean boot or after a lighting reset. The two IS31FL3733 controllers use the factory channel map and current setting, with separate key and underglow zones. The wave renderer interpolates the original palettes across the factory horizontal positions. Timing and gamma are approximations of the C firmware.

| Vial Lighting effect | Gemini effect |
| --- | --- |
| Off | Off |
| Solid Color | Solid color |
| Cycle Left Right | Rainbow Wave |
| Hue Breathing | Pastel Wave |
| Hue Pendulum | Miami Wave |
| Hue Wave | Kira Wave |

Use Vial to remap keys and save lighting preferences. Protocol mode follows the USB host. The original keyboard shortcuts for forcing a protocol, the serial console, manual CLI port swap, and programmable KLL fade profiles are outside this port. The USB mux on PA12 automatically tries the other connector when the board has never configured or loses its configured session. It preserves a suspended host's connector.

## Build and qualify

Run these commands from `hexgears/gemini-rmk`.

```sh
rustup target add --toolchain stable thumbv7em-none-eabi
rustup component add --toolchain stable llvm-tools-preview
tools/coverage.sh
cargo +stable build --locked --release --target thumbv7em-none-eabi

rustup target add --toolchain nightly thumbv7em-none-eabi
RUSTFLAGS='-Zlocation-detail=none -Zfmt-debug=none' \
  cargo +nightly build --locked --release --target thumbv7em-none-eabi \
  --no-default-features --features sram-qualification --target-dir target/sram
```

CI checks host line coverage, the compressed Vial definition, Clippy, and both ARM images. Coverage measures host-testable Rust logic. The peripheral integration requires hardware.

1. Connect an SWD probe and one USB connector. For the first run use the SRAM ELF. The [ATSAM4S SRAM loader script](../../inputclub/keyboards/kira-rmk/tools/load-sram.sh) also works with Gemini's ATSAM4S8B. It requires Probe-rs, GDB, and the ARM binutils. Pass the SRAM ELF and the probe's `VID:PID:SERIAL` from `probe-rs list`.
2. With read/write access to the matching Linux USB node, run `python3 tools/qualify.py /sys/bus/usb/devices/3-1 --visual --keys --vial-write`. Substitute the actual sysfs path. The script verifies report descriptors, Boot/NKRO, consumer and system actions, HID-IO, VialRGB, both LED buses, and separate press/release debounce. Omitting `--vial-write` skips the temporary remap.
3. Cold start once on each USB connector, using one cable at a time. Check that the board enumerates as `308f:0015` and picks Rainbow Wave with clean preferences. Test suspend and resume on both connectors. Verify Fn-layer highlighting and each wave visually.
4. Run the script with `--dfu` last to check that HID-IO FlashMode enters the factory loader at `308f:0014`. The application uses the original loader marker and links at `0x00404000`. Validate flash installation with the factory loader before distribution. In the flash build, verify a Vial remap and a non-default RGB setting survive a cold boot, then restore and verify the original settings.

The flash image reserves two 4 KiB erase blocks at `0x0047a000` for Vial. The factory application area ends at `0x0047e000`. The SRAM variant uses volatile configuration and leaves flash untouched during ordinary tests.

HID-IO board command `0x1000` reads lighting/debounce status with payload `00`, sets zone RGB with `01 R G B` or `02 R G B`, and sets debounce with `03 press release` in milliseconds. The default is 5 ms for each edge, and each threshold can be set to 1–50 ms. Payload `04` reads the two LED bus errors. FlashMode is command `0x0016` with an empty payload.

Use the [shared USB release qualification runner](../../tools/README.md) to check USB reset, suspend, host and keyboard wake, and DFU on Linux.

Gemini and Kira share the SAM4S8B MPU setup. It guards the main stack and
marks SRAM execute-never outside subregions that contain executable code.
