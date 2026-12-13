# Kira RMK firmware

This standalone Cargo workspace targets the Input Club Kira's ATSAM4S8B.
The firmware uses the original 6 × 19 switch matrix, with 99 populated
positions. USB exposes one keyboard interface with 29-byte NKRO reports in
report protocol and eight-byte reports in boot protocol, a Vial interface,
a HID-IO interface, and RMK's standard composite HID interface. Mouse,
consumer, and system reports share one interrupt IN endpoint and reach
the OS through its native HID driver.

Two IS31FL3733 controllers drive key backlighting, underglow, and the dedicated
Num Lock, Caps Lock, and Scroll Lock indicators. Both controllers use
ATSAM4 TWI PDC transfers. The lock indicators follow the host's HID LED
reports. VialRGB controls the selected effect, brightness, and speed. HID-IO
can switch to solid colors and set each zone independently. The firmware powers down the LED drivers
while USB is suspended or unconfigured.

Start in this directory so Cargo loads the RMK event settings from
`.cargo/config.toml`.

```sh
rustup target add --toolchain stable thumbv7em-none-eabi
cargo +stable build --locked --release --target thumbv7em-none-eabi
arm-none-eabi-objcopy -O binary target/thumbv7em-none-eabi/release/kira-rmk kira-rmk.bin
cargo +stable test --locked --no-default-features
```

For line coverage, install the stable toolchain's `llvm-tools-preview`
component and run `tools/coverage.sh`. CI requires 75% line coverage of the
host-testable Kira library and builds both target images.

The [design and compatibility guide](DESIGN.md) describes the flash layout,
USB interfaces, and differences from the factory firmware.

Kira RMK uses the same Cortex-M4 MPU setup as Kira RTIC, including a main-stack
guard and execute-never SRAM subregions. The SRAM qualification build keeps
its executable sections available. See [Kira CPU memory protection](../kira/README.md#cpu-memory-protection).

## Configuration

Use Vial to edit the four-layer keymap. Its unlock chord is **Escape + Space**.
On the factory map, hold **Right Ctrl + Right Shift** for the control layer
or **Right Ctrl + Right Alt** for the lighting layer. Unassigned positions
fall through to the base layer. Layer 3 is free for remapping.

- The control layer has media, display brightness, sleep and wake, and the
  original international and language bindings. Esc enters DFU. The host
  selects Boot or NKRO through USB's HID protocol request.
- The lighting layer offers mode cycling on F7, key and underglow color
  presets on F1/F2, brightness on −/=, speed on Page Down/Page Up, off on
  Delete, resume on Home, pause on End, gamma on Backslash, and the LED test
  on Keypad Enter. Esc resets the effect and its settings.

The stock Vial Lighting panel uses fixed effect names. This table maps them
to the factory palettes and effects shipped with Kira. The wave modes keep
their factory palettes. Vial’s color picker applies to Solid Color.

| Vial effect | Kira effect |
| --- | --- |
| Solid Color | Static RGB |
| Breathing | Orange fade-in |
| Cycle Left Right | Rainbow wave |
| Hue Breathing | Pastel wave |
| Hue Pendulum | Miami wave |
| Hue Wave | Kira wave |

Kira Wave is the factory startup effect. Use **Save** in Vial’s Lighting
panel to persist the selected effect, color, brightness, and speed. The flash build stores these alongside remaps in the
existing RMK settings region at `0x0047a000–0x0047bfff`. The signed loader's
update journal and the legacy settings occupy the final 16 KiB. Debounce
changes are volatile. The qualification build runs from SRAM with volatile
settings.

For host commands, use normal single-report HID-IO framing. The Kira extension
uses command `0x1000`.

| Payload bytes | Operation |
| --- | --- |
| `00` | Return format version, LED driver mask, lock mask, key RGB, underglow RGB, press debounce, release debounce |
| `01 R G B` | Set key backlighting |
| `02 R G B` | Set underglow |
| `03 press release` | Set separate debounce times, each 1–50 ms |
| `04` | Return the last error for each LED bus. Zero means no error |

The default is 5 ms on both edges. Use the qualification script's keyboard
test with the switch fully released between presses. Increase the affected
edge's debounce if an old switch repeatedly produces extra transitions.
Status bits 0 and 1 indicate that the matching TWI driver accepted the current
PWM frame. Check the lights visually to verify their position and color.

The HID-IO `FlashMode` command (`0x0016`, empty payload) acknowledges the
request, then reboots Kira into its existing DFU loader. The physical reset
button under the board remains available. Kira's bootloader may require a
signed firmware image.

## Hardware qualification

Connect Kira's USB port and MCU-Link or another CMSIS-DAP SWD probe. The SRAM
build exercises the same RMK matrix, USB, HID-IO, Vial, and LED code with
volatile keymap storage. It avoids writes to the firmware and configuration
partitions.

```sh
rustup target add --toolchain nightly thumbv7em-none-eabi
RUSTFLAGS='-Zlocation-detail=none -Zfmt-debug=none' \
  cargo +nightly build --locked --release --target thumbv7em-none-eabi \
  --no-default-features --features sram-qualification --target-dir target/sram
probe-rs list
tools/load-sram.sh target/sram/thumbv7em-none-eabi/release/kira-rmk VID:PID:SERIAL
```

Keep the debugger running and use a second terminal for the Linux host test.
The script needs read/write access to Kira's node under `/dev/bus/usb`. It
claims the test interfaces and restores the Linux HID driver when it exits. Substitute
Kira's USB port for `3-1`.

```sh
python3 tools/qualify.py /sys/bus/usb/devices/3-1 --factory-map --vial-write --visual --keys --aux-keys --dfu
```

Disconnect the SWD ribbon from Kira while leaving its own USB cable attached
before checking lighting. Kira shares the second LED bus with debug-header
signals. The ribbon can hold SDA low. The SRAM program continues to run after
disconnecting SWD.

The host test checks USB interface layout and report descriptors, HID-IO
discovery and a full-size echo, IN and OUT endpoint halt and recovery, Vial
identity and layout, both LED buses, host lock masks in both keyboard
protocols, and debounce adjustments. Run `--vial-write` to remap a key and
restore it. The prompts for `--visual` and `--keys` qualify LED color and
location and real keyboard reports, including seven simultaneous keys.
VialRGB qualification enumerates the stock effect IDs and selects and reads
back each mode. Use `--matrix-row` to check for phantom presses while
holding Z, M, or K. Use `--aux-keys` to check native press and release reports
from the factory volume and sleep shortcuts while the test claims the
interface. Run `--dfu` last to verify that the loader enumerates as
`308f:0012`.

### Vial persistence from flash

The factory C loader can install the raw RMK application through USB DFU.
The Rust single-slot loader installs a signed bundle of the same application.
The older experimental Rust SRAM-staging loader accepts up to 96 KiB.
For a storage test with that loader, the `flash-qualification` build links
the same firmware at `0x00430000` for a storage test started through SWD.
Kira keeps its installed signed application and bootloader throughout
this test. [Kira bootloader](https://github.com/kiibohd/kiibohd-bootloader)

Back up all 512 KiB of Kira's flash over SWD and check that the scratch
image's address range and the settings sectors are erased on the test
keyboard before programming.

```sh
cargo +stable build --locked --release --target thumbv7em-none-eabi \
  --features flash-qualification
arm-none-eabi-objcopy -O binary target/thumbv7em-none-eabi/release/kira-rmk kira-qualification.bin
probe-rs download kira-qualification.bin --chip ATSAM4S8B --probe VID:PID:SERIAL \
  --protocol swd --format bin --base-address 0x00430000 --restore-unwritten --verify
probe-rs gdb --chip ATSAM4S8B --probe VID:PID:SERIAL --protocol swd \
  --reset-halt --gdb-connection-string 127.0.0.1:1339
```

In GDB, start the flash qualification image. Repeat this step after
each cold boot to launch it again.

```text
target extended-remote 127.0.0.1:1339
set $sp = *(unsigned int *)0x00430000
set $pc = *(unsigned int *)0x00430004
continue
```

Run the following from a second terminal with read/write access to Kira's Vial
`hidraw` node. Cold boot and restart the qualification image through SWD
between each command. The test records the original binding before editing it.

```sh
python3 tools/qualify_vial_persistence.py /sys/bus/usb/devices/3-1 /tmp/kira-vial.json prepare
python3 tools/qualify_vial_persistence.py /sys/bus/usb/devices/3-1 /tmp/kira-vial.json check-and-restore
python3 tools/qualify_vial_persistence.py /sys/bus/usb/devices/3-1 /tmp/kira-vial.json check-restored
```

Restore the scratch and settings sectors from the verified backup when
qualification is complete. Include an enumeration and typing check on
another host and measure current draw with lighting at maximum and suspended
before releasing Kira firmware.

Kira builds with published `atsam4-hal 0.5.1`. The USB adapter bridges the
HAL's Embassy USB driver 0.2 to RMK's 0.3 stack. It uses endpoint state and
halt controls from
[atsam4-hal PR #93](https://github.com/atsam-rs/atsam4-hal/pull/93).
The two TWI controllers use the final-byte fix from
[atsam4-hal PR #94](https://github.com/atsam-rs/atsam4-hal/pull/94).
The original wiring and LED channel map are documented in
[the Kira schematics](https://github.com/kiibohd/pcb/tree/master/Kira) and
[the original controller firmware](https://github.com/kiibohd/controller/tree/master/Scan/Kira).

## Releases

Push a tag named `kira-rmk-vX.Y.Z` on a commit containing this workflow.
After build checks pass, GitHub publishes `kira-rmk.bin` for the original C
loader, `kira-rmk-signed.bin` for the Rust loader configured with the release
public key, and `SHA256SUMS` for both. Signed update versions encode the tag as
`major × 1,000,000 + minor × 1,000 + patch`. Keep minor and patch below 1,000
and increase the version for each release.

The signing key is available to the release job through the `kira-release`
GitHub Actions environment. A Rust loader enrolled with a different key
requires an update signed with its enrolled key.
See the [bootloader flashing guide](https://github.com/kiibohd/kiibohd-bootloader/blob/kira/single-slot-dfu/docs/kira-flashing.md).

## Upstream RMK follow-up

- [ ] Qualify opt-in BLE NKRO on a BLE keyboard before opening the upstream
  PR. Exercise a chord larger than six keys, release, reconnect, and the
  feature-disabled report format.

Use the [shared USB release qualification runner](../../../tools/README.md) to check USB reset, suspend, host and keyboard wake, and DFU on Linux.
