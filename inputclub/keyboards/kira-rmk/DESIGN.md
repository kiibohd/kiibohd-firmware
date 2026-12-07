# Kira RMK firmware design

Kira uses a SAM4S8B with 512 KiB of flash and 128 KiB of SRAM. The board
crate owns the original 6 × 19 switch matrix, its 99 populated positions,
the two ISSI IS31FL3733 buses, and the USB adaptation for atsam4-hal.
The wiring and LED placement follow the [Kira KiCad project](https://github.com/kiibohd/pcb/tree/master/Kira)
and [original controller sources](https://github.com/kiibohd/controller/tree/master/Scan/Kira).

## Input and configuration

RMK runs the matrix and converts debounced transitions to key actions.
Before each column strobe, the board drains all six sense lines while
the columns are low, then returns the sense lines to input mode. The
PIO glitch filter stays enabled on those inputs. This matches the
factory scanner's protection against residual charge causing presses in
neighboring columns.
Separate press and release thresholds default to 5 ms. HID-IO can set
either threshold to 1–50 ms until reset. The compiled factory keymap
defines the base layout, Right Ctrl + Right Shift for the control layer,
and Right Ctrl + Right Alt for the lighting layer. Unassigned layer
positions fall through. Vial edits the four runtime layers, macros,
combos, and tap dances. Escape + Space is the Vial unlock chord.
Factory configuration is compiled from Rust. The target has no KLL
build or runtime dependency.

The application keeps four USB HID interfaces under VID/PID `308f:0013`.

| Interface | Reports and routing |
| --- | --- |
| Boot keyboard | Report protocol sends a 29-byte NKRO bitmap. Boot protocol sends the standard eight-byte six-key report. Host LED reports drive the three lock indicators. |
| Vial | Raw 32-byte configuration reports, including VialRGB v1 mode discovery, selection, and save. |
| HID-IO | Discovery, echo, board status, solid-zone colors, debounce, DFU entry, and outgoing mouse reports. A host component is needed to turn mouse reports into a virtual input device. |
| Consumer and system control | One native interrupt IN endpoint with distinct report IDs for consumer and system usages. The OS receives these directly. |

The SAM4S USB adapter bridges Embassy's current driver API to atsam4-hal.
It preserves the keyboard's control-transfer lock reports and handles Kira's
VialRGB commands on the existing Vial endpoints. Keyboard protocol
selection remains a standard host USB request. DFU entry writes the
original Kira backup-register marker before software reset. The board's
recessed reset switch also enters either loader.

## Lighting

Two asynchronous TWI PDC transactions write the two ISSI PWM frames.
The renderer uses the factory LED positions and palettes for Miami,
Rainbow, Pastel, and Kira waves, plus Orange Fade, static colors, and an
on-keyboard RGB test. The stock Vial GUI assigns fixed names to its
effect IDs. The [Kira controls guide](README.md#configuration) maps the
names shown in the GUI to the factory effects. Kira Wave is the factory
startup effect. Vial's Save command
persists the effect settings in RMK storage. The lock LEDs follow the USB
host independently of the effect. The LED drivers shut down while USB
is suspended or unconfigured.

## Flash layout and loader compatibility

| Inclusive addresses | Use |
| --- | --- |
| `0x00400000–0x00403fff` | Original C loader or Rust signed loader |
| `0x00404000–0x00479fff` | RMK application, up to 472 KiB |
| `0x0047a000–0x0047bfff` | RMK flash settings, including VialRGB |
| `0x0047c000–0x0047dfff` | Rust loader's signed update journal |
| `0x0047e000–0x0047ffff` | Legacy settings |

The same raw application is linked at `0x00404000` for every SAM4S8B
Kira. The early startup hands clock configuration back to the HAL if a
loader has left the master clock on a PLL. The flash build derives the USB
serial number from the MCU’s own ID at runtime. The SRAM and scratch
qualification builds have different link addresses and are for testing.

The **original C Kira loader** accepts the raw application through its
physical DFU entry and has room for it within its legacy application
partition. The C loader’s factory update path may clear the legacy
settings and its user-signature metadata. The **Rust signed loader**
accepts a signed bundle containing those same application bytes. A single
signed bundle works across Kiras whose Rust loaders trust the same release
key and whose stored version floors accept the bundle version. A board
enrolled with a different key needs a bundle signed by that key. The
earlier experimental SRAM-staging Rust loader has a 96 KiB payload limit
and cannot install this build.

Distribute the same raw application for factory DFU and a release-signed
bundle for Rust DFU. The update formats and SWD migration are documented
in the [Kira flashing guide](https://github.com/kiibohd/kiibohd-bootloader/blob/main/docs/kira-flashing.md).

## Main differences from the C application

- Vial remapping, macros, combos, tap dances, and flash settings replace
  KLL-based layout builds. Legacy settings stay separate from RMK's.
- The two factory layer chords and main control and lighting bindings are
  present. The C-only manual Boot/NKRO controls, legacy storage
  shortcuts, per-zone fade timing, layer highlighting, and pixel/channel
  diagnostics have no factory bindings in RMK.
- Lighting is exposed through VialRGB and HID-IO. The C console and
  matrix trace commands are separate legacy facilities. RMK provides
  adjustable press/release debounce and LED bus status over HID-IO.
- Media and system actions use native USB HID. The mouse path uses
  HID-IO. Vial is an additional HID interface.
- The original C bootloader remains a supported update route. The Rust
  loader adds authenticated application updates, SHA-256 flash readback,
  and a rollback floor. It recovers into signed DFU after an interrupted
  update or failed verification.
