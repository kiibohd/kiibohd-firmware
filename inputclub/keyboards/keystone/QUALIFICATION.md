# Keystone Qualification & Evidence Log

This document records the pinned repository revisions, verified firmware and bootloader
build budgets, schematic hardware inventory, live SAM4S Xplained Pro (`ATSAM4SD32C`)
silicon test results, host/simulator test counts, and pending physical Keystone hardware
qualification gates.

## 1. Repository Branches & Logical PR Slices

| Repository | Branch | Scope |
| --- | --- | --- |
| `kiibohd/kiibohd-bootloader` | `keystone/signed-dfu` | Signed Rust DFU bootloaders for Keystone Fullsize (`KSFS` / `308f:0026`) and TKL (`KSTK` / `308f:0028`) with safe active-LOW strobe & solenoid parking |
| `kiibohd/kiibohd-core` | `keystone/hall-pipeline` | Shared `no_std` Hall pipeline, normalized `0..=4000` travel, `SensorHealth`, manual actuation, intent engine (`CoexistWithDigital` / `ConsumeDigital`), and opt-in `AdaptiveKeyEstimator` (`Off` default) |
| `hid-io/hid-io-core` | `keystone/protocol-and-host` | Versioned HID-IO contract (`0x0060..0x0065`, `0x0070..0x0073`), `SimulatedKeystoneDevice`, `hid-io-tray` Keystone client + `keystone-cli`, profile manager, virtual gamepad mapper, creative-app adapter, and OS capability matrix |
| `kiibohd/kll-spec` | `keystone/analog-intent-spec` | Specification of `KLLAnalogFullScale`, `DepthPress`/`DepthRelease` crossings, `DepthIntentAtLeast`/`DepthIntentBelow` peak-intent bands, and action ownership |
| `kiibohd/kiibohd-firmware` | `keystone/baseline-and-fixes` | Baseline Hall matrix/ADC/scancode bugfixes, `PA16` solenoid boot parking, qualification runner (`tools/qualify_keystone.py`) |
| `kiibohd/kiibohd-firmware` | `keystone/core-and-settings` | Shared `common/keystone-core` crate: verified `pcb-next` LED maps (`[B,G,R]`), `PA29`/`PA30` strap decoder, crash-safe two-slot EFC0 settings journal, and golden-vector HID-IO state |
| `kiibohd/kiibohd-firmware` | `keystone/rtic-and-rmk` | Completed Keystone Fullsize/TKL RTIC targets (464 KiB flash map, MPU guard, GPBR DFU handoff, real lock LEDs, `hidio_send_irq` fix) + full `fullsize-rmk` and `tkl-rmk` RMK bring-up |
| `kiibohd/kiibohd-firmware` | `keystone/audio-and-movies` | Fixed-point 4-preset DACC percussive audio + SAM4S `TC0 Ch2`/`DACC` PDC driver, `0x0070..0x0073` backlit movie compositor + target matrix + host movie player, and factory diagnostics |

## 2. Final Build Budgets (`thumbv7em-none-eabi`, `--release`)

Unified ATSAM4S8B 512 KiB flash partition map:
- `0x0040_0000..0x0040_3fff` (16 KiB): Signed Rust DFU bootloader
- `0x0040_4000..0x0047_7fff` (464 KiB): Application image (RTIC or RMK)
- `0x0047_8000..0x0047_9fff` (8 KiB): Crash-safe two-slot Keystone settings journal
- `0x0047_a000..0x0047_bfff` (8 KiB): RMK Vial dynamic keymap storage
- `0x0047_c000..0x0047_dfff` (8 KiB): Bootloader signed update journal
- `0x0047_e000..0x0047_ffff` (8 KiB): Reserved / factory calibration

| Image | Variant | Flash (`text`) | Budget % | RAM (`bss`+`data`) | RAM % | Status |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `sam4s8b-dfu` (`flash-keystone-fs`) | Fullsize Bootloader | 15,364 B | 93.8% of 16 KiB | — | — | **PASS** (live DFU verified) |
| `sam4s8b-dfu` (`flash-keystone-tkl`) | TKL Bootloader | 15,372 B | 93.8% of 16 KiB | — | — | **PASS** (cross-build + unit tests) |
| `keystonefs` (RTIC) | Fullsize RTIC | 131,916 B | 27.8% of 464 KiB | 25,132 B | 19.2% of 128 KiB | **PASS** (stock + `intent-demo.kll`) |
| `keystonetkl` (RTIC) | TKL RTIC | 130,656 B | 27.5% of 464 KiB | 24,044 B | 18.3% of 128 KiB | **PASS** (stock + `intent-demo.kll`) |
| `keystone-fullsize-rmk` | Fullsize RMK | 157,352 B | 33.1% of 464 KiB | 20,348 B | 15.5% of 128 KiB | **PASS** (live SAM4SD32C verified) |
| `keystone-tkl-rmk` | TKL RMK | 156,296 B | 32.9% of 464 KiB | 19,740 B | 15.1% of 128 KiB | **PASS** (cross-build + host tests) |

## 3. Verified Schematic Hardware Matrix (`kiibohd/pcb-next`)

| Attribute | Keystone Fullsize | Keystone TKL |
| --- | --- | --- |
| MCU | `ATSAM4S8BA-AU` (QFP-64) | `ATSAM4S8BA-AU` (QFP-64) |
| Clock | 12 MHz crystal (`PB8`/`PB9`) | 12 MHz crystal (`PB8`/`PB9`) |
| 3.3 V LDO | `MIC5504-3.3YM5-TR` (300 mA) | `MIC5504-3.3YM5-TR` (300 mA) |
| `ADVREF` | `+3.3 V` via `250 Ω` + `0.1 µF` | `+3.3 V` via `250 Ω` + `0.1 µF` |
| USB runtime / DFU IDs | `308f:0027` / `308f:0026` | `308f:0029` / `308f:0028` |
| Hall sensors & matrix | `LC605 05ASR`, 22×6 (`S1..S115`), active-LOW P-MOSFET strobes (`DMG2301LK-7`, 1 kΩ pull-up) | `LC605 05ASR`, 18×6 (`S1..S94`), active-LOW P-MOSFET strobes (`DMG2301LK-7`, 1 kΩ pull-up) |
| ADC sense rows | `PA17–PA22` (`AD0,1,2,3,8,9`), `1N4148WT` + `3.9 kΩ` pulldown + `20 kΩ` series + opt `1 nF` | Same |
| Layout straps (`PA29`, `PA30`) | ANSI `(0,0)`, ISO `(0,1)`, JIS `(1,0)` | Same |
| RGB drivers | 2× `IS31FL3743B` on SPI (`PA11` CS0, `PA31` CS1, `PA15` SDB), `[B,G,R]` order | Same |
| Indicators | `LED2` (`U1` off 33), `LED3` (`U1` off 51), `LED118/119` yellow on `PA15` (active-LOW) | `LED2` (`U1` off 33), `LED3` (`U1` off 51), `LED97/98` yellow on `PA15` (active-LOW) |
| Optional audio (`+BUZZER`) | `BZ1` Murata `PKMCS0909E4000-R1` directly on `PB13` (`DAC0`) → `GND` | Same |
| Optional solenoid (`+SOLENOID`) | `L2` via `FDN327N` N-MOSFET on `PA16` (active-HIGH, parked LOW at boot) | Same |

## 4. Automated Test & Live Silicon Verification Summary

| Suite / Gate | Environment | Status | Evidence |
| --- | --- | --- | --- |
| `kiibohd-bootloader` unit tests (`rust-p256` & `compact-p256`) | Linux host | **PASS** | 22/22 passed |
| `kiibohd-hall-effect` pipeline, intent & adaptive tests | Linux host + `thumbv7em` check | **PASS** | 16/16 passed (`--features kll-core`) |
| `hid-io-protocol` Keystone wire & simulator tests | Linux host + `thumbv7em` check | **PASS** | 35/35 passed (golden vectors verified) |
| `hid-io-tray` + `keystone-cli` host tests | Linux host | **PASS** | 14/14 passed (12 lib + 2 tray) + simulator & live CLI verified |
| `common/keystone-core` unit tests + LLVM coverage | Linux host | **PASS** | 15/15 passed; **92.95% line / 94.80% region coverage** (all 6 modules >80%, gate ≥80%) |
| `fullsize-rmk` & `tkl-rmk` host tests | Linux host | **PASS** | 9/9 + 9/9 passed |
| `tools/test_qualify_*.py` & `tools/test_movie_player.py` | Linux host | **PASS** | 10/10 passed (all 3 movie demo clips + mono/LCD RGB16 backlight/interrupt cleanup) |
| SAM4S Xplained Pro (`ATSAM4SD32C`) DFU & Flash Smoke | Live silicon (J-Link + Beagle 12, port `3-1`) | **PASS** | `qualify-sam4s-dfu.py` PASS; `FLASH_SMOKE_RESULT=0x4b424c02` |
| SAM4S Xplained Pro signed `KSFS` bootloader + `keystone-fullsize-rmk` | Live silicon (port `3-1`) | **PASS** | Rejected `KSTK` (`exit=74`); accepted signed `KSFS`; enumerated `308f:0027` with Boot/NKRO + Aux + Vial/VialRGB + HID-IO; live `0x0000..0x0016`, `0x0060..0x0073`, live `0x0064` telemetry, live `keystone-cli` (`profile-export`/`import`, `gamepad-demo`), and `0x0016` DFU handoff back to `308f:0026` |
| SAM4S Xplained Pro cold-reboot EFC0 settings persistence | Live silicon (HID-IO `0x0062 Commit` + SWD reset) | **PASS** | Committed `1650/1350` (`gen=1`), hard-reset MCU, read back `default_press=1650, default_release=1350, generation=1` |
| SAM4S Xplained Pro live USB HID-IO backlit movie streaming | Live silicon (`tools/movie_player.py --hidraw`) | **PASS** | `connection-check` 40 frames (38.0 FPS), `comet` 48 frames (39.1 FPS), `two-zone-pulse` 42 frames (38.0 FPS) — 1,040 chunks / 130 frames, 0 errors |
| SAM4S Xplained Pro `TC0 Ch2` + `DACC` PDC 44.1 kHz playback | Live silicon (HID-IO `0x0065` + SWD) | **PASS** | `DACC_BLOCKS_SENT=6` (1,536 samples), `DACC_UNDERRUNS=0`, `MR=0x26000107`, `CHSR=0x1`, clean idle drain (`TCR=0, TNCR=0, PTSR=0`) |
| **Phase 9 Physical Keystone Fullsize & TKL Hardware Gates** | Physical Keystone PCBs | **PENDING** | Deferred until physical Keystone boards are on hand: PCB rev/polarity inventory, SWD backup, LC605 noise/travel/crosstalk sweep, per-key actuation/intent feel, physical `[B,G,R]` + `LED2`/`LED3` + `PA15` check, `BZ1` piezo acoustic check, `PA16` solenoid population check, USB suspend/remote-wake, cold boot & power-loss stress |
