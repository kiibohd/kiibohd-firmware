# Keystone Baseline & Qualification Evidence Log

This document records the pinned repository baseline, build budgets, schematic
hardware inventory, and open physical qualification gates for Keystone Fullsize
and Keystone TKL (RTIC and RMK).

## 1. Baseline Repository Revisions

| Repository | Revision / Branch | Notes |
| --- | --- | --- |
| `kiibohd/kiibohd-firmware` | `4284ef1` (`main` baseline) | Branch `keystone/baseline-and-fixes` adds schematic fixes and qualification runner. |
| `kiibohd/kiibohd-bootloader` | `b56ac4f` (`main` baseline) | Adding Keystone Fullsize (`KSFS`) and TKL (`KSTK`) targets to `boards/sam4s8b`. |
| `kiibohd/kiibohd-core` | `2c5a8898` (locked in `Cargo.lock`) | Shared `kll-core`, `kiibohd-hall-effect`, `kiibohd-hid-io`, `kiibohd-usb`. |
| `atsam-rs/atsam4-hal` | `0.6.0` | ATSAM4S8B / ATSAM4SD32C HAL (`adc`, `dacc`, `spi`, `udp`, `embassy-usb`). |
| `kiibohd/pcb-next` | `HEAD` (`Keystone/`, `KeystoneTKL/`) | Verified KiCad schematics, netlists, and PCBs. |
| `kiibohd/controller-next` | `Keystone`, `Keystone_Bootloader`, `HETest`, `HETest2` | Audited for hardware safety, ADC timing, DAC prototype, and RGB maps. |

## 2. Baseline RTIC Build Budgets (`thumbv7em-none-eabi`, `--release`)

Flash application budget with the 16 KiB bootloader, 16 KiB RTIC+RMK settings,
and 8 KiB signed update journal is **464 KiB (475,136 bytes)** at `0x00404000–0x00477fff`.
SRAM budget is **128 KiB (131,072 bytes)** at `0x20000000–0x2001ffff`.

| Image | Variant | Flash (`text`) | RAM (`bss`+`uninit`+`data`) | Status |
| --- | --- | ---: | ---: | --- |
| `keystonefs` (baseline stock, pre-fix) | Fullsize RTIC | 124,892 B | 23,852 B | Reproducible build |
| `keystonetkl` (baseline stock, pre-fix) | TKL RTIC | 124,472 B | 22,788 B | Reproducible build |
| `keystonefs` (stock, post-Phase 1 fixes) | Fullsize RTIC | 125,960 B | 23,680 B | Full `S1..S115` map + bugfixes |
| `keystonetkl` (stock, post-Phase 1 fixes) | TKL RTIC | 124,440 B | 22,616 B | Post-Phase 1 bugfixes |
| `keystonefs` (intent-demo) | Fullsize RTIC | 124,856 B | 23,680 B | Verified CI build |
| `keystonetkl` (intent-demo) | TKL RTIC | 124,648 B | 22,616 B | Verified CI build |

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

## 4. Hardware & Validation Gate Log

| Gate | Environment | Status | Evidence |
| --- | --- | --- | --- |
| Baseline RTIC cross-builds (stock + intent-demo) | Linux CI / local host | **PASS** | Section 2 budgets above |
| Qualification runner (`tools/qualify_keystone.py`) | Simulated CI | **PASS** | `tools/test_qualify_keystone.py` |
| SAM4S Xplained Pro (`ATSAM4SD32C`, J-Link + Beagle 12) | Attached dev board | **IN PROGRESS** | Phase 1b bootloader / Phase 4 RMK / Phase 5 DACC |
| Keystone Fullsize & TKL physical prototypes | Hardware unavailable | **PENDING** | Deferred to Phase 9 (all physical gates marked `pending`) |
