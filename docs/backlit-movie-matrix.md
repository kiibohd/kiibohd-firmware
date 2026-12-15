# HID-IO Backlit Movie Support Matrix

This matrix inventories every maintained backlit keyboard target in `kiibohd-firmware`
for the HID-IO movie protocol (`0x0070 MovieCapabilities`, `0x0071 MovieSession`,
`0x0072 MovieChunk`, `0x0073 MoviePresent`) alongside legacy direct LED streaming
(`0x0021 PixelSetting`, `0x0026 DirectSet`).

## Protocol Overview

- **Logical frame contract:** The host queries `0x0070 MovieCapabilities` to discover
  the board's topology (`RgbMatrix`, `ZoneRgb`, `MonoMatrix`, or `GlobalDimming`),
  native pixel format (`Rgb8` or `Mono8`), pixel count, max FPS, and max chunk size
  (48 bytes per 64-byte HID-IO packet).
- **Atomic presentation & safety:** Firmware stages incoming `0x0072 MovieChunk`
  packets in an off-screen buffer and promotes them atomically on `0x0073 MoviePresent`,
  applying brightness capping and preserving hardware lock indicators (`NumLock`,
  `CapsLock`, `ScrollLock`).
- **Automatic restoration:** On explicit `0x0071 Stop`, idle timeout (`250 ms..30 s`),
  USB Suspend, disconnect, or DFU entry, firmware terminates the session and restores
  normal board lighting automatically.
- **Shared `no_std` compositor (`kiibohd-movie` in `kiibohd-core`):**
  Provides the reusable `MovieCompositor` (`RgbMatrix`, `ZoneRgb`, `MonoMatrix`,
  `GlobalDimming`), the `St7565LcdCompositor` (`MonoLcd` 128×32 / 256×32 1-bit
  page-packed GDDRAM with 2×2 Bayer dithering), and `KeyboardMovieTarget`
  capability profiles for every Input Club and Hexgears backlit/LCD keyboard.
  Keystone-specific IS31FL3743B adapters live in
  [`common/keystone-core/src/movie.rs`](../common/keystone-core/src/movie.rs).

## Maintained Backlit Firmware Targets

| Board | Runtime(s) | MCU | LED Driver / Topology | Native Format | Pixel / Channel Count | Legacy `0x0021`/`0x0026` | Movie `0x0070..0x0073` | Validation Status |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Keystone Fullsize** | RMK | ATSAM4S8B | 2× IS31FL3743B SPI (`RgbMatrix`, `[B,G,R]`) | `Rgb8` | 115 keys (+ `LED2`/`LED3` preserved) | N/A | Implemented (`MovieCompositor`) | Host unit tests + SAM4S Xplained Pro silicon (`0x0070..0x0073`); physical Keystone LED check pending |
| **Keystone TKL** | RMK | ATSAM4S8B | 2× IS31FL3743B SPI (`RgbMatrix`, `[B,G,R]`) | `Rgb8` | 94 keys (+ `LED2`/`LED3` preserved) | N/A | Implemented (`MovieCompositor`) | Host unit tests + firmware cross-build; physical Keystone LED check pending |
| **Keystone Fullsize / TKL** | RTIC | ATSAM4S8B | 2× IS31FL3743B SPI (`RgbMatrix`, `[B,G,R]`) | `Rgb8` | 115 / 94 keys (+ `LED2`/`LED3` preserved) | Supported (`issi_spi.rs`) | Shared compositor ready (`keystone-core::movie`) | Cross-builds green; RTIC `kiibohd-hid-io` v0.1.8 wire hookup follows `hid-io-protocol` release |
| **Input Club Kira** | RTIC / RMK | ATSAM4S8B | 2× IS31FL3733 I2C (`RgbMatrix` + underglow) | `Rgb8` | 99 keys + 26 underglow (125) | Supported (RTIC) | `kiibohd-movie` (`KeyboardMovieTarget::Kira`) | Core crate profile & tests passing; firmware wire-up ready |
| **Hexgears Gemini Dusk/Dawn** | RTIC / RMK | ATSAM4S8B | 2× IS31FL3733 I2C (`RgbMatrix` + underglow) | `Rgb8` | 87 keys + 32 underglow (119) | Supported (RTIC) | `kiibohd-movie` (`KeyboardMovieTarget::HexgearsGemini`) | Core crate profile & tests passing; firmware wire-up ready |
| **Input Club K-Type** | RTIC / RMK | MK20DX256 | 2× IS31FL3733 I2C (`RgbMatrix` + underglow) | `Rgb8` | 87 keys + 32 underglow (119) | Supported (RTIC) | `kiibohd-movie` (`KeyboardMovieTarget::KType`) | Core crate profile & tests passing (MK20 target) |
| **Input Club WhiteFox** | RTIC / RMK | MK20DX256 | IS31FL3731 I2C (`MonoMatrix`) | `Mono8` | 68 keys | Supported (RTIC) | `kiibohd-movie` (`KeyboardMovieTarget::WhiteFox`) | Core crate profile & tests passing (MK20 target) |
| **Infinity 60% LED** | RTIC / RMK | MK20DX256 | IS31FL3731 I2C (`MonoMatrix`) | `Mono8` | 61 keys | Supported (RTIC) | `kiibohd-movie` (`KeyboardMovieTarget::Infinity60Led`) | Core crate profile & tests passing (MK20 target) |
| **Infinity ErgoDox (Switch LEDs)** | RTIC / RMK | MK20DX256 | IS31FL3731 I2C (`MonoMatrix`) | `Mono8` | 38 keys / half | N/A | `kiibohd-movie` (`KeyboardMovieTarget::InfinityErgoDoxBacklight`) | Core crate profile & tests passing (MK20 target) |
| **Infinity ErgoDox (ST7565R LCDs)** | RTIC / RMK | MK20DX256 | ST7565R SPI (`MonoLcd`) + 3×16-bit FTM0 RGB LCD backlight | `Mono1BitPage` (5) + per-frame `Rgb16` (48-bit) / `Rgb8` (24-bit) on `0x0073` | 128×32 (512 B) / half or 256×32 (1024 B) dual + per-frame RGB16 backlight | N/A | `kiibohd-movie` (`St7565LcdCompositor` + `LcdBacklightColor`) | Core crate page compositor, 2×2 Bayer dithering, and atomic per-frame RGB8/RGB16/DualRGB16 backlight tested |

## Host Movie Player

Use [`tools/movie_player.py`](../tools/movie_player.py) to play
deterministic demo scenes from `tools/rgb_movie_demos/preview.py` or local video files
(via `ffmpeg`) over HID-IO on any supported RGB, monochrome backlight, or LCD keyboard:

```sh
# Simulated verification (no hardware required)
python3 tools/movie_player.py --scene connection-check --simulate
python3 tools/movie_player.py --scene comet --simulate --topology mono
python3 tools/movie_player.py --scene comet --simulate --topology lcd
python3 tools/movie_player.py --scene two-zone-pulse --simulate

# Live USB HID-IO device (Linux hidraw)
python3 tools/movie_player.py --scene comet --hidraw /dev/hidraw12 --brightness 180
```
