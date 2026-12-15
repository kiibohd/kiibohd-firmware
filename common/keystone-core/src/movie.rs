// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Keystone IS31FL3743B adapters over `kiibohd-movie` (`kiibohd-core`).

pub use kiibohd_movie::*;

use crate::board_map::{FULLSIZE_LEDS, KeystoneVariant, TKL_LEDS};

/// Return verified `kiibohd-movie` capabilities for Keystone Fullsize or TKL.
pub const fn keystone_capabilities(variant: KeystoneVariant) -> MovieCapabilities {
    match variant {
        KeystoneVariant::Fullsize => KeyboardMovieTarget::KeystoneFullsize.capabilities(),
        KeystoneVariant::Tkl => KeyboardMovieTarget::KeystoneTkl.capabilities(),
    }
}

/// Render the currently presented `MovieCompositor` frame into Keystone's two-chip
/// IS31FL3743B `[Blue, Green, Red]` PWM buffers.
pub fn render_keystone_movie(
    compositor: &MovieCompositor<MAX_MOVIE_PIXELS>,
    variant: KeystoneVariant,
    chips: &mut [[u8; 198]; 2],
) {
    let table = match variant {
        KeystoneVariant::Fullsize => FULLSIZE_LEDS,
        KeystoneVariant::Tkl => TKL_LEDS,
    };
    compositor.render_mapped(|idx, r, g, b| {
        if let Some(led) = table.get(idx) {
            led.write_rgb(chips, r, g, b);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keystone_movie_adapter_writes_hardware_bgr_channels() {
        let mut comp = MovieCompositor::new(keystone_capabilities(KeystoneVariant::Tkl));
        let mut reply = [0u8; 16];
        comp.handle(
            cmd_id::MOVIE_SESSION,
            &[1, session_subcmd::START, 0xF4, 0x01, 128],
            0,
            &mut reply,
        );
        let sid = u16::from_le_bytes([reply[1], reply[2]]);
        let mut chunk = [0u8; 15];
        chunk[0] = 1;
        chunk[1..3].copy_from_slice(&sid.to_le_bytes());
        chunk[3..5].copy_from_slice(&1u16.to_le_bytes());
        chunk[5..7].copy_from_slice(&0u16.to_le_bytes());
        chunk[7] = 2;
        chunk[8] = PixelFormat::Rgb8 as u8;
        chunk[9..15].copy_from_slice(&[255, 0, 0, 0, 0, 255]);
        comp.handle(cmd_id::MOVIE_CHUNK, &chunk, 10, &mut reply);
        comp.handle(
            cmd_id::MOVIE_PRESENT,
            &[1, sid as u8, (sid >> 8) as u8, 1, 0],
            20,
            &mut reply,
        );
        let mut chips = [[0u8; 198]; 2];
        render_keystone_movie(&comp, KeystoneVariant::Tkl, &mut chips);
        assert_eq!(&chips[0][15..18], &[0, 0, 128]);
        assert_eq!(&chips[0][69..72], &[128, 0, 0]);
        assert_eq!(
            keystone_capabilities(KeystoneVariant::Fullsize).pixel_count,
            115
        );
    }
}
