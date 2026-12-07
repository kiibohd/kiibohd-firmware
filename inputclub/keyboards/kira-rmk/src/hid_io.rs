//! Single-report HID-IO framing and Kira control.

pub const REPORT_SIZE: usize = 64;
pub const REPORT_DESCRIPTOR: &[u8] = &[
    0x06, 0x1c, 0xff, 0x0a, 0x00, 0x11, 0xa1, 0x01, // HID-IO application
    0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x40, 0x09, 0x01, 0x91,
    0x02, // 64-byte output
    0x09, 0x02, 0x81, 0x02, // 64-byte input
    0xc0,
];

use crate::lighting::{Lighting, Mode};

const COMMANDS: [u8; 8] = [0, 0, 1, 0, 2, 0, 0x16, 0];
pub type Report = [u8; REPORT_SIZE];

/// Handle the single-report subset of HID-IO. See the packet layout in
/// hid-io-core's hid-io-protocol crate. Length includes the two-byte command ID.
pub fn respond(report: &[u8], state: &mut State) -> Option<Report> {
    let mut reply = [0; REPORT_SIZE];
    if report.first() == Some(&0x60) {
        reply[0] = 0x60;
        return Some(reply);
    }

    let [header, length, id_low, id_high, ..] = *report else {
        return None;
    };
    let length = usize::from(length);
    if header != 0 || !(2..=REPORT_SIZE - 2).contains(&length) {
        return None;
    }

    let command = u16::from_le_bytes([id_low, id_high]);
    let data = report.get(4..length + 2)?;
    let (mut ack, mut prefix) = (true, None);
    let status;
    let payload: &[u8] = match (command, data) {
        (0, []) => &COMMANDS,
        (1, property) => {
            let property = property.first().copied().unwrap_or(0);
            prefix = Some(property);
            match property {
                0x04 => b"Kira",
                0x07 => b"ATSAM4S8B",
                0x08 => b"kiibohd-firmware (RMK)",
                0x09 => env!("CARGO_PKG_VERSION").as_bytes(),
                0x0a => b"Input Club",
                _ => {
                    ack = false;
                    &[]
                }
            }
        }
        (2, bytes) => bytes,
        (0x16, []) => {
            state.dfu_requested = true;
            &[0, 0]
        }
        // Board extension. Keep it out of SupportedIds for protocol clients
        // that deserialize that list as a closed enum.
        (0x1000, [0]) => {
            let [kr, kg, kb] = state.lighting.keys;
            let [ur, ug, ub] = state.lighting.underglow;
            status = [
                1,
                state.led_ready,
                state.lighting.locks,
                kr,
                kg,
                kb,
                ur,
                ug,
                ub,
                state.press_ms,
                state.release_ms,
            ];
            &status
        }
        (0x1000, [1, r, g, b]) => {
            state.lighting.keys = [*r, *g, *b];
            state.lighting.mode = Mode::Solid;
            &[]
        }
        (0x1000, [2, r, g, b]) => {
            state.lighting.underglow = [*r, *g, *b];
            state.lighting.mode = Mode::Solid;
            &[]
        }
        (0x1000, [3, press @ 1..=50, release @ 1..=50]) => {
            state.press_ms = *press;
            state.release_ms = *release;
            &[]
        }
        (0x1000, [4]) => &state.led_errors,
        (0x16, _) => {
            ack = false;
            &[1]
        }
        _ => {
            ack = false;
            &[]
        }
    };

    let prefix_len = usize::from(prefix.is_some());
    let payload_start = 4 + prefix_len;
    reply[0] = if ack { 0x20 } else { 0x40 };
    reply[1] = (2 + prefix_len + payload.len()) as u8;
    reply[2..4].copy_from_slice(&[id_low, id_high]);
    if let Some(property) = prefix {
        reply[4] = property;
    }
    reply[payload_start..payload_start + payload.len()].copy_from_slice(payload);
    Some(reply)
}

#[derive(Clone, Copy)]
pub struct State {
    pub lighting: Lighting,
    pub led_ready: u8,
    pub led_errors: [u8; 2],
    pub press_ms: u8,
    pub release_ms: u8,
    pub dfu_requested: bool,
}

impl Default for State {
    fn default() -> Self {
        Self {
            lighting: Lighting::default(),
            led_ready: 0,
            led_errors: [0; 2],
            press_ms: 5,
            release_ms: 5,
            dfu_requested: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn supported_ids_and_device_name_follow_hid_io_framing() {
        let ids = respond(&[0, 2, 0, 0], &mut State::default()).unwrap();
        assert_eq!(ids[..12], [0x20, 10, 0, 0, 0, 0, 1, 0, 2, 0, 0x16, 0]);

        let name = respond(&[0, 3, 1, 0, 4], &mut State::default()).unwrap();
        assert_eq!(&name[..9], b"\x20\x07\x01\x00\x04Kira");
        assert!(name[9..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn test_packet_echoes_a_full_report_without_fragmenting() {
        let mut request = [0xab; REPORT_SIZE];
        request[..4].copy_from_slice(&[0, 62, 2, 0]);
        let reply = respond(&request, &mut State::default()).unwrap();
        request[0] = 0x20;
        assert_eq!(reply, request);
    }

    #[test]
    fn unsupported_commands_receive_nak_and_malformed_frames_are_dropped() {
        let reply = respond(&[0, 2, 0x17, 0], &mut State::default()).unwrap();
        assert_eq!(reply[..4], [0x40, 2, 0x17, 0]);
        for malformed in [
            &[][..],
            &[0],
            &[0, 2],
            &[0, 1, 2],
            &[0, 63, 2, 0],
            &[0x10, 2, 2, 0],
            &[0xa0, 2, 2, 0],
        ] {
            assert!(respond(malformed, &mut State::default()).is_none());
        }
    }

    #[test]
    fn board_controls_validate_debounce_and_preserve_independent_zones() {
        let mut state = State::default();
        state.led_ready = 3;
        state.led_errors = [0, 5];
        let errors = respond(&[0, 3, 0, 0x10, 4], &mut state).unwrap();
        assert_eq!(&errors[..6], &[0x20, 4, 0, 0x10, 0, 5]);
        let before = state.lighting.underglow;
        assert_eq!(
            respond(&[0, 6, 0, 0x10, 1, 100, 200, 250], &mut state).unwrap()[0],
            0x20
        );
        assert_eq!(state.lighting.keys, [100, 200, 250]);
        assert_eq!(state.lighting.underglow, before);
        assert_eq!(
            respond(&[0, 5, 0, 0x10, 3, 0, 51], &mut state).unwrap()[0],
            0x40
        );
        assert_eq!((state.press_ms, state.release_ms), (5, 5));
        assert_eq!(
            respond(&[0, 5, 0, 0x10, 3, 50, 1], &mut state).unwrap()[0],
            0x20
        );
        let status = respond(&[0, 3, 0, 0x10, 0], &mut state).unwrap();
        assert_eq!(
            &status[..15],
            &[0x20, 13, 0, 0x10, 1, 3, 0, 100, 200, 250, 0, 20, 64, 50, 1]
        );
    }

    #[test]
    fn flash_mode_requires_an_empty_request() {
        let mut state = State::default();
        assert_eq!(respond(&[0, 3, 0x16, 0, 1], &mut state).unwrap()[0], 0x40);
        assert!(!state.dfu_requested);
        let ack = respond(&[0, 2, 0x16, 0], &mut state).unwrap();
        assert_eq!(&ack[..6], &[0x20, 4, 0x16, 0, 0, 0]);
        assert!(state.dfu_requested);
    }
}
