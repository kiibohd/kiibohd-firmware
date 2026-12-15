// Copyright 2026 Input Club / Kiibohd Contributors
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

//! Single-report HID-IO responder for Keystone RMK (`0x0000..0x0016` + `0x0060..0x0065` + `0x0070..0x0073`),
//! reusing `keystone_core::protocol::KeystoneHostState` so RTIC, RMK, and `hid-io-protocol`
//! share byte-for-byte identical framing and golden vectors.

use keystone_core::{
    audio::AudioEngine,
    board_map::{KeystoneVariant, PhysicalLayout},
    movie::MovieCompositor,
    protocol::{HostAction, KeystoneHostState, RuntimeKind},
    settings::{KeystoneSettings, SettingsFlash, SettingsJournal},
};
pub use kiibohd_hid_io::single_report::{REPORT_DESCRIPTOR, REPORT_SIZE, Report};
use kiibohd_hid_io::single_report::{Request, reply, sync};

/// Supported HID-IO command IDs advertised via `0x0000` (`SupportedIds`).
const SUPPORTED_COMMANDS: [u8; 26] = [
    0x00, 0x00, // 0x0000 SupportedIds
    0x01, 0x00, // 0x0001 GetInfo
    0x02, 0x00, // 0x0002 TestPacket
    0x16, 0x00, // 0x0016 FlashMode
    0x60, 0x00, // 0x0060 AnalogCapabilities
    0x61, 0x00, // 0x0061 AnalogHealth
    0x62, 0x00, // 0x0062 SettingsTransaction
    0x63, 0x00, // 0x0063 AnalogTelemetryControl
    0x65, 0x00, // 0x0065 AudioControl
    0x70, 0x00, // 0x0070 MovieCapabilities
    0x71, 0x00, // 0x0071 MovieSession
    0x72, 0x00, // 0x0072 MovieChunk
    0x73, 0x00, // 0x0073 MoviePresent
];

/// Result of handling one incoming 64-byte HID-IO report.
pub struct HidIoOutcome {
    pub report: Option<Report>,
    pub action: HostAction,
}

/// Complete host-facing Keystone RMK HID-IO context.
pub struct KeystoneHidIo {
    pub board_name: &'static str,
    pub fw_version: &'static str,
    pub host: KeystoneHostState,
}

impl KeystoneHidIo {
    pub fn new(
        board_name: &'static str,
        fw_version: &'static str,
        variant: KeystoneVariant,
        layout: PhysicalLayout,
        audio_populated: bool,
        initial_settings: KeystoneSettings,
        generation: u32,
    ) -> Self {
        Self {
            board_name,
            fw_version,
            host: KeystoneHostState::new(
                variant,
                layout,
                RuntimeKind::Rmk,
                audio_populated,
                initial_settings,
                generation,
            ),
        }
    }

    pub fn respond<F: SettingsFlash>(
        &mut self,
        report: &[u8],
        now_ms: u32,
        movie: &mut MovieCompositor,
        audio: Option<&mut AudioEngine>,
        journal: Option<&mut SettingsJournal<F>>,
    ) -> HidIoOutcome {
        let Some(req) = Request::decode(report) else {
            return HidIoOutcome {
                report: None,
                action: HostAction::None,
            };
        };
        let (command, data) = match req {
            Request::Sync => {
                return HidIoOutcome {
                    report: Some(sync()),
                    action: HostAction::None,
                };
            }
            Request::Command { id, payload } => (id, payload),
        };

        let mut buf = [0u8; 60];
        let mut ack = true;
        let mut prefix = None;
        let mut action = HostAction::None;

        let payload: &[u8] = match command {
            0x0000 if data.is_empty() => &SUPPORTED_COMMANDS,
            0x0001 => {
                let prop = data.first().copied().unwrap_or(0);
                prefix = Some(prop);
                match prop {
                    0x04 => self.board_name.as_bytes(),
                    0x07 => b"ATSAM4S8B",
                    0x08 => b"kiibohd-firmware (RMK)",
                    0x09 => self.fw_version.as_bytes(),
                    0x0a => b"Input Club",
                    _ => {
                        ack = false;
                        &[]
                    }
                }
            }
            0x0002 => data,
            0x0016 => {
                if data.is_empty() {
                    action = HostAction::EnterDfu;
                    &[0, 0]
                } else {
                    ack = false;
                    &[1]
                }
            }
            0x0060..=0x0065 => {
                let (len, act) = self
                    .host
                    .handle_with_audio(command, data, &mut buf, audio, journal);
                action = act;
                &buf[..len]
            }
            0x0070..=0x0073 => {
                let len = movie.handle(command, data, now_ms, &mut buf);
                &buf[..len]
            }
            _ => {
                ack = false;
                &[]
            }
        };

        HidIoOutcome {
            report: reply(command, ack, prefix, payload),
            action,
        }
    }

    /// Build a single-report `0x0064` telemetry notification packet if keys are subscribed.
    pub fn build_telemetry_report(
        &mut self,
        device_time_ms: u32,
        travel_lookup: impl Fn(u16) -> u16,
    ) -> Option<Report> {
        let mut payload = [0u8; 64];
        let len = self
            .host
            .build_telemetry_frame(device_time_ms, travel_lookup, &mut payload)?;
        if len > 60 {
            return None;
        }
        // Packet type = Data (0x00), 16-bit ID = 0x0064
        let mut out = [0u8; REPORT_SIZE];
        out[0] = 0x00;
        out[1] = (len + 2) as u8;
        out[2..4].copy_from_slice(&0x0064u16.to_le_bytes());
        out[4..4 + len].copy_from_slice(&payload[..len]);
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use keystone_core::settings::{SLOT_BYTES, SettingsError};

    struct DummyFlash;
    impl SettingsFlash for DummyFlash {
        fn read_slot(&self, _slot: usize, buf: &mut [u8; SLOT_BYTES]) -> Result<(), SettingsError> {
            buf.fill(0xFF);
            Ok(())
        }
        fn erase_slot(&mut self, _slot: usize) -> Result<(), SettingsError> {
            Ok(())
        }
        fn program_slot(
            &mut self,
            _slot: usize,
            _offset: usize,
            _data: &[u8],
        ) -> Result<(), SettingsError> {
            Ok(())
        }
    }

    #[test]
    fn capabilities_and_dfu_follow_hid_io_wire_contract() {
        use keystone_core::movie::keystone_capabilities;
        let mut movie = MovieCompositor::new(keystone_capabilities(KeystoneVariant::Fullsize));
        let mut audio = AudioEngine::default();
        let mut hidio = KeystoneHidIo::new(
            "Keystone FS",
            "0.1.0",
            KeystoneVariant::Fullsize,
            PhysicalLayout::Ansi,
            true,
            KeystoneSettings::factory_default(),
            0,
        );

        // 0x0060 AnalogCapabilities v1
        let out = hidio.respond::<DummyFlash>(
            &[0x00, 3, 0x60, 0x00, 0x01],
            0,
            &mut movie,
            Some(&mut audio),
            None,
        );
        let rep = out.report.unwrap();
        assert_eq!(rep[0], 0x20); // ACK
        assert_eq!(rep[1], 26); // 2 byte ID + 24 byte payload
        assert_eq!(&rep[2..4], &[0x60, 0x00]);
        let expected: [u8; 24] = [
            0x00, 0x01, 0x01, 0x01, 0x00, 0x02, 0x01, 0x00, 0x73, 0x00, 0xa0, 0x0f, 0x28, 0x00,
            0x0c, 0x04, 0xff, 0x03, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00,
        ];
        assert_eq!(&rep[4..28], &expected);

        // 0x0065 StreamStart + StreamChunk over HID-IO
        let rate = 11_025u16.to_le_bytes();
        let start = hidio.respond::<DummyFlash>(
            &[0x00, 8, 0x65, 0x00, 1, 0x04, rate[0], rate[1], 1, 200],
            0,
            &mut movie,
            Some(&mut audio),
            None,
        );
        assert_eq!(start.report.unwrap()[4], 0x00);
        let chunk = hidio.respond::<DummyFlash>(
            &[0x00, 8, 0x65, 0x00, 1, 0x05, 128, 200, 220, 180],
            0,
            &mut movie,
            Some(&mut audio),
            None,
        );
        let crep = chunk.report.unwrap();
        assert_eq!(crep[4], 0x00);
        assert_eq!(u16::from_le_bytes([crep[5], crep[6]]), 4);

        // 0x0016 FlashMode
        let dfu = hidio.respond::<DummyFlash>(
            &[0x00, 2, 0x16, 0x00],
            0,
            &mut movie,
            Some(&mut audio),
            None,
        );
        assert_eq!(dfu.action, HostAction::EnterDfu);
        assert_eq!(dfu.report.unwrap()[0], 0x20);
    }

    #[test]
    fn telemetry_subscription_builds_valid_64_byte_frame() {
        use keystone_core::{movie::keystone_capabilities, protocol::Status};
        let mut movie = MovieCompositor::new(keystone_capabilities(KeystoneVariant::Tkl));
        let mut hidio = KeystoneHidIo::new(
            "Keystone TKL",
            "0.1.0",
            KeystoneVariant::Tkl,
            PhysicalLayout::Ansi,
            false,
            KeystoneSettings::factory_default(),
            0,
        );
        // Subscribe to S1 and S2
        let sub = hidio.respond::<DummyFlash>(
            &[0x00, 8, 0x63, 0x00, 1, 2, 1, 0, 2, 0],
            0,
            &mut movie,
            None,
            None,
        );
        assert_eq!(sub.report.unwrap()[4], Status::Ok as u8);

        let pkt = hidio.build_telemetry_report(500, |sw| sw * 500).unwrap();
        assert_eq!(pkt[0], 0x00);
        assert_eq!(pkt[1], 22); // 2 + 12 + 2*4
        assert_eq!(&pkt[2..4], &[0x64, 0x00]);
        assert_eq!(pkt[4 + 8], 1); // FULL_SNAPSHOT
        assert_eq!(pkt[4 + 9], 2); // 2 keys
    }
}
