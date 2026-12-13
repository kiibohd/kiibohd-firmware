use super::*;
use embedded_storage::nor_flash::{ErrorType, NorFlashError, NorFlashErrorKind, ReadNorFlash};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Failure;

impl NorFlashError for Failure {
    fn kind(&self) -> NorFlashErrorKind {
        NorFlashErrorKind::Other
    }
}

#[derive(Clone, Copy, Default)]
enum Fault {
    #[default]
    None,
    Read,
    Erase,
    TornWrite,
    SilentCorruption,
}

struct Flash {
    bytes: [u8; 2 * RECORD_LENGTH],
    fault: Fault,
}

impl Flash {
    fn blank() -> Self {
        Self {
            bytes: [0xff; 2 * RECORD_LENGTH],
            fault: Fault::None,
        }
    }
}

impl ErrorType for Flash {
    type Error = Failure;
}

impl ReadNorFlash for Flash {
    const READ_SIZE: usize = 4;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Failure> {
        if matches!(self.fault, Fault::Read) {
            return Err(Failure);
        }
        let offset = offset as usize;
        bytes.copy_from_slice(&self.bytes[offset..offset + bytes.len()]);
        Ok(())
    }

    fn capacity(&self) -> usize {
        self.bytes.len()
    }
}

impl NorFlash for Flash {
    const WRITE_SIZE: usize = 8;
    const ERASE_SIZE: usize = RECORD_LENGTH;

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Failure> {
        let offset = offset as usize;
        let length = if matches!(self.fault, Fault::TornWrite) {
            8
        } else {
            bytes.len()
        };
        let dest = &mut self.bytes[offset..offset + length];
        assert!(dest.iter().all(|&byte| byte == 0xff));
        dest.copy_from_slice(&bytes[..length]);
        match self.fault {
            Fault::TornWrite => Err(Failure),
            Fault::SilentCorruption => {
                dest[11] ^= 1;
                Ok(())
            }
            _ => Ok(()),
        }
    }

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Failure> {
        if matches!(self.fault, Fault::Erase) {
            return Err(Failure);
        }
        self.bytes[from as usize..to as usize].fill(0xff);
        Ok(())
    }
}

#[test]
fn blank_round_trip_and_unchanged_save() {
    let mut store = LightingStore::new(Flash::blank());
    assert_eq!(store.load(), Ok(None));
    for i in 1..=3 {
        let settings = [i; SETTINGS_LENGTH];
        store.save(settings).unwrap();
        assert_eq!(store.load(), Ok(Some(settings)));
        store.0.fault = Fault::Erase;
        assert_eq!(store.save(settings), Ok(()));
        store.0.fault = Fault::None;
    }
}

#[test]
fn failed_save_preserves_previous_settings() {
    for fault in [
        Fault::Read,
        Fault::Erase,
        Fault::TornWrite,
        Fault::SilentCorruption,
    ] {
        let mut store = LightingStore::new(Flash::blank());
        let previous = [1; SETTINGS_LENGTH];
        store.save(previous).unwrap();
        store.0.fault = fault;
        let expected = if matches!(fault, Fault::SilentCorruption) {
            Error::Verify
        } else {
            Error::Flash(Failure)
        };
        assert_eq!(store.save([2; SETTINGS_LENGTH]), Err(expected));
        store.0.fault = Fault::None;
        assert_eq!(store.load(), Ok(Some(previous)));
    }
}

#[test]
fn generation_wrap_and_crc_corruption() {
    assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    let mut flash = Flash::blank();
    let old = Record {
        generation: u32::MAX,
        settings: [3; SETTINGS_LENGTH],
    };
    flash.bytes[..RECORD_LENGTH].copy_from_slice(&old.encode());
    let mut store = LightingStore::new(flash);
    store.save([4; SETTINGS_LENGTH]).unwrap();
    assert_eq!(store.load(), Ok(Some([4; SETTINGS_LENGTH])));
    store.0.bytes[0] ^= 1;
    assert_eq!(store.load(), Ok(Some([4; SETTINGS_LENGTH])));
    store.0.bytes[0] ^= 1;
    store.0.bytes[RECORD_LENGTH + 8] ^= 1;
    assert_eq!(store.load(), Ok(Some(old.settings)));
    store.0.bytes[0] ^= 1;
    assert_eq!(store.load(), Ok(None));
}
