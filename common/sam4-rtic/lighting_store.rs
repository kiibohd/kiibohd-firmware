//! Power-loss-tolerant storage for keyboard lighting settings.

use embedded_storage::nor_flash::NorFlash;

pub use crate::LIGHTING_SETTINGS_LENGTH as SETTINGS_LENGTH;
use crate::{LIGHTING_RECORD_LENGTH as RECORD_LENGTH, LIGHTING_SETTINGS_MAGIC as MAGIC};
const BODY_LENGTH: usize = RECORD_LENGTH - 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Record {
    generation: u32,
    settings: [u8; SETTINGS_LENGTH],
}

impl Record {
    fn encode(self) -> [u8; RECORD_LENGTH] {
        let mut bytes = [0; RECORD_LENGTH];
        bytes[..4].copy_from_slice(&MAGIC);
        bytes[4..8].copy_from_slice(&self.generation.to_le_bytes());
        bytes[8..8 + SETTINGS_LENGTH].copy_from_slice(&self.settings);
        let crc = crc32(&bytes[..BODY_LENGTH]);
        bytes[BODY_LENGTH..].copy_from_slice(&crc.to_le_bytes());
        bytes
    }

    fn decode(bytes: [u8; RECORD_LENGTH]) -> Option<Self> {
        if bytes[..4] != MAGIC || bytes[BODY_LENGTH..] != crc32(&bytes[..BODY_LENGTH]).to_le_bytes()
        {
            return None;
        }
        Some(Self {
            generation: u32::from_le_bytes(bytes[4..8].try_into().unwrap()),
            settings: bytes[8..8 + SETTINGS_LENGTH].try_into().unwrap(),
        })
    }
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let low = 0_u32.wrapping_sub(crc & 1);
            crc = (crc >> 1) ^ (low & 0xedb8_8320);
        }
    }
    !crc
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    Flash(E),
    Verify,
}

/// Expects a flash view containing two reserved erase sectors, starting at offset zero.
pub struct LightingStore<F>(F);

impl<F: NorFlash> LightingStore<F> {
    pub fn new(flash: F) -> Self {
        const { assert!(8 + SETTINGS_LENGTH <= BODY_LENGTH) };
        assert!(flash.capacity() >= 2 * F::ERASE_SIZE);
        assert!(RECORD_LENGTH.is_multiple_of(F::WRITE_SIZE));
        assert!(RECORD_LENGTH.is_multiple_of(F::READ_SIZE));
        assert!(F::ERASE_SIZE >= RECORD_LENGTH);
        Self(flash)
    }

    fn read(&mut self, offset: u32) -> Result<Option<Record>, Error<F::Error>> {
        let mut bytes = [0; RECORD_LENGTH];
        self.0.read(offset, &mut bytes).map_err(Error::Flash)?;
        Ok(Record::decode(bytes))
    }

    fn latest(&mut self) -> Result<Option<(u32, Record)>, Error<F::Error>> {
        let second = F::ERASE_SIZE as u32;
        let left = self.read(0)?;
        let right = self.read(second)?;
        Ok(match (left, right) {
            (Some(a), Some(b)) if (b.generation.wrapping_sub(a.generation) as i32) > 0 => {
                Some((second, b))
            }
            (Some(a), _) => Some((0, a)),
            (_, Some(b)) => Some((second, b)),
            _ => None,
        })
    }

    pub fn load(&mut self) -> Result<Option<[u8; SETTINGS_LENGTH]>, Error<F::Error>> {
        Ok(self.latest()?.map(|(_, record)| record.settings))
    }

    pub fn save(&mut self, settings: [u8; SETTINGS_LENGTH]) -> Result<(), Error<F::Error>> {
        let erase = F::ERASE_SIZE as u32;
        let (offset, generation) = match self.latest()? {
            Some((_, current)) if current.settings == settings => return Ok(()),
            Some((previous, current)) => (erase - previous, current.generation.wrapping_add(1)),
            None => (0, 0),
        };
        let record = Record {
            generation,
            settings,
        };
        self.0.erase(offset, offset + erase).map_err(Error::Flash)?;
        self.0
            .write(offset, &record.encode())
            .map_err(Error::Flash)?;
        if self.read(offset)? != Some(record) {
            return Err(Error::Verify);
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "lighting_store_tests.rs"]
mod tests;
