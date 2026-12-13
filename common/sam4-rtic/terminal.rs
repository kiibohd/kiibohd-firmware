//! Board maintenance commands transported over the HID-IO terminal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    Debounce { press: u8, release: u8 },
    DebounceStatus,
    PortSwap,
}

impl Command {
    pub fn parse(line: &str) -> Option<Self> {
        let mut words = line.split_ascii_whitespace();
        let command = match words.next()? {
            "portUSB" => Self::PortSwap,
            "debounce" => {
                let Some(press) = words.next() else {
                    return Some(Self::DebounceStatus);
                };
                let press = press.parse().ok()?;
                let release = match words.next() {
                    Some(value) => value.parse().ok()?,
                    None => press,
                };
                if !(1..=50).contains(&press) || !(1..=50).contains(&release) {
                    return None;
                }
                Self::Debounce { press, release }
            }
            _ => return None,
        };
        words.next().is_none().then_some(command)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn accepts_factory_commands_and_rejects_invalid_arguments() {
        assert_eq!(Command::parse("portUSB\r\n"), Some(Command::PortSwap));
        assert_eq!(Command::parse("debounce"), Some(Command::DebounceStatus));
        assert_eq!(
            Command::parse("debounce 6"),
            Some(Command::Debounce {
                press: 6,
                release: 6
            })
        );
        assert_eq!(
            Command::parse("debounce 1 50"),
            Some(Command::Debounce {
                press: 1,
                release: 50
            })
        );
        for line in [
            "",
            "portUSB extra",
            "debounce 0",
            "debounce 4 51",
            "debounce x",
            "debounce 4 y",
            "debounce 4 8 9",
            "reset",
        ] {
            assert_eq!(Command::parse(line), None);
        }
    }
}
