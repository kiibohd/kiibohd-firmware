/// Tracks uninterrupted samples of the opposite level, separately for each switch.
pub struct Debounce<const ROWS: usize, const COLS: usize> {
    since: [[Option<u32>; COLS]; ROWS],
}

impl<const ROWS: usize, const COLS: usize> Debounce<ROWS, COLS> {
    pub const fn new() -> Self {
        Self {
            since: [[None; COLS]; ROWS],
        }
    }

    pub fn update(
        &mut self,
        position: (usize, usize),
        stable: bool,
        sampled: bool,
        now_ms: u32,
        threshold_ms: u8,
    ) -> bool {
        let since = &mut self.since[position.0][position.1];
        if stable == sampled {
            *since = None;
            return false;
        }
        let start = *since.get_or_insert(now_ms);
        if now_ms.wrapping_sub(start) < u32::from(threshold_ms) {
            return false;
        }
        *since = None;
        true
    }
}

impl<const ROWS: usize, const COLS: usize> Default for Debounce<ROWS, COLS> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::Debounce;

    #[test]
    fn interrupted_press_and_separate_release_thresholds() {
        let mut debounce = Debounce::<1, 1>::new();
        assert!(!debounce.update((0, 0), false, true, 0, 5));
        assert!(!debounce.update((0, 0), false, false, 4, 5));
        assert!(!debounce.update((0, 0), false, true, 7, 5));
        assert!(!debounce.update((0, 0), false, true, 11, 5));
        assert!(debounce.update((0, 0), false, true, 12, 5));
        assert!(!debounce.update((0, 0), true, false, 13, 9));
        assert!(!debounce.update((0, 0), true, false, 21, 9));
        assert!(debounce.update((0, 0), true, false, 22, 9));
    }

    #[test]
    fn simultaneous_switches_survive_timestamp_wrap() {
        let mut debounce = Debounce::<1, 2>::new();
        assert!(!debounce.update((0, 0), false, true, u32::MAX - 1, 4));
        assert!(!debounce.update((0, 1), false, true, 0, 4));
        assert!(debounce.update((0, 0), false, true, 2, 4));
        assert!(!debounce.update((0, 1), false, true, 2, 4));
        assert!(debounce.update((0, 1), false, true, 4, 4));
    }
}
