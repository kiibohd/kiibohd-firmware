//! Column-at-a-time scanner for the factory 19 × 6 Gemini matrix.
use core::convert::Infallible;
use embedded_hal::digital::{InputPin, OutputPin};
use kll_core::{TriggerEvent, trigger::Phro};

use crate::{
    debounce::Debounce,
    layout::{COLS, ROWS, USAGES},
};

pub const DEFAULT_DEBOUNCE_MS: u8 = 6;

pub struct Matrix<C, R> {
    cols: [C; COLS],
    rows: [R; ROWS],
    debounce: Debounce<ROWS, COLS>,
    pressed: [[bool; COLS]; ROWS],
    changed_at: [[u32; COLS]; ROWS],
    column: usize,
    wake_requested: bool,
    tick: u32,
    pub press_ms: u8,
    pub release_ms: u8,
}

impl<C: OutputPin<Error = Infallible>, R: InputPin<Error = Infallible>> Matrix<C, R> {
    pub fn new(mut cols: [C; COLS], rows: [R; ROWS]) -> Self {
        for col in &mut cols {
            col.set_low().unwrap();
        }
        cols[0].set_high().unwrap();
        Self {
            cols,
            rows,
            debounce: Debounce::new(),
            pressed: [[false; COLS]; ROWS],
            changed_at: [[0; COLS]; ROWS],
            column: 0,
            wake_requested: false,
            tick: 0,
            press_ms: DEFAULT_DEBOUNCE_MS,
            release_ms: DEFAULT_DEBOUNCE_MS,
        }
    }

    pub fn scan(&mut self, now_ms: u32) -> ([Option<TriggerEvent>; ROWS], bool) {
        let column = self.column;
        let mut events = [None; ROWS];
        for (row, event) in events.iter_mut().enumerate() {
            if USAGES[row][column] == 0 {
                continue;
            }
            let sampled = self.rows[row].is_high().unwrap();
            let pressed = &mut self.pressed[row][column];
            let timestamp = &mut self.changed_at[row][column];
            let threshold = if *pressed {
                self.release_ms
            } else {
                self.press_ms
            };
            let last_state = self.tick.wrapping_sub(*timestamp);
            let state = if self
                .debounce
                .update((row, column), *pressed, sampled, now_ms, threshold)
            {
                let state = Phro::from_state(*pressed, sampled);
                self.wake_requested |= state == Phro::Press;
                *pressed = sampled;
                *timestamp = self.tick;
                state
            } else if *pressed {
                Phro::Hold
            } else {
                continue;
            };
            *event = Some(TriggerEvent::Switch {
                index: (1 + row * COLS + column) as u16,
                state,
                last_state,
            });
        }
        self.cols[column].set_low().unwrap();
        self.column = (column + 1) % COLS;
        self.cols[self.column].set_high().unwrap();
        let complete = self.column == 0;
        if complete {
            self.tick = self.tick.wrapping_add(1);
        }
        (events, complete)
    }
}

impl<C, R> Matrix<C, R> {
    /// Consume the wake request once, independently of pending USB reports.
    pub fn take_wake_request(&mut self) -> bool {
        core::mem::take(&mut self.wake_requested)
    }

    pub fn event_at(&self, index: usize) -> Option<TriggerEvent> {
        let position = index
            .checked_sub(1)
            .filter(|position| *position < ROWS * COLS)?;
        let (row, col) = (position / COLS, position % COLS);
        if USAGES[row][col] == 0 {
            return None;
        }
        let state = if self.pressed[row][col] {
            Phro::Hold
        } else {
            Phro::Off
        };
        Some(TriggerEvent::Switch {
            index: index as u16,
            state,
            last_state: self.tick.wrapping_sub(self.changed_at[row][col]),
        })
    }
}
