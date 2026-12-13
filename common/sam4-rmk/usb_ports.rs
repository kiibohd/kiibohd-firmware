//! Select the second connector when the first does not enumerate.

pub struct UsbPorts {
    next_check: u32,
    settle_ms: u32,
    manual: Option<u32>,
}

impl UsbPorts {
    pub const fn new(now: u32) -> Self {
        Self {
            next_check: now.wrapping_add(1_000),
            settle_ms: 1_000,
            manual: None,
        }
    }

    /// Allow the USB terminal acknowledgement to leave before switching.
    pub fn request_switch(&mut self, now: u32) {
        self.manual = Some(now.wrapping_add(50));
    }

    /// A suspended host still owns the connector. Keep it selected so it can resume.
    pub fn should_switch(&mut self, now: u32, has_host: bool) -> bool {
        if let Some(deadline) = self.manual {
            if (now.wrapping_sub(deadline) as i32) < 0 {
                return false;
            }
            *self = Self::new(now);
            return true;
        }
        if has_host {
            *self = Self::new(now);
            return false;
        }
        if (now.wrapping_sub(self.next_check) as i32) < 0 {
            return false;
        }
        self.settle_ms = (self.settle_ms + 250).min(3_000);
        self.next_check = now.wrapping_add(self.settle_ms);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probes_both_ports_with_bounded_backoff() {
        let mut ports = UsbPorts::new(0);
        assert!(!ports.should_switch(999, false));
        let mut now = 1000;
        for delay in [1250, 1500, 1750, 2000, 2250, 2500, 2750, 3000, 3000] {
            assert!(ports.should_switch(now, false));
            now += delay;
            assert!(!ports.should_switch(now - 1, false));
        }
    }

    #[test]
    fn selected_host_holds_port_until_it_is_gone() {
        let mut ports = UsbPorts::new(0);
        assert!(ports.should_switch(1_000, false));
        assert!(!ports.should_switch(10_000, true));
        assert!(!ports.should_switch(10_999, false));
        assert!(ports.should_switch(11_000, false));
    }

    #[test]
    fn deadline_handles_counter_wrap() {
        let mut ports = UsbPorts::new(u32::MAX - 500);
        assert!(!ports.should_switch(u32::MAX, false));
        assert!(!ports.should_switch(498, false));
        assert!(ports.should_switch(499, false));
    }
}
