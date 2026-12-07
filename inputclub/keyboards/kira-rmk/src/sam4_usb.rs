//! Compatibility between the HAL's Embassy USB driver 0.2 and RMK's 0.3 API.
use atsam4_hal::udp::embassy as hal;
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_usb::driver as usb;
use hal::driver::{
    Bus as _, ControlPipe as _, Driver as _, Endpoint as _, EndpointIn as _, EndpointOut as _,
};
use kira_rmk::vial_rgb;
use rmk::embassy_futures::select::{Either, select};

// RMK owns the 32-byte Vial IN/OUT pair and echoes unsupported RGB commands.
// Remember the corresponding OUT request so definition and keymap replies
// with similar bytes are never mistaken for lighting commands.
static VIAL_RGB_REPLY: AtomicBool = AtomicBool::new(false);

pub struct Driver<'d>(pub hal::Driver<'d>);

pub struct Bus<'d> {
    bus: hal::Bus<'d>,
    control: hal::ControlPipe<'d>,
    event: Option<usb::Event>,
    setup: [u8; 8],
    lock_leds: Option<u8>,
}

pub struct Endpoint<E>(E);

fn old_addr(addr: usb::EndpointAddress) -> hal::driver::EndpointAddress {
    let dir = if addr.is_in() {
        hal::driver::Direction::In
    } else {
        hal::driver::Direction::Out
    };
    hal::driver::EndpointAddress::from_parts(addr.index(), dir)
}

fn old_type(kind: usb::EndpointType) -> Result<hal::driver::EndpointType, usb::EndpointAllocError> {
    match kind {
        usb::EndpointType::Bulk => Ok(hal::driver::EndpointType::Bulk),
        usb::EndpointType::Interrupt => Ok(hal::driver::EndpointType::Interrupt),
        _ => Err(usb::EndpointAllocError),
    }
}

impl<'d> usb::Driver<'d> for Driver<'d> {
    type Bus = Bus<'d>;
    type EndpointIn = Endpoint<hal::InEndpoint<'d>>;
    type EndpointOut = Endpoint<hal::OutEndpoint<'d>>;

    fn start(self, control_max_packet_size: u16) -> Self::Bus {
        let (bus, control) = self.0.start(control_max_packet_size);
        Bus {
            bus,
            control,
            event: None,
            setup: [0; 8],
            lock_leds: None,
        }
    }

    fn alloc_endpoint_in(
        &mut self,
        config: &usb::EndpointConfig,
    ) -> Result<Self::EndpointIn, usb::EndpointAllocError> {
        self.0
            .alloc_endpoint_in(
                old_type(config.ep_type)?,
                config.addr.map(old_addr),
                config.max_packet_size,
                config.interval.full_speed_b_interval(config.ep_type),
            )
            .map(Endpoint)
            .map_err(|_| usb::EndpointAllocError)
    }

    fn alloc_endpoint_out(
        &mut self,
        config: &usb::EndpointConfig,
    ) -> Result<Self::EndpointOut, usb::EndpointAllocError> {
        self.0
            .alloc_endpoint_out(
                old_type(config.ep_type)?,
                config.addr.map(old_addr),
                config.max_packet_size,
                config.interval.full_speed_b_interval(config.ep_type),
            )
            .map(Endpoint)
            .map_err(|_| usb::EndpointAllocError)
    }
}

fn bus_event(event: hal::driver::Event) -> usb::Event {
    match event {
        hal::driver::Event::Reset => usb::Event::Reset(usb::Speed::Full),
        hal::driver::Event::Suspend => usb::Event::Suspend,
        hal::driver::Event::Resume => usb::Event::Resume,
        hal::driver::Event::PowerDetected => usb::Event::PowerDetected,
        hal::driver::Event::PowerRemoved => usb::Event::PowerRemoved,
    }
}

fn read_error(error: hal::driver::EndpointError) -> usb::EndpointError {
    match error {
        hal::driver::EndpointError::BufferOverflow => usb::EndpointError::BufferOverflow,
        hal::driver::EndpointError::Disabled => usb::EndpointError::Disabled,
    }
}

async fn control<T>(
    bus: &mut hal::Bus<'_>,
    event: &mut Option<usb::Event>,
    transfer: impl Future<Output = T>,
) -> Result<T, usb::EndpointDisabledError> {
    if event.is_some() {
        return Err(usb::EndpointDisabledError);
    }
    match select(bus.poll(), transfer).await {
        Either::First(pending) => {
            *event = Some(bus_event(pending));
            Err(usb::EndpointDisabledError)
        }
        Either::Second(result) => Ok(result),
    }
}

impl usb::Bus for Bus<'_> {
    async fn enable(&mut self) {
        self.bus.enable().await;
    }
    async fn disable(&mut self) {
        self.bus.disable().await;
    }

    async fn poll(&mut self) -> usb::Event {
        if let Some(event) = self.event.take() {
            return event;
        }
        match select(self.bus.poll(), self.control.setup()).await {
            Either::First(event) => bus_event(event),
            Either::Second(setup) => {
                self.setup = setup;
                self.lock_leds = None;
                usb::Event::Setup(setup)
            }
        }
    }

    fn control_max_packet_size(&self) -> usize {
        self.control.max_packet_size()
    }

    async fn control_data_out(&mut self, buf: &mut [u8]) -> Result<usize, usb::EndpointError> {
        let max = self.control.max_packet_size();
        let mut length = 0;
        for packet in buf.chunks_mut(max) {
            let count = control(
                &mut self.bus,
                &mut self.event,
                self.control.data_out(packet, length == 0, false),
            )
            .await?
            .map_err(read_error)?;
            length += count;
            if count < max {
                break;
            }
        }
        // Interface 0 is the RMK boot keyboard. RMK's current SET_REPORT
        // handler acknowledges the control-path output without publishing it.
        if self.setup == [0x21, 9, 0, 2, 0, 0, 1, 0] && length == 1 {
            self.lock_leds = Some(buf[0] & 7);
        }
        Ok(length)
    }

    async fn control_data_in(
        &mut self,
        data: &[u8],
        needs_zlp: bool,
    ) -> Result<(), usb::EndpointDisabledError> {
        let max = self.control.max_packet_size();
        let zlp = data.is_empty() || (needs_zlp && data.len().is_multiple_of(max));
        let count = data.len().div_ceil(max) + usize::from(zlp);
        let packets = data.chunks(max).chain(zlp.then_some(&[][..]));
        for (index, packet) in packets.enumerate() {
            control(
                &mut self.bus,
                &mut self.event,
                self.control.data_in(packet, index == 0, index + 1 == count),
            )
            .await?
            .map_err(|_| usb::EndpointDisabledError)?;
        }
        Ok(())
    }

    async fn control_accept(&mut self) {
        let accepted = control(&mut self.bus, &mut self.event, self.control.accept())
            .await
            .is_ok();
        if let Some(leds) = self.lock_leds.take().filter(|_| accepted) {
            super::board(|state| state.lighting.locks = leds);
        }
    }
    async fn control_reject(&mut self) {
        self.lock_leds = None;
        self.control.reject().await;
    }
    async fn control_accept_set_address(&mut self, addr: u8) {
        let _ = control(
            &mut self.bus,
            &mut self.event,
            self.control.accept_set_address(addr),
        )
        .await;
    }
    async fn endpoint_set_enabled(&mut self, addr: usb::EndpointAddress, enabled: bool) {
        self.bus.endpoint_set_enabled(old_addr(addr), enabled);
    }
    fn endpoint_is_enabled(&mut self, addr: usb::EndpointAddress) -> bool {
        self.bus.endpoint_is_enabled(old_addr(addr))
    }
    async fn endpoint_set_stalled(&mut self, addr: usb::EndpointAddress, stalled: bool) {
        self.bus.endpoint_set_stalled(old_addr(addr), stalled);
    }
    fn endpoint_is_stalled(&mut self, addr: usb::EndpointAddress) -> bool {
        self.bus.endpoint_is_stalled(old_addr(addr))
    }
    async fn remote_wakeup(&mut self) -> Result<(), usb::Unsupported> {
        self.bus.remote_wakeup().await.map_err(|_| usb::Unsupported)
    }
}

fn endpoint_info(old: &hal::driver::EndpointInfo) -> usb::EndpointInfo {
    let dir = if old.addr.is_in() {
        usb::Direction::In
    } else {
        usb::Direction::Out
    };
    let ep_type = match old.ep_type {
        hal::driver::EndpointType::Interrupt => usb::EndpointType::Interrupt,
        hal::driver::EndpointType::Bulk => usb::EndpointType::Bulk,
        _ => unreachable!("only interrupt and bulk endpoints are allocated"),
    };
    usb::EndpointInfo::new(
        usb::EndpointAddress::from_parts(old.addr.index(), dir),
        ep_type,
        old.max_packet_size,
        usb::EndpointInterval::from_ms(old.interval_ms),
    )
}

macro_rules! impl_endpoint {
    ($kind:ident) => {
        impl usb::Endpoint for Endpoint<hal::$kind<'_>> {
            fn info(&self) -> usb::EndpointInfo {
                endpoint_info(hal::driver::Endpoint::info(&self.0))
            }

            async fn wait_enabled(&mut self) {
                hal::driver::Endpoint::wait_enabled(&mut self.0).await;
            }

            fn is_enabled(&self) -> bool {
                self.0.is_enabled()
            }

            fn is_stalled(&self) -> bool {
                self.0.is_stalled()
            }

            async fn set_stalled(&mut self, stalled: bool) {
                self.0.set_stalled(stalled);
            }
        }
    };
}

impl_endpoint!(InEndpoint);
impl_endpoint!(OutEndpoint);

impl usb::EndpointOut for Endpoint<hal::OutEndpoint<'_>> {
    async fn read_transfer(&mut self, buf: &mut [u8]) -> Result<usize, usb::EndpointError> {
        let max = usize::from(self.0.info().max_packet_size);
        if buf.is_empty() {
            return self.0.read(buf).await.map_err(read_error);
        }
        let mut length = 0;
        for packet in buf.chunks_mut(max) {
            let count = self.0.read(packet).await.map_err(read_error)?;
            length += count;
            if count < max {
                break;
            }
        }
        if max == vial_rgb::REPORT_SIZE {
            VIAL_RGB_REPLY.store(vial_rgb::is_request(&buf[..length]), Ordering::Relaxed);
        }
        Ok(length)
    }
}

impl usb::EndpointIn for Endpoint<hal::InEndpoint<'_>> {
    async fn write_transfer(
        &mut self,
        data: &[u8],
        needs_zlp: bool,
    ) -> Result<(), usb::EndpointDisabledError> {
        let max = usize::from(self.0.info().max_packet_size);
        let mut reply = [0; vial_rgb::REPORT_SIZE];
        let data = if max == vial_rgb::REPORT_SIZE
            && VIAL_RGB_REPLY.swap(false, Ordering::Relaxed)
            && vial_rgb::is_request(data)
        {
            reply.copy_from_slice(data);
            if reply[0] == 0x09 {
                if !super::save_rgb().await {
                    reply[0] = 0xff;
                }
            } else {
                super::board(|state| vial_rgb::respond(&mut reply, &mut state.lighting));
            }
            &reply[..]
        } else {
            data
        };
        let zlp = data.is_empty() || (needs_zlp && data.len().is_multiple_of(max));
        for packet in data.chunks(max).chain(zlp.then_some(&[][..])) {
            self.0
                .write(packet)
                .await
                .map_err(|_| usb::EndpointDisabledError)?;
        }
        Ok(())
    }
}
