//! Compatibility between the HAL's Embassy USB driver 0.2 and RMK's 0.3 API.
use core::{cell::RefCell, future::poll_fn};
use cortex_m::interrupt::{self, Mutex};
use embassy_usb::driver as usb;
use embassy_usb_driver_02 as old;
use mk20dx_hal::usb::embassy as hal;
use old::{
    Bus as _, ControlPipe as _, Driver as _, Endpoint as _, EndpointIn as _, EndpointOut as _,
};
use rmk::embassy_futures::select::{Either, select};

// The 0.3 API allows endpoint handles to access bus halt/enable operations.
static BUS: Mutex<RefCell<Option<hal::Bus>>> = Mutex::new(RefCell::new(None));

fn bus<T>(f: impl FnOnce(&mut hal::Bus) -> T) -> T {
    interrupt::free(|cs| f(BUS.borrow(cs).borrow_mut().as_mut().unwrap()))
}

pub struct Driver(pub hal::Driver);

pub struct Bus {
    control: hal::ControlPipe,
    event: Option<usb::Event>,
}

pub struct Endpoint(hal::Endpoint);

fn old_addr(addr: usb::EndpointAddress) -> old::EndpointAddress {
    let dir = if addr.is_in() {
        old::Direction::In
    } else {
        old::Direction::Out
    };
    old::EndpointAddress::from_parts(addr.index(), dir)
}

fn old_type(kind: usb::EndpointType) -> Result<old::EndpointType, usb::EndpointAllocError> {
    match kind {
        usb::EndpointType::Bulk => Ok(old::EndpointType::Bulk),
        usb::EndpointType::Interrupt => Ok(old::EndpointType::Interrupt),
        _ => Err(usb::EndpointAllocError),
    }
}

impl<'d> usb::Driver<'d> for Driver {
    type Bus = Bus;
    type EndpointIn = Endpoint;
    type EndpointOut = Endpoint;

    fn start(self, control_max_packet_size: u16) -> Self::Bus {
        let (bus, control) = self.0.start(control_max_packet_size);
        interrupt::free(|cs| {
            assert!(BUS.borrow(cs).borrow_mut().replace(bus).is_none());
        });
        Bus {
            control,
            event: None,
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

fn bus_event(event: old::Event) -> usb::Event {
    match event {
        old::Event::Reset => usb::Event::Reset(usb::Speed::Full),
        old::Event::Suspend => usb::Event::Suspend,
        old::Event::Resume => usb::Event::Resume,
        old::Event::PowerDetected => usb::Event::PowerDetected,
        old::Event::PowerRemoved => usb::Event::PowerRemoved,
    }
}

fn read_error(error: old::EndpointError) -> usb::EndpointError {
    match error {
        old::EndpointError::BufferOverflow => usb::EndpointError::BufferOverflow,
        old::EndpointError::Disabled => usb::EndpointError::Disabled,
    }
}

async fn control<T>(
    event: &mut Option<usb::Event>,
    transfer: impl Future<Output = T>,
) -> Result<T, usb::EndpointDisabledError> {
    if event.is_some() {
        return Err(usb::EndpointDisabledError);
    }
    match select(poll_bus(), transfer).await {
        Either::First(pending) => {
            *event = Some(bus_event(pending));
            Err(usb::EndpointDisabledError)
        }
        Either::Second(result) => Ok(result),
    }
}

async fn poll_bus() -> old::Event {
    // The HAL poll operation is cancellation-safe and retains all state in
    // the controller, so each poll can briefly borrow the singleton bus.
    poll_fn(|cx| bus(|bus| core::pin::pin!(bus.poll()).poll(cx))).await
}

impl usb::Bus for Bus {
    async fn enable(&mut self) {
        poll_fn(|cx| bus(|bus| core::pin::pin!(bus.enable()).poll(cx))).await;
    }
    async fn disable(&mut self) {
        poll_fn(|cx| bus(|bus| core::pin::pin!(bus.disable()).poll(cx))).await;
    }

    async fn poll(&mut self) -> usb::Event {
        if let Some(event) = self.event.take() {
            return event;
        }
        match select(poll_bus(), self.control.setup()).await {
            Either::First(event) => bus_event(event),
            Either::Second(setup) => usb::Event::Setup(setup),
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
                &mut self.event,
                self.control.data_in(packet, index == 0, index + 1 == count),
            )
            .await?
            .map_err(|_| usb::EndpointDisabledError)?;
        }
        Ok(())
    }

    async fn control_accept(&mut self) {
        let _ = control(&mut self.event, self.control.accept()).await;
    }

    async fn control_reject(&mut self) {
        self.control.reject().await;
    }
    async fn control_accept_set_address(&mut self, addr: u8) {
        let _ = control(&mut self.event, self.control.accept_set_address(addr)).await;
    }
    async fn endpoint_set_enabled(&mut self, addr: usb::EndpointAddress, enabled: bool) {
        bus(|bus| bus.endpoint_set_enabled(old_addr(addr), enabled));
    }
    fn endpoint_is_enabled(&mut self, addr: usb::EndpointAddress) -> bool {
        let endpt = unsafe { &*mk20dx_hal::pac::Usb0::ptr() }
            .endpt(addr.index())
            .read();
        if addr.is_in() {
            endpt.eptxen().bit_is_set()
        } else {
            endpt.eprxen().bit_is_set()
        }
    }
    async fn endpoint_set_stalled(&mut self, addr: usb::EndpointAddress, stalled: bool) {
        bus(|bus| bus.endpoint_set_stalled(old_addr(addr), stalled));
    }
    fn endpoint_is_stalled(&mut self, addr: usb::EndpointAddress) -> bool {
        bus(|bus| bus.endpoint_is_stalled(old_addr(addr)))
    }
    async fn remote_wakeup(&mut self) -> Result<(), usb::Unsupported> {
        poll_fn(|cx| bus(|bus| core::pin::pin!(bus.remote_wakeup()).poll(cx)))
            .await
            .map_err(|_| usb::Unsupported)
    }
}

fn endpoint_info(old: &old::EndpointInfo) -> usb::EndpointInfo {
    let dir = if old.addr.is_in() {
        usb::Direction::In
    } else {
        usb::Direction::Out
    };
    let ep_type = match old.ep_type {
        old::EndpointType::Interrupt => usb::EndpointType::Interrupt,
        old::EndpointType::Bulk => usb::EndpointType::Bulk,
        _ => unreachable!("only interrupt and bulk endpoints are allocated"),
    };
    usb::EndpointInfo::new(
        usb::EndpointAddress::from_parts(old.addr.index(), dir),
        ep_type,
        old.max_packet_size,
        usb::EndpointInterval::from_ms(old.interval_ms),
    )
}

impl usb::Endpoint for Endpoint {
    fn info(&self) -> usb::EndpointInfo {
        endpoint_info(self.0.info())
    }

    async fn wait_enabled(&mut self) {
        self.0.wait_enabled().await;
    }

    fn is_enabled(&self) -> bool {
        let addr = self.0.info().addr;
        let reg = unsafe { &*mk20dx_hal::pac::Usb0::ptr() }
            .endpt(addr.index())
            .read();
        if addr.is_in() {
            reg.eptxen().bit_is_set()
        } else {
            reg.eprxen().bit_is_set()
        }
    }

    fn is_stalled(&self) -> bool {
        bus(|bus| bus.endpoint_is_stalled(self.0.info().addr))
    }

    async fn set_stalled(&mut self, stalled: bool) {
        bus(|bus| bus.endpoint_set_stalled(self.0.info().addr, stalled));
    }
}

impl usb::EndpointOut for Endpoint {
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
        Ok(length)
    }
}

impl usb::EndpointIn for Endpoint {
    async fn write_transfer(
        &mut self,
        data: &[u8],
        needs_zlp: bool,
    ) -> Result<(), usb::EndpointDisabledError> {
        let max = usize::from(self.0.info().max_packet_size);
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
