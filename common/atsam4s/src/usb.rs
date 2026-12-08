//! Bridge the HAL's USB bus to the usb-device 0.2 API used by kiibohd-usb.

use atsam4_hal::udp::usb_device as hal_usb;
use hal_usb::bus::UsbBus as HalUsbBus;
pub use usb_device;
use usb_device::{
    bus::{PollResult, UsbBus},
    endpoint::{EndpointAddress, EndpointType},
    Result, UsbDirection, UsbError,
};

pub struct UdpBus(pub(crate) atsam4_hal::udp::UdpBus);

fn hal_address(address: EndpointAddress) -> hal_usb::endpoint::EndpointAddress {
    u8::from(address).into()
}

fn usb_error(error: hal_usb::UsbError) -> UsbError {
    match error {
        hal_usb::UsbError::WouldBlock => UsbError::WouldBlock,
        hal_usb::UsbError::ParseError => UsbError::ParseError,
        hal_usb::UsbError::BufferOverflow => UsbError::BufferOverflow,
        hal_usb::UsbError::EndpointOverflow => UsbError::EndpointOverflow,
        hal_usb::UsbError::EndpointMemoryOverflow => UsbError::EndpointMemoryOverflow,
        hal_usb::UsbError::InvalidEndpoint => UsbError::InvalidEndpoint,
        hal_usb::UsbError::Unsupported => UsbError::Unsupported,
        hal_usb::UsbError::InvalidState => UsbError::InvalidState,
    }
}

impl UsbBus for UdpBus {
    const QUIRK_SET_ADDRESS_BEFORE_STATUS: bool =
        <atsam4_hal::udp::UdpBus as HalUsbBus>::QUIRK_SET_ADDRESS_BEFORE_STATUS;

    fn alloc_ep(
        &mut self,
        direction: UsbDirection,
        address: Option<EndpointAddress>,
        endpoint_type: EndpointType,
        max_packet_size: u16,
        interval: u8,
    ) -> Result<EndpointAddress> {
        use hal_usb::endpoint::{
            EndpointType as HalEndpointType, IsochronousSynchronizationType, IsochronousUsageType,
        };
        let direction = match direction {
            UsbDirection::Out => hal_usb::UsbDirection::Out,
            UsbDirection::In => hal_usb::UsbDirection::In,
        };
        let endpoint_type = match endpoint_type {
            EndpointType::Control => HalEndpointType::Control,
            EndpointType::Isochronous => HalEndpointType::Isochronous {
                synchronization: IsochronousSynchronizationType::NoSynchronization,
                usage: IsochronousUsageType::Data,
            },
            EndpointType::Bulk => HalEndpointType::Bulk,
            EndpointType::Interrupt => HalEndpointType::Interrupt,
        };
        self.0
            .alloc_ep(
                direction,
                address.map(hal_address),
                endpoint_type,
                max_packet_size,
                interval,
            )
            .map(|address| u8::from(address).into())
            .map_err(usb_error)
    }

    fn enable(&mut self) {
        self.0.enable();
    }

    fn reset(&self) {
        self.0.reset();
    }

    fn set_device_address(&self, address: u8) {
        self.0.set_device_address(address);
    }

    fn write(&self, address: EndpointAddress, data: &[u8]) -> Result<usize> {
        self.0.write(hal_address(address), data).map_err(usb_error)
    }

    fn read(&self, address: EndpointAddress, data: &mut [u8]) -> Result<usize> {
        self.0.read(hal_address(address), data).map_err(usb_error)
    }

    fn set_stalled(&self, address: EndpointAddress, stalled: bool) {
        self.0.set_stalled(hal_address(address), stalled);
    }

    fn is_stalled(&self, address: EndpointAddress) -> bool {
        self.0.is_stalled(hal_address(address))
    }

    fn suspend(&self) {
        self.0.suspend();
    }

    fn resume(&self) {
        self.0.resume();
    }

    fn poll(&self) -> PollResult {
        use hal_usb::bus::PollResult as HalPollResult;
        match self.0.poll() {
            HalPollResult::None => PollResult::None,
            HalPollResult::Reset => PollResult::Reset,
            HalPollResult::Data {
                ep_out,
                ep_in_complete,
                ep_setup,
            } => PollResult::Data {
                ep_out,
                ep_in_complete,
                ep_setup,
            },
            HalPollResult::Suspend => PollResult::Suspend,
            HalPollResult::Resume => PollResult::Resume,
        }
    }

    fn force_reset(&self) -> Result<()> {
        self.0.force_reset().map_err(usb_error)
    }
}
