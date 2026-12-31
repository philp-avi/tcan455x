//! The connections of the TCAN455x. This is the only place with pin numbers.

use core::convert::Infallible;

use embedded_hal_bus::spi::{DeviceError, ExclusiveDevice, NoDelay};
use esp_hal::{
    Async,
    clock::CpuClock,
    gpio::{Flex, Input, InputConfig, Level, Output, OutputConfig, Pull},
    spi::{
        Mode,
        master::{Config as SpiConfig, Spi, SpiDma},
    },
    time::Rate,
    timer::timg::TimerGroup,
};

use crate::logger;

/// The fastest that the 80 MHz SPI clock source can be divided to, within the device's 18 MHz.
const SPI_FREQUENCY: Rate = Rate::from_mhz(16);

pub type SpiBus = ExclusiveDevice<SpiDma<'static, Async>, Output<'static>, NoDelay>;
pub type SpiError = DeviceError<esp_hal::spi::Error, Infallible>;

pub struct Board {
    pub spi: SpiBus,
    pub reset: Output<'static>,
    /// Inverted on the board: low holds the WAKE pin high.
    pub wake: Output<'static>,
    pub interrupt: Input<'static>,
    /// Can also be an input of the device.
    pub gpio1: Flex<'static>,
    pub gpo2: Input<'static>,
    /// Needs the internal pull-up, as the board has none.
    pub nwkrq: Input<'static>,
    /// Outputs for other parts of the board, which stay low.
    _unused: [Output<'static>; 2],
}

impl Board {
    /// Start the processor, the logger and the scheduler. SPI transfers shorter than `dma_size` do not use DMA.
    pub fn init(dma_size: usize) -> Self {
        let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
        let output = OutputConfig::default();
        let pull_up = InputConfig::default().with_pull(Pull::Up);

        let unused = [
            Output::new(peripherals.GPIO12, Level::Low, output),
            Output::new(peripherals.GPIO13, Level::Low, output),
        ];
        logger::init(
            peripherals.USB_DEVICE,
            peripherals.GPIO20,
            peripherals.GPIO19,
        );
        esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

        let bus = Spi::new(peripherals.SPI2, spi_config(dma_size))
            .expect("the SPI configuration is valid")
            .with_sck(peripherals.GPIO6)
            .with_mosi(peripherals.GPIO5)
            .with_miso(peripherals.GPIO4)
            .with_dma(peripherals.DMA_CH0)
            .into_async();
        let chip_select = Output::new(peripherals.GPIO3, Level::High, output);
        let Ok(spi) = ExclusiveDevice::new_no_delay(bus, chip_select);

        let mut gpio1 = Flex::new(peripherals.GPIO7);
        gpio1.apply_input_config(&pull_up);
        gpio1.set_input_enable(true);

        Self {
            spi,
            reset: Output::new(peripherals.GPIO9, Level::Low, output),
            wake: Output::new(peripherals.GPIO10, Level::Low, output),
            interrupt: Input::new(peripherals.GPIO2, pull_up),
            gpio1,
            gpo2: Input::new(peripherals.GPIO1, pull_up),
            nwkrq: Input::new(peripherals.GPIO8, pull_up),
            _unused: unused,
        }
    }
}

pub fn spi_config(dma_size: usize) -> SpiConfig {
    SpiConfig::default()
        .with_frequency(SPI_FREQUENCY)
        .with_mode(Mode::_0)
        .with_min_async_transfer_size(dma_size)
}
