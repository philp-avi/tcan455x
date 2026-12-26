//! Logging to the USB-Serial-JTAG port. Without a USB host the output is dropped after waiting once for 50 ms.

use core::convert::Infallible;

use embassy_time::Instant;
use embedded_io::{ErrorType, Write};
use esp_hal::{
    Blocking,
    peripherals::{GPIO19, GPIO20, USB_DEVICE},
    usb::usb_serial_jtag::{UsbSerialJtag, UsbSerialJtagTx},
};
use static_cell::StaticCell;

pub fn init(usb: USB_DEVICE<'static>, dp: GPIO20<'static>, dm: GPIO19<'static>) {
    static OUTPUT: StaticCell<Output> = StaticCell::new();

    let (_, usb) = UsbSerialJtag::new(usb, dp, dm, Default::default())
        .expect("these are the pins of the USB PHY")
        .split();
    esp_log::init(OUTPUT.init(Output(usb)));
}

struct Output(UsbSerialJtagTx<'static, Blocking>);

impl ErrorType for Output {
    type Error = Infallible;
}

impl Write for Output {
    fn write(&mut self, bytes: &[u8]) -> Result<usize, Infallible> {
        // Fails while no host is reading
        let _ = Write::write_all(&mut self.0, bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> Result<(), Infallible> {
        let _ = Write::flush(&mut self.0);
        Ok(())
    }
}

/// Milliseconds since power on, shown on each log line.
#[unsafe(no_mangle)]
extern "Rust" fn _esp_log_timestamp() -> u64 {
    Instant::now().as_millis()
}
