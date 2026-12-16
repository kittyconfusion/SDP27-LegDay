#![no_std]
#![no_main]

//! One full refresh on a Waveshare 2.9" (B) V4 in 4-wire SPI mode.
//! Nano ESP32, native USB, no external UART on D0. Connect VCC to 3V3 and GND to GND.
//! DIN=D3, CLK=D4, CS=D5, DC=D6, RST=D7, BUSY=D0. On the custom PCB keep both
//! SW1 switches open and disconnect J2/J3 before reusing the IMU SPI pins.
//! Run with `cargo run --release -p sdp27-leg-day --example epaper-2in9b-v4 --target xtensa-esp32s3-none-elf`.
//! Controller settings follow Waveshare's epd2in9b_V4 reference:
//! https://github.com/waveshareteam/e-Paper/blob/master/RaspberryPi_JetsonNano/python/lib/waveshare_epd/epd2in9b_V4.py
//! This is a standalone bench test. The blocking waits belong here, outside the recorder.

#[path = "epaper/panel.rs"]
mod panel;

use esp_backtrace as _;
use esp_hal::{delay::Delay, gpio::Level};
use esp_println::println;
use panel::Panel;

esp_bootloader_esp_idf::esp_app_desc!();

impl Panel {
    fn test_pattern(&mut self) -> Result<u64, &'static str> {
        self.initialize()?;
        println!("Writing black, white and red bands with a black border");
        for plane in [0x24, 0x26] {
            self.command(0x4e, &[0])?; // Return to the first column and row
            self.command(0x4f, &[0, 0])?;
            self.command(plane, &[])?;
            for y in 0..296 {
                // A cleared bit draws black. A set bit in the second plane draws red.
                let mut row = [0u8; 16];
                if plane == 0x24 && (100..288).contains(&y) {
                    row[1..15].fill(0xff);
                }
                if plane == 0x26 && (196..288).contains(&y) {
                    row[1..15].fill(0xff);
                }
                self.send(Level::High, &row)?;
            }
        }

        println!("Full refresh requested. Watching BUSY on D0/GPIO44.");
        let ms = self.refresh(0xf7, || {})?;
        self.sleep()?;
        Ok(ms)
    }
}

#[esp_hal::main]
fn main() -> ! {
    let p = esp_hal::init(esp_hal::Config::default());
    let mut panel = Panel::new(
        p.SPI3, p.GPIO6, p.GPIO7, p.GPIO8, p.GPIO9, p.GPIO10, p.GPIO44,
    );
    let delay = Delay::new();
    println!("Waveshare 2.9-inch B V4 | SPI3 mode 0 | 1 MHz");
    let result = panel.test_pattern();
    // Keep the result visible if the USB monitor attached late. Only refresh once.
    loop {
        match result {
            Ok(ms) => println!(
                "BUSY cycle complete in {} ms. Check for three bands. Panel sent to sleep.",
                ms
            ),
            Err(message) => println!("{}", message),
        }
        delay.delay_millis(5000);
    }
}
