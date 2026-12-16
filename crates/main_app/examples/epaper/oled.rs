//! Small status screen for the breadboard demo. The SD writer owns file state.
use super::{Menu, Page, glyph};
use esp_hal::{Blocking, i2c::master::I2c};
use esp_println::println;
use ssd1306::{
    Ssd1306,
    mode::BufferedGraphicsMode,
    prelude::{DisplayConfig, DisplayRotation, DisplaySize128x64, I2CInterface},
};

type Display = Ssd1306<
    I2CInterface<I2c<'static, Blocking>>,
    DisplaySize128x64,
    BufferedGraphicsMode<DisplaySize128x64>,
>;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Status {
    Ready,
    Error,
    Running(u64),
    Stopped(u64),
    Asleep,
}

pub struct Oled {
    pub address: u8,
    display: Display,
    shown: Option<Status>,
}

impl Oled {
    pub fn probe(mut bus: I2c<'static, Blocking>) -> Option<Self> {
        // The labels 0x78/0x7A include the write bit. esp-hal wants a 7-bit address.
        let address = [0x3cu8, 0x3d]
            .into_iter()
            .find(|&addr| bus.write(addr, &[0, 0xe3]).is_ok())?;
        println!("OLED ACK at 0x{:02X}, trying SSD1306 128x64", address);
        // The main app enables the async factory. This example uses blocking I2C.
        let interface = I2CInterface::new(bus, address, 0x40);
        let mut display = Ssd1306::new(interface, DisplaySize128x64, DisplayRotation::Rotate0)
            .into_buffered_graphics_mode();
        if let Err(error) = display.init() {
            println!("OLED init failed: {:?}", error);
            return None;
        }
        Some(Self {
            address,
            display,
            shown: None,
        })
    }

    // Reuse the e-paper font. Painting both on and off pixels erases the old digit.
    fn text(&mut self, y: u32, scale: u32, text: &[u8], previous: &[u8]) {
        let left = (128 - (6 * text.len() as u32 - 1) * scale) / 2;
        for (i, &ch) in text.iter().enumerate() {
            if previous.get(i) == Some(&ch) {
                continue;
            }
            let x = left + i as u32 * 6 * scale;
            for (col, bits) in glyph(ch).into_iter().enumerate() {
                for dx in 0..scale {
                    for dy in 0..7 * scale {
                        self.display.set_pixel(
                            x + col as u32 * scale + dx,
                            y + dy,
                            bits & (1 << (dy / scale)) != 0,
                        );
                    }
                }
            }
        }
    }

    fn show(&mut self, status: Status) -> Result<(), <Display as DisplayConfig>::Error> {
        if self.shown == Some(status) {
            return Ok(());
        }
        if status == Status::Asleep {
            self.display.set_display_on(false)?;
        } else {
            // Most ticks change one digit. Only send that rectangle over I2C.
            let previous = match (self.shown, status) {
                (Some(Status::Running(old)), Status::Running(now))
                    if (old < 3600) == (now < 3600) =>
                {
                    Some(clock(old))
                }
                _ => None,
            };
            if previous.is_none() {
                self.display.clear_buffer();
                self.text(4, 1, b"LEGDAY - DEMO", &[]);
                let footer: &[u8] = match status {
                    Status::Running(_) => b"WRITING TO SD",
                    Status::Error => b"CHECK SD CARD",
                    Status::Stopped(_) => b"SAVED TO SD",
                    _ if self.address == 0x3c => b"OLED 0X3C",
                    _ => b"OLED 0X3D",
                };
                self.text(53, 1, footer, &[]);
            }
            match status {
                Status::Running(t) | Status::Stopped(t) => {
                    let time = clock(t);
                    let old = previous.as_ref().map_or(&[][..], |v| &v[..]);
                    if t < 3600 {
                        self.text(18, 4, &time[3..], old.get(3..).unwrap_or_default());
                    } else {
                        self.text(25, 2, &time, old);
                    }
                }
                Status::Error => self.text(18, 4, b"ERROR", &[]),
                _ => self.text(18, 4, b"READY", &[]),
            }
            self.display.flush()?;
            if self.shown == Some(Status::Asleep) {
                self.display.set_display_on(true)?;
            }
        }
        println!("OLED 0x{:02X} {:?}", self.address, status);
        self.shown = Some(status);
        Ok(())
    }
}

fn clock(seconds: u64) -> [u8; 8] {
    let mut time = *b"00:00:00";
    for (index, value) in [
        (0, seconds / 3600),
        (3, seconds / 60 % 60),
        (6, seconds % 60),
    ] {
        time[index] += (value / 10 % 10) as u8;
        time[index + 1] += (value % 10) as u8;
    }
    time
}

// Called from the idle loop and during e-paper BUSY. Use the same clock and
// final elapsed time as the menu so a slow e-paper update never adds seconds.
pub fn sync(screen: &mut Option<Oled>, menu: &Menu, now: u64, asleep: bool) {
    let Some(oled) = screen else { return };
    let status = match menu.page {
        Page::Recording => Status::Running(now.saturating_sub(menu.start_ms) / 1000),
        Page::Stopped if !asleep => Status::Stopped(menu.elapsed_seconds),
        _ if asleep => Status::Asleep,
        Page::Error => Status::Error,
        _ => Status::Ready,
    };
    if let Err(error) = oled.show(status) {
        println!(
            "OLED write failed: {:?}. Continuing with e-paper only.",
            error
        );
        *screen = None;
    }
}
