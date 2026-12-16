//! Waveshare 2.9-inch B V4, SPI3 mode 0 at 1 MHz. See the vendor's command sequence:
//! https://github.com/waveshareteam/e-Paper/blob/master/RaspberryPi_JetsonNano/python/lib/waveshare_epd/epd2in9b_V4.py
use embedded_hal::spi::SpiBus;
use esp_hal::{
    Blocking,
    delay::Delay,
    gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
    peripherals::*,
    spi::{
        Mode,
        master::{Config, Spi},
    },
    time::{Instant, Rate},
};

pub struct Panel {
    spi: Spi<'static, Blocking>,
    cs: Output<'static>,
    dc: Output<'static>,
    reset: Output<'static>,
    busy: Input<'static>,
    delay: Delay,
}

impl Panel {
    pub fn send(&mut self, dc: Level, bytes: &[u8]) -> Result<(), &'static str> {
        self.dc.set_level(dc);
        self.cs.set_low();
        // Finish clocking the last byte before changing CS or DC.
        let result = self.spi.write(bytes).and_then(|_| self.spi.flush());
        self.cs.set_high();
        result.map_err(|_| "SPI transfer failed")
    }

    pub fn command(&mut self, opcode: u8, data: &[u8]) -> Result<(), &'static str> {
        self.send(Level::Low, &[opcode])?;
        if !data.is_empty() {
            self.send(Level::High, data)?;
        }
        Ok(())
    }

    fn wait_idle(&self, timeout_ms: u32) -> Result<(), &'static str> {
        for _ in 0..timeout_ms / 10 {
            if self.busy.is_low() {
                return Ok(());
            }
            self.delay.delay_millis(10);
        }
        Err("BUSY stayed high. Check power, RESET, BUSY and panel revision.")
    }

    pub fn new(
        bus: SPI3<'static>,
        din: GPIO6<'static>,
        clk: GPIO7<'static>,
        cs: GPIO8<'static>,
        dc: GPIO9<'static>,
        reset: GPIO10<'static>,
        busy: GPIO44<'static>,
    ) -> Self {
        // Nano D3..D7 are the unused IMU SPI leads on J10 when the IMUs use I2C.
        let cs = Output::new(cs, Level::High, OutputConfig::default()); // D5, J10.5
        let dc = Output::new(dc, Level::Low, OutputConfig::default()); // D6, J10.3
        let reset = Output::new(reset, Level::High, OutputConfig::default()); // D7, J10.1
        let busy = Input::new(busy, InputConfig::default().with_pull(Pull::Up)); // D0, J10.17
        let spi = Spi::new(
            bus,
            Config::default()
                .with_frequency(Rate::from_mhz(1))
                .with_mode(Mode::_0),
        )
        .unwrap()
        .with_sck(clk) // D4, J10.7
        .with_mosi(din); // D3, J10.9
        Self {
            spi,
            cs,
            dc,
            reset,
            busy,
            delay: Delay::new(),
        }
    }

    pub fn initialize(&mut self) -> Result<(), &'static str> {
        self.delay.delay_millis(200);
        self.reset.set_low();
        self.delay.delay_millis(2);
        self.reset.set_high();
        self.delay.delay_millis(200);
        // V3 rests high. Stop before issuing V4 commands on a high or floating line.
        for _ in 0..20 {
            if self.busy.is_high() {
                return Err("Expected V4 BUSY low after reset. Check revision and D0 wiring.");
            }
            self.delay.delay_millis(10);
        }
        self.command(0x12, &[])?; // Software reset
        self.delay.delay_millis(10);
        self.wait_idle(5000)?;

        // The controller addresses 128 pixels across (16 bytes) and 296 rows.
        self.command(0x01, &[0x27, 0x01, 0x00])?; // Last gate is 295
        self.command(0x11, &[0x03])?; // Advance X, then Y
        self.command(0x44, &[0, 15])?;
        self.command(0x45, &[0, 0, 0x27, 0x01])?;
        self.command(0x3c, &[0x05])?; // Border waveform
        self.command(0x21, &[0, 0x80])?; // Display update control
        self.command(0x18, &[0x80])?; // Internal temperature sensor
        self.wait_idle(5000)?;

        Ok(())
    }

    pub fn sleep(&mut self) -> Result<(), &'static str> {
        self.command(0x10, &[0x01])
    }

    pub fn is_busy(&self) -> bool {
        self.busy.is_high()
    }

    pub fn refresh(&mut self, mode: u8, mut poll: impl FnMut()) -> Result<u64, &'static str> {
        self.command(0x22, &[mode])?;
        let start = Instant::now();
        self.command(0x20, &[])?;
        // A disconnected write-only SPI target can look successful to the MCU.
        // Require an actual BUSY pulse before reporting a completed update.
        let mut asserted = false;
        loop {
            let elapsed = start.elapsed().as_millis();
            if self.is_busy() {
                asserted = true;
            } else if asserted {
                return Ok(elapsed);
            } else if elapsed >= 2000 {
                return Err(
                    "No BUSY pulse after refresh. Check the six signals and panel revision.",
                );
            }
            if elapsed >= 45_000 {
                return Err("Timed out waiting for panel refresh.");
            }
            poll();
            self.delay.delay_millis(5);
        }
    }
}
