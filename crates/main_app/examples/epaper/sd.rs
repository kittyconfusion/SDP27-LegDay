//! SPI2 is reserved for the card. SPI3 drives the e-paper independently.
use super::storage::Clock;
use embedded_hal::spi::SpiBus;
use embedded_hal_bus::spi::ExclusiveDevice;
use embedded_sdmmc::{SdCard, VolumeManager};
use esp_hal::{
    Blocking,
    delay::Delay,
    gpio::{Level, Output, OutputConfig},
    peripherals::*,
    spi::master::{Config, Spi},
    time::Rate,
};
use esp_println::println;

pub type Card = SdCard<ExclusiveDevice<Spi<'static, Blocking>, Output<'static>, Delay>, Delay>;

// The original KiCad pinout. Use the existing sd-right-facing feature on this breadboard.
pub fn init(
    bus: SPI2<'static>,
    clk: GPIO47<'static>,
    mosi: GPIO21<'static>,
    d9: GPIO18<'static>,
    d11: GPIO38<'static>,
) -> Option<VolumeManager<Card, Clock>> {
    #[cfg(feature = "sd-right-facing")]
    let (cs, miso) = (d9, d11);
    #[cfg(not(feature = "sd-right-facing"))]
    let (cs, miso) = (d11, d9);
    println!(
        "SD SPI2: CLK D12 MOSI D10 {}",
        if cfg!(feature = "sd-right-facing") {
            "CS D9 MISO D11"
        } else {
            "CS D11 MISO D9"
        }
    );
    let cs = Output::new(cs, Level::High, OutputConfig::default());
    let mut spi = Spi::new(bus, Config::default().with_frequency(Rate::from_khz(400)))
        .ok()?
        .with_sck(clk)
        .with_miso(miso)
        .with_mosi(mosi);
    Delay::new().delay_millis(10);
    // Send at least 74 clocks with CS and MOSI high before CMD0.
    spi.write(&[0xff; 10]).ok()?;
    spi.flush().ok()?;
    let device = ExclusiveDevice::new(spi, cs, Delay::new()).ok()?;
    let card = SdCard::new(device, Delay::new());
    match card.num_bytes() {
        Ok(bytes) => println!("SD capacity {} bytes", bytes),
        Err(e) => {
            println!("SD init failed: {:?}", e);
            return None;
        }
    }
    card.spi(|dev| {
        dev.bus_mut()
            .apply_config(&Config::default().with_frequency(Rate::from_mhz(4)))
    })
    .ok()?;
    Some(VolumeManager::new(card, Clock))
}
