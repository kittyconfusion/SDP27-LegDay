//! Read-only custom-PCB SD diagnostic. No filesystem writes or sensor setup.
//! Build: cargo build --release -p quadriceps --example sd-check --target xtensa-esp32s3-none-elf
#![no_std]
#![no_main]

use embedded_hal::spi::SpiBus;
use embedded_hal_bus::spi::ExclusiveDevice;
use embedded_sdmmc::{Block, BlockDevice, BlockIdx, SdCard, sdcard::spi::AcquireOpts};
use esp_backtrace as _;
use esp_hal::{
    delay::Delay,
    gpio::{Level, Output, OutputConfig},
    spi::{
        Mode,
        master::{Config, Spi},
    },
    time::Rate,
};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal::main]
fn main() -> ! {
    esp_println::logger::init_logger_from_env();
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let delay = Delay::new();
    println!("SD CHECK: read-only; custom PCB; 100 kHz SPI mode 0");
    println!("REWORK: DET isolated; verify actual 3V/GND jumpers before power");
    println!("EXPERIMENTAL: CLK also feeds DAT1; DAT2 remains grounded");
    println!("CLK D12/GPIO47; SO/MISO D9/GPIO18; SI/MOSI D10/GPIO21; CS D11/GPIO38");
    let mut cs = Output::new(peripherals.GPIO38, Level::High, OutputConfig::default());
    let mut spi = Spi::new(
        peripherals.SPI2,
        Config::default()
            .with_frequency(Rate::from_khz(100))
            .with_mode(Mode::_0),
    )
    .unwrap()
    .with_sck(peripherals.GPIO47)
    .with_miso(peripherals.GPIO18)
    .with_mosi(peripherals.GPIO21);
    delay.delay_millis(500);
    // Required startup clocks with CS deasserted, supplied by the caller rather
    // than embedded-sdmmc. No commands modifying stored sectors are issued.
    SpiBus::write(&mut spi, &[0xff; 16]).unwrap();
    cs.set_low();
    SpiBus::write(&mut spi, &[0x40, 0, 0, 0, 0, 0x95]).unwrap(); // CMD0 + valid CRC.
    let mut response = [0xff; 16];
    SpiBus::transfer_in_place(&mut spi, &mut response).unwrap();
    cs.set_high();
    SpiBus::write(&mut spi, &[0xff]).unwrap();
    println!("Raw CMD0 response bytes: {:02x?}", response);
    println!("An 01 byte means the card answered in idle state; all FF means no response.");

    let device = ExclusiveDevice::new(spi, cs, Delay::new()).unwrap();
    let card = SdCard::new_with_options(
        device,
        Delay::new(),
        AcquireOpts {
            acquire_retries: 3,
            use_crc: true,
        },
    );
    match card.num_bytes() {
        Ok(bytes) => {
            println!(
                "SD INIT OK: capacity {} bytes, type {:?}",
                bytes,
                card.get_card_type()
            );
            let mut blocks = [Block::new()];
            match card.read(&mut blocks, BlockIdx(0)) {
                Ok(()) => println!(
                    "SD READ OK: sector 0, first 16 bytes {:02x?}, signature {:02x} {:02x}",
                    &blocks[0].contents[..16],
                    blocks[0].contents[510],
                    blocks[0].contents[511]
                ),
                Err(error) => println!(
                    "SD READ FAILED after successful initialization: {:?}",
                    error
                ),
            }
        }
        Err(error) => println!("SD INIT FAILED: {:?}", error),
    }
    println!("SD CHECK COMPLETE: no card data was written; no further SPI transactions.");
    loop {
        delay.delay_millis(5_000);
        println!("SD CHECK idle; result above. Reset to repeat after hardware checks.");
    }
}
