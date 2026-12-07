#![no_std]
#![no_main]

// A small bring-up image for the custom PCB's rerouted USB data connection.
// No sensor, SD, LED, switch, or battery-sense pins are configured here.
// A verified flash followed by this heartbeat checks both download and runtime
// USB traffic; it does not validate the PCB's charging or power circuitry.
use esp_backtrace as _;
use esp_hal::delay::Delay;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal::main]
fn main() -> ! {
    let _peripherals = esp_hal::init(esp_hal::Config::default());
    let delay = Delay::new();
    let mut heartbeat = 0_u32;

    loop {
        esp_println::println!("USB LINK CHECK: application running; heartbeat {}", heartbeat);
        heartbeat = heartbeat.wrapping_add(1);
        delay.delay_millis(2_000);
    }
}
