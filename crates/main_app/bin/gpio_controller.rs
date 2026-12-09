use alloc::{borrow::ToOwned, format};
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_time::Timer;
use esp_hal::{
    Async,
    gpio::{
        Input,
        Level::{self, High, Low},
        Output,
    },
    i2c::master::I2c,
};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

// Adafruit 7-segment backpack uses the HT16K33 chip and only partially uses it
// It is a general purpose LED controller with support for 128 LEDs
use ht16k33_async::HT16K33;

use ssd1306::{
    I2CDisplayInterface, Ssd1306Async,
    mode::{TerminalModeAsync, TerminalModeError},
    prelude::{I2CInterface, *},
    rotation::DisplayRotation::Rotate0,
};

use log::error;

use crate::bin::tasks::shared_status::{
    ClassifierStatus, GlobalConfig, GpioStatus, NetworkStatus, SensorStatus,
};

// Controls a ssd1306 OLED, powered-on light, network connection light, classification light, and on-switch
pub struct StandardGPIO {
    i2c_bus: &'static Mutex<CriticalSectionRawMutex, I2c<'static, Async>>,
    // If the device is not found, display_device is kept as a None type
    display_device: Option<
        Ssd1306Async<
            I2CInterface<I2cDevice<'static, CriticalSectionRawMutex, I2c<'static, Async>>>,
            DisplaySize128x64,
            TerminalModeAsync,
        >,
    >,
    powered_on_light: Output<'static>,
    network_light: Output<'static>,
    classify_light: Output<'static>,
    on_switch: Input<'static>,

    global_config: Mutex<CriticalSectionRawMutex, GlobalConfig>,
    gpio_status: Mutex<CriticalSectionRawMutex, GpioStatus>,
    network_status: Mutex<CriticalSectionRawMutex, NetworkStatus>,
    sensor_status: Mutex<CriticalSectionRawMutex, SensorStatus>,
    classifier_status: Mutex<CriticalSectionRawMutex, ClassifierStatus>,
}

impl StandardGPIO {
    pub async fn new(
        i2c_bus: &'static Mutex<CriticalSectionRawMutex, I2c<'static, Async>>,
        powered_on_light: Output<'static>,
        network_light: Output<'static>,
        classify_light: Output<'static>,
        on_switch: Input<'static>,

        global_config: Mutex<CriticalSectionRawMutex, GlobalConfig>,
        gpio_status: Mutex<CriticalSectionRawMutex, GpioStatus>,
        network_status: Mutex<CriticalSectionRawMutex, NetworkStatus>,
        sensor_status: Mutex<CriticalSectionRawMutex, SensorStatus>,
        classifier_status: Mutex<CriticalSectionRawMutex, ClassifierStatus>,
    ) -> Self {
        Self {
            i2c_bus: i2c_bus,
            display_device: None,
            powered_on_light: powered_on_light,
            network_light: network_light,
            classify_light: classify_light,
            on_switch: on_switch,

            global_config: global_config,
            gpio_status: gpio_status,
            network_status: network_status,
            sensor_status: sensor_status,
            classifier_status: classifier_status,
        }
    }
    pub async fn update_status_lights(&mut self) {
        let net_status = self.network_status.lock().await;
        let gpio_status = self.gpio_status.lock().await;
        let global = self.global_config.lock().await;

        self.network_light.set_level(match *net_status {
            NetworkStatus::Connected => High,
            // Will probably slow down the blinking later but want a simple blink when pairing
            NetworkStatus::Pairing => {
                if self.network_light.output_level() == High {
                    Low
                } else {
                    High
                }
            }
            NetworkStatus::Disabled => Low,
        });

        self.powered_on_light
            .set_level(if gpio_status.is_power_on { High } else { Low });

        self.classify_light
            .set_level(if global.is_classifying { High } else { Low });
    }

    pub async fn update_inputs(&mut self) {
        let mut gpio_status = self.gpio_status.lock().await;
        gpio_status.is_power_on = self.on_switch.is_low();
    }

    // Takes up to 0.5 ms to display each character
    // Luckily the I2C mutex lock is released between characters
    pub async fn update_display_with_status(&mut self) {
        if self.display_device.is_none() {
            self.init_display().await;
            return;
        }
        let disp = self.display_device.as_mut().unwrap();

        let global = *{ self.global_config.lock().await };

        let result: Result<(), TerminalModeError> = async {
            disp.clear().await?;
            disp.write_str(&format!(
                "SD  REC {} READ {}",
                if global.is_sd_recording == true { 1 } else { 0 },
                if global.is_sd_readback == true { 1 } else { 0 }
            ))
            .await?;

            Ok(())
        }
        .await;
    }

    // Try initializing the OLED but if that doesn't work just leave display_device as None
    pub async fn init_display(&mut self) {
        let device = I2cDevice::new(self.i2c_bus);
        let interface = I2CDisplayInterface::new_custom_address(device, 0x3D);
        let mut display =
            Ssd1306Async::new(interface, DisplaySize128x64, Rotate0).into_terminal_mode();

        match display.init().await {
            Ok(()) => {
                let _ = display.clear().await;
                self.display_device = Some(display);
            }
            Err(_) => {
                self.display_device = None;
            }
        }
    }
}

// Used to store the current GPIO switch state and also keep track of current file number
// One thread-shared enum is kept in a mutex and is created at the beginning of record.rs
#[derive(Copy, Clone, PartialEq, Eq)]
pub enum RecordingStatus {
    RecordingOff(u16),
    RecordingOn(u16),
    Setup,
}
// 7-segment 0-9 bit mask
const NUM_FONT: [u8; 10] = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F];

pub struct RecordingGPIO {
    i2c_bus: &'static Mutex<CriticalSectionRawMutex, I2c<'static, Async>>,
    // If the display is not found, display_address is kept as a None type
    display_address: Option<u8>,
    recording_light: Output<'static>,
}
impl RecordingGPIO {
    pub async fn new(
        bus: &'static Mutex<CriticalSectionRawMutex, I2c<'static, Async>>,
        mut recording_light: Output<'static>,
    ) -> Self {
        let mut display_address = Some(0x72);
        let device = I2cDevice::new(&bus);
        let mut display: HT16K33<I2cDevice<'_, CriticalSectionRawMutex, I2c<'static, Async>>> =
            HT16K33::new(device, display_address.unwrap());

        // The display sometimes misses its first setup right after power-up, so give it
        // three tries. If it still fails we carry on without it (LED + serial log only)
        for attempt in 1..=3 {
            match display.setup().await {
                Ok(()) => break,
                Err(error) if attempt < 3 => {
                    log::warn!("7-seg 0x72 setup attempt {attempt}: {error:?}. Retrying.");
                    Timer::after_millis(100).await;
                }
                Err(error) => {
                    error!("7-seg 0x72 setup failed: {error:?}. Use the recording LED and serial log.");
                    display_address = None;
                }
            }
        }

        recording_light.set_low();

        Self {
            i2c_bus: bus,
            display_address,
            recording_light,
        }
    }
    pub fn set_recording_light(&mut self, level: Level) {
        self.recording_light.set_level(level);
    }

    fn create_adafruit_mapping(num: u16) -> [u8; 16] {
        let mut buffer = [0u8; 16];

        // The Adafruit 7-seg backpack uses the HT16K33 LED controller like so
        buffer[0] = NUM_FONT[((num / 1000) % 10) as usize]; // Digit 1 (most significant) 
        buffer[2] = NUM_FONT[((num / 100) % 10) as usize]; // Digit 2

        buffer[6] = NUM_FONT[((num / 10) % 10) as usize]; // Digit 3
        buffer[8] = NUM_FONT[((num / 1) % 10) as usize]; // Digit 4 (least significant)

        buffer
    }

    // Write an integer to the 7-segment display
    // Pretty much just ignore random failures because this is not mission critical
    pub async fn update_display(&mut self, num: u16) {
        if self.display_address.is_none() {
            return;
        }
        let buffer: [u8; 16] = Self::create_adafruit_mapping(num);
        // Whenever actually used, I2cDevice handles the mutex lock automatically!!!!
        let device = I2cDevice::new(self.i2c_bus);
        let mut display = HT16K33::new(device, self.display_address.unwrap());

        let _ = display.write_whole_display(&buffer).await;
    }
}
