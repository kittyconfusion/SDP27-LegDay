//! Wiring for the two assemblies we need to keep usable during the transition.
//!
//! These are definitions only for now. main.rs still owns the pins and does
//! not select either profile yet. Recording/classifying/replay is a separate
//! choice from which physical board is connected.

use super::sensors::config::{self, BusId};
use esp_hal::gpio::{Level, Pull};

// All pin numbers below are ESP32 GPIO numbers, not Nano D-pin numbers.
#[derive(Clone, Copy)]
pub struct SdPins {
    pub clock: u8,
    pub miso: u8,
    pub mosi: u8,
    pub chip_select: u8,
}

#[derive(Clone, Copy)]
pub struct RecordingSwitch {
    pub gpio: u8,
    pub pull: Pull,
    pub active_level: Level,
}

#[derive(Clone, Copy)]
pub struct BoardProfile {
    pub name: &'static str,
    pub sd: SdPins,
    pub recording_switch: RecordingSwitch,
    pub recording_led_gpio: u8,
    pub display_bus: BusId,
    pub battery_sense_gpio: Option<u8>,
    pub i2c0_sda_scl: [u8; 2],
    pub i2c1_sda_scl: [u8; 2],
    pub pressure_gpios: [u8; config::PRESSURE_COUNT],
}

// Preserve the old recorder's actual settings. Its pull-up plus HIGH-to-record
// behavior is intentional here as a record of the existing code, not a new
// decision about the final switch UI. Verify that wiring before enabling it.
pub const PROTOBOARD: BoardProfile = BoardProfile {
    name: "protoboard",
    sd: SdPins {
        clock: 47,
        miso: 38,
        mosi: 21,
        chip_select: 18,
    },
    recording_switch: RecordingSwitch {
        gpio: 7, // Nano D4
        pull: Pull::Up,
        active_level: Level::High,
    },
    recording_led_gpio: 48, // Nano D13
    display_bus: BusId::I2c0,
    battery_sense_gpio: None,
    i2c0_sda_scl: [config::I2C0_SDA_GPIO, config::I2C0_SCL_GPIO],
    i2c1_sda_scl: [config::I2C1_SDA_GPIO, config::I2C1_SCL_GPIO],
    pressure_gpios: config::PRESSURE_GPIOS,
};

// This is the board with the reversed SD breakout and the three short jumpers.
// A correctly oriented replacement breakout would use a different SD mapping.
pub const CUSTOM_PCB_REWORKED: BoardProfile = BoardProfile {
    name: "custom-pcb-reworked",
    sd: SdPins {
        clock: 47,
        miso: 18,
        mosi: 21,
        chip_select: 38,
    },
    recording_switch: RecordingSwitch {
        gpio: 17, // Nano D8; open stays OFF through the pull-down
        pull: Pull::Down,
        active_level: Level::High,
    },
    recording_led_gpio: 48,      // Nano D13
    display_bus: BusId::I2c1,    // J11 / I2C_2B
    battery_sense_gpio: Some(5), // Nano D2; analog input through the divider
    i2c0_sda_scl: [config::I2C0_SDA_GPIO, config::I2C0_SCL_GPIO],
    i2c1_sda_scl: [config::I2C1_SDA_GPIO, config::I2C1_SCL_GPIO],
    pressure_gpios: config::PRESSURE_GPIOS,
};

// No assignments for the draft power/network/classifier LEDs are made here.
// Their wiring has not been agreed. In particular, GPIO30 must not be treated
// as a spare Nano pin. Resolve those placeholders when startup uses a profile.
