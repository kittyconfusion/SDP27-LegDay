//! Wiring for the two assemblies we need to keep usable during the transition.
//!
//! main.rs supplies the available pin handles; this module assigns them using
//! the selected profile. Recording/classifying/replay is a separate choice
//! from which physical board is connected.

use super::sensors::config::{self, BusId};
use esp_hal::gpio::{AnyPin, Level, Pin, Pull};

#[cfg(all(feature = "sd-left-facing", not(feature = "board-custom-pcb")))]
compile_error!(
    "sd-left-facing requires board-custom-pcb; the protoboard has no SD orientation option"
);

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

// Nathan's breakout faces right and plugs straight into the PCB headers. Only
// the SD assignment matches the protoboard; D8, battery sense and display stay
// on the custom PCB's wiring.
pub const CUSTOM_PCB: BoardProfile = BoardProfile {
    name: "custom-pcb-right-facing",
    sd: PROTOBOARD.sd,
    ..CUSTOM_PCB_REWORKED
};

pub const SELECTED: BoardProfile = if cfg!(feature = "board-custom-pcb") {
    if cfg!(feature = "sd-left-facing") {
        CUSTOM_PCB_REWORKED
    } else {
        CUSTOM_PCB
    }
} else {
    PROTOBOARD
};

// PressureReader owns typed ADC pins rather than AnyPin handles. Both boards
// use A0..A3; reject a profile edit that would silently disagree with that reader.
const _: () = assert!(
    matches!(SELECTED.pressure_gpios, [1, 2, 3, 4]),
    "The pressure reader requires A0..A3 (GPIO1..GPIO4)"
);

const _: () = assert!(match SELECTED.battery_sense_gpio {
    Some(5) => cfg!(feature = "board-custom-pcb"),
    None => !cfg!(feature = "board-custom-pcb"),
    _ => false,
});

// These owned HAL handles are assigned once at startup. No unsafe GPIO steals
// or runtime pin switching: one selected signal gets one physical pin.
pub struct BoardPins {
    pub sd_clock: AnyPin<'static>,
    pub sd_miso: AnyPin<'static>,
    pub sd_mosi: AnyPin<'static>,
    pub sd_chip_select: AnyPin<'static>,
    pub i2c0_sda: AnyPin<'static>,
    pub i2c0_scl: AnyPin<'static>,
    pub i2c1_sda: AnyPin<'static>,
    pub i2c1_scl: AnyPin<'static>,
    pub recording_switch: AnyPin<'static>,
    pub recording_led: AnyPin<'static>,
}

pub fn take_pins(pins: [AnyPin<'static>; 11]) -> BoardPins {
    let mut available = pins.map(Some);
    let mut take = |number| {
        let slot = available
            .iter_mut()
            .find(|pin| pin.as_ref().is_some_and(|pin| pin.number() == number))
            .expect("Selected board pin is unavailable or assigned twice");
        slot.take().expect("Selected board pin was already taken")
    };

    BoardPins {
        sd_clock: take(SELECTED.sd.clock),
        sd_miso: take(SELECTED.sd.miso),
        sd_mosi: take(SELECTED.sd.mosi),
        sd_chip_select: take(SELECTED.sd.chip_select),
        i2c0_sda: take(SELECTED.i2c0_sda_scl[0]),
        i2c0_scl: take(SELECTED.i2c0_sda_scl[1]),
        i2c1_sda: take(SELECTED.i2c1_sda_scl[0]),
        i2c1_scl: take(SELECTED.i2c1_sda_scl[1]),
        recording_switch: take(SELECTED.recording_switch.gpio),
        recording_led: take(SELECTED.recording_led_gpio),
    }
}

// No assignments for the draft power/network/classifier LEDs are made here.
// Their wiring has not been agreed. In particular, GPIO30 must not be treated
// as a spare Nano pin. Startup leaves those optional outputs unassigned.
