//! Which GPIO does what, for each of the boards we still need to keep running
//!
//! Until the team fully moves over to the custom PCB, the same firmware has to work on:
//!
//!   1. the custom PCB, SD breakout facing LEFT     (the default build, no flags needed)
//!   2. the custom PCB, SD breakout facing RIGHT    (--features sd-right-facing)
//!   3. the protoboard                              (--no-default-features --features esp32s3,recording)
//!
//! The SD header on the custom PCB was laid out in reverse order. A breakout plugged
//! straight in faces right and works as is (Nathan's unit). Mine faces left, with three
//! short jumper wires moving the signals over to where that orientation needs them
//!
//! main.rs hands every pin it has to take_pins(), and this file gives them back by ROLE
//! (SD clock, record switch, ...) for whichever board was selected at build time. Picking
//! a board is completely separate from picking a mode (recording / replay / classifying)

use super::sensors::config::{self, BusId};
use esp_hal::gpio::{AnyPin, Level, Pin, Pull};

#[cfg(all(feature = "sd-right-facing", not(feature = "board-custom-pcb")))]
compile_error!(
    "sd-right-facing requires board-custom-pcb; the protoboard has no SD orientation option"
);

// =========================== WHAT A BOARD PROFILE CONTAINS ===========================

// NOTE: every pin number in this file is an ESP32 GPIO number, NOT the D-number printed
// on the Arduino Nano. The Nano name is given in a comment wherever it helps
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

    // The internal resistor that holds the pin steady while the switch is open
    pub pull: Pull,

    // The level the pin reads when the switch is in the RECORD position
    pub active_level: Level,
}

#[derive(Clone, Copy)]
pub struct BoardProfile {
    // Printed in the startup log, so you can tell which build is actually on the board
    pub name: &'static str,
    pub sd: SdPins,
    pub recording_switch: RecordingSwitch,
    pub recording_led_gpio: u8,

    // The I2C bus the 7-seg display is plugged into
    pub display_bus: BusId,

    // None = this board has no battery divider, so the battery task isn't started
    pub battery_sense_gpio: Option<u8>,
    pub i2c0_sda_scl: [u8; 2],
    pub i2c1_sda_scl: [u8; 2],
    pub pressure_gpios: [u8; config::PRESSURE_COUNT],
}

// ==================================== THE THREE BOARDS =====================================

// Same wiring as the old record_app, including its switch: pull-up, and HIGH means record
// That is copied over from what already worked, it is NOT a decision about the final
// switch. An open or floating switch reads as ON here, which is why the recorder waits
// to see OFF first before it will start a file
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

// My unit: the SD breakout faces LEFT, with three short jumpers swapping the signals over
// Compared to the right-facing board below, MISO and chip select trade places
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
    display_bus: BusId::I2c0,    // J10 ribbon (A4 / A5)
    battery_sense_gpio: Some(5), // Nano D2; analog input through the divider
    i2c0_sda_scl: [config::I2C0_SDA_GPIO, config::I2C0_SCL_GPIO],
    i2c1_sda_scl: [config::I2C1_SDA_GPIO, config::I2C1_SCL_GPIO],
    pressure_gpios: config::PRESSURE_GPIOS,
};

// Nathan's unit: the breakout faces RIGHT and plugs straight into the PCB headers, no jumpers
// Its SD pins end up the same as the protoboard's. Everything else (D8 switch, battery
// sense, display bus) is the custom PCB's wiring, copied from the profile above
pub const CUSTOM_PCB: BoardProfile = BoardProfile {
    name: "custom-pcb-right-facing",
    sd: PROTOBOARD.sd,
    ..CUSTOM_PCB_REWORKED
};

// ============================= WHICH BOARD THIS BUILD IS FOR =============================

// Chosen once at compile time from the build features. Nothing switches pins at runtime
pub const SELECTED: BoardProfile = if cfg!(feature = "board-custom-pcb") {
    if cfg!(feature = "sd-right-facing") {
        CUSTOM_PCB
    } else {
        CUSTOM_PCB_REWORKED
    }
} else {
    PROTOBOARD
};

// The two checks below run at COMPILE time. If someone edits a profile in a way the rest
// of the code can't follow, the build fails here instead of the board quietly misbehaving

// The pressure reader is hard-wired to A0..A3 (it holds typed ADC pins, not AnyPin handles)
// so a profile is not allowed to move them
const _: () = assert!(
    matches!(SELECTED.pressure_gpios, [1, 2, 3, 4]),
    "The pressure reader requires A0..A3 (GPIO1..GPIO4)"
);

// Same idea for the battery: the ADC code only knows GPIO5, and only on the custom PCB
const _: () = assert!(match SELECTED.battery_sense_gpio {
    Some(5) => cfg!(feature = "board-custom-pcb"),
    None => !cfg!(feature = "board-custom-pcb"),
    _ => false,
});

// ================================ HANDING OUT THE PINS =================================

// The pins by role, ready for main.rs to build the SPI / I2C buses, switch and LED from
// Each one is handed over exactly ONCE at startup, with no unsafe pin stealing involved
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

// main.rs passes in every pin that ANY of the boards could need (11 of them), and each
// role picks out its pin by GPIO number. The one pin the selected board doesn't use is
// simply dropped
//
// This panics at boot if a profile asks for a pin that isn't in the list, or asks for the
// same pin twice. Both are wiring table mistakes we want to hear about right away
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

// The draft power / network / classifier LEDs are NOT assigned anywhere in this file
// Nobody has agreed on their wiring yet, so main.rs leaves them out for now
// Careful with GPIO30: it is used by the module's memory and is NOT a spare Nano pin
