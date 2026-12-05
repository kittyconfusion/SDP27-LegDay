# Custom PCB recorder bring-up

Branch: `tim/custom-pcb-bringup`, based on `data-collection-commented` at
`35c958d`. Pin assignments below follow Tim's supplied KiCad schematic screenshot
and the confirmed D8 recording-switch / D13 LED allocation. The earlier battery
build ran on the custom PCB; the SD initialization changes below have not been
tested on hardware. Tim confirmed the reversed breakout label order on
2026-12-04, then clarified that the installed clock jumper comes from D12,
not the separately proposed D3. Firmware now matches that installed bench
wiring, including the limitations below; it has not been hardware-validated.

## Pin mapping

Rust `esp-hal` uses ESP32 GPIO numbers, not Arduino D-pin numbers.

| Purpose / connector | Nano pin | ESP32-S3 GPIO | Change from protoboard |
| --- | --- | --- | --- |
| J6 / PCB I2C_1 SDA, SCL | A4, A5 | 11, 12 | None; firmware I2C0 |
| J7 / PCB I2C_2 SDA, SCL | A6, A7 | 13, 14 | None; firmware I2C1 |
| Display on J11 / I2C_2B | A6, A7 | 13, 14 | Display moves from firmware I2C0 to I2C1 |
| SD clock jumper to actual CLK / J8 pad 7 | D12 | 47 | Existing CLK net also remains connected to breakout DAT1 |
| J8 actual SD MISO / pad 6 | D9 | 18 | Reassigned from intended CS net |
| J8 SD MOSI | D10 | 21 | None |
| J8 actual SD chip select / pad 4 | D11 | 38 | Reassigned from intended MISO net |
| J4 pressure P0, P1 | A0, A1 | 1, 2 | None |
| J5 pressure P2, P3 | A2, A3 | 3, 4 | None |
| Battery sense, R24/R25 | D2 | 5 | New calibrated analog input |
| J10 recording switch | D8 | 17 | Previously D4/GPIO7 |
| J10 recording LED / Nano D13 LED | D13 | 48 | None |

### SD header rework: experimental bench wiring

The table above describes the repaired firmware connections. Do not simply
reverse the four SPI GPIOs.
Adafruit's nine-pin header order is 3V, GND, CLK, SO, SI, CS, DAT1, DAT2, DET.
Tim confirmed the mounted order is DET, DAT2, DAT1, CS, SI, SO, CLK, GND, 3V:

| PCB pad | Original PCB net / GPIO | Actual breakout pin |
| --- | --- | --- |
| 1 | 3.3 V | DET: must be isolated from the supply |
| 2 | GND | DAT2: still grounded in Tim's current bench assembly |
| 3 | SD_CLK / D12 / GPIO47 | DAT1; now also jumpered to actual CLK |
| 4 | SD_MISO / D11 / GPIO38 | CS |
| 5 | SD_MOSI / D10 / GPIO21 | SI / MOSI |
| 6 | SD_CS_N / D9 / GPIO18 | SO / MISO |
| 7 | Unconnected | CLK: requires a jumper |
| 8 | Unconnected | GND: requires a jumper |
| 9 | Unconnected | 3V: requires a jumper |

Both binaries now use **D12/GPIO47 for clock**, matching Tim's installed jumper
from the original PCB SD_CLK net to actual breakout CLK. DAT1 shares that wire
and receives the same clock pulses. DAT2 is still grounded. Tim elected to try
the read-only diagnostic with this assembly before further mechanical rework.
Software cannot disable the card's DAT1 pin or isolate DAT2 from these nets.
The earlier D3/GPIO6 proposal avoided clocking DAT1 by supplying CLK separately;
it was not the jumper Tim installed. D3 is now unconfigured and remains free.

DAT1/DAT2 are normally held high by their pull-ups even in SPI mode. The current
DAT1-clock/DAT2-ground wiring departs from that requirement. This does not prove
the card is damaged or that every card will fail, but successful initialization
or one sector read does not validate reliable recording. Grounding DAT2 also
draws current through its pull-up; that is not the only concern. The supported
repair isolates DAT2 from ground and separates DAT1 from the clock signal,
or uses a correctly oriented/cross-wired breakout instead.

Tim reports DET is cut and actual 3V/GND are jumpered. Verify power by actual
breakout labels, not ambiguous header numbering: Tim's later numbered jumper
pairs do not match the earlier nine-position list. Disconnect battery and both
USB inputs during rework and continuity checks. Confirm actual 3V/GND polarity,
DET isolation, and absence of a hard 3V-to-GND short before powering. On a fresh
assembly, unwanted header pins can be omitted. A socket improves serviceability
but does not correct pin order.
If the backup breakout is instead rotated to restore the intended pin order,
it needs the original CLK D12 / MISO D11 / MOSI D10 / CS D9 firmware mapping;
do not use this repaired-mount pin assignment for that assembly.

### SD initialization and read-only diagnostic

The recorder now waits 500 ms with CS HIGH, sends 128 clocks with MOSI HIGH at
400 kHz, and keeps that clock until its initial volume-open operation succeeds.
It then restores the previous 1 MHz transfer rate. If the initial boot check
fails, a later successful startup retry also enables 1 MHz. This implements the
startup clocks required by `embedded-sdmmc`; it cannot repair incorrect wiring.
The inherited runtime card-removal/recovery behavior is otherwise unchanged.

The standalone `sd-check` example uses 100 kHz, sends startup clocks, prints the
raw CMD0 response, queries capacity, and reads sector 0. It does not write card
data or initialize the IMUs. Both binaries use the same repaired pin map. Use
the diagnostic first after verifying the physical connections. Build without
flashing:

```sh
cargo build --locked --offline --release -p quadriceps --example sd-check \
  --target xtensa-esp32s3-none-elf
```

The IMU slot order and addresses stay unchanged:

| Frame slot | Placement | Firmware bus / PCB connector | Address |
| --- | --- | --- | --- |
| 0 | Non-prosthetic upper | I2C0 / J6 | 0x69 |
| 1 | Non-prosthetic lower | I2C0 / J6, daisy chain | 0x68 |
| 2 | Prosthetic upper | I2C1 / J7 | 0x69 |
| 3 | Prosthetic lower | I2C1 / J7, daisy chain | 0x68 |

Connect the 7-segment backpack to J11. Its existing address remains 0x72.
**Both SW1 bridges must be OFF/open in I2C mode.** Closing them joins the two
SDA/SCL buses for future shared SPI use; that conflicts with the current two-bus
I2C configuration and repeated 0x68/0x69 addresses.

D3/GPIO6 (future IMU MISO) and D4..D7/GPIO7..10 (future chip selects) remain
unconfigured. The IMUs remain in I2C mode; their SPI
wiring and dip-switch modes are not implemented. B0/GPIO46 and B1/GPIO0 remain
unclaimed. Both affect boot mode and are connected to the Nano RGB LED.

## Recording control

Wire the recording switch between D8 and 3.3 V: closed/HIGH records;
open/LOW stops. The firmware uses an internal pull-down, so an absent switch
keeps recording OFF. An SPDT switch can instead select D8 between 3.3 V and GND.
The LED stays active HIGH on D13. Add the appropriate series resistor if using
an external LED; the Nano's existing D13 LED is already on the board.

The inherited 8888 error handling has not been redesigned in this pinout branch.
In particular, its previously reviewed IMU/readiness, fault-latching and SD-close
limitations remain. OFF is not a new guarantee that all queued data has reached SD.

## Battery telemetry

R24 = 100 kohm from +BATT to D2, R25 = 100 kohm from D2 to GND, with the
shown 100 nF capacitor. The nominal divider is 1/2, so a 4.2 V cell puts
approximately 2.1 V on D2. Firmware reconstructs `battery_mV = sense_mV * 2 * K`;
K compensates the actual divider/ADC gain error. D2 is never a digital output.

ADC1 is still owned by `sensors/pressure.rs`; it now also owns the D2 channel.
Only battery sense uses esp-hal's curve calibration, which produces millivolts.
Each batch averages 32 calibrated readings. The recorder takes one sample (plus
one discarded conversion after the ADC mux switch) per acquisition poll, rather
than blocking one frame for the full batch. Batches start about five seconds
after the previous one completes. No sample array or heap allocation is used.

The supplied generic 21-point resting-voltage lookup table gives a rounded
percentage by linear interpolation. A fixed-point EMA smooths voltage before
lookup (alpha = 1/4 per batch); its first value is seeded directly from the
first measurement. Increases are allowed because charging status is unknown.

Serial reports include filtered voltage, instantaneous batch voltage, and the
pre-K voltage needed for meter calibration:

```text
Battery D2/GPIO5: ~88%, 4100 mV filtered (instant 4100 mV; pre-K 4100 mV; sense 2050 mV; K 1000000 ppm; last ADC step ... us; charging unknown)
```

The example is illustrative, not a hardware measurement. Wi-Fi/e-ink code can
call `latest_battery_status().await` for a copy of the latest timestamped
`BatteryStatus`; it need not access the ADC or parse serial logs. It returns
`None` until the first batch completes. Its `charging` field is `None` on this
revision, not an assumed false. Pressure channels retain raw ADC counts, and
the 120-byte SD frame remains unchanged.

For a conventional 1S 3.7 V LiPo, 4.2 V is the normal full-charge voltage.
Discharge limits depend on the actual cell and protection circuit; around
3.0 V is a common lower limit, not a universal operating target. These percentages
are approximate: the actual pack has no supplied discharge curve, and loaded
voltage is not resting voltage. Charging can make the estimate read high, including
100% before charging finishes. CHG/PGOOD are described as LED-only in the supplied
spec, so firmware cannot detect that condition. Capacity in mAh is not used by
this algorithm (the supplied spec says 4000 mAh; earlier discussion said 4500 mAh).

Named settings live in `sensors/battery.rs`: `BATT_CAL_K_PPM`, `SAMPLE_COUNT`,
`REPORT_PERIOD_US`, `FILTER_DIVISOR`, `BATT_CUTOFF_MV`, and `LOW_CONFIRM_US`.
The compiled ESP32-S3 debug types show 64 bytes of monitor state and a 32-byte
telemetry snapshot, plus the mutex/optional storage overhead. The lookup table
is 84 bytes of constant data. No heap or 32-element sample buffer is used.
Hardware cycle cost and the effect on 225-Hz sampling still require measurement.

### Meter calibration: obtaining K

1. After this custom-PCB firmware is flashed, leave recording OFF. Keep the
   board powered and the load/charging state steady; no full-charge condition
   is required for voltage calibration.
2. Set the meter to DC volts and measure **across +BATT and GND**, not only at D2.
3. At approximately the same time, copy one or more serial lines. Use their
   **pre-K** value, not the filtered voltage or displayed percentage. That
   value is always before K, so this procedure also works when recalibrating.
4. Calculate `K = meter_voltage_mV / pre_K_mV` and
   `BATT_CAL_K_PPM = round(K * 1_000_000)`. For example, a meter reading of
   4.100 V and `pre-K 4000 mV` gives K = 1.025, so set
   `BATT_CAL_K_PPM` to `1_025_000`. Do not use this example value for the board.
5. Rebuild/reflash, then compare the **instant** corrected voltage with the meter.
   The filtered value needs time to settle after changes. A second comparison
   at a different battery voltage is useful: one gain factor does not remove
   all ADC nonlinearity or validate the generic percentage curve.

Calibration recorded on 2026-12-03 for this Nano/PCB: Fluke **3861 mV**, with
matching pre-K reports **3806, 3800, 3806, 3806, 3802 mV**. Their mean is
**3804 mV**, so `K = 3861 / 3804 = 1.014984227...` and the configured constant is
`BATT_CAL_K_PPM = 1_014_984`. This is a board-specific, one-point gain correction;
it does not establish accuracy across the full discharge curve. It must be
reflashed before the running firmware uses it. Keep pre-K logs uncorrected so a
later recalibration cannot accidentally apply K twice.

### Low-voltage handling

The status flag `low_voltage_confirmed` is set when filtered voltage is below
3350 mV across observed batches spanning 30 seconds. A recovery above threshold
or a gap longer than two reporting periods resets confirmation. Serial emits
a low-battery warning when this flag is set.

**This is advisory, not automatic cutoff or battery protection.** The attached
spec's deep-sleep step is not enabled: the inherited recorder has no reliable
SD-drain/close acknowledgement, and MCU sleep does not disconnect the common
3.3 V supply to external IMUs, SD and display. A shutdown policy must first
finish or explicitly abandon recording, acknowledge SD completion, and account
for remaining peripheral current and the actual cell protection. This telemetry
change does not establish that the charger/regulator/protection circuit is safe.

## Build and first bench check

Build without flashing:

```sh
cargo build --locked --offline --release -p quadriceps --bin quadriceps \
  --features sensor-fusion --target xtensa-esp32s3-none-elf
```

After checking physical wiring, switch state and the two open SW1 bridges, flash
this branch using the usual `cargo run` command with the same package, features,
and target. Rediscover the USB port rather than reusing an old device name.

For the first powered test:

1. Leave recording OFF and keep the battery supplying the cut-SJ1 Nano.
2. Check all required IMUs report Ready, software fusion is enabled, and the
   display works on J11. Confirm D8 open stays OFF before closing the switch.
3. Use the paired meter/pre-K procedure above, then check corrected voltage at
   D2 and the battery. Treat percentage as an estimate, especially while charging.
4. Check the per-poll ADC-step duration and sustained fresh-sample counts during
   each 32-poll batch. Compile success does not establish timing.
5. Capture a short stationary/tilt trial and audit the SD file using
   `tools/decode_leg.py` before collecting labeled training data.

The proposed external USB D+/D- wiring is not changed or validated by this branch.
Before wiring it, review connector selection and the VBUS/power-path arrangement;
do not connect two computer hosts to a shared D+/D- pair.

## References

- [Adafruit SD breakout schematic and header order](https://github.com/adafruit/Adafruit-MicroSD-SPI-or-SDIO-card-breakout-PCB/blob/master/Adafruit%20SDIO%20microSD.sch)
- [Adafruit SD breakout pin functions](https://learn.adafruit.com/adafruit-microsd-spi-sdio/pinouts)
- [Espressif SD pull-up requirements, including unused lines in SPI mode](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/sd_pullup_requirements.html)
- [Arduino Nano ESP32 GPIO mapping](https://support.arduino.cc/hc/en-us/articles/10483225565980-Select-pin-numbering-for-Nano-ESP32-in-Arduino-IDE)
- [Arduino B0/B1 guidance](https://support.arduino.cc/hc/en-us/articles/9625819325212-About-the-B1-and-B0-pins-on-the-Nano-ESP32)
- [esp-hal 1.2.2 curve-calibration source](https://docs.rs/esp-hal/1.2.2/src/esp_hal/analog/adc/calibration/curve.rs.html)
- [Adafruit LiPo voltage explanation](https://learn.adafruit.com/li-ion-and-lipoly-batteries/voltages)
- [TI on relaxed open-circuit voltage versus loaded-voltage gauging](https://www.ti.com.cn/zh-cn/video/6202855669001)
- [ESP32-S3 sleep modes](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/system/sleep_modes.html)
