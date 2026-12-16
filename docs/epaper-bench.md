# LegDay display bench notes

## First test on the spare Nano

The ESP32-S3 ran the Waveshare 2.9-inch (B) V4 full-refresh sequence on SPI3 at 1 MHz using 3.3 V. BUSY took 16.353 seconds and Tim saw all three color bands. The printed panel revision is still unconfirmed.

| Display | Nano | ESP32-S3 | Custom PCB J10 |
|---|---|---|---|
| DIN | D3 | GPIO6 | 9 |
| CLK | D4 | GPIO7 | 7 |
| CS | D5 | GPIO8 | 5 |
| DC | D6 | GPIO9 | 3 |
| RST | D7 | GPIO10 | 1 |
| BUSY | D0/RX | GPIO44 | 17 |
| VCC | 3V3 | 3.3 V | 8 |
| GND | GND | GND | 11 |

For a J10 test, leave both SW1 switches open and the J2/J3 IMU SPI leads unplugged. Verify the actual ribbon mapping end-to-end with power removed, especially 3V3 and ground. These numbers refer to the PCB connector.

## Two-button menu on the standalone breadboard

Since v6 the two buttons use J10 pins 2 and 4. With power disconnected, remove the old D9/D10 connections and disconnect the button commons from GND. Use normally open switches with a separate 1 kΩ series resistor for each signal. Either side of each resistor can face its button. The firmware enables internal pull-downs.

| Action | Wiring from 3V3 (J10 pin 8) | Input |
|---|---|---|
| Next | 3V3 → button → 1 kΩ → D8 | GPIO17, J10 pin 2 |
| Previous | 3V3 → button → 1 kΩ → D13 | GPIO48, J10 pin 4 |
| Select | Press both together for at least 20 ms, then release both | Select the highlighted action |

The [Nano schematic](https://docs.arduino.cc/resources/schematics/ABX00083-schematics.pdf) shows Q1 driving the D13 LED. It should light while Previous is pressed. The resistors limit current if a different firmware configures a pin as an output. The existing production recorder still drives D13 as an LED and reads D8 as a switch. Use the menu example for this wiring and disconnect the original D8 switch.

## v8 demo for Nathan

This breadboard uses the original KiCad wiring. **Include `--features sd-right-facing`** for this setup. The two displays use SPI3 and I²C0. The SD breakout uses SPI2, initially at 400 kHz and then 4 MHz. A0–A3 stay free.

| Breakout signal | Nano | GPIO |
|---|---|---|
| CS / DAT3 | D9 | 18 |
| SI / CMD / MOSI | D10 | 21 |
| SO / DAT0 / MISO | D11 | 38 |
| CLK | D12 | 47 |
| 3V3, GND | 3V3, GND | — |

With power off, insert a FAT16 or FAT32 card. Reconnect USB and run from the repository root. Omit the feature only for the reworked left-facing breakout with D9 and D11 exchanged.

```sh
cargo run --locked --offline --release -p sdp27-leg-day --example epaper-menu --features sd-right-facing --target xtensa-esp32s3-none-elf
```

1. Wait for **LEGDAY HOME**. D8 moves down, D13 moves up, pressing and releasing both selects. Only four rows fit. Press Next again to scroll to the fifth.
2. Choose **New Recording → Start Demo**. The OLED shows elapsed time while the Nano writes a new `DEMO0001.LEG` or the next available number. Start requires a second selection. No files are created at boot.
3. Choose **Stop and Save**. Wait for **Saved to SD** before powering down. The writer flushes the last padded block, closes the file, reopens it and checks the length, header and first synthetic frame. An error may leave a partial file. Keep the card inserted until power is off.
4. Choose **Home → Browse Recordings**. The browser shows real root-level FAT short names, up to 512 visible ASCII .LEG entries including trashed names. Demo takes appear first. Back sits above the first file. Select a take and open **File Information** or **First Frame**. Use D8 and D13 to scroll. The bar at the right shows where you are in the list.
5. For a safe retake demonstration choose a DEMO file, then **Re-record → Start Retake**. Cancel is selected initially. Stop and Save creates a new numbered demo file and puts the original in Trash after the new one passes the reopen checks.
6. **Move to Trash → Confirm Trash** removes a file from the browser. **Home → Trash → filename → Restore** brings it back. Both default to Cancel. The Trash menu is below Settings. The Back action in the file menu is below Move to Trash.

### Inspect a take without writing to the card

Press and release both buttons on a row marked `>` to open its detail page. Select Back or any plain value to return one level. Returning from an IMU or pressure page puts the cursor back on the same row. The inspector reads only the first sample for sensor details.

- **File Information** shows the nominal rate, block size, file size, block and frame counts, first-to-last timestamp span in whole milliseconds, block length check, format and header/frame sizes. Only the NW signature, block size and nominal rate come from the 16-byte header. A legacy file assumes 12 KiB blocks and 120-byte frames, with no guessed sample rate.
- The frame count uses each block's big-endian used length, excluding its two length bytes and the padding. `BLOCK LENGTHS OK` checks the layout only. It says nothing about sensor quality. A truncated or malformed block suppresses the totals. For more than 1,024 blocks the inspector skips the scan to bound the time spent on synchronous card reads. Use the Mac decoder for those files.
- **First Frame** shows sequence, binary IMU and pressure masks, whole seconds plus remaining microseconds of the MCU timestamp, status flags in hex and orientation source or synthetic marker. The rightmost mask bit is slot 0. A mask of `1111` is decimal 15.
- **IMU 1–4** correspond to slots 0–3 in order. NP means non-prosthetic, P means prosthetic. Each side lists upper then lower. Check freshness before interpreting raw accelerometer and gyroscope counts. QX, QY and QZ are the signed Q30 integers stored in the file. QW is not stored. Quaternion availability follows the decoder's freshness and orientation-source bits.
- **Pressures** shows A0–A3 as raw ADC counts. Sampled means the channel's bit is set. The current recorder sets all four bits even with no pressure sensors attached.

**Trash is reversible.** The card keeps the original .LEG data. A zero-byte `LEGTRASH/<basename>.DEL` marker controls visibility. Restore removes only the marker. This avoids losing takes or leaking allocated clusters through the current SD library's unlink operation. Trash does not reclaim space. The files remain visible on a computer, so exclude trashed takes and all DEMO files from training. Remove matching markers if manually deleting or renaming files on the Mac.

**Recorded format.** The shared `legday-core` writer supplies the 16-byte NW header and 12,288-byte blocks. The 120-byte frames have a generated 225 Hz timebase, advancing sequence, synthetic status bit 15, no valid sensors and zero IMU, pressure and quaternion payloads. The timestamp represents simulated sampling. This tests storage and UI, not live IMU timing. The breadboard has no RTC, so FAT dates use a fixed placeholder.

To decode a demonstration after powering down and mounting the card on the Mac, adjust the volume and file names as needed.

```sh
python3 tools/decode_leg.py "/Volumes/NO NAME/DEMO0001.LEG" -o /tmp/DEMO0001.csv
```

**December 15 v7 bench test.** The spare Nano mounted a 31,268,536,320-byte card with 20 recordings. Files 18–20 had NW headers at 225 Hz and 17 was headerless. Tim confirmed D8, D13, Select and the live file list. The first new take, DEMO0001.LEG, closed with 1,694 generated frames and 208,912 bytes. The reopen check passed. Separate tests on disposable FAT16 and FAT32 disk images exercised cancel, retake, trash, restore and legacy preview. The Python decoder read 2,250 synthetic frames in 23 blocks for a ten-second test file.

### Display behavior

The v4 cursor fix passed the bench test. The v5 demo adds the OLED timer in `crates/main_app/examples/epaper/oled.rs`. Only the e-paper is rotated 180°. The production recorder is unchanged.

#### OLED timer on the spare Nano

Connect VCC to 3V3, GND to GND, SDA to A4/GPIO11 and SCL to A5/GPIO12. The module marked NFP1315-61AY acknowledged at 0x3C, and the SSD1306-compatible 128 × 64 initialization and first screen transfer succeeded. The 0x78/0x7A markings are the write bytes for 7-bit addresses 0x3C/0x3D. The demo tries both at 100 kHz. The earlier demo only checked for an ACK.

The OLED shows READY during e-paper startup and elapsed minutes and seconds while recording. It adds hours after one hour. Only changed digits need repainting between ticks. Stop and Save holds the final time until Home or sleep.

Bench result on December 15 with the spare Nano and 3.3 V supply. Tim confirmed that the OLED counted up and returned to READY after the test. Serial confirmed successful writes for seconds 0 through 10, Stopped(10) and Ready. The first tick completed during the 1,420 ms e-paper refresh.

If the OLED fails to initialize or a write fails, the menu continues on e-paper. Check serial for the error, then power down to check wiring and restart to probe again.

#### E-paper controls

The red DEMO marker stays fixed. On boot the menu opens directly on New Recording. Tap D8 three times at half-second intervals to reach Settings. Repeated taps stop at the end. Previous and Next update the target during BUSY. A single key moves the cursor on release. Hold either key, add the other, then release both to select. If the cursor is moving on the same page, Select waits until the requested row appears. Another navigation tap cancels that pending selection. Repeat presses during a page change cannot activate an unseen control.

If the menu seems stuck, release both keys. The five-second USB status shows the page, row, display state, D13/D8 pressed flags and BUSY. An idle board should show both buttons false. A failed panel operation enters RetryOnPress. Tap and release one button to request a full redraw without repeating the action. A normal wake can take about 16 seconds with red and white flashing. At the end of a list, D8 has nowhere to go. Tap D13 to move up.

- **Sensor Diagnostics** shows the OLED address probe, the SD file count and the offline IMU state.
- **Settings** toggles arrow/inverted highlighting and idle sleep between 10 minutes (default) and 2 minutes. Settings reset on reboot. The timer page stays awake. The next menu change after sleep needs a base refresh and can produce visible red/white flicker. Serial distinguishes a base refresh from a partial update.

### Wire time and visible latency

Measured during v2 startup and the v5 timer test on December 15 at 1 MHz. Transfer timing includes SPI overhead. Refresh time runs from activation to BUSY release.

| Update | Pixel payload | SPI | Refresh |
|---|---:|---:|---:|
| Two-plane base | 9,472 bytes | 77.392 ms | 16,209 ms |
| 24 × 96 cursor | 288 bytes | 2.840 ms | 1,423 ms |
| v5 menu with OLED active | 3,904 bytes | 32.199 ms | 1,420 ms |

Earlier builds used different windows for the cursor, file highlight and page changes. When moving the cursor after leaving Diagnostics, Tim saw the old page return on alternating taps. In v4 every partial update sends the entire changing area (244 × 128, 3,904 bytes). The red DEMO label stays outside it. The extra SPI traffic costs about 30 ms at 1 MHz and avoids relying on pixels left over from a previous page. Buttons are sampled between 512-byte chunks and during BUSY. Boot and wake still use the color base refresh.

To check for stale pages, enter Sensor Diagnostics and select Back. Home should return with Sensor Diagnostics highlighted. Tap D13, then D8. The arrow should visit Browse Recordings and return to Sensor Diagnostics while the title stays on Home. In serial, a D8 tap alone prints `Released D13=false D8=true`. Only a two-button release should print both flags true. Compare the `Ready` page with the title on the panel after each refresh.

The controller stores the image in RAM. Command 0x20 starts the physical update. Keep panel power and reset stable until BUSY clears. A Nano restart can also reset the display, so the visible image cannot confirm a recording is still active. A completed image persists after power-off. [Waveshare V4 register and update sequences](https://files.waveshare.com/upload/a/af/2.9-inch-e-Paper-%28B%29--V4-user-manual.pdf)

### Color and RAM on the v8 breadboard

The December 15 v8 flash logged 77.432 ms to send both color planes at 1 MHz and 16.207 s from refresh activation to BUSY release. This measures the controller, not the duration of visible flickering. The two post-refresh writes that prepare the next partial update are outside that SPI measurement. Normal menu updates take about 32 ms to send and 1.42 s to refresh.

Keep red for a fixed label such as DEMO. A static red warning symbol can stay in the right margin while a black arrow or box next to it changes. Show a fault immediately on the OLED, then in black on the e-paper. Wait until recording has stopped before doing a color redraw for a persistent fault. [Waveshare's V4 manual](https://www.waveshare.com/wiki/2.9inch_e-Paper_Module_%28B%29_Manual) describes black-and-white partial updates. Its [Python driver](https://github.com/waveshareteam/e-Paper/blob/master/RaspberryPi_JetsonNano/python/lib/waveshare_epd/epd2in9b_V4.py) also has a fast color sequence. We have not measured that sequence on this panel.

Measured December 16 from the v8 Xtensa release build with `sd-right-facing`, using Rust type layouts and the ELF symbol and section tables.

| Object | Bytes | Included |
|---|---:|---|
| E-paper image cell | 4,737 | One 296 × 128 bitmap at one bit per pixel, reused for both planes, plus the cell flag |
| E-paper Panel | 6 | SPI and pin handles |
| OLED object | 1,120 | Includes the 1,024-byte bitmap, interface and display state |
| **Direct display objects** | **5,863** | **5.73 KiB** |
| SD recording block cell | 12,296 | Includes 12,288 bytes for one padded block |
| File catalog cell | 6,156 | 512 names and bookkeeping |

The whole example has 24,880 bytes of `.data` and 6,260 bytes of `.bss`. These already include the three static cells above. Other costs include 5,872 bytes of RAM code, 1,024 bytes of vectors and the live stack. The OLED is local. One Navigation object is 336 bytes and each Menu snapshot is 320 bytes. Object sizes do not give peak stack usage. Measure that on the integrated tasks before sizing their stacks.

The example does not link the CNN. For the current `demo.ldm`, the model API reports 82,636 scratch bytes with the default column budget. With 12,000 bytes of input, 24 bytes of logits and a 27,000-byte window, those buffers total 121,660 bytes. If the 149,336-byte model is copied into RAM, the subtotal becomes 270,996 bytes before alignment, metadata and stacks. The older measurements in `docs/classifier.md` used a smaller column budget. Avoid duplicating the recorder's block buffer when integrating the UI.

## Decisions to revisit with the team

- Use the menu chord for Start/Stop and the OLED for immediate recording status when integrating with the recorder. Confirm the displayed filename after pending movement settles.
- J10 pin 6 (B0/GPIO46) and pin 16 (B1/GPIO0) are boot straps shared with the RGB LED. GPIO0 low at reset requests the bootloader with GPIO46 low. A firmware delay cannot change what was sampled at reset. D1/TX on pin 19 can drive boot messages, so avoid a direct button short to ground. Evaluate these on the bench before assigning controls.
- Before connecting this timer to real recordings, check the OLED address in the main app, 3.3 V pull-ups and IMU timing on the shared bus. Drive recording status and immediate errors from the recorder itself.
- Connect the file browser to Nathan’s playback code to step beyond the first frame. Keep existing takes until a replacement closes successfully and the user confirms. Use an inverted filename and reserve red for persistent status or errors during a color refresh.
- Before integrating, measure partial refresh, button response and ghosting across repeated moves. Keep blocking display waits out of acquisition and SD writes. An e-paper image persists through power loss, so an on-screen recording indicator needs a live LED or OLED alongside it.

[Waveshare V4 partial-refresh example](https://github.com/waveshareteam/e-Paper/blob/master/RaspberryPi_JetsonNano/python/examples/epd_2in9b_V4_test.py) · [Arduino Nano ESP32 pinout](https://docs.arduino.cc/resources/pinouts/ABX00083-full-pinout.pdf) · [ESP32-S3 boot straps](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/boot-mode-selection.html) · [SSD1306 address selection, section 8.1.5](https://cdn-shop.adafruit.com/datasheets/SSD1306.pdf)
