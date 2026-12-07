# Main integration change log

This is the cumulative review record for `tim/main-integration`. It covers work
already brought into this branch and the remaining steps before a PR to `main`.
Each completed step records its scope and validation; the checklist below is
work still required, not a list of features already functioning on the board.

Existing teammate comments are to remain intact. Add short explanations beside
new code where useful. The recorder's fixed 120-byte sensor-frame format and
original pressure measurements are to be preserved. Pressure selection belongs
at classifier ingestion, consistently with training.

## Baseline and preserved source branches

- Nathan's baseline: `origin/main-improvements`, commit
  `fa06d4ad566e7aa9fc954252785bf978db6fb6cd`. A fresh fetch on 2026-12-07
  confirmed it is an ancestor of the current integration branch.
- Tim's source checkpoint: `tim/custom-pcb-bringup`, commit
  `4834baefdb980caaa1ff88f8519a4c9599e47a03`. The functioning custom-PCB
  recorder, software fusion wiring, battery monitor, and hardware diagnostics
  remain preserved there while their functionality is ported in small steps.
- Working checkpoint before the board-selection patch: `382e51d`, two commits
  after Nathan's baseline. The existing VS Code checkout is used throughout;
  no separate working tree or new hardware-specific branch is needed.
- Nathan's sensor-backend, sensor-task, and visualization assignments (#1, #3,
  #16 in the earlier handoff) remain with their assigned contributor. Recorder
  and fusion integration should use the agreed sensor-frame interface rather
  than replace that work.

Detailed earlier notes remain in [docs/main-integration-log.md](docs/main-integration-log.md).
Some sections there describe their staged/uncommitted state at the time;
commits listed here establish the later checkpoints.

## Completed: portable libraries, commit 659c64d

- Restored `legday-classifier` and `legday-fusion`, including CNN inference,
  preprocessing, the earlier nearest-centroid baseline, quaternion math,
  Madgwick fusion, model/golden fixtures, and existing tests.
- Restored portable clock and fused-frame support in `legday-core`.
- Registered the local workspace members and made core hardware dependencies
  optional behind the chip feature so host tests can run on the Mac.
- Kept the team's raw-frame types as re-exports instead of introducing a second
  incompatible implementation. The fused wire format remains 120 bytes.
- Preserved Nathan's workspace profiles and third-party dependency versions.

Validation recorded at this checkpoint: 38 host library tests and 10 recorder
contract tests passed; S3 main/recorder/library builds passed. Importing these
libraries did not activate live fusion, classification, or new task spawns.

## Completed: recovered tools, data, and profile definitions, commit 382e51d

- Restored Python training/preprocessing scripts, LEG unpacking and decoding
  tools, their tests, and classifier/fusion reference documents from Tim's saved
  branch. The decoder produces per-frame CSV and a JSON health summary without
  modifying source recordings or sanitizing their raw measurements.
- Restored Alex's eight recordings, supplied labels, audits, and derived replay
  data. Added a host Rust replay example and a documented quality review.
- Verified that the eight files can pass through the existing inference path:
  122 windows completed; 12 timing/sequence windows were skipped. This used the
  synthetic demo model, so it is not a real-gait accuracy result.
- Identified label-correlated sensor failures in that dataset. A controlled
  experiment needs the same enabled channels across labels, recording-level
  holdouts, and verified label intervals. No new model was trained or installed.
- Added `board.rs` definitions for protoboard and reworked custom-PCB wiring.
  At that checkpoint these were definitions only, with no startup selection.

References: [data/replay review](docs/alex-offline-replay.md),
[training workflow](docs/classifier-training-workflow.md), and
[decoder usage](tools/README.md).

## Additional recovered document and USB bring-up

- Restored `docs/Data_layout_&_measurements.md` unchanged from the custom-PCB
  branch. Section 10 documents every field in the 120-byte frame. Its bench
  measurements describe historical firmware/hardware, not a fresh benchmark of
  Nathan's new task layout. This restoration was still untracked when this log
  was created; include it deliberately in a later commit.
- Added a standalone `usb-link-check` example that prints a heartbeat without
  configuring external sensor/SD/status pins. It built, but was not the image
  used for the subsequent flash test.
- The existing `382e51d` main image built and flashed successfully through the
  custom PCB's charging USB-C connector to an ESP32-S3 v0.2 with 16 MB flash.
  Flash verification was enabled. It was left in the bootloader because that
  image still contained prototype pin assignments. Runtime acquisition, charger
  capability, and sensor health were not established by that upload.
- Untracked `EX_MicroSD_Data/11.*` files were already present before this patch.
  They are user inputs/results and are not edited, staged, or removed here.

## P2b: connect board selection to main_app, 2026-12-07

### Build selection

One application supports the two assemblies and the two custom-PCB SD mountings.
Hardware selection is independent of recording, replay, and classification mode.

| Features | Board | SD mounting | CLK / MISO / MOSI / CS |
| --- | --- | --- | --- |
| None added | Protoboard | Existing assembly | 47 / 38 / 21 / 18 |
| `board-custom-pcb` | Custom PCB | Right-facing, direct headers | 47 / 38 / 21 / 18 |
| `board-custom-pcb,sd-left-facing` | Custom PCB | Left-facing, reworked jumpers | 47 / 18 / 21 / 38 |

All numbers are ESP32 GPIO numbers. `sd-left-facing` without `board-custom-pcb`
is rejected at compile time. These features belong to the `sdp27-leg-day`
package, not the legacy `quadriceps` application.

From the repository root, build the selected main application with:

```sh
# Protoboard; preserves the default board choice.
cargo build --locked --offline --release -p sdp27-leg-day --bin sdp27-leg-day \
  --target xtensa-esp32s3-none-elf

# Nathan's custom PCB, right-facing SD breakout.
cargo build --locked --offline --release -p sdp27-leg-day --bin sdp27-leg-day \
  --target xtensa-esp32s3-none-elf --features board-custom-pcb

# Tim's custom PCB, left-facing SD breakout with the existing rework.
cargo build --locked --offline --release -p sdp27-leg-day --bin sdp27-leg-day \
  --target xtensa-esp32s3-none-elf --features board-custom-pcb,sd-left-facing
```

When intentionally flashing, replace `cargo build` with `cargo run` and set
`ESPFLASH_PORT` to the freshly discovered port. These commands select wiring;
they do not make the incomplete recorder/classifier tasks functional.

### Files and behavior changed

| File | Change and reason |
| --- | --- |
| `crates/main_app/Cargo.toml` | Add the two hardware-selection features without changing the default chip, dependencies, or operating preset. |
| `crates/main_app/bin/board.rs` | Add the direct/right-facing custom profile, select a profile from features, and assign owned HAL pin handles from that profile. Reject duplicated/unavailable digital pin assignments before configuring outputs. Guard the existing fixed A0..A3 pressure-reader assignment. Update only our own earlier module/status notes to reflect active startup selection. |
| `crates/main_app/main.rs` | Use the selected SD, I2C, switch, recording-LED, and display-bus assignments. Log the selection at startup. Configure custom D8 as input with pull-down; retain the legacy protoboard D4 pull-up setting. Keep recording LED initially OFF. |
| `crates/main_app/bin/tasks/gpio_task.rs` | Accept absent auxiliary status LEDs and the selected recording LED. The task remains a stub; this patch does not implement recording control. |
| `change_log.md` | Start this cumulative PR review record, including earlier commits and remaining integration work. |
| `docs/main-integration-log.md` | Append the new checkpoint; preserve earlier entries as historical records. |

The draft power/network/classifier lights have no agreed physical connections.
They are now absent rather than initialized on GPIO30 (memory), GPIO17 (custom
recording input), or GPIO6 (reserved for possible IMU SPI). The recording LED
uses GPIO48 in both board profiles. No legacy recorder or sensor-backend files
are changed. Analog pressure pins remain GPIO1..GPIO4; custom battery GPIO5 is
identified in the selected profile but is not initialized/read by this patch.

### Validation and current limits

- Passed locked/offline S3 release builds for the protoboard, right-facing
  custom PCB, and left-facing custom PCB. Each main build currently reports 97
  warnings, mostly the existing unused imports/placeholder code.
- Passed the unchanged legacy `quadriceps` S3 release build (25 warnings).
- Confirmed that `sd-left-facing` alone fails with the intended explanatory
  compile error rather than silently selecting the wrong wiring.
- Verified all existing comments in `main.rs`, `gpio_task.rs`, and the package
  manifest were retained. Only our earlier `board.rs` module/status notes were
  updated; new comments explain new wiring behavior.
- Confirmed that the sensor backend, legacy recorder, root manifest, lockfile,
  prior untracked files, and staged contents are unchanged. `git diff --check`
  passed. Only `board.rs` was run through rustfmt; no unrelated files were
  reformatted.

No hardware flash or task activation is part of P2b. Selecting the custom PCB
does not yet restore all behavior from the custom-PCB source branch. The patch
and this log are left unstaged for review; no commit or push was performed.

## P3 and P4 · Recording, software Quat6 and LEG decoding · 2026-12-07

Build the `sdp27-leg-day` binary with `--features recording` for the protoboard.
Add `board-custom-pcb` for the right-facing custom assembly, or both
`board-custom-pcb,sd-left-facing` for the reworked left-facing assembly.
Selecting recording uses Nathan's SD-recording preset and includes fusion.

```sh
cargo build --locked --offline --release -p sdp27-leg-day --bin sdp27-leg-day \
  --target xtensa-esp32s3-none-elf --features recording,board-custom-pcb,sd-left-facing
```

| Where to review | Behavior |
| --- | --- |
| `crates/main_app/main.rs`, `Cargo.toml` | Construct SPI on the core that owns it. In recording mode, start the SD writer on core 1 and the capture task on core 0. The package's only new dependency is the existing local fusion crate. |
| `bin/tasks/recorder.rs` under `main_app` | Capture owns the existing sensor reader, switch and recording indicators. A FIFO holds up to 225 messages while FAT operations run on the other core. A stop request follows the final queued frame. A full queue ends the session and latches a visible fault after the queued prefix has been drained. |
| `bin/sensors/imu.rs` under `main_app` | Port the bounded startup retry loop from Tim's bring-up branch. Each enabled slot gets up to three attempts, with 100 ms between failures. The register setup and polling path still use the integration branch's sensor reader. |
| `bin/sd_controller.rs` under `main_app` | Use a create-only numbered file, persist its header before acknowledging start, and keep the handles open through the session. Check block writes, file length growth, flush and close. Scan failures reach the recorder. SD initialization uses the bring-up sequence of 128 idle clocks at 400 kHz followed by 1 MHz transfers after mounting. |
| `crates/legday-core/src/leg_file.rs` | Share one block size between Nathan's header and the writer. Each 12 KiB block holds up to 102 whole frames. The final block carries its own used length and zero padding. |
| `tools/decode_leg.py`, `tools/leg_header.py`, `Scripts/unpack_leg.py` | Parse block size and nominal rate from the 16-byte `NW` header. CSV offsets and the input hash include the header. The JSON distinguishes nominal and measured Hz. Both tools retain the legacy headerless input path. |
| `tools/README.md` and decoder tests | Document header offsets and cover declared block sizes, conflicting overrides, malformed headers, truncated blocks and extraction. |

**Switch and display.** Start with the switch OFF. After media and all four
required IMUs initialize, the optional display shows 0000. The recorder
requires a stable OFF followed by a stable ON (30 ms debounce). This keeps a
floating/open protoboard switch with a pull-up from silently starting a file
at boot. Solid LED means the new file and header are open and acknowledged.
OFF ends acquisition for that file. Wait for the LED to go dark or the
file-closed serial message before removing power or media. A blinking LED
and 8888 on an attached display mean a latched fault. A queue overflow can
leave a structurally valid prefix of an interrupted take. Keep that take
identified as incomplete. Numbers above 9999 exceed the display and 8888 is
reserved. After startup, individual stale/failed IMU reads still use the
per-frame masks. Seeing a solid LED alone does not establish four fresh IMUs.

**Quaternion path.** Every acquisition in recording mode, including idle time
between takes, runs `sensors.read → frame::encode → FrameFusion::update →
encode_le`. The same fused bytes go to the latest-frame snapshot and, during
a take, the SD queue. The four filters retain their state across switch cycles.
The source flags and per-slot fresh mask describe quaternion availability.
The ADC pressure counts pass through at bytes 64–71. The nominal polling
rate is 225 Hz. Actual cadence and per-slot freshness come from the recording.

**Validation.** The default main image and all three recording/board
combinations linked as locked, offline S3 release builds. The Mac ran 39
library tests, 10 classifier/recorder contract tests and 12 Python decoder
and unpacker tests. A separate Mac fixture used the actual Rust fusion,
header and block encoder for 103 synthetic four-IMU frames. Both Python
tools read one full block plus a one-frame final block. CSV reported 103
available quaternions per slot, preserved pressure counts and frame offsets
18 and 12306 at the two block starts. The unpacked payload matched all 103
Rust output frames byte for byte. Headerless Alex `1.LEG` still decoded to
4,091 frames from 61 blocks of 8,192 bytes. These checks used no attached
hardware. Physical recording, SD latency and repeatable cold starts remain
bench checks.

**Assembly follow-up.** `legday-classifier/src/cnn.rs::dot` serves dense
layers, convolution and attention. Its S3 path requires 16-byte alignment
on both inputs and a common length divisible by four. The fusion filter
mostly works with small 3- and 4-component expressions. Benchmark a complete
four-slot update alongside sensor read time before adding a shared kernel.
The current recorder calls portable fusion math.

## P5 · Custom-PCB battery telemetry · 2026-12-07

- Restored the battery estimator and its ten tests from `tim/custom-pcb-bringup`
  in `crates/main_app/bin/sensors/battery.rs`. The gain of 1.014984 comes from
  Tim's original Nano and divider (3,861 mV on the Fluke and 3,804 mV pre-K).
  Compare the live result with a meter when using a different Nano or PCB.
- The custom profile enables calibrated readings on D2/GPIO5. The battery
  task and pressure reader take turns on one ADC1 driver. Each pressure
  scan holds the lock for its four raw readings. Each battery step holds it
  for two conversions, discarding the first after switching channels. Both
  release it before logging or sleeping. Protoboard builds omit the battery
  pin and task. Pressure fields retain their original four ADC counts.
- `bin/tasks/battery_task.rs` collects 32 spaced samples, publishes a filtered
  voltage and estimated percentage, then waits five seconds for the next
  batch. It runs on the custom PCB even with recording idle or faulted.
  `latest_battery_status()` exposes the latest completed measurement to future
  consumers. The voltage estimate has no charger-status input. Restored the
  compatible USB filter `tools/monitor_battery.py` from the bring-up branch.
- Passed all ten host estimator tests and checked that the serial filter
  parses the new task's output format. Five locked/offline S3 release builds
  linked (default, custom, and recording on each of the three wiring profiles).
  Battery voltage and recording cadence with the new task still need a bench check.
- Verified GitHub branch tips on Dec 7. `origin/main` at `6f1b16e` and
  `origin/main-improvements` at `fa06d4a` are both ancestors of the published
  `tim/main-integration` at `382e51d`. Local P2b–P5 edits still need to
  be reviewed and committed for inclusion in a PR.
- The user's home `sensor-check` output showed ten fresh samples from I2C0
  address 0x69 with only that IMU connected. The separate diagnostic exercised
  raw acquisition. The recorder, fusion, battery task and SD writer require
  their own hardware checks.

## Remaining integration and merge checklist

- [x] Implement and build recording mode, switch/LED/display acknowledgments,
  software fusion in the capture path and support for both LEG layouts on the host.
- [ ] Capture one stationary take and one deliberately tilted take on the
  physical hardware. Verify the actual four-slot freshness, software source
  counts, orientation response, close acknowledgments and file numbering.
- [x] Port the custom-PCB battery monitor and verify the estimator and builds.
- [ ] Compare the custom board's filtered battery voltage with a meter and check
  frame intervals through several battery reporting periods during a recording.
- [ ] Connect the classifier task to a consistent recent frame window and the
  exported model. Add matching enabled-sensor policy on Python/Rust ingestion,
  and measure inference time, RAM use, acquisition gaps, and scheduling impact.
- [ ] Keep dataset preparation/training reproducible: raw recordings + labels,
  quality audit, recording/session holdouts, model + normalization + provenance,
  and Python/Rust golden parity. Do not claim accuracy from the synthetic model
  or Alex's label-correlated sensor dropouts.
- [ ] Bench-test the actual protoboard and both custom-PCB SD mountings. A build
  cannot establish electrical routing or recording correctness. Check file
  creation, multiple switch cycles, final flush, all IMUs, fusion fields, and
  visible failure handling before making this the team's recorder.
- [ ] Refresh Nathan's branch and `main` before PR creation. Agree the merge
  order with his existing PR so the final comparison has the intended base.
  Review example-data/generated-output size and all untracked files explicitly.
  No commits, pushes, or PR creation are performed automatically by this log.
