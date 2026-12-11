# Tim’s field guide · Nano flash, gait recordings and classifier demo

**Meeting card · 7 December 2026 · `tim/main-integration` at `2cdbbed`**

1. **Flash the board in my hand.** Use the feature row below. All four IMUs and an SD card are needed for recorder mode.
2. **Record two hardware checks first.** All four stationary, then tilt one known IMU. Decode both. Look for the expected fresh slots, software orientation, plausible cadence and two different filenames.
3. **Collect labeled trials.** One activity per take. Write down the displayed filename immediately. Reserve a separate take of each activity for the demonstration.
4. **Demonstrate on the Mac.** Show a real recording’s health summary, train from the labeled activity folders, verify the exported model against PyTorch, then replay an unseen take through Rust. The current integrated Nano firmware records and fuses. Live gait predictions on the Nano are a subsequent firmware checkpoint.

## Flash the recorder

From a new Mac terminal, run:

```sh
cd /Users/timhoefler/Documents/SDP_GITHUB/SDP27-LegDay
git status -sb
espflash list-ports
```

Set `ESPFLASH_PORT` to the **current** Espressif `/dev/cu.usbmodem…` entry. The example below uses a previously seen port. Close any serial monitor holding it.

| Board in my hand | Set this shell variable |
| --- | --- |
| Team protoboard, old wiring | `board_features=recording` |
| Nathan’s custom PCB, right-facing direct SD header | `board_features=recording,board-custom-pcb` |
| My custom PCB, left-facing SD breakout with jumpers | `board_features=recording,board-custom-pcb,sd-left-facing` |

```sh
export ESPFLASH_PORT=/dev/cu.usbmodem214101
board_features=recording,board-custom-pcb,sd-left-facing
cargo run --locked --offline --release -p sdp27-leg-day --bin sdp27-leg-day \
  --target xtensa-esp32s3-none-elf --features "$board_features"
```

**Change the second line for the physical board.** `cargo run` builds, flashes and opens the monitor. Substitute `cargo build` for a compile-only check. Recording includes software Quat6. `quadriceps --features sensor-fusion` belongs to the historical recorder on its source branch. Omitting `recording` from the new app selects a preset whose live classifier task is still a stub.

- **Reconnect the monitor:** `espflash monitor --port "$ESPFLASH_PORT"`. Ctrl+C exits. If the port disappears, run `espflash list-ports` again. After a verified flash that says `waiting for download`, release any boot strap held for flashing and tap RESET to boot the app.
- **Only one IMU on my desk:** `cargo run --locked --offline --release -p quadriceps --example sensor-check --target xtensa-esp32s3-none-elf`. This installs the serial raw-sensor diagnostic. Reflash the recorder for the lab.
- **At the harness:** Start OFF. Wait for `Recorder ready`, then switch ON. Solid LED means the file header was acknowledged. Note the number. Switch OFF and wait for the LED to go dark or `SD file closed` before removing the card. Blinking LED / 8888 means fault; flag that take. On the custom PCB the input is D8, active HIGH. The protoboard uses D4 and its original pull-up. Custom firmware also reports battery voltage and estimated percentage.

**Parity with the existing harness:** the new recorder covers the intended four-IMU acquisition, pressure ADCs, switch, LED/display, software fusion and numbered SD files. It adds the 16-byte NW file header before the blocks; each frame is still 120 bytes. The older branch kept a rolling frame history, whereas the new recorder publishes the latest frame and has a writer queue. The queue cannot supply a classifier history while idle. Tonight’s physical cold boot, repeated recordings and decoded output are the acceptance test. A build cannot identify which image is already on the lab board.

## Label sheet to use while recording

The trainer needs **one verified activity class for each accepted span**. Its actual input label is the immediate **folder name** containing an unpacked recording. The number on the SD card is just the join key. The trainer discovers the classes in the folders. There is no requirement to collect the six example classes.

For a first demo, pick two or three clearly distinguishable activities such as `STAND`, `WALK` and `SIT`. Record several distinct 20–30 s takes of each if time permits. Keep placement and enabled sensors consistent. Separate another take per class before training; use another session or wearer if that is the generalization claim. A deliberate tilt is a hardware check and stays out of the gait dataset. Use separate short ASCII labels such as `STAIRUP` and `STAIRDN` if direction matters. The exporter stores **eight ASCII bytes per class**. Use unique uppercase names of eight characters or fewer. A steady seated posture and the act of sitting down deserve different labels if both are targets.

Save a CSV called `labels.csv` alongside your session files on the Mac. Example rows only; replace the filenames, times and labels with observations. Start and end are **seconds from the first stored frame**. End is exclusive; a blank end runs through the last frame. Use elapsed-time notes to trim setup, settling and switch handling. Exclude uncertain takes. One row per file in this recipe.

```csv
file,label,split,start_s,end_s,subject,notes
181.LEG,STAND,train,2,22,P01,standing still
182.LEG,WALK,train,3,23,P01,steady level walking
183.LEG,STAND,holdout,2,22,P01,separate take
184.LEG,WALK,holdout,3,23,P01,separate take
```

Step count, speed, footwear and placement notes help interpretation. The activity ID is the supervised target. A file mixing unmarked walking and standing has inadequate ground truth for this whole-take recipe.

## SD card → audited, labeled training files

Use a fresh session directory for each collection. Run these blocks in the same terminal from the repo root. Substitute the card volume name and copy the actual label sheet into `$session/labels.csv`. Keep the original card files and source notes.

```sh
export session="$PWD/recordings/meeting-01"
mkdir -p "$session/raw" "$session/audit"
ls /Volumes
cp -p /Volumes/MY_SD_CARD/*.LEG "$session/raw/"
```

For a quick look at one take:

```sh
python3 tools/decode_leg.py "$session/raw/181.LEG" -o "$session/audit/181.csv"
```

Read the sibling `181.summary.json`. Compare `nominal_sample_hz` (225 for new files), `frame_rate_hz` (measured), `fresh_frames_per_imu`, `available_quaternion_frames_per_imu`, `missing_frame_sequence_numbers`, frame intervals and warnings. Check how each slot responds in the tilt CSV. A stationary level IMU can legitimately have near-zero quaternion xyz. Check availability and the response to the tilt. ADC pressure counts can be nonzero with the sensors disconnected.

**Prepare only takes you accepted.** This copyable block creates category folders from the sheet, trims by measured timestamps and clears the pressure validity byte on classifier-input copies. Recorded pressure values, raw files, and audit CSVs retain their original data. Use the same pressure policy for future live inference. The trainer does not screen windows for sequence/timestamp gaps, so this recipe rejects trimmed takes with breaks larger than the Rust replay allows. Review per-slot quality separately. If a take fails, correct the manifest or choose another verified continuous take.

```sh
python3 - <<'PY'
import csv, math, os, re, tempfile
from pathlib import Path
from Scripts.unpack_leg import unpack
from tools.decode_leg import decode

s = Path(os.environ["session"])
with (s / "labels.csv").open(encoding="utf-8-sig", newline="") as stream:
    rows = list(csv.DictReader(stream))
seen, classes = set(), {"train": set(), "holdout": set()}
dest = s / "prepared"
if dest.exists():
    raise SystemExit(f"{dest} already exists; use a new session or move the previous preparation")
with tempfile.TemporaryDirectory(dir=s) as tmp:
    root = Path(tmp) / "prepared"
    for row in rows:
        name, label, split = (row[k].strip() for k in ("file", "label", "split"))
        if (not re.fullmatch(r"[0-9]+[.]LEG", name, re.I) or name.upper() in seen
                or not re.fullmatch(r"[A-Z0-9_]{1,8}", label) or split not in classes):
            raise ValueError(f"Check filename, duplicate, label or split: {row}")
        seen.add(name.upper())
        src = s / "raw" / name
        audit = decode(src, s / "audit" / (src.stem + ".csv"), force=True)
        if audit["nominal_sample_hz"] not in (None, 225):
            raise ValueError(f"{name}: model recipe expects 225 Hz")
        data = unpack(src.read_bytes())
        start = float(row["start_s"] or 0)
        end = float(row["end_s"]) if row["end_s"].strip() else math.inf
        if not (0 <= start < end):
            raise ValueError(f"{name}: invalid interval")
        first = int.from_bytes(data[:8], "little")
        out, prev = bytearray(), None
        for i in range(0, len(data), 120):
            frame = bytearray(data[i:i+120])
            t = int.from_bytes(frame[:8], "little")
            if not start <= (t - first) / 1e6 < end:
                continue
            seq = int.from_bytes(frame[8:12], "little")
            if prev and (seq != (prev[1] + 1) % 2**32 or not 0 < t - prev[0] <= 8888):
                raise ValueError(f"{name}: discontinuity at sequence {seq}; review interval")
            prev = t, seq
            frame[13] = 0
            out.extend(frame)
        if len(out) < 225 * 120:
            raise ValueError(f"{name}: less than one complete window in labeled interval")
        folder = root / split / label
        folder.mkdir(parents=True, exist_ok=True)
        (folder / (src.stem + ".Q6B")).write_bytes(out)
        classes[split].add(label)
        print(split, label, name, len(out)//120, "frames")
    if len(classes["train"]) < 2 or classes["train"] != classes["holdout"]:
        raise ValueError("For this demo, include at least two classes and a held-out take of each")
    root.rename(dest)
PY
```

## Train and export on the Mac

Python/PyTorch learns the weights; Rust runs the exported CNN. These commands use the Apple Silicon Mac. From the repo root:

```sh
python3 -c 'import numpy, torch, sklearn, matplotlib; print(torch.__version__)'
python3 Scripts/train_classifier.py train "$session/prepared/train" "$session/run-01" --width 16 --seed 0
cat "$session/run-01/report.txt"
```

If the imports fail, activate the project’s Python environment, or create a virtual environment and install `numpy torch scikit-learn matplotlib` there. Width 16 is a small starting point. Keep the run directory with the label sheet, original data, sensor policy and `git rev-parse HEAD`. Use a fresh output name for each experiment.

- **`model.ldm`** includes architecture, ordered labels, normalization and weights. There is no manual conversion to Rust arrays.
- **`golden.bin`** contains a raw validation window and PyTorch’s expected scores. It lets Rust check the entire conversion and inference path.
- **`report.txt` and plots** describe the trainer’s internal validation. It holds back the end of each training file with a gap between overlapping windows. Use the separate `holdout` takes for an independent demonstration. Several long trials are more useful here than many one-second snippets.
- Each input window contains **225 frames**. Preprocessing produces 24 accel/gyro channels, four pressure channels and 12 quaternion-derived gravity channels, then averages groups of three into **75 time steps**. Flagging pressure unavailable consistently lets me train the IMU-only hardware while preserving all 40 input slots.

## December 10 presentation shortcut

Run `./Scripts/mdr-replay.sh STAIRUP` at the repo root. [The rehearsed nine-class demo](../docs/mdr-classifier-demo.md) includes the generator, training commands and slide diagram. The host replay now accepts `--model` and `--golden` directly. The temporary-copy recipe below documents the earlier revision.

## Earlier temporary-copy procedure

The replay example embeds its weights at compile time. Use a **temporary copy of the committed source** so the team’s tracked demo weights stay intact. These commands use the run above and the held-out WALK take from the example sheet. Substitute an actual accepted filename and class.

```sh
candidate_src=$(mktemp -d)
git archive HEAD Cargo.toml Cargo.lock crates | tar -x -C "$candidate_src"
cp "$session/run-01/model.ldm" "$candidate_src/crates/legday-classifier/models/demo.ldm"
cp "$session/run-01/golden.bin" "$candidate_src/crates/legday-classifier/models/demo_golden.bin"
(
  cd "$candidate_src" || exit 1
  cargo +stable test --locked --offline -p legday-classifier --lib \
    --target aarch64-apple-darwin demo_model_matches_pytorch &&
  cargo +stable run --locked --offline --release -p legday-classifier \
    --example replay-frames --target aarch64-apple-darwin -- \
    "$session/prepared/holdout/WALK/184.Q6B" --no-pressure
)
```

**What to show on screen:** the known held-out activity, passing golden test, number of timing-valid windows and count predicted for each class. Repeat the replay line inside the temporary source directory for each held-out take. For a known WALK file, for example, 17 WALK votes out of 20 inferred windows means 17/20 for that take; report skipped windows alongside it. The example always prints “synthetic demo weights,” even after substituting a candidate. The two files copied into the temporary build establish which model it actually ran. Golden parity checks implementation agreement. Held-out predictions measure performance on those trials. Neither is proof of accuracy across wearers.

**If someone asks for a demo before new data exists:** run the following from the real repo. It uses the committed synthetic model and Alex’s real, previously unpacked sensor data. Show that the pipeline runs and reports quality; label the outputs as illustrative. In Alex’s files, dead IMUs correlate with the activity label.

```sh
cargo +stable run --locked --offline --release -p legday-classifier \
  --example replay-frames --target aarch64-apple-darwin -- \
  EX_MicroSD_Data/Alex_Data_processed/replay/6.Q6B --no-pressure
```

**To rehearse training with zero lab data:** run `python3 Scripts/train_classifier.py synth "$session/synthetic" --files 2 --seconds 10`, then use that directory as the trainer input and a new output directory. A single epoch (`--epochs 1`) exercises export and parity. Keep synthetic and real runs in separate directories.

**Rehearsal result at this commit.** On this Mac, four synthetic numbered NW-header files and a two-class label sheet passed through the preparation block above. The run trained for one epoch, exported a fresh LDM and golden pair, passed the Rust parity test, and inferred eight complete windows on a separate synthetic take. That verifies the commands. Tonight’s real files determine the gait result.

## What still has to happen for live inference on the Nano?

There is currently **no working live-classification flash flag in this integrated app**. Nathan’s SD readback code supplies previously stored frames. Capturing fresh frames, replaying from SD, and classifying a window are separate operations. The recorder feature enables capture, fusion and writing. Copying an LDM into the repo alone doesn’t spawn a classifier.

To finish the live path, link `legday-classifier` into `main_app`; embed the selected LDM; allocate the input and scratch buffers once; publish recent fused frames into a consistent 225-frame history even with SD recording off. On the classifier task, snapshot a complete window, release the lock, check timestamps and masks, clear pressure validity on that copy, then call `preprocess::frames_input` and `cnn::Model::infer`. Publish the winning label and timestamp to serial first. Measure inference time, RAM, and acquisition gaps on the Nano while all four IMUs run. Use the same golden pair and held-out motion trials to check the deployed image. A copy of `model.ldm` plus its paired golden file in the classifier crate is the existing embedding mechanism; `--install-demo` overwrites the tracked demo pair.

## What the memory settings actually select

| Setting | Integration branch at `2cdbbed` |
| --- | --- |
| PSRAM clock | `crates/main_app/main.rs` explicitly sets `SpiRamFreq::Freq80m` before calling the allocator. |
| PSRAM bus width | The pinned ESP-HAL 1.2.2 default is `PsramMode::Auto`. On S3 it attempts octal first, then quad if detection fails. Octal means eight data lines. A successful build gives no runtime readback. |
| Program flash | The HAL PSRAM setup inherits `FlashFreq80m` for runtime MSPI timing. Separately, `.cargo/config.toml` uses the stock `espflash flash` runner with no explicit flash mode, flash frequency or custom bootloader. **The integration branch does not guarantee QIO flash at 80 MHz.** QIO means four data lines. `--baud=921600` is the upload link speed. |
| SD | A separate SPI2 bus clocks the SD card. Its clock and breakout orientation flags are independent of program flash and PSRAM. |

My previous tested QIO setup is in commit `de34a91` on `tim/testing-memory-and-sensors`. Inspect it from this checkout:

```sh
git show de34a91:crates/scripts/espflash-runner.sh
git show de34a91:crates/scripts/bootloader/README.md
```

That runner explicitly uses a **DIO image header, 80 MHz, 16 MB and a QIO-capable second-stage bootloader**. The bootloader enables quad reads after ROM startup. Preserve that combination if porting it. A future dedicated change can restore the runner and bootloader, check its recorded SHA-256, and verify cold boot plus live flash-controller mode on each team board. Use the current recorder image for the meeting baseline. The 120 MHz DDR configuration has temperature-dependent timing considerations; this project’s target here is 80 MHz. [Espressif’s flash and PSRAM guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-guides/flash_psram_config.html)
