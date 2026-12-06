# Alex recordings: offline replay and label review

Reviewed on 2026-12-06. This is an offline classifier pipeline check. It does not
train a model, measure gait-classification accuracy, or change firmware tasks.

## Where the integration currently stands

The workspace is on `tim/main-integration`, at pushed commit `659c64d`.
It is based on Nathan's `main-improvements` commit `fa06d4a` and adds the portable
frame/fusion/classifier libraries. A fresh fetch still shows `fa06d4a` as the
remote `main-improvements` tip at the time of this review.

The three staged P2a files define board profiles only. They are not selected by
startup yet. The main application's sensor, classifier, and recording task
wiring remains incomplete. The custom PCB runtime changes and battery monitor
remain on the preserved `tim/custom-pcb-bringup` branch. They have not all been
ported into this application.

The example data disappeared from the file browser because the integration
branch did not contain that folder. It was still present in the saved custom
PCB branch, not deleted from the repository's history.

## Restored inputs and provenance

- Restored `EX_MicroSD_Data/Alex_Data/1.LEG` through `8.LEG` from source commit
  `4834baefdb980caaa1ff88f8519a4c9599e47a03` without switching branches.
- Restored their eight summaries and the batch health audit under
  `EX_MicroSD_Data/Alex_Data_processed/`. Each summary's input SHA-256 matches
  the restored recording. The batch audit also discusses 9-11; those possible
  scraps were not used in this replay.
- Restored the existing `Scripts/unpack_leg.py` and its tests, plus the existing
  classifier/fusion reference documents. These were omitted from the earlier
  library-only integration, rather than removed from the source branch.
- Read Alex's supplied `Data description 12_1_2026 - Sheet1.csv` from Downloads
  and saved a byte-identical copy alongside the raw recordings. The source CSV
  and recordings were not edited.

These recovered inputs, derived replay results, and the new host example are
left unstaged. The previously staged board-profile patch is unchanged; its
staged-diff hash was checked before and after this analysis. Nothing was
committed, pushed, or flashed.

## What the label CSV establishes

The CSV has unique entries for exactly files 1-8. Files 1-5 are labelled `Walk`;
files 6-8 are labelled `Speed Walk`. All eight rows list 30 steps and a 0.94 m
step length, giving 28.2 m. Reported speed agrees with distance divided by time
to the precision supplied.

The source does not say whether step length/distance was independently measured
or assumed. It provides file-level activity labels, not transition timestamps,
sensor placement/orientation, subject identity, or a full collection protocol.
Treat the file association as reported by the supplied sheet, not independently
proven by the motion data.

Seven CSV durations differ from the MCU timestamp spans by less than 0.1 s.
File 4 is the exception: 19.00 s in the CSV versus 20.051 s in the recording.
This needs clarification; do not silently change the label sheet's value.

## Data quality and training confounding

| Files | Reported label | Available raw IMU data | Main limitation |
| --- | --- | --- | --- |
| 1-5 | Walk | Mostly IMU0; file 3 briefly has IMU1 | No complete four-IMU data; file 4 also has 476 missing sequence numbers. |
| 6 | Speed Walk | IMUs 0-2 almost always fresh; IMU3 about 80.7% | Best partial recording, but still gaps/missing samples. |
| 7 | Speed Walk | IMUs 0-2 mostly fresh; IMU3 about 23.3% | IMU1 has 3,093 saturated axis readings. |
| 8 | Speed Walk | IMUs 0-2 mostly fresh; IMU3 about 15.4% | Missing data and a substantial timestamp gap. |

All eight lack available quaternion/orientation fields. The twelve
gravity-direction features therefore remain unavailable in this replay; zero
quaternion placeholders were not treated as measured identity rotations.

**Sensor availability alone separates the two reported labels.** IMU2 is never
fresh in files 1-5, and is almost always fresh in files 6-8. A model could learn
which sensors were connected instead of learning walking speed. Zero-filling
missing channels does not remove that confound.

For a controlled first experiment, use the same available channels for every
file: IMU0 only, with pressure excluded, and a deliberate orientation policy.
Exclude windows crossing timing/sequence discontinuities. Hold out entire
recordings rather than randomly mixing neighboring windows from the same file.
With only eight trials and limited collection metadata, any result would be a
small exploratory walk-versus-fast-walk experiment, not broad gait validation.
That experiment has not been trained or evaluated here.

The current synthetic demo model's outputs are WALK, RUN, STAIRS, SIT, STAND,
and TRANS. It has no separate Speed Walk class. Do not substitute RUN for Speed
Walk. If both labels are mapped to WALK for a coarse activity task, these eight
files provide only one ground-truth activity class.

## Offline replay actually performed

Added `crates/legday-classifier/examples/replay-frames.rs`, a host-only example
that calls the existing Rust preprocessing and CNN inference. The algorithms
and committed model weights were not changed.

The existing unpacker validated the legacy 8192-byte padded blocks and extracted
120-byte frames into `Alex_Data_processed/replay/*.Q6B`. The example processed
non-overlapping windows of 225 raw frames, averaged to 40 channels by 75 steps.
It skipped windows with sequence gaps, non-increasing timestamps, or individual
timestamp steps above 8,888 us (twice the nominal 225-Hz period).

Missing IMUs remain masked through existing preprocessing. `--no-pressure`
clears pressure validity on a temporary frame copy at classifier ingestion;
recorded values and source files remain intact. No unavailable IMUs or
quaternions were reconstructed. A window passing the timing check can still
have missing/saturated sensor data: this is a diagnostic replay, not a clean
training-window selection.

| File | Frames | Inferred windows | Timing/sequence windows skipped |
| --- | ---: | ---: | ---: |
| 1.LEG | 4091 | 18 | 0 |
| 2.LEG | 4058 | 18 | 0 |
| 3.LEG | 4216 | 17 | 1 |
| 4.LEG | 4037 | 12 | 5 |
| 5.LEG | 4380 | 19 | 0 |
| 6.LEG | 3427 | 13 | 2 |
| 7.LEG | 3448 | 15 | 0 |
| 8.LEG | 3170 | 10 | 4 |
| Total | 30827 | 122 | 12 |

Trailing partial windows were not inferred. All 122 inferred windows produced
finite inputs and scores. The model was the existing synthetic demo model;
top-output counts in the logs are not classification accuracy and must not be
presented as validated real-world predictions.

Validation performed: all eight raw hashes matched their audits, all eight
replay runs completed, the three existing unpacker tests passed, the host
release example built, and malformed input/unknown CLI options were rejected.

Results and per-file console logs are under
`EX_MicroSD_Data/Alex_Data_processed/replay/`. `results.json` records the replay
counts and `label_review.json` records label/arithmetic/duration comparisons.

To repeat the already-extracted file 6 replay from the repository root:

```sh
cargo +stable run --locked --offline --release -p legday-classifier \
  --example replay-frames --target aarch64-apple-darwin -- \
  EX_MicroSD_Data/Alex_Data_processed/replay/6.Q6B --no-pressure
```

This command runs on the Mac. It does not flash or run the new main application.

## Accurate presentation update

The portable Rust classifier and fusion code is integrated into the new
workspace and has passed its existing tests. Real recorded sensor frames can
be decoded, preprocessed, and run through the Rust inference pipeline offline;
122 windows completed in this check. The available dataset has sensor dropouts
correlated with its labels, so validated real-gait accuracy remains pending.
The next training experiment should control the channel set across classes and
use recording-level holdouts, followed by clean multi-IMU recollection.
