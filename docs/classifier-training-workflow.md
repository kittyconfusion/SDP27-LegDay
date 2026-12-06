# Recording, training, and inference workflow

Reviewed on 2026-12-06 in `tim/main-integration`. This describes the code that
exists, the connections still missing, and a proposed order for adding them.
It is not a claim that the new main application already classifies live data.

## The short version

```text
SD recordings + verified labels
    -> validate, unpack, and prepare a labelled dataset on the Mac
    -> train the CNN in Python/PyTorch
    -> export model.ldm + golden.bin + evaluation report
    -> check the exported model with Rust on the Mac
    -> embed the accepted model and flash the S3
    -> periodically classify a recent window of live sensor frames
```

The Rust CNN code performs inference: it applies learned weights to an input.
It does not implement CNN backpropagation/training. The older nearest-centroid
baseline in `prototype.rs` can learn by averaging, but that is a separate model.

## What is already present

| Part | Existing code | Current limitation |
| --- | --- | --- |
| Human-readable CSV and summary | `tools/decode_leg.py` | Restored from the custom-PCB branch with its README and six tests. Handles legacy padded 120-byte-frame recordings; `NW` header support is still pending. |
| Extract recorded frames | `Scripts/unpack_leg.py` | Handles the legacy padded 120-byte-frame recordings used in Alex's files. Does not yet handle Nathan's 16-byte `NW` file header. |
| Prepare supervised dataset | No combined LEG + label-CSV command yet | Must validate labels, quality, provenance, and recording boundaries. |
| Python preprocessing | `Scripts/legday_ml.py` | Needs an explicit, shared enabled-sensor policy. |
| Train and export CNN | `Scripts/train_classifier.py` | Reads category folders containing `.Q6B` / `.BIN`, not `.LEG` + CSV; validation currently uses the end of each recording. |
| Rust preprocessing/inference | `crates/legday-classifier/src/preprocess.rs`, `cnn.rs` | Available as portable library code; not connected to a classifier task in the new main application. |
| Offline replay | `crates/legday-classifier/examples/replay-frames.rs` | Uses the embedded synthetic demo model. Diagnostic replay, not training or an accuracy measurement. |
| Export parity check | `cnn::tests::demo_model_matches_pytorch` | Checks the embedded model against its paired PyTorch golden window. |

The two Python training files were restored unchanged from custom-PCB commit
`4834baefdb980caaa1ff88f8519a4c9599e47a03`. They were omitted from the earlier
portable-library-only integration; this is not a replacement trainer.

## 1. Keep recordings and labels together

Numbered filenames are workable if they have a verified manifest. Activity
folders are also useful, but need not be created by the firmware. A host-side
preparation command can turn numbered recordings and their label sheet into
the category folders the existing trainer expects.

Proposed layout, not an output already generated:

```text
datasets/session-2026-12-xx/
    raw/                  # unmodified .LEG files and original label CSV
    prepared/
        WALK/trial-001.Q6B
        FASTWALK/trial-006.Q6B
    manifest.json         # source hashes, labels, subject/session/trial IDs,
                          # sensor policy, quality decisions, trims, and split
```

Use explicit label mappings such as `Walk -> WALK` and `Speed Walk -> FASTWALK`.
Do not silently equate speed walking with running. The current model exporter
stores eight ASCII bytes per class name and silently truncates longer names;
the preparation/training interface should reject unsupported names rather than
let two labels collide. Display-friendly text can be maintained separately.

A file-level label applies only if the whole accepted interval shows that
activity. Record warm-up/rest intervals and transitions separately, or provide
verified start/end times for labelled intervals. Do not guess these from the
filename. Step count and speed are useful metadata; activity is the supervised
classification target in the current trainer.

## 2. Validate and prepare before training

The next small implementation should be a dataset-preparation command accepting
raw files and a label CSV. It should produce an audit before accepting data:

- Check unique file IDs, missing/extra recordings, explicit label mappings,
  parseable frames, and the expected sampling rate.
- Support legacy padded blocks and Nathan's `NW` header format through explicit
  parsing. The latter currently stores block size and sample rate in bytes
  2-5, big endian; the sensor-frame payload remains 120 bytes, little endian.
- Check timestamps, sequence continuity, sensor validity, saturation, and
  quaternion availability. Split recordings into contiguous accepted segments
  or reject affected windows. Never remove bad frames and join across a gap as
  if time had remained continuous.
- Preserve raw measurements and the 120-byte layout. Exclude pressure at
  classifier ingestion/preprocessing, with the same policy in Python and Rust.
  When pressure is added later, train and deploy a model with pressure enabled.
- Record source hashes and reasons for every exclusion so results are traceable.

For Alex's existing files, see `alex-offline-replay.md`. Sensor availability
correlates with the labels, so training the full four-IMU input would allow the
model to learn the hardware failure pattern. An exploratory use of those files
would require the same IMU0-only/no-pressure policy for every class and a
deliberate policy for unavailable orientation. This policy is not implemented
in the trainer yet.

## 3. Train on the Mac

The existing trainer discovers labels from immediate category subfolders.
Once a suitable prepared dataset exists, its current interface is:

```sh
python3 Scripts/train_classifier.py train datasets/session-2026-12-xx/prepared \
  runs/session-2026-12-xx --width 32 --epochs 40
```

Those paths are illustrative, not existing prepared training data. Help is
available now with `python3 Scripts/train_classifier.py train --help`.
The required NumPy, PyTorch, scikit-learn, and Matplotlib imports were checked
successfully in the current Python environment. No training was started.

Each inference input comes from 225 frames, about one second at 225 Hz. Python
and Rust convert the frames into 40 channels: 24 accelerometer/gyroscope values,
four pressures, and 12 gravity-direction components derived from quaternions.
Groups of three frames are averaged into 75 time steps. Normalization uses
means and standard deviations learned from the training set only.

The current trainer holds out the last portion of every recording, with a gap
to prevent overlapping training/validation windows. Before reporting new gait
accuracy, add whole-recording holdouts; use subject/session holdouts when the
dataset supports them. Choose the split before making overlapping windows.
Keep a final test set separate from validation used to select the model.

## 4. Export and verify the model

Training already exports:

- `model.ldm`: architecture, class IDs, channel normalization, and float weights.
- `golden.bin`: one raw frame window and the corresponding PyTorch scores.
- `report.txt`, confusion/training plots, and an embedding plot when generated.

Keep these as a versioned run bundle, along with the manifest, preprocessing
policy, code revision, seed, and split. The current `.ldm` format does not
explicitly encode the raw sampling rate or enabled-sensor policy. Until those
are enforced by the model/interface, the deployment bundle must supply them.

Rust can run the same exported network on the Mac. The existing paired-model
test exercises preprocessing and inference against the Python golden output:

```sh
cargo +stable test --locked --offline -p legday-classifier --lib \
  --target aarch64-apple-darwin demo_model_matches_pytorch
```

That command checks the currently embedded model/golden pair, not an arbitrary
new output directory. The trainer's `--install-demo` option replaces
`models/demo.ldm` and `models/demo_golden.bin` in the classifier crate. Install a
candidate deliberately, then rerun parity and offline evaluation. A later
candidate-check CLI could validate a run without replacing the embedded pair.
Any new sensor-selection policy must also apply consistently to the golden
check; masking only Python training inputs would break that agreement.

## 5. Connect inference to the firmware task

The classifier library belongs outside hardware/task orchestration. A task in
Nathan's application can call it without rewriting the CNN or quaternion math:

1. Parse the embedded model and allocate its input/scratch buffers once.
2. Maintain about one second of recent fused frames, independent of whether
   an SD recording is active.
3. At a chosen cadence, copy a consistent window and release any shared-buffer
   lock before preprocessing/inference. Reject or flag incomplete/gapped input.
4. Apply the model's sensor policy and `preprocess::frames_input` or
   `window_input`, then `cnn::Model::infer`.
5. Publish the label, scores, timestamp, and input-quality status for serial,
   display, or networking consumers. Softmax scores are not a guarantee of
   correctness; an unavailable/uncertain result needs a deliberate policy.

One classification about every 250 ms using overlapping one-second windows is
a possible starting point, not a measured firmware capability. Measure its
latency, RAM use, and effect on acquisition before fixing that cadence.

In this checkout, `main_app` has no classifier dependency/task yet, and the
`is_classifying` startup branch is a placeholder. Copying weights and flashing
alone will not activate inference. Firmware recording mode and inference mode
are separate from Python training; selecting a sensor preset named `Training`
does not train the CNN on the board. Board pin profiles are another independent
choice and should not require separate copies of the whole application.

## Suggested checkpoints

1. Dataset preparer and audit, with no training or firmware changes.
2. Explicit shared sensor policy and recording-level splits in the trainer;
   one controlled host training/export/parity/evaluation run.
3. Classifier task integration, followed by live acquisition/inference timing
   and a labelled hardware test.

This review restored the two existing Python files and added this workflow
document. It did not change weights, firmware logic, the three staged board
profile files, or source recordings. No commit, push, or flash was performed.
