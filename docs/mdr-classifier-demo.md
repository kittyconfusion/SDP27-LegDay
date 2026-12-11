# LegDay classifier demo for midyear review

**With one minute on stage**, open the diagram, then run this from the repo root on Tim’s Mac. The prepared model and recordings are under `recordings/mdr-demo/`. USB, the hat, and the SD card can stay disconnected.

```sh
./Scripts/mdr-replay.sh STAIRUP
```

![Four temporal convolutions, global average pooling and a nine-class head](mdr-classifier-architecture.png)

Point out three lines in the terminal. The golden check tests whether Rust reproduces PyTorch’s result on a reference window. The four fresh counts show 13,500 samples from each simulated IMU. The final lines show how the exported model classified 60 separate one-second windows from a different take. Try `./Scripts/mdr-replay.sh STAIRDN` to show the other direction.

**What I can say at MDR:** “I can train the temporal CNN on my Mac, export the weights and normalization, and use our Rust inference code to identify motion from 120-byte frames. Today I’m showing simulated movements through the actual software. Measuring gait accuracy requires labeled recordings from people. Running the model on live sensors is a separate integration step.”

## Reproduce training and export

The following commands use the Python installation verified on Tim’s Mac and create a fresh run. The Python packages are NumPy, PyTorch, Matplotlib and scikit-learn. Pick another directory name for a second rehearsal.

```sh
demo=recordings/mdr-rehearsal
/usr/bin/python3 Scripts/generate_mdr_recordings.py "$demo/data"
OMP_NUM_THREADS=2 VECLIB_MAXIMUM_THREADS=2 /usr/bin/python3 Scripts/train_classifier.py train \
    "$demo/data/train" "$demo/run" --width 16 --epochs 12 --hop 112 --seed 0
./Scripts/mdr-replay.sh JUMP "$demo"
```

The generator writes 27 one-minute takes at 225 Hz. It stores two takes per class in `train/` and one independently seeded take per class in `heldout/`. The directory name supplies the label. The manifest identifies every file as synthetic and records its seed information. Each NW-header `.LEG` passes through the existing recorder unpacker, which checks block sizes and padding. Its extracted `.Q6B` must match the original frames byte for byte. To inspect an example, open [the generator](../Scripts/generate_mdr_recordings.py) or the [wire layout](Data_layout_&_measurements.md).

The simulation varies cadence, starting phase, segment angle, sensor mounting axis and raw noise. It generates four segment orientations, computes each gyro from angular rate, and projects gravity and a periodic load into the accelerometer axes. The quaternions come directly from the simulated angles. This exercises the classifier’s quaternion input; Madgwick fusion accuracy requires a separate test. All four pressure values and their validity bits are zero. Pressure stays in its reserved channels during training and replay.

| Folder label | Activity represented |
|---|---|
| WALK / FASTWALK | Walking / brisk walking |
| JOG / RUN | Light jogging / running |
| STAIRUP / STAIRDN | Ascending / descending stairs |
| JUMP | Repeated two-legged jumps |
| SIT / LIE | Holding a seated / lying posture |

For stand-to-sit or stand-to-lie events, label the transition interval separately. A minute spent in a chair supplies seated-posture windows. Exact speed and distance are optional for supervised class labels. For human data keep the file, label and usable time range, wearer/session ID and sensor quality; hold out whole people or sessions before reporting generalization.

## What happens to the weights?

1. The [trainer](../Scripts/train_classifier.py) uses Adam and weighted cross-entropy. It computes means and standard deviations from training windows. The last 20% of each training take supplies internal validation, with a gap to avoid overlapping training windows. The separate held-out takes stay out of model selection.
2. `run/model.ldm` contains layer shapes, class order, learned parameters, and per-channel normalization. `run/golden.bin` pairs one validation window with its PyTorch logits. `run/report.txt` and `run/training.png` show training results.
3. [Rust replay](../crates/legday-classifier/examples/replay-frames.rs) loads the exported file with `--model`, checks the reference with `--golden`, and feeds a different recording through the crate’s frame preprocessing and CNN. `mdr-replay.sh` supplies both paths. The label argument selects the **file**; the model receives only its sensor features.
4. On the Nano, the crate can embed an aligned LDM at compile time; its existing example asset is `crates/legday-classifier/models/demo.ldm`. The integrated recorder still needs a live task that gathers a continuous 225-frame window and calls `preprocess::frames_input` and `cnn::Model::infer`. The MDR demo runs that inference on the Mac. Keep candidate weights in their run directory until choosing a deployment model.

## Network in numbers

Width 16, four valid 1D convolutions with ReLU, no max-pool layers, no attention. The two stride-2 convolutions reduce the time dimension. The global mean pools each learned feature over time. Training uses 20% dropout before the final linear layer.

| Stage | Kernel / stride | Output per window | Activations | Trainable parameters |
|---|---|---|---:|---:|
| Input after 3-frame averaging | — | 40 × 75 | 3,000 | 0 |
| Conv1 + ReLU | 7 / 1 | 16 × 69 | 1,104 | 4,496 |
| Conv2 + ReLU | 5 / 2 | 16 × 33 | 528 | 1,296 |
| Conv3 + ReLU | 5 / 1 | 32 × 29 | 928 | 2,592 |
| Conv4 + ReLU | 3 / 2 | 32 × 14 | 448 | 3,104 |
| Global average pool | over 14 steps | 32 | 32 | 0 |
| Linear classifier | — | 9 scores | 9 | 297 |

**11,785 trainable parameters**, 468,896 multiply-accumulates per window, 47,748-byte exported model. Convolution weights are shared across time, which is why the activation and parameter counts differ.

## Rehearsed result

The trainer used 1,656 training windows and 432 internal validation windows. On the nine separate synthetic takes, Rust predicted the programmed class on 60/60 windows per take, 540/540 total, with zero timing skips. These labels come from hand-designed signals with deliberately different rhythms and postures. The result verifies an end-to-end software demonstration. Human gait accuracy remains unmeasured.

## Change note, December 10

The new Python generator writes labeled, one-minute NW-header LEG files with all four IMUs, software-format quaternions, and absent pressure sensors. The trainer preserves zero channels during noise augmentation. The host replay example accepts an exported LDM and its paired PyTorch reference window without replacing the embedded fixtures.

Verified on the Mac with 27 synthetic takes. All LEG payloads matched their extracted frames. The nine-class export passed Rust/PyTorch parity and correctly classified 540 of 540 one-second windows on separately generated takes. Human gait validation and live Nano inference remain open.
