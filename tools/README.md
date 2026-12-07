# Inspecting recorded sensor frames

Run from the repository root; Python 3.9+ and the standard library are sufficient:

```sh
python3 tools/decode_leg.py EX_MicroSD_Data/29.LEG
```

This creates `29.csv` and `29.summary.json` beside the input. CSV has one row per
120-byte frame. Metadata, signed raw accel/gyro counts, unsigned pressure ADC
counts and signed Q30 quaternion x/y/z components are preserved as decimal
integers. No resampling, filtering, unit conversion or quaternion-w reconstruction
is performed. The binary input is never modified.

The main application recorder writes a 16-byte file header. Bytes 0–1 contain
ASCII `NW`, bytes 2–3 give the physical block size, and bytes 4–5 give the
nominal sampling rate in Hz. Both integers are big endian. Bytes 6–15 are
reserved and currently zero. The first block begins at offset 16 and its first
120-byte frame begins at offset 18. Each block starts with a big-endian length
that includes its own two bytes, followed by whole frames and zero padding.
Even the final block occupies the full declared size on disk.

Both this decoder and `Scripts/unpack_leg.py` use the declared block size.
The JSON reports `nominal_sample_hz` separately from the observed `frame_rate_hz`.
For headerless files, the tools infer sector-multiple block sizes from lengths
and zero padding. For a legacy file with an unusual block size, specify it:

```sh
python3 tools/decode_leg.py capture.LEG --block-bytes 12288 -o capture-raw.csv
```

Existing derived files are protected. Use `--force` to replace them. Truncated or
structurally invalid files produce an error rather than a silently shortened
CSV. This decoder supports the current 120-byte frame format only. The legacy headerless format
has no magic/version marker, so structural checks cannot conclusively distinguish
every possible older format; do not use it for the old 40-byte recordings.

## CSV columns

The first columns identify the frame, SD block and absolute byte offset in the
file. The original payload fields then follow their wire order:

| Frame bytes | CSV fields | Representation |
| --- | --- | --- |
| 0-7 | `timestamp_us` | Raw microseconds since MCU boot |
| 8-11 | `sequence` | Unsigned frame counter |
| 12-13 | `imu_mask`, `pressure_mask` | Raw validity bit masks |
| 14-15 | `status_flags` | Raw unsigned flags |
| 16-63 | `imu0_ax` ... `imu3_gz` | Signed sensor counts; ax/ay/az/gx/gy/gz per slot |
| 64-71 | `pressure0_adc` ... `pressure3_adc` | Unsigned ADC counts |
| 72-119 | `imu0_qx_q30` ... `imu3_qz_q30` | Signed fixed-point quaternion vector components |

Slot order is defined in `crates/record_app/bin/sensors/config.rs`: IMU 0/1 are
non-prosthetic upper/lower; 2/3 are prosthetic upper/lower. Pressure channels
0-3 correspond to A0-A3; heel/ball positions must come from the actual wiring.

Extra audit columns show `dt_us`, `sequence_delta`, hexadecimal masks/flags,
`orientation_source`, and individual validity/availability indicators. Empty
deltas on the first row mean that there is no preceding frame. Unavailable raw
slots remain exactly as recorded; filter by `imuN_valid` before interpreting
them. A zero quaternion vector can be identity when available, or a placeholder
when unavailable; check `imuN_quat_available`.

## Auditing and Excel

Open the CSV in Excel, select `timestamp_us` as the x-axis for an XY chart, then
plot one pressure ADC channel or selected IMU axes. Filter to valid samples for
that IMU. Use the quaternion columns to inspect changes in orientation; Q30 is
an integer representation, not degrees. The CSV is plain text, so Excel may
change how values are displayed without changing the file.

The JSON audit reports recording cadence, frame intervals, sequence gaps,
per-slot availability, quaternion plausibility, range flags and each available
channel's minimum/maximum/zero count. This helps locate pressure responses and
check whether orientation was recorded. Raw rail hits are counts of exact ADC
endpoints, not proof of clipping or disconnection. Summary channel ranges exclude
unavailable slots; the CSV preserves them.

Frame-start intervals above 5000 us are counted for your timing audit. These
intervals are not the duration of an I2C read and do not establish synchronized
physical measurement times. Sequence continuity cannot prove that polling missed
no hardware samples. Available orientation does not by itself establish accuracy.

Run the decoder tests with:

```sh
python3 -m unittest discover -s tools -p test_decode_leg.py
```
