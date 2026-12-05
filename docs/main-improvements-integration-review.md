# Main application integration: first review

Reviewed on 2026-12-04. This is a handoff and proposed sequence, not an
implemented integration. No firmware was edited, merged, committed, pushed,
or flashed during this review.

## What was compared

| Source | Exact revision / state |
| --- | --- |
| Nathan's handoff | `docs/Whats_been_changed.txt`, as supplied in the staged working tree |
| Latest fetched `origin/main-improvements` | `fa06d4ad566e7aa9fc954252785bf978db6fb6cd` |
| `origin/main` | `6f1b16e6473821b864825eddeb2eed58e3cbee4c` |
| `data-collection-commented` / current branch HEAD | `35c958de8d4e58dd19fa0b7c7317f849c5717e51` |
| Current working branch | `tim/custom-pcb-bringup`, including its existing staged PCB/battery/SD changes |

The local `main-improvements` branch is three commits behind the fetched remote.
The review used the remote revision above, not that older local branch.
The current checkout and staged files were preserved. Nathan's tree was exported
to a temporary directory for inspection and a baseline build.

Temporary evidence and backup patches:
`/private/tmp/legday-main-review-84uxik2n/`. This location is for local review,
not a durable team artifact; it contains the baseline source export, build/test
logs, a complete tracked-working-change patch, a staged-change patch, and a
manifest with their hashes. The review document is the durable summary.

## Recommendation

Keep the current recorder available as the fallback while integrating into
Nathan's application in a separate branch/worktree. Do not replace it with
`main-improvements` before recording parity is demonstrated.

Use one application with two independent choices:

- **Hardware profile:** protoboard versus the current reworked custom PCB.
- **Operating mode:** live sensors, recording, classification, or SD replay.

These choices answer different questions. Choosing a recording preset must not
silently change which GPIO is an input or which bus carries the display.
Two named firmware artifacts can come from the same application source; two
copies of the entire application would make fixes drift between them.

The current custom-board profile must describe the actual SD rework, not just
the original schematic. A correctly oriented replacement breakout may need a
different SD mapping from this repaired assembly.

## What Nathan's branch does today

- `main.rs` sets up hardware, shared state, executors, and task-spawn locations.
- `bin/tasks/shared_status.rs` defines `GlobalConfig` presets and status types.
- `bin/tasks/sd_readback_task.rs` contains the file reader and paced frame
  uploader. Both are spawned only for the readback configuration.
- The default preset enables classification, but its classifier spawn is still
  a comment. Network and live-sensor spawns are also placeholders.
- `bin/tasks/gpio_task.rs` is currently a sleeping task, not a completed UI or
  recording controller.
- `bin/tasks/sd_recording_task.rs` contains an extracted `Recording` helper,
  but is not declared in `tasks/mod.rs`. It still refers to names from the old
  recorder such as `BUFFER_SIZE`, `RING`, and `BYTES_PER_RECORD`. Its existence
  does not mean recording works in the new application.
- The corrected ring size is in frames: roughly 225 entries of 120 bytes, not
  27,000 entries. Keep that correction.

These are Rust modules compiled into one firmware image. They are not separately
launched scripts. Embassy tasks run on executors; moving a loop into a file
does not, by itself, give it a dedicated CPU thread or make CPU work parallel.

Source anchors at the reviewed revision:

- [Startup and task wiring](https://github.com/kittyconfusion/SDP27-LegDay/blob/fa06d4ad566e7aa9fc954252785bf978db6fb6cd/crates/main_app/main.rs)
- [Operating presets and statuses](https://github.com/kittyconfusion/SDP27-LegDay/blob/fa06d4ad566e7aa9fc954252785bf978db6fb6cd/crates/main_app/bin/tasks/shared_status.rs)
- [Recording draft](https://github.com/kittyconfusion/SDP27-LegDay/blob/fa06d4ad566e7aa9fc954252785bf978db6fb6cd/crates/main_app/bin/tasks/sd_recording_task.rs)
- [SD helper and new file header](https://github.com/kittyconfusion/SDP27-LegDay/blob/fa06d4ad566e7aa9fc954252785bf978db6fb6cd/crates/main_app/bin/sd_controller.rs)

## Ownership boundaries

Tim reports that another contributor owns handoff tasks **#1, #3, and #16**:
sensor-backend improvements, the sensor acquisition task, and visualization.
Do not implement or replace those files as a side effect of Tim's integration.

Tim's useful areas are the portable classifier/fusion libraries, the classifier
task adapter (#6), the hardware-profile proposal and pinout documentation (#12),
and a coordinated recording-parity patch (#10). Coordinate changes to Nathan's
SD helpers and replay (#11) instead of replacing his implementation wholesale.

For quaternions (#2), distinguish the reusable filter from its acquisition hook:
Tim can supply `legday_fusion::frame::FrameFusion`; the sensor-task owner places
the call after encoding a raw frame and before publishing it or recording it.
That preserves the sensor owner's loop and avoids running fusion twice.

## Classifier impact and the frame handoff

The task layout does not force a rewrite of the CNN, preprocessing, quaternion
math, or Xtensa kernels. Those live in hardware-independent libraries already:

| Code | Responsibility |
| --- | --- |
| `legday-core` | Raw/fused frame types, byte encoding, windows |
| `legday-fusion` | Orientation filtering and raw-frame-to-Quat6 adapter |
| `legday-classifier` | Preprocessing, CNN inference, quaternion utilities, earlier centroid baseline |
| Application classifier task | Obtain a consistent window, call the library, publish results/status |

Proposed data flow:

```text
sensor owner: read -> encode 120-byte frame -> optional fusion -> publish
                                                          |          |
                                                          |          +-> SD recorder
                                                          +-> recent-frame history
                                                                  |
classifier task: copy a consistent window -> preprocess -> infer -> publish result

SD replay: decode file container -> publish the same kind of 120-byte frames
```

The frame history and the loss-sensitive SD queue have different jobs. A latest
snapshot is not a lossless stream, and a consumer must not drain another
consumer's history. Agree on one publishing/snapshot API with the sensor owner.
Release the history lock before preprocessing or inference. Avoid allocating
two independent one-second histories without budgeting the extra roughly 27 kB.

The current CNN input is 40 channels: 24 accel/gyro, 4 pressure, and 12 gravity
direction components. The present recipe averages 225 frames into 75 steps.
225 frames represents one second only when the sample timing supports it;
timestamp gaps and freshness masks still matter. The committed demo model is
trained on synthetic data, not a validated gait model.

Pressure policy remains Tim's: preserve acquired pressure values and the fixed
120-byte layout. If pressure sensors are absent, apply the chosen channel policy
at classifier ingestion and apply the same policy in Python training. The
current encoder marks all configured ADC channels valid; that does not detect
whether pressure sensors are physically connected. Existing mask handling alone
therefore does not implement an explicit no-pressure configuration.

## Payload encoding versus SD file format

`main-improvements` already uses 120-byte sensor payloads. Its missing portable
classifier/fusion crates are a branch-divergence issue, not evidence that the
new architecture needs a different frame size.

`to_le_bytes()` writes a number least-significant-byte first, deliberately
avoiding native Rust struct padding and implicit host/MCU assumptions. For
example, `0x1234u16` becomes bytes `34 12`. The Python reader explicitly uses
little-endian fields to match. This is the frame serialization contract, not
part of the classifier model itself.

| Layer | Current recorder | Nathan's new SD helper |
| --- | --- | --- |
| Sensor payload | 120 bytes, little-endian numeric fields | Same 120-byte layout; base encoder leaves orientation unavailable until fusion runs |
| Padded recording block | 2-byte big-endian inclusive used length, frames, padding | Same intended block concept |
| File prefix | No file-wide header | New 16-byte prefix: `NW`, big-endian block size and sample rate, reserved bytes |

The new file prefix moves the first frame to byte 18 instead of byte 2.
`tools/decode_leg.py` and `Scripts/unpack_leg.py` currently expect the older
header-free container. They must gain explicit support for both containers
before using new recordings for the existing analysis/training workflow. Keep
old files readable; do not silently reinterpret them or change the payload.

Tim explicitly accepted Nathan's 16-byte file-header approach after this first
review. The following fields are implemented by both `create_header()` and
`get_header_information()` at the reviewed revision; they are not just a sketch:

| File byte offsets | Meaning | Encoding / current value |
| --- | --- | --- |
| 0..2 | File identifier | ASCII `NW`, bytes `4e 57` |
| 2..4 | Physical padded block size in bytes | Big-endian `u16`, currently 12288 |
| 4..6 | Nominal sample rate in Hz | Big-endian `u16`, currently 225 |
| 6..16 | Reserved | Zero-filled by the current writer; no further fields defined yet |

The decoder should read the block size from this prefix rather than guess it
for new files. Legacy files still need the existing validation/detection path.
During recorder integration, derive the header's block size from the actual
writer configuration; the helper currently has its own hardcoded 12 KiB value.
No header or decoder implementation was changed by accepting this design.

The new prefix identifies the container but does not yet fully version the
120-byte payload, units, slot order, or board/model provenance. Those are
follow-up contract decisions, not changes made during this review.

## Hardware differences to isolate behind profiles

All numbers here are ESP32 GPIOs, except where a Nano label is given.

| Function | Existing `data-collection-commented` recorder | Current custom-PCB recorder |
| --- | --- | --- |
| SD CLK / MISO / MOSI / CS | 47 / 38 / 21 / 18 | 47 / 18 / 21 / 38; actual CLK jumpered |
| Record input | 7, internal pull-up; preserve/review existing semantics | 17 (D8), pull-down; HIGH records |
| Record LED | 48 (D13) | 48 (D13) |
| Display bus | I2C0 | I2C1, connector J11 |
| Battery ADC | Not implemented | GPIO5 (D2), nominal 100k/100k divider |
| I2C0 / I2C1 | 11/12 and 13/14 | Same |
| Pressure ADC channels | 1, 2, 3, 4 | Same |

Nathan's new GPIO scaffold is a third, unfinished assignment set: it initializes
GPIO17 as a network LED output, GPIO6 as a classifier LED, GPIO7 as a pulled-up
switch, and GPIO30 as a power LED. Do not flash this scaffold on the current
custom wiring without resolving the profile. GPIO17 now has a different role.
GPIO30 also needs particular review: Espressif lists GPIO26-32 as commonly used
for flash/PSRAM. Do not assume it is a spare Nano LED pin.
[Espressif pin guidance](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/sd_pullup_requirements.html)

Profile selection should reject conflicting selections and print the selected
board and mode at boot. An optional device should only claim pins when enabled;
this also applies to battery ADC and any future diagnostic display.

## Proposed small patches, in order

1. **Restore the portable libraries only.** In a separate integration branch
   based on `fa06d4a`, add `legday-fusion`, `legday-classifier`, and the missing
   `legday-core` fused/clock modules and compatibility exports. Add workspace
   members and necessary feature wiring. Preserve Nathan's existing Cargo
   dependencies, profiles, and SD work; do not copy the entire manifests or lock
   file from another branch. No task spawns, GPIO changes, model activation, or
   sensor-backend edits in this patch. Exclude scratch `Cargo.toml.new`.
2. **Add hardware profiles.** Keep the protoboard available; put the current
   repaired custom-board assignments in their own profile. Build both. Record
   exactly which wiring each artifact expects before any flash.
3. **Add the classifier adapter (#6).** Agree on the frame-history API with the
   sensor owner, then implement window acquisition and result/status publishing.
   Reuse the library rather than embedding model code in `main.rs`. Keep this
   separate from the sensor task and visualization work.
4. **Finish recorder parity (#10).** Use Nathan's SD helper, define a bounded SD
   queue, preserve whole frames, drain the final partial block, and acknowledge
   stop/close errors. Bring over the SD startup-clock fix in a focused change.
   Update both host container readers for the new prefix, with compatibility
   tests. Recording and classifier activation need not happen in one patch.
5. **Integrate the sensor owner's work**, resolve the agreed publish/fusion hook,
   then perform stationary/moving recordings and decode them. Test restart,
   stop/start, and failure behavior before selecting the MDR image.

Patch 1 is the recommended next implementation checkpoint. Its acceptance test
is host library/contract tests plus targeted S3 builds of both applications;
passing it is not permission to replace the demonstrated recorder image.

The existing recorder-contract test imports the actual `record_app` encoder.
Keep that test, and add a check of the new `main_app` producer at the integration
boundary. Passing only the old-encoder test cannot validate a changed producer.

Do not promise a 2-3 hour finish for the complete integration: task wiring,
file compatibility, board selection, and hardware validation are distinct work.
Each patch can be reviewed and stopped independently.

## Verification performed in this review

- Fetched origin and pinned `main-improvements` to `fa06d4a`.
- Exported that exact tree to a temporary directory; no checkout change.
- Unmodified Nathan baseline: release build of `sdp27-leg-day` for
  `xtensa-esp32s3-none-elf` passed, with 104 warnings. This does not validate the
  unfinished tasks or hardware.
- Current portable libraries: **38 tests passed** (15 classifier, 11 core,
  12 fusion) on `aarch64-apple-darwin`.
- Current recorder-to-fusion/classifier contract: **10 tests passed**. These
  exercise the current recorder encoder, not an integrated new-main sensor task.
- No new captured SD files were available for validation. Earlier bench serial
  observations showed four fresh IMU streams and zero overruns; they do not
  establish contents of the recordings left at the lab.

Commands used:

```sh
# Run inside the exported, unmodified Nathan tree:
cargo build --locked --offline --release -p sdp27-leg-day \
  --bin sdp27-leg-day --target xtensa-esp32s3-none-elf

# Run inside the current custom-PCB checkout:
cargo +stable test --locked --offline -p legday-core -p legday-fusion \
  -p legday-classifier --lib --target aarch64-apple-darwin
cargo +stable test --locked --offline -p legday-classifier \
  --test recorder_contract --target aarch64-apple-darwin
```

## Change ledger and explanation style

**R0 - review only, 2026-12-04:** added this document. Firmware files, Nathan's
handoff, existing staged changes, branch selection, and flashed firmware were
not changed. Git remote-tracking information was refreshed. Temporary build
artifacts and backup patches live outside the checkout.

**R1 - checkpoint preparation, 2026-12-04:** documented Tim's acceptance of
Nathan's implemented header fields and created `tim/main-integration` at
`fa06d4a` in `/private/tmp/SDP27-LegDay-main-integration`. It has no upstream
configured. The existing VS Code checkout remains on `tim/custom-pcb-bringup`;
its staged files were not changed. No libraries have been imported into the
integration branch yet. No commit or push was performed. The integration
worktree is temporary storage, so commit completed patches before relying on
it as durable storage.

For every later patch, append: changed files, purpose, behavior before/after,
interface impact, validation result, unresolved limitations, and commit ID once
committed. Each patch should have one responsibility and a reviewable diff.

Comments should explain the data, units, ownership, and non-obvious reasons in
ordinary language. Explain unfamiliar operations such as `to_le_bytes()` at the
relevant boundary. Keep the team's tone without forced jokes, vague claims of
robustness, blanket attribution banners, or cosmetic rewrites of unrelated code.
Walk through each patch with Tim before proceeding to the next stage.
