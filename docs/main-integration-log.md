# Main integration log

## P1 - restore portable libraries, 2026-12-05

This patch makes Tim's existing frame, fusion, and classifier libraries available
in Nathan's workspace. It does not activate them in `main_app`. No GPIOs,
application task loops, operating presets, file formats, or sensor drivers were
changed. Tasks #1, #3, and #16 remain with their assigned sensor contributor.

### Revisions and scope

- Integration branch: `tim/main-integration`.
- Base: `fa06d4ad566e7aa9fc954252785bf978db6fb6cd`, the latest fetched
  `origin/main-improvements` at the start of this patch.
- Source: `4834baefdb980caaa1ff88f8519a4c9599e47a03`, the pushed
  `tim/custom-pcb-bringup` checkpoint.
- Current checkout: `/Users/timhoefler/Documents/SDP_GITHUB/SDP27-LegDay`,
  the existing VS Code workspace, now on `tim/main-integration`.
- The pushed `tim/custom-pcb-bringup` branch remains preserved at `4834bae`.
- No commit, push, or flash was performed for P1. The patch is staged for review.

The [earlier integration review](https://github.com/kittyconfusion/SDP27-LegDay/blob/4834baefdb980caaa1ff88f8519a4c9599e47a03/docs/main-improvements-integration-review.md)
records the architecture and ownership decisions. Nathan's accepted 16-byte
`NW` file header is unchanged by this patch; supporting it in the host decoders
belongs to the later recording/replay integration.

### Files changed to connect the libraries

| File | Change and reason |
| --- | --- |
| `Cargo.toml` | Register `legday-fusion` and `legday-classifier` as workspace members. Preserve Nathan's existing development/release profiles and default application. |
| `Cargo.lock` | Add the two local package entries. No third-party package version or checksum changes. |
| `crates/legday-core/Cargo.toml` | Make the ESP-specific dependencies optional behind the explicit `esp32s3` feature, allowing frame/math tests to run on the Mac. Keep existing dependency versions and the generic dependencies. |
| `crates/legday-core/src/lib.rs` | Gate the old hardware IMU module on that feature; expose `clock` and `fused`; re-export the existing raw types from `lib_recording` so the restored code can use its original API. |

The re-export does not create another raw-frame implementation. Existing callers
can still use `legday_core::lib_recording::SensorFrame`; the portable libraries
can use `legday_core::SensorFrame`. Both names refer to the same 72-byte raw
frame type. `legday_core::fused::FusedFrame` adds the quaternion fields and has a
120-byte wire encoding. The application's `SensorFrame` alias is the separate
120-byte byte-array alias; do not confuse these similarly named types.

The `legday-core::imu_controller` module now requires `legday-core/esp32s3`.
Neither current application refers to that module, and both application builds
pass without enabling it. Explicitly enabling the feature also compiles the
legacy module. A future caller of that hardware API must enable the feature.

### Files imported without changing their contents

All 14 files below were copied byte for byte from the source checkpoint and
verified by SHA-256. This is an import, not a new classifier or filter rewrite.

| File(s) | Existing responsibility |
| --- | --- |
| `crates/legday-core/src/clock.rs` | Sample-clock/timestamp utilities; not connected to live acquisition by P1. |
| `crates/legday-core/src/fused.rs` | Fused-frame encoding/decoding, orientation flags, and rolling windows. |
| `crates/legday-fusion/Cargo.toml` | Portable fusion package definition. |
| `crates/legday-fusion/src/lib.rs` | Existing Madgwick, gyro-bias, orientation math, and tests. |
| `crates/legday-fusion/src/frame.rs` | Existing adapter that fills Quat6 fields from fresh raw measurements. |
| `crates/legday-classifier/Cargo.toml` | Portable classifier package definition. |
| `crates/legday-classifier/src/lib.rs` | Module exports and existing public API. |
| `crates/legday-classifier/src/preprocess.rs` | Existing 40-channel preprocessing and window conversion. |
| `crates/legday-classifier/src/cnn.rs` | Existing CNN model reader/inference and Xtensa kernels. |
| `crates/legday-classifier/src/prototype.rs` | Earlier centroid baseline. |
| `crates/legday-classifier/src/quaternion.rs` | Existing Q30 quaternion utilities. |
| `crates/legday-classifier/models/demo.ldm` | Existing synthetic-data model, not a validated gait model. |
| `crates/legday-classifier/models/demo_golden.bin` | Existing saved reference output for numerical compatibility tests. |
| `crates/legday-classifier/tests/recorder_contract.rs` | Tests the actual existing `record_app` encoder against fusion and preprocessing. |

The scratch file `crates/legday-fusion/Cargo.toml.new` was deliberately excluded.
Training scripts, data-analysis tools, board-specific battery code, and PCB pin
changes were not imported as part of this library-only checkpoint.

### Behavior before and after

Before: Nathan's workspace did not contain the portable fusion/classifier crates
or the shared fused-frame/clock modules they need.

After: those crates can be built and tested independently in the workspace. The
existing applications still run their existing code paths: P1 adds no sensor,
fusion, classifier, networking, or recording task spawns. `main_app` does not
yet call the restored model or filter. Its unfinished task wiring remains
unfinished; this patch does not establish recorder parity or hardware readiness.

Pressure policy is unchanged: P1 does not zero or reinterpret acquired pressure
data. An explicit no-pressure classifier configuration and the corresponding
Python training policy still need a separate, reviewed change.

### Verification

| Check | Result |
| --- | --- |
| Host library tests | 38 passed: 15 classifier, 11 core, 12 fusion. |
| Existing recorder contract tests | 10 passed. |
| S3 release build: Nathan's main application | Passed; 104 warnings, matching the baseline warning count. |
| S3 release build: existing recorder | Passed; 25 warnings. |
| S3 release build: portable classifier and fusion dependency | Passed, including the Xtensa implementation. |
| S3 check: core library with `esp32s3` explicitly enabled | Passed; legacy hardware module remains available. |
| Source fidelity | All 14 imported files match the source checkpoint byte for byte. |
| Scope | No changes in `.cargo`, `main_app`, `record_app`, `ulp_app`, or the existing raw-frame/recording/IMU source files in `legday-core`. |
| Build configuration | Workspace profiles/settings unchanged apart from two added members; lockfile unchanged apart from two local package entries. |

Commands, run from the integration checkout:

```sh
cargo +stable test --locked --offline -p legday-core -p legday-fusion \
  -p legday-classifier --lib --target aarch64-apple-darwin
cargo +stable test --locked --offline -p legday-classifier \
  --test recorder_contract --target aarch64-apple-darwin
cargo build --locked --offline --release -p sdp27-leg-day -p quadriceps \
  --bin sdp27-leg-day --bin quadriceps --target xtensa-esp32s3-none-elf
cargo build --locked --offline --release -p legday-classifier \
  --target xtensa-esp32s3-none-elf
cargo check --locked --offline --release -p legday-core --lib \
  --features esp32s3 --target xtensa-esp32s3-none-elf
```

Full local logs are `/private/tmp/legday-integration-unit-tests.log`,
`legday-integration-contract-tests.log`, `legday-integration-firmware-build.log`,
`legday-integration-classifier-build.log`, and
`legday-integration-esp-core-check.log`, all under `/private/tmp`.
The source/hash manifest is `/private/tmp/legday-portable-import-manifest.json`.

No board was flashed or tested during P1. The contract tests exercise the old
recorder producer, not a future sensor task in `main_app`; that boundary will
need its own verification when the sensor owner's work is integrated.

### Review and next checkpoint

Review the four glue files first; the imported algorithm files are unchanged.
The exact scope can be inspected with `git diff --cached` in this checkout.
Commit this patch only after review; it is not yet a completed merge or release.

The next proposed checkpoint is hardware profiles, independent of operating
modes. Agree on that patch's scope before editing it. Classifier task wiring,
recording parity, decoder changes, and the sensor contributor's tasks remain
separate checkpoints. No further runtime integration was attempted in P1.

### Handoff review, 2026-12-05

Tim is coordinating edits between Codex and Claude Code. On reinspection, two
follow-up edits were present in `legday-core/Cargo.toml` and `src/lib.rs`: clearer
comments and relocation of the existing `pub use lib_recording::*` below the
module declarations. The feature configuration, public API, and runtime behavior
are unchanged. Those edits were retained and included in the staged patch.

At that handoff, the original checkout was clean on `tim/custom-pcb-bringup`;
the 19-file integration patch was in a separate worktree. A clean status in
one checkout does not describe another worktree's index. Both
assistants should inspect the latest working and staged diffs in the intended
checkout at each handoff, and avoid simultaneous edits to the same files.

### Moved into the normal VS Code workspace, 2026-12-05

Tim requested that ongoing work be visible in his existing workspace rather
than a temporary checkout. The integration patch was moved into that workspace
and its branch changed to `tim/main-integration`. The committed/pushed custom
PCB branch was not modified.

Before moving, all 19 changed files and both staged/unstaged binary patches
were independently backed up. After moving, every file hash and the exact
staging state matched the originals. The duplicate temporary worktree was then
restored to its clean base and removed without a force operation. The backup
remains at `/private/tmp/legday-worktree-transfer-y2euop0t`.

Both Codex and Claude Code should now work in the existing VS Code workspace.
Do not continue editing the old `/private/tmp/SDP27-LegDay-main-integration`
path. The source patch is unchanged by the move; only this log was updated.
All 19 files remain staged for review/commit. No commit, push, flash, or further
runtime integration was performed during the move.

## P2a - board-profile definitions for review, 2026-12-05

P1 was committed and pushed by Tim as
`659c64d89269fa7a1f486e6c4157da0a07450d64`. GitHub's branch reference was
checked directly and matched the local commit before starting this step.

This step defines the wiring separately from operating modes, without choosing
or activating a profile. It is intentionally a definition/review checkpoint
before changing startup's peripheral ownership.

| File | Change |
| --- | --- |
| `crates/main_app/bin/board.rs` | New `BoardProfile`, SD-pin and switch definitions, with `PROTOBOARD` and `CUSTOM_PCB_REWORKED` constants. GPIOs, switch pulls/active levels, display bus, battery-sense availability, and shared sensor pins are explicit. |
| `crates/main_app/bin.rs` | Declare the module so the compiler checks it. |
| `docs/main-integration-log.md` | Record this scope, validation, and remaining work. |

The protoboard values follow the recorder at `35c958d`; the custom values follow
Tim's pushed custom-board recorder at `4834bae`. The common I2C and pressure
GPIOs reference the existing sensor configuration instead of introducing a
second independent set of constants. No sensor-backend files were edited.

The legacy protoboard switch is recorded as GPIO7, pull-up, HIGH-to-record,
matching its actual code. This does not silently redesign its UI or establish
that an unplugged switch stays OFF. Confirm the team's physical switch and its
desired behavior before wiring that profile into the new task controller. The
custom-board switch remains GPIO17/D8, pull-down, HIGH-to-record.

The custom profile explicitly means the reworked SD assembly (CLK47, MISO18,
MOSI21, CS38). A correctly oriented replacement breakout needs another verified
mapping. Battery GPIO5 is only described; no ADC initialization is added here.

Validation: the S3 release build of `sdp27-leg-day` passed. It has 109 warnings,
including the five unused profile/type definitions because no profile has been
selected yet. The actual `main.rs`, GPIO task, SD helpers, sensor files, portable
algorithms, manifests, and lockfile are unchanged in P2a. No new tests were added
for these constants; runtime/hardware validation would be misleading before the
profiles are connected to startup. No commit, push, or flash was performed.

Next review: read `board.rs` and confirm its two wiring tables. The next patch
can add explicit profile selection and use it during startup. That patch must
resolve the unassigned power/network/classifier LEDs, avoid the draft GPIO30
output, and keep GPIO17 as an input on the custom board. Existing startup has
not been made safe to flash on the custom PCB by this definition-only step.
Recording parity, classifier activation, and tasks #1/#3/#16 remain separate.

## P2b - active board and SD-orientation selection, 2026-12-07

The P2a definitions and recovered host tools were committed in `382e51d`.
Startup now selects the protoboard by default, the right-facing custom PCB with
`board-custom-pcb`, or Tim's reworked left-facing SD assembly with both
`board-custom-pcb,sd-left-facing`. The latter flag alone is rejected.

The selected profile now supplies the SD and I2C pin handles, recording input
and LED, and display bus. Unassigned auxiliary LEDs are optional instead of
driving GPIO30, GPIO17, or GPIO6. The GPIO task remains a stub; recording, fusion,
battery monitoring, and classification are not activated by this checkpoint.
The legacy recorder and sensor-backend files are unchanged, and existing
teammate comments are preserved.

The cumulative file list, build commands, verification results, earlier work,
and remaining merge checklist now live in [change_log.md](../change_log.md).
