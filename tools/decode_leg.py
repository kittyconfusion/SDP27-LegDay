#!/usr/bin/env python3
"""Decode current 120-byte .LEG recordings into raw CSV and an audit JSON.

    python3 tools/decode_leg.py EX_MicroSD_Data/29.LEG
    python3 tools/decode_leg.py capture.LEG -o decoded.csv --block-bytes 12288

Uses only the Python standard library. Does not rescale, filter, interpolate,
reconstruct quaternion w, or replace unavailable readings. Original integers
are preserved. Only current 120-byte frames are supported, not old 40-byte files.
"""

import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import tempfile

if __package__:
    from .leg_header import HEADER_BYTES, parse_header
else:
    from leg_header import HEADER_BYTES, parse_header


FRAME = struct.Struct("<QIBBH24h4H12i")
FRAME_BYTES = 120
assert FRAME.size == FRAME_BYTES
AXES = ("ax", "ay", "az", "gx", "gy", "gz")
IMU_FIELDS = [f"imu{slot}_{axis}" for slot in range(4) for axis in AXES]
PRESSURE_FIELDS = [f"pressure{slot}_adc" for slot in range(4)]
QUAT_FIELDS = [f"imu{slot}_q{axis}_q30" for slot in range(4) for axis in "xyz"]
PAYLOAD_FIELDS = [
    "timestamp_us", "sequence", "imu_mask", "pressure_mask", "status_flags",
] + IMU_FIELDS + PRESSURE_FIELDS + QUAT_FIELDS
AUDIT_FIELDS = [
    "dt_us", "sequence_delta", "imu_mask_hex", "pressure_mask_hex",
    "status_flags_hex", "orientation_source",
] + [f"imu{i}_valid" for i in range(4)] + [
    f"pressure{i}_valid" for i in range(4)
] + [f"imu{i}_quat_available" for i in range(4)]
CSV_FIELDS = ["frame_index", "block_index", "file_offset"] + PAYLOAD_FIELDS + AUDIT_FIELDS
SOURCE_NAMES = {0: "unavailable", 1: "dmp", 2: "software", 3: "reserved"}


def blocks(path, block_bytes, data_offset=0):
    """Yield structurally checked padded blocks, including their headers."""
    if block_bytes < FRAME_BYTES + 2 or block_bytes > 65536:
        raise ValueError("Block size must be between 122 and 65536 bytes")
    with Path(path).open("rb") as source:
        source.seek(data_offset)
        index = 0
        while True:
            block = source.read(block_bytes)
            if not block:
                return
            offset = data_offset + index * block_bytes
            if len(block) != block_bytes:
                raise ValueError(f"Truncated block at file byte {offset}: {len(block)} bytes")
            used = int.from_bytes(block[:2], "big")
            if not 2 <= used <= block_bytes or (used - 2) % FRAME_BYTES:
                raise ValueError(f"Invalid used length {used} at file byte {offset}")
            if any(block[used:]):
                raise ValueError(f"Nonzero block padding at file byte {offset + used}")
            yield index, block, used
            index += 1


def validate_block_size(path, block_bytes, data_offset=0):
    count = 0
    for _, _, used in blocks(path, block_bytes, data_offset):
        count += (used - 2) // FRAME_BYTES
    if not count:
        raise ValueError("No 120-byte frames found")
    return count


def detect_block_size(path):
    """Read the NW block size or infer it from the complete legacy blocks."""
    path = Path(path)
    size = path.stat().st_size
    if not size:
        raise ValueError("Input file is empty")
    with path.open("rb") as source:
        prefix = source.read(HEADER_BYTES)
    header = parse_header(prefix)
    if header:
        validate_block_size(path, header[0], HEADER_BYTES)
        return header[0]
    first_used = int.from_bytes(prefix[:2], "big")
    candidates = []
    for candidate in range(512, min(size, 65536) + 1, 512):
        if candidate < first_used or size % candidate:
            continue
        try:
            validate_block_size(path, candidate)
        except ValueError:
            continue
        candidates.append(candidate)
    if len(candidates) != 1:
        detail = f"ambiguous candidates {candidates}" if candidates else "no valid block size"
        raise ValueError(
            f"Cannot auto-detect format ({detail}); use --block-bytes for the "
            "firmware's BUFFER_SIZE. File must use current 120-byte frames, "
            "with complete blocks and zero padding."
        )
    return candidates[0]


def percentile(histogram, fraction):
    """Nearest-rank percentile without keeping a list of all intervals."""
    count = sum(histogram.values())
    if not count:
        return None
    rank = max(1, math.ceil(count * fraction))
    seen = 0
    for value, frequency in sorted(histogram.items()):
        seen += frequency
        if seen >= rank:
            return value


def median(histogram):
    count = sum(histogram.values())
    if not count:
        return None
    ranks = ((count + 1) // 2, (count + 2) // 2)
    middle = []
    seen = 0
    for value, frequency in sorted(histogram.items()):
        for rank in ranks:
            if seen < rank <= seen + frequency:
                middle.append(value)
        seen += frequency
        if len(middle) == 2:
            return sum(middle) / 2


def update_range(ranges, name, value):
    entry = ranges.setdefault(name, {"count": 0, "min": value, "max": value, "zero_count": 0})
    entry["count"] += 1
    entry["min"] = min(entry["min"], value)
    entry["max"] = max(entry["max"], value)
    entry["zero_count"] += value == 0


def decode(path, output=None, block_bytes=None, force=False):
    """Write CSV and JSON; return the machine-readable audit summary."""
    path = Path(path)
    output = Path(output) if output else path.with_suffix(".csv")
    summary_path = output.with_suffix(".summary.json")
    if len({path.resolve(), output.resolve(), summary_path.resolve()}) != 3:
        raise ValueError("Input, CSV and summary must have different paths")
    for destination in (output, summary_path):
        if destination.exists() and not force:
            raise ValueError(f"Output already exists: {destination}; use -o or --force")
    with path.open("rb") as source:
        prefix = source.read(HEADER_BYTES)
    header = parse_header(prefix)
    data_offset = HEADER_BYTES if header else 0
    nominal_hz = None
    if header:
        declared_size, nominal_hz = header
        if block_bytes is not None and block_bytes != declared_size:
            raise ValueError(f"--block-bytes {block_bytes} conflicts with NW header {declared_size}")
        block_bytes = declared_size
    elif block_bytes is None:
        block_bytes = detect_block_size(path)
    validate_block_size(path, block_bytes, data_offset)
    output.parent.mkdir(parents=True, exist_ok=True)

    imu_masks, pressure_masks, flags_seen, sources, intervals = (Counter() for _ in range(5))
    fresh = [0] * 4
    pressure_valid = [0] * 4
    quat_available = [0] * 4
    quat_nonzero = [0] * 4
    quat_invalid_norm = [0] * 4
    imu_rail_hits = [0] * 4
    pressure_full_scale = [0] * 4
    ranges = {}
    first = previous = None
    frames = block_count = missing_sequences = duplicates = resets = wraps = 0
    timestamp_errors = long_intervals = 0
    source_hash = hashlib.sha256(prefix[:data_offset])
    # Write into a temporary folder: invalid input must not leave a plausible
    # partial CSV. Only publish the two derived files after decoding completes.
    with tempfile.TemporaryDirectory(prefix=".leg-decode-", dir=output.parent) as temporary:
        csv_temp = Path(temporary) / "frames.csv"
        with csv_temp.open("w", newline="", encoding="utf-8") as destination:
            writer = csv.writer(destination)
            writer.writerow(CSV_FIELDS)
            for block_index, block, used in blocks(path, block_bytes, data_offset):
                block_count += 1
                source_hash.update(block)
                for position in range(2, used, FRAME_BYTES):
                    values = FRAME.unpack_from(block, position)
                    timestamp, sequence, imu_mask, pressure_mask, flags = values[:5]
                    source = flags & 3
                    imu_valid = [int(bool(imu_mask & (1 << i))) for i in range(4)]
                    p_valid = [int(bool(pressure_mask & (1 << i))) for i in range(4)]
                    q_available = [int(bool(valid and source in (1, 2))) for valid in imu_valid]
                    dt = delta = ""
                    if previous is not None:
                        dt = timestamp - previous[0]
                        delta = (sequence - previous[1]) & 0xffffffff
                        intervals[dt] += 1
                        timestamp_errors += dt <= 0
                        long_intervals += dt > 5000
                        if delta == 0:
                            duplicates += 1
                        elif delta < 0x80000000:
                            missing_sequences += delta - 1
                            wraps += sequence < previous[1]
                        else:
                            resets += 1
                    if first is None:
                        first = (timestamp, sequence)
                    previous = (timestamp, sequence)
                    writer.writerow([
                        frames, block_index, data_offset + block_index * block_bytes + position,
                        *values, dt, delta, f"0x{imu_mask:02X}", f"0x{pressure_mask:02X}",
                        f"0x{flags:04X}", SOURCE_NAMES[source],
                        *imu_valid, *p_valid, *q_available,
                    ])
                    imu_masks[imu_mask] += 1
                    pressure_masks[pressure_mask] += 1
                    flags_seen[flags] += 1
                    sources[source] += 1
                    for i in range(4):
                        fresh[i] += imu_valid[i]
                        pressure_valid[i] += p_valid[i]
                        quat_available[i] += q_available[i]
                        if imu_valid[i]:
                            for axis in range(6):
                                value = values[5 + i * 6 + axis]
                                update_range(ranges, IMU_FIELDS[i * 6 + axis], value)
                                imu_rail_hits[i] += value in (-32768, 32767)
                        if p_valid[i]:
                            value = values[29 + i]
                            update_range(ranges, PRESSURE_FIELDS[i], value)
                            pressure_full_scale[i] += value == 4095
                        if q_available[i]:
                            q = values[33 + i * 3:36 + i * 3]
                            quat_nonzero[i] += any(q)
                            # Tolerate rounding; this is a plausibility check,
                            # not a measurement of orientation accuracy.
                            quat_invalid_norm[i] += sum(v * v for v in q) > (1 << 60) * 1.00001
                            for axis, value in enumerate(q):
                                update_range(ranges, QUAT_FIELDS[i * 3 + axis], value)
                    frames += 1

        if not frames:
            raise ValueError("No frames found")
        duration = (previous[0] - first[0]) / 1_000_000
        good_time = timestamp_errors == 0 and duration > 0
        notes = [
            "CSV payload fields preserve original integers, including unavailable-slot zeros.",
            "Channel ranges exclude readings whose corresponding validity/source flags are unavailable.",
            "Frame-start intervals are not I2C acquisition duration or physical sample synchronization.",
            "Contiguous frame sequence numbers do not prove that polling captured every hardware sample.",
            "Pressure validity means ADC channels were read, not that sensors were connected or calibrated.",
            "Zero quaternion xyz can represent identity only when its availability flags are set.",
        ]
        warnings = []
        if not any(quat_available):
            warnings.append("No available quaternions: check flashed firmware and sensor-fusion feature.")
        if imu_masks[15] != frames:
            warnings.append(f"{frames - imu_masks[15]} frames do not contain four fresh IMU slots.")
        for slot, count in enumerate(fresh):
            if count == 0:
                warnings.append(f"IMU slot {slot} is never marked fresh in this recording.")
        if missing_sequences or duplicates or resets:
            warnings.append("Recorded sequence discontinuities exist; inspect the per-row sequence_delta.")
        if timestamp_errors:
            warnings.append("Non-increasing timestamps: recording may contain resets or duplicate frames.")
        if long_intervals:
            warnings.append(
                f"{long_intervals} frame-start intervals exceed 5000 us; maximum {max(intervals)} us."
            )
        if any(quat_invalid_norm):
            warnings.append("Available Q30 quaternion vectors exceed unit length; inspect flagged channels.")
        if sources[3]:
            warnings.append("Reserved orientation-source value 3 appears in the recording.")
        if any(mask & 0xf0 for mask in list(imu_masks) + list(pressure_masks)):
            warnings.append("Unexpected high validity-mask bits; verify the frame format/version.")
        interval_count = sum(intervals.values())
        range_settings = []
        for flags in sorted(flags_seen):
            range_settings.append({
                "flags_hex": f"0x{flags:04X}",
                "ranges_recorded": bool(flags & 0x1000),
                "accel_range_g": [2, 4, 8, 16][(flags >> 8) & 3] if flags & 0x1000 else None,
                "gyro_range_dps": [250, 500, 1000, 2000][(flags >> 10) & 3] if flags & 0x1000 else None,
            })
        summary = {
            "input": str(path.resolve()), "input_sha256": source_hash.hexdigest(),
            "csv": str(output.resolve()), "summary": str(summary_path.resolve()),
            "file_header_bytes": data_offset, "nominal_sample_hz": nominal_hz,
            "block_bytes": block_bytes, "blocks": block_count,
            "frame_bytes": FRAME_BYTES, "frames": frames,
            "first_timestamp_us": first[0], "last_timestamp_us": previous[0],
            "duration_s": duration, "frame_rate_hz": (frames - 1) / duration if good_time else None,
            "first_sequence": first[1], "last_sequence": previous[1],
            "missing_frame_sequence_numbers": missing_sequences,
            "duplicate_sequences": duplicates, "backward_sequence_jumps": resets,
            "sequence_wraps": wraps, "nonincreasing_timestamps": timestamp_errors,
            "frame_intervals_us": {
                "min": min(intervals) if intervals else None,
                "mean": sum(v * n for v, n in intervals.items()) / interval_count if interval_count else None,
                "median": median(intervals), "p95": percentile(intervals, 0.95),
                "max": max(intervals) if intervals else None, "above_5000_us": long_intervals,
            },
            "all_four_imus_fresh_frames": imu_masks[15], "fresh_frames_per_imu": fresh,
            "valid_pressure_frames_per_channel": pressure_valid,
            "available_quaternion_frames_per_imu": quat_available,
            "nonzero_available_quaternion_frames_per_imu": quat_nonzero,
            "quaternion_norm_failures_per_imu": quat_invalid_norm,
            "imu_axis_rail_hits_per_imu": imu_rail_hits,
            "pressure_adc_4095_counts": pressure_full_scale,
            "orientation_sources": {SOURCE_NAMES[k]: v for k, v in sorted(sources.items())},
            "imu_masks": {f"0x{k:02X}": v for k, v in sorted(imu_masks.items())},
            "pressure_masks": {f"0x{k:02X}": v for k, v in sorted(pressure_masks.items())},
            "status_flags": {f"0x{k:04X}": v for k, v in sorted(flags_seen.items())},
            "range_settings": range_settings, "channel_raw_ranges": ranges,
            "warnings": warnings, "notes": notes,
        }
        summary_temp = Path(temporary) / "summary.json"
        summary_temp.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        # Recheck before publication, after potentially long decoding.
        if not force and (output.exists() or summary_path.exists()):
            raise ValueError("An output appeared during decoding; choose another output filename")
        csv_temp.replace(output)
        summary_temp.replace(summary_path)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=Path)
    parser.add_argument("-o", "--output", type=Path, help="CSV path; defaults to input with .csv extension")
    parser.add_argument("--block-bytes", type=int, help="Explicit BUFFER_SIZE; otherwise auto-detect sector multiples")
    parser.add_argument("--force", action="store_true", help="Replace existing CSV and summary, never the input")
    args = parser.parse_args()
    try:
        summary = decode(args.input, args.output, args.block_bytes, args.force)
    except (OSError, ValueError, struct.error) as error:
        parser.exit(1, f"Error: {error}\n")
    rate = summary["frame_rate_hz"]
    rate_text = f"{rate:.2f} Hz" if rate is not None else "rate unavailable"
    print(f"Decoded {summary['frames']:,} frames in {summary['blocks']} blocks ({summary['block_bytes']} bytes/block)")
    print(f"Duration: {summary['duration_s']:.3f} s; stored frame rate: {rate_text}")
    print(f"Fresh IMU counts: {summary['fresh_frames_per_imu']}")
    print(f"Available quaternion counts: {summary['available_quaternion_frames_per_imu']}")
    print(f"CSV: {summary['csv']}\nAudit: {summary['summary']}")
    for warning in summary["warnings"]:
        print(f"Audit note: {warning}")


if __name__ == "__main__":
    main()
