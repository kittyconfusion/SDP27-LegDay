#!/usr/bin/env python3
"""Generate labeled, synthetic NW .LEG takes for a four-IMU classifier demonstration."""
import argparse
import csv
from pathlib import Path
import struct

import numpy as np

from legday_ml import FRAME_DTYPE, Q30
from unpack_leg import unpack

HZ = 225
BLOCK_BYTES = 12 * 1024
# Cycles/sec per leg, thigh/calf mean angle (deg), swing (deg), vertical impact (g).
# These are hand-picked signals for a software demo, not measured gait parameters.
MOTIONS = {
    "WALK":     (0.95, (11, -7), (20, 26), 0.18),
    "FASTWALK": (1.20, (13, -9), (25, 32), 0.26),
    "JOG":      (1.40, (20, -16), (31, 43), 0.55),
    "RUN":      (1.70, (27, -23), (40, 54), 0.88),
    "STAIRUP":  (0.78, (37, 9), (32, 23), 0.32),
    "STAIRDN":  (0.86, (16, -23), (21, 34), 0.39),
    "JUMP":     (0.90, (20, -15), (26, 32), 1.35),
    "SIT":      (0.21, (84, 2), (0.8, 0.5), 0.005),
    "LIE":      (0.17, (85, 83), (0.6, 0.6), 0.004),
}


def recording(label, seconds, rng):
    frequency, offsets, swings, impact = MOTIONS[label]
    n = seconds * HZ
    frames = np.zeros(n, dtype=FRAME_DTYPE)
    frames["sequence"] = np.arange(n)
    frames["timestamp_us"] = np.arange(n, dtype=np.int64) * 1_000_000 // HZ
    frames["imu_mask"] = 0b1111
    frames["flags"] = 0x1A02  # Range metadata: ±8 g, ±1000 deg/s; orientation present.
    # All four pressure values and their validity mask stay zero.
    t = np.arange(n) / HZ
    phase = 2 * np.pi * frequency * rng.uniform(0.95, 1.05) * t + rng.uniform(0, 2*np.pi)
    phase += 0.08 * np.sin(0.6 * t)
    for slot in range(4):
        segment = slot % 2  # thigh, calf, thigh, calf
        p = phase - segment * 0.48
        if slot >= 2 and label != "JUMP":
            p = p + np.pi
        swing = swings[segment] * rng.uniform(0.92, 1.08)
        angle = np.deg2rad(offsets[segment] + rng.normal(0, 2) +
                           swing * (np.sin(p) + 0.14 * np.sin(2*p)))
        axis = np.array([1.0, rng.normal(0.11, 0.02), rng.normal(-0.05, 0.02)])
        axis /= np.linalg.norm(axis)
        xyz = np.sin(angle[:, None] / 2) * axis
        w = np.cos(angle / 2)
        frames["quat"][:, slot] = np.rint(xyz * np.where(w < 0, -1, 1)[:, None] * Q30)
        x, y, z = xyz.T
        gravity = np.column_stack((2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)))
        # Project a periodic vertical load onto sensor axes. Gyro and attitude
        # come from the same joint trajectory, with independent raw sensor noise.
        accel = gravity * (1 + impact * np.cos(2*p))[:, None] + rng.normal(0, 0.015, (n, 3))
        gyro = np.rad2deg(np.gradient(angle, 1/HZ))[:, None] * axis + rng.normal(0, 0.3, (n, 3))
        raw = np.column_stack((accel * 4096, gyro * 32.8))
        frames["imu"][:, slot] = np.clip(np.rint(raw), -32768, 32767)
    return frames


def write_take(root, split, label, take, frames):
    folder = root / split / label
    folder.mkdir(parents=True, exist_ok=True)
    stem = f"S{take:07}"
    leg = folder / (stem + ".LEG")
    leg_bytes = bytearray(struct.pack(">2sHH10x", b"NW", BLOCK_BYTES, HZ))
    per_block = (BLOCK_BYTES - 2) // FRAME_DTYPE.itemsize
    for start in range(0, len(frames), per_block):
        payload = frames[start:start + per_block].tobytes()
        used = 2 + len(payload)
        leg_bytes.extend(struct.pack(">H", used) + payload + bytes(BLOCK_BYTES - used))
    leg.write_bytes(leg_bytes)
    extracted = unpack(leg.read_bytes())
    if extracted != frames.tobytes():
        raise ValueError(f"frame round trip failed for {leg}")
    leg.with_suffix(".Q6B").write_bytes(extracted)
    return leg.relative_to(root)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new directory, separate from human data")
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--train-takes", type=int, default=2)
    args = parser.parse_args()
    if args.seconds < 5 or args.train_takes < 1 or args.seed < 0:
        parser.error("use at least 5 seconds, one train take and a nonnegative seed")
    if args.output.exists():
        parser.error(f"choose a new directory; {args.output} already exists")
    args.output.mkdir(parents=True)
    with (args.output / "manifest.csv").open("w", newline="") as f:
        manifest = csv.writer(f)
        manifest.writerow(["file", "label", "split", "source", "frames", "seed", "class_index", "take"])
        for idx, label in enumerate(MOTIONS):
            for split, takes in (("train", args.train_takes), ("heldout", 1)):
                for take in range(1, takes + 1):
                    rng = np.random.default_rng([args.seed, idx, int(split == "heldout"), take])
                    frames = recording(label, args.seconds, rng)
                    leg = write_take(args.output, split, label, take, frames)
                    manifest.writerow([leg, label, split, "synthetic", len(frames), args.seed, idx, take])
    print(f"{len(MOTIONS)} classes, {args.train_takes} training takes + 1 held-out take per class; "
          f"{args.seconds * HZ} frames/take. Labels in {args.output / 'manifest.csv'}")


if __name__ == "__main__":
    main()
