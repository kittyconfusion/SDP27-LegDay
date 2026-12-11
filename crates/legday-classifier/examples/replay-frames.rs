//! Replay extracted 120-byte frames through the existing classifier on a computer.
//!
//! First use Scripts/unpack_leg.py to remove a legacy .LEG file's block wrapper.
//! Optionally load a trained .ldm and check its paired PyTorch golden window.

use legday_classifier::{cnn, preprocess};
use legday_core::fused::{FUSED_FRAME_WIRE_BYTES, FusedFrame, status};
use std::{env, error::Error, fs, io};

// The current model recipe uses 225 raw frames per second. The model file
// describes window dimensions but does not carry a raw sample-rate field.
const SAMPLE_HZ: u64 = 225;
const MAX_STEP_US: u64 = 2 * 1_000_000 / SAMPLE_HZ;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args().skip(1);
    const USAGE: &str = "usage: replay-frames extracted.Q6B [--no-pressure] [--model model.ldm] [--golden golden.bin]";
    let path = args
        .next()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, USAGE))?;
    let mut no_pressure = false;
    let mut model_path = None;
    let mut golden_path = None;
    while let Some(flag) = args.next() {
        match flag.as_str() {
            "--no-pressure" => no_pressure = true,
            "--model" => model_path = Some(args.next().ok_or(USAGE)?),
            "--golden" => golden_path = Some(args.next().ok_or(USAGE)?),
            _ => return Err(USAGE.into()),
        }
    }
    let bytes = fs::read(&path)?;
    if bytes.is_empty() || bytes.len() % FUSED_FRAME_WIRE_BYTES != 0 {
        return Err("Input must contain whole 120-byte frames. Unpack .LEG blocks first.".into());
    }
    let frames: Vec<_> = bytes
        .chunks_exact(FUSED_FRAME_WIRE_BYTES)
        .map(|chunk| {
            let encoded: &[u8; FUSED_FRAME_WIRE_BYTES] = chunk.try_into().unwrap();
            FusedFrame::decode_le(encoded)
        })
        .collect();
    let exported = model_path.as_ref().map(fs::read).transpose()?;
    let model = cnn::Model::parse(exported.as_deref().unwrap_or(&cnn::DEMO_MODEL.0))
        .map_err(|error| format!("Model could not be parsed: {error:?}"))?;
    let needed = model.steps * model.decimation;
    if frames.len() < needed {
        return Err(format!("Need {needed} frames, found {}.", frames.len()).into());
    }
    let mut input = vec![0.0; model.input_floats()];
    let mut scratch = vec![0.0; model.scratch_floats()];
    let mut logits = vec![0.0; model.classes];
    let mut top_counts = vec![0usize; model.classes];
    let mut fresh_counts = [0usize; 4];
    let mut orientation_frames = 0;
    for frame in &frames {
        for (slot, count) in fresh_counts.iter_mut().enumerate() {
            *count += usize::from(frame.raw.valid_imu_mask & (1 << slot) != 0);
        }
        orientation_frames +=
            usize::from(frame.raw.status_flags & status::ORIENTATION_SOURCE_MASK != 0);
    }

    println!(
        "Model: {}",
        model_path.as_deref().unwrap_or("embedded synthetic demo")
    );
    if let Some(golden) = golden_path {
        let check = cnn::check_against_golden(&model, &fs::read(golden)?, &mut input, &mut scratch)
            .map_err(|error| format!("Golden check failed: {error:?}"))?;
        if !check.same_answer || !(check.max_error < 1e-3) {
            return Err(format!("Golden mismatch: {check:?}").into());
        }
        println!(
            "PyTorch/Rust golden check passed; max relative error {:.6}",
            check.max_error
        );
    }
    println!("Input: {path}");
    println!(
        "Frames: {}; fresh per IMU: {fresh_counts:?}; orientation-source frames: {orientation_frames}",
        frames.len()
    );
    println!(
        "Pressure: {}",
        if no_pressure {
            "excluded at classifier ingestion; source file unchanged"
        } else {
            "preserved according to recorded validity mask"
        }
    );
    println!(
        "Window: {needed} raw frames -> {} channels x {} steps",
        model.channels, model.steps
    );

    let mut inferred = 0;
    let mut skipped_timing = 0;
    // Non-overlapping windows keep this diagnostic easy to interpret. Missing
    // IMUs stay masked; do not invent measurements or an orientation source.
    for window in frames.chunks_exact(needed) {
        let continuous = window.windows(2).all(|pair| {
            let elapsed = pair[1]
                .raw
                .timestamp_us
                .checked_sub(pair[0].raw.timestamp_us);
            pair[1].raw.sequence == pair[0].raw.sequence.wrapping_add(1)
                && elapsed.is_some_and(|step| step > 0 && step <= MAX_STEP_US)
        });
        if !continuous {
            skipped_timing += 1;
            continue;
        }
        preprocess::frames_input(
            |index| {
                window.get(index).copied().map(|mut frame| {
                    // Mask a copy, at the classifier boundary. Never alter recorded
                    // pressure values or the raw file to simulate absent sensors.
                    if no_pressure {
                        frame.raw.valid_pressure_mask = 0;
                    }
                    frame
                })
            },
            window.len(),
            model.channels,
            model.steps,
            model.decimation,
            model.mean,
            model.std,
            &mut input,
        )
        .map_err(|error| format!("Preprocessing failed: {error:?}"))?;
        if input.iter().any(|value| !value.is_finite()) {
            return Err("Preprocessing produced a non-finite input.".into());
        }
        model
            .infer(&input, &mut scratch, &mut logits, None)
            .map_err(|error| format!("Inference failed: {error:?}"))?;
        if logits.iter().any(|value| !value.is_finite()) {
            return Err("Inference produced a non-finite score.".into());
        }
        let best = logits
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.total_cmp(b))
            .unwrap()
            .0;
        top_counts[best] += 1;
        inferred += 1;
    }
    println!(
        "Windows: inferred={inferred}, skipped_timing={skipped_timing}, trailing_frames={}",
        frames.len() % needed
    );
    for (class, count) in top_counts.iter().enumerate() {
        println!("Top output {}: {count} windows", model.class_name(class));
    }
    if inferred == 0 {
        return Err("No complete, timing-continuous windows were available.".into());
    }
    Ok(())
}
