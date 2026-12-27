//! `p3c-roommap build`: build a room map from a frame sequence + tracker CSV.

use crate::calib;
use crate::frames;
use crate::mapbuild::{FrameOutcome, MapBuilder};
use crate::tracking;
use std::path::PathBuf;
use std::time::Instant;

/// A map with fewer landmarks than this cannot support the relocalization inlier threshold.
pub const MIN_MAP_POINTS: usize = 100;

/// Build arguments.
pub struct Args {
    /// Frames directory or `shm:<path>`.
    pub frames: String,
    /// Tracker CSV.
    pub tracking: PathBuf,
    /// Calibration JSON.
    pub calib: PathBuf,
    /// Output directory.
    pub out: PathBuf,
    /// Minimum distance between keyframes (m).
    pub min_dist: f64,
    /// Minimum angle between keyframes (deg).
    pub min_angle: f64,
}

/// Run the builder.
pub fn run(a: &Args) -> Result<(), String> {
    let rig = calib::load(&a.calib)?;
    calib::require_stereo(&rig)?;
    let samples = tracking::load(&a.tracking)?;
    let frames = frames::load_source(&a.frames, rig.cams.len())?;
    let associated = tracking::associate_frames(&frames, &samples)?;
    let total_frames = frames.len();
    let n = associated.len();
    let mut builder = MapBuilder::new(rig, a.min_dist, a.min_angle);
    let mut skipped = total_frames - n;
    let mut empty = 0usize;
    for pair in associated {
        let sample = &pair.sample;
        match builder.add_frame(sample.ts_ns, pair.frame, &sample.pose)? {
            FrameOutcome::Added => {}
            FrameOutcome::Skipped => skipped += 1,
            FrameOutcome::Empty => empty += 1,
            FrameOutcome::InvalidPose => skipped += 1,
        }
    }
    let refine_start = Instant::now();
    let (map, stats) = builder.finish();
    let refine_s = refine_start.elapsed().as_secs_f64();
    if stats.keyframes == 0 {
        return Err(format!(
            "no keyframe with triangulated points ({empty} empty candidate frames, {skipped} frames skipped)"
        ));
    }
    if map.points() < MIN_MAP_POINTS {
        return Err(format!(
            "map has only {} points from {} keyframes; need at least {MIN_MAP_POINTS}",
            map.points(),
            stats.keyframes
        ));
    }
    map.save(&a.out).map_err(|e| e.to_string())?;
    println!(
        "map: {} keyframes, {} points, {} multi-view landmarks, drift trusted {} ({} frames skipped, {} empty candidates; refinement {:.1} s) -> {}",
        stats.keyframes,
        map.points(),
        stats.multi_view_landmarks,
        map.precision.verified,
        skipped,
        empty,
        refine_s,
        a.out.display()
    );
    Ok(())
}
