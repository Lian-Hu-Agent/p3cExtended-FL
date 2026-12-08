//! `p3c-roommap build`: build a room map from a frame sequence + tracker CSV.

use crate::calib;
use crate::frames;
use crate::map::RoomMap;
use crate::orb::OrbParams;
use crate::stereo::{self, StereoParams};
use crate::tracking;
use std::path::PathBuf;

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
    // Room frame: gravity-aligned (keep roll/pitch), origin at the first associated frame.
    // Using the full inverse would bake the first frame's roll/pitch into the
    // room frame, and relocalisation's 4-DoF PnP (yaw + translation) would fail.
    let first = &associated[0].sample.pose;
    let yaw0 = crate::quat::yaw_of(crate::quat::quat_of(&first.r));
    let origin = crate::geom::Pose {
        r: crate::quat::mat_of(crate::quat::qyaw(-yaw0)),
        t: crate::geom::scale(
            crate::geom::mat_vec(&crate::quat::mat_of(crate::quat::qyaw(-yaw0)), first.t),
            -1.0,
        ),
    };
    let ids: Vec<usize> = rig.cams.iter().map(|c| c.id).collect();
    let device_uid = crate::map::rig_device_uid(&rig);
    let mut map = RoomMap::new(&device_uid, &ids);
    map.sessions = 1;
    let op = OrbParams::default();
    let sp = StereoParams::default();
    let mut added = 0usize;
    // Include frames outside the timestamp tolerance in the skip report.
    let mut skipped = total_frames - n;
    let mut empty = 0usize;
    for pair in associated {
        let sample = pair.sample;
        let room_from_body = origin.compose(&sample.pose);
        if !map.wants_keyframe(&room_from_body, a.min_dist, a.min_angle) {
            skipped += 1;
            continue;
        }
        let imgs = calib::frame_images(&rig, &pair.frame.images)?;
        let feats: Vec<_> = rig
            .cams
            .iter()
            .zip(&imgs)
            .map(|(c, im)| stereo::features(im, c, &op))
            .collect();
        let pts = stereo::triangulate(&feats[0], &feats[1], &rig.cams[0], &rig.cams[1], &sp);
        // Empty keyframes both make an unusable map look successful and can suppress a later,
        // valid keyframe at the same pose. Do not insert them into the map at all.
        if pts.is_empty() {
            empty += 1;
            continue;
        }
        map.add_keyframe(sample.ts_ns, room_from_body, &pts);
        added += 1;
    }
    if added == 0 {
        return Err(format!(
            "no keyframe with triangulated points ({empty} empty candidate frames, {skipped} frames skipped)"
        ));
    }
    if map.points() < MIN_MAP_POINTS {
        return Err(format!(
            "map has only {} points from {added} keyframes; need at least {MIN_MAP_POINTS}",
            map.points()
        ));
    }
    map.save(&a.out).map_err(|e| e.to_string())?;
    println!(
        "map: {} keyframes, {} points ({} frames skipped, {} empty candidates) -> {}",
        added,
        map.points(),
        skipped,
        empty,
        a.out.display()
    );
    Ok(())
}
