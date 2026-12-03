//! `p3c-roommap build`: build a room map from a frame sequence + tracker CSV.

use crate::calib;
use crate::frames;
use crate::map::RoomMap;
use crate::orb::{Image, OrbParams};
use crate::stereo::{self, StereoParams};
use crate::tracking;
use std::path::PathBuf;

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
    let samples = tracking::load(&a.tracking)?;
    let frames = frames::load_source(&a.frames, rig.cams.len())?;
    let n = frames.len().min(samples.len());
    if n == 0 {
        return Err("no frames or no tracking samples".into());
    }
    // Room frame: gravity-aligned (keep roll/pitch), origin at the first frame.
    // Using the full inverse would bake the first frame's roll/pitch into the
    // room frame, and relocalisation's 4-DoF PnP (yaw + translation) would fail.
    let first = &samples[0].pose;
    let yaw0 = crate::quat::yaw_of(crate::quat::quat_of(&first.r));
    let origin = crate::geom::Pose {
        r: crate::quat::mat_of(crate::quat::qyaw(-yaw0)),
        t: crate::geom::scale(
            crate::geom::mat_vec(&crate::quat::mat_of(crate::quat::qyaw(-yaw0)), first.t),
            -1.0,
        ),
    };
    let ids: Vec<usize> = rig.cams.iter().map(|c| c.id).collect();
    let mut map = RoomMap::new("p3c", &ids);
    map.sessions = 1;
    let op = OrbParams::default();
    let sp = StereoParams::default();
    let mut added = 0usize;
    let mut skipped = 0usize;
    for i in 0..n {
        let room_from_body = origin.compose(&samples[i].pose);
        if !map.wants_keyframe(&room_from_body, a.min_dist, a.min_angle) {
            skipped += 1;
            continue;
        }
        let imgs: Vec<Image> = frames[i]
            .images
            .iter()
            .filter_map(|g| Image::new(g.w, g.h, &g.data))
            .collect();
        if imgs.len() != rig.cams.len() {
            skipped += 1;
            continue;
        }
        let feats: Vec<_> = rig
            .cams
            .iter()
            .zip(&imgs)
            .map(|(c, im)| stereo::features(im, c, &op))
            .collect();
        let pts = stereo::triangulate(&feats[0], &feats[1], &rig.cams[0], &rig.cams[1], &sp);
        map.add_keyframe(samples[i].ts_ns, room_from_body, &pts);
        added += 1;
    }
    if added == 0 {
        return Err("no keyframe added: check frames, tracking and the distance threshold".into());
    }
    map.save(&a.out).map_err(|e| e.to_string())?;
    println!(
        "map: {} keyframes, {} points ({} frames skipped) -> {}",
        added,
        map.points(),
        skipped,
        a.out.display()
    );
    Ok(())
}
