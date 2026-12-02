//! `p3c-roommap relocalize`: recognize a saved room in a new frame sequence and write the
//! `room_from_slam` offset (yaw + translation).

use crate::calib;
use crate::frames;
use crate::geom;
use crate::map::{self, RelocParams, RoomMap};
use crate::orb::{Image, OrbParams};
use crate::quat::{mat_of, qyaw, quat_of};
use crate::stereo;
use crate::tracking;
use std::path::PathBuf;

/// Relocalization arguments.
pub struct Args {
    /// Frames directory or `shm:<path>`.
    pub frames: String,
    /// Tracker CSV.
    pub tracking: PathBuf,
    /// Calibration JSON.
    pub calib: PathBuf,
    /// Saved map (directory or `map.bin`).
    pub map: PathBuf,
    /// Output result file.
    pub out: PathBuf,
}

fn mean_yaw(v: &[f64]) -> f64 {
    let s: f64 = v.iter().map(|y| y.sin()).sum();
    let c: f64 = v.iter().map(|y| y.cos()).sum();
    s.atan2(c)
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    v[v.len() / 2]
}

/// Run relocalization.
pub fn run(a: &Args) -> Result<(), String> {
    let rig = calib::load(&a.calib)?;
    let samples = tracking::load(&a.tracking)?;
    let frames = frames::load_source(&a.frames, rig.cams.len())?;
    let map = RoomMap::load(&a.map)?;
    let n = frames.len().min(samples.len());
    if n == 0 {
        return Err("no frames or no tracking samples".into());
    }
    let op = OrbParams::default();
    let rp = RelocParams::default();
    let mut yaws = Vec::new();
    let mut ts = Vec::new();
    let mut inliers = Vec::new();
    let mut used_frames = 0usize;
    for i in 0..n {
        let imgs: Vec<Image> = frames[i]
            .images
            .iter()
            .filter_map(|g| Image::new(g.w, g.h, &g.data))
            .collect();
        if imgs.len() != rig.cams.len() {
            continue;
        }
        let feats: Vec<_> = rig
            .cams
            .iter()
            .zip(&imgs)
            .map(|(c, im)| stereo::features(im, c, &op))
            .collect();
        let r_tilt = map::tilt_of(quat_of(&samples[i].pose.r));
        if let Some(r) = map.relocalize(&feats, &rig, &r_tilt, None, &rp) {
            let (yaw, t) = map::room_from_slam(&r, &samples[i].pose);
            yaws.push(yaw);
            ts.push(t);
            inliers.push(r.inliers as f64);
            used_frames += 1;
        }
    }
    if used_frames == 0 {
        return Err("relocalization failed on every frame".into());
    }
    let yaw = mean_yaw(&yaws);
    let ty = median(&mut ts.iter().map(|t| t[1]).collect::<Vec<_>>());
    let tx = median(&mut ts.iter().map(|t| t[0]).collect::<Vec<_>>());
    let tz = median(&mut ts.iter().map(|t| t[2]).collect::<Vec<_>>());
    let pose = geom::Pose {
        r: mat_of(qyaw(yaw)),
        t: [tx, ty, tz],
    };
    let q = quat_of(&pose.r);
    let text = format!(
        "yaw = {yaw:.9}\ntx = {tx:.9}\nty = {ty:.9}\ntz = {tz:.9}\npx = {:.9}\npy = {:.9}\npz = {:.9}\nqx = {:.9}\nqy = {:.9}\nqz = {:.9}\nqw = {:.9}\nframes = {used_frames}\n",
        pose.t[0], pose.t[1], pose.t[2], q[0], q[1], q[2], q[3]
    );
    std::fs::write(&a.out, text).map_err(|e| e.to_string())?;
    let mean_inliers: f64 = inliers.iter().sum::<f64>() / inliers.len() as f64;
    println!(
        "relocalized: {used_frames}/{n} frames, mean inliers {mean_inliers:.1}, yaw {:.2} deg, t [{tx:.3}, {ty:.3}, {tz:.3}] -> {}",
        yaw.to_degrees(),
        a.out.display()
    );
    Ok(())
}
