//! `p3c-roommap live-apply`: relocalize from the live frame ring (`PIMAX_ROOMMAP_FRAMES=1`) and
//! the raw head-pose ring (`PIMAX_ANCHOR=1`), then write the offset for Monado.

use crate::applycmd;
use crate::calib;
use crate::frames;
use crate::geom;
use crate::headring;
use crate::map::{self, RelocParams, RoomMap};
use crate::orb::{Image, OrbParams};
use crate::quat::{mat_of, qyaw, quat_of};
use crate::stereo;
use std::path::PathBuf;

/// Live arguments.
pub struct Args {
    /// Saved map.
    pub map: PathBuf,
    /// Calibration JSON.
    pub calib: PathBuf,
    /// Frame ring (default `$XDG_RUNTIME_DIR/p3c-cam.frames`).
    pub frames: Option<PathBuf>,
    /// Head ring (default `$XDG_RUNTIME_DIR/pimax-anchor.head`).
    pub ring: Option<PathBuf>,
    /// Write the offset (otherwise print it).
    pub apply: bool,
    /// Monado pid (default: the writer of the head ring).
    pub pid: Option<u32>,
}

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

fn ring_pid(path: &PathBuf) -> Option<u32> {
    let b = std::fs::read(path).ok()?;
    if b.len() < 16 {
        return None;
    }
    Some(u32::from_le_bytes(b[12..16].try_into().ok()?))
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

/// Run live relocalization.
pub fn run(a: &Args) -> Result<(), String> {
    let rig = calib::load(&a.calib)?;
    let map = RoomMap::load(&a.map)?;
    let frames_path = a
        .frames
        .clone()
        .unwrap_or_else(|| runtime_dir().join("p3c-cam.frames"));
    let ring_path = a
        .ring
        .clone()
        .unwrap_or_else(|| runtime_dir().join("pimax-anchor.head"));
    let frames = frames::load_shm(&frames_path, rig.cams.len())?;
    let ring = headring::load(&ring_path)?;
    if ring.is_empty() {
        return Err(format!("{}: no head samples", ring_path.display()));
    }
    let op = OrbParams::default();
    let rp = RelocParams::default();
    let mut yaws = Vec::new();
    let mut ts = Vec::new();
    let mut inliers = Vec::new();
    let mut used = 0usize;
    for frame in &frames {
        let Some(ft) = frame.ts_ns else { continue };
        let Some(sample) = headring::nearest(&ring, ft, 20_000_000) else {
            continue;
        };
        if !sample.valid {
            continue;
        }
        let imgs: Vec<Image> = frame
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
        let kps: Vec<usize> = feats.iter().map(|f| f.kps.len()).collect();
        let r_tilt = map::tilt_of(quat_of(&sample.pose.r));
        match map.relocalize(&feats, &rig, &r_tilt, None, &rp) {
            Some(r) => {
                let (yaw, t) = map::room_from_slam(&r, &sample.pose);
                eprintln!(
                    "frame {}: kps {:?} -> ok, inliers {}",
                    frame.index, kps, r.inliers
                );
                yaws.push(yaw);
                ts.push(t);
                inliers.push(r.inliers as f64);
                used += 1;
            }
            None => {
                eprintln!("frame {}: kps {:?} -> no reloc", frame.index, kps);
            }
        }
    }
    if used == 0 {
        return Err(format!(
            "relocalization failed on every frame ({} frames, {} head samples)",
            frames.len(),
            ring.len()
        ));
    }
    let yaw = mean_yaw(&yaws);
    let tx = median(&mut ts.iter().map(|t| t[0]).collect::<Vec<_>>());
    let ty = median(&mut ts.iter().map(|t| t[1]).collect::<Vec<_>>());
    let tz = median(&mut ts.iter().map(|t| t[2]).collect::<Vec<_>>());
    let pose = geom::Pose {
        r: mat_of(qyaw(yaw)),
        t: [tx, ty, tz],
    };
    let pid = a.pid.or_else(|| ring_pid(&ring_path)).unwrap_or(0);
    let mean_inliers: f64 = inliers.iter().sum::<f64>() / inliers.len() as f64;
    if a.apply {
        if pid == 0 {
            return Err("no Monado pid: pass --pid or start Monado with PIMAX_ANCHOR=1".into());
        }
        let p = applycmd::write_offset(&pose, pid)?;
        println!(
            "live: {used}/{} frames, mean inliers {mean_inliers:.1}, yaw {:.2} deg, t [{tx:.3}, {ty:.3}, {tz:.3}] -> {}",
            frames.len(),
            yaw.to_degrees(),
            p.display()
        );
    } else {
        print!("{}", applycmd::offset_text(&pose, pid));
        println!(
            "live: {used}/{} frames, mean inliers {mean_inliers:.1}, yaw {:.2} deg, t [{tx:.3}, {ty:.3}, {tz:.3}]",
            frames.len(),
            yaw.to_degrees()
        );
    }
    Ok(())
}
