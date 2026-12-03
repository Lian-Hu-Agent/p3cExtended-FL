//! `p3c-roommap live-apply`: relocalize from the live frame ring (`PIMAX_ROOMMAP_FRAMES=1`) and
//! the raw head-pose ring (`PIMAX_ANCHOR=1`), then write the offset for Monado.
//!
//! When the map directory has a `room-setup.toml` (from `p3c-roommap setup capture`), the offset
//! also puts the play-area centre on the floor with -Z forward, and the play area is written to
//! Monado's `pimax-stage-bounds` file.

use crate::applycmd;
use crate::boundscmd;
use crate::calib;
use crate::frames;
use crate::geom::{self, Pose};
use crate::headring;
use crate::map::{self, RelocParams, RoomMap};
use crate::orb::{Image, OrbParams};
use crate::quat::{mat_of, qyaw, quat_of};
use crate::setup::{self, RoomSetup};
use crate::stereo::{self, Rig};
use std::path::{Path, PathBuf};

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

/// One live relocalization: `room_from_slam` plus what the fix was made from.
pub struct LiveFix {
    /// Pure map alignment (no room setup, no floor shift).
    pub room_from_slam: Pose,
    /// Frames that matched.
    pub used: usize,
    /// Frames read from the ring.
    pub total: usize,
    /// Mean PnP inliers over the used frames.
    pub mean_inliers: f64,
    /// Head ring path and samples, for a setup capture.
    pub ring_path: PathBuf,
    /// Sorted head samples.
    pub ring: Vec<headring::Sample>,
}

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

fn ring_pid(path: &Path) -> Option<u32> {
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

/// Relocalize against `map` from the current frame and head rings.
pub fn relocalize_live(
    map: &RoomMap,
    rig: &Rig,
    frames_path: &Path,
    ring_path: &Path,
) -> Result<LiveFix, String> {
    let frames = frames::load_shm(frames_path, rig.cams.len())?;
    let ring = headring::load(ring_path)?;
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
        match map.relocalize(&feats, rig, &r_tilt, None, &rp) {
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
    // Multi-frame consistency: a single lucky (or wrong) frame must not write an offset.
    let yaw0 = mean_yaw(&yaws);
    let tx0 = median(&mut ts.iter().map(|t| t[0]).collect::<Vec<_>>());
    let ty0 = median(&mut ts.iter().map(|t| t[1]).collect::<Vec<_>>());
    let tz0 = median(&mut ts.iter().map(|t| t[2]).collect::<Vec<_>>());
    let center = [tx0, ty0, tz0];
    let keep: Vec<usize> = (0..yaws.len())
        .filter(|&i| {
            let d = (yaws[i] - yaw0).abs();
            let dy = d.min(std::f64::consts::TAU - d);
            dy.to_degrees() < 10.0 && geom::norm(geom::sub(ts[i], center)) < 0.5
        })
        .collect();
    if keep.len() < 3 {
        return Err(format!(
            "only {} consistent frame(s) (of {}); need at least 3",
            keep.len(),
            used
        ));
    }
    let yaw = mean_yaw(&keep.iter().map(|&i| yaws[i]).collect::<Vec<_>>());
    let tx = median(&mut keep.iter().map(|&i| ts[i][0]).collect::<Vec<_>>());
    let ty = median(&mut keep.iter().map(|&i| ts[i][1]).collect::<Vec<_>>());
    let tz = median(&mut keep.iter().map(|&i| ts[i][2]).collect::<Vec<_>>());
    let mean_inliers = inliers.iter().sum::<f64>() / inliers.len() as f64;
    Ok(LiveFix {
        room_from_slam: Pose {
            r: mat_of(qyaw(yaw)),
            t: [tx, ty, tz],
        },
        used,
        total: frames.len(),
        mean_inliers,
        ring_path: ring_path.to_path_buf(),
        ring,
    })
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
    let fix = relocalize_live(&map, &rig, &frames_path, &ring_path)?;
    let setup = match RoomSetup::load(&a.map) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("room map: ignoring {e}");
            None
        }
    };
    let final_pose = setup::final_offset(
        &fix.room_from_slam,
        setup.as_ref().map(|s| s.floor_y),
        setup.as_ref(),
    );
    let yaw = crate::map::yaw_of_mat(&final_pose.r);
    let pid = a.pid.or_else(|| ring_pid(&ring_path)).unwrap_or(0);
    if let Some(s) = &setup {
        eprintln!("room map: {}", s.describe());
    }
    if a.apply {
        if pid == 0 {
            return Err("no Monado pid: pass --pid or start Monado with PIMAX_ANCHOR=1".into());
        }
        let p = applycmd::write_offset(&final_pose, pid)?;
        if let Some(s) = &setup {
            if s.play_area.iter().all(|v| *v >= 0.3) {
                if let Err(e) = boundscmd::run(&boundscmd::Args {
                    width: s.play_area[0],
                    depth: s.play_area[1],
                    pid: Some(pid),
                    file: None,
                }) {
                    eprintln!("room map: stage bounds not written: {e}");
                }
            }
        }
        println!(
            "live: {}/{} frames, mean inliers {:.1}, yaw {:.2} deg, t [{:.3}, {:.3}, {:.3}] -> {}",
            fix.used,
            fix.total,
            fix.mean_inliers,
            yaw.to_degrees(),
            final_pose.t[0],
            final_pose.t[1],
            final_pose.t[2],
            p.display()
        );
    } else {
        print!("{}", applycmd::offset_text(&final_pose, pid));
        println!(
            "live: {}/{} frames, mean inliers {:.1}, yaw {:.2} deg, t [{:.3}, {:.3}, {:.3}]",
            fix.used,
            fix.total,
            fix.mean_inliers,
            yaw.to_degrees(),
            final_pose.t[0],
            final_pose.t[1],
            final_pose.t[2]
        );
    }
    Ok(())
}
