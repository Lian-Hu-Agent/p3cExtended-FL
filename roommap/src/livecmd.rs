//! `p3c-roommap live-apply`: relocalize from the live frame ring (`PIMAX_ROOMMAP_FRAMES=1`) and
//! the raw head-pose ring (`PIMAX_ANCHOR=1`), then write the offset for Monado.
//!
//! The rings are polled continuously for a few seconds, so the decision uses many frames instead
//! of one 8-slot snapshot. When the map directory has a `room-setup.toml` (from
//! `p3c-roommap setup capture`), the offset also puts the play-area centre on the floor with -Z
//! forward, and the play area is written to Monado's `pimax-stage-bounds` file.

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
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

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
    /// Seconds to keep collecting frames (default 6).
    pub seconds: f64,
    /// Consistent frames needed (default 3).
    pub min_frames: usize,
    /// Monado pid (default: the writer of the head ring).
    pub pid: Option<u32>,
}

/// One live relocalization: `room_from_slam` plus what the fix was made from.
pub struct LiveFix {
    /// Pure map alignment (no room setup, no floor shift).
    pub room_from_slam: Pose,
    /// Frames that matched the map.
    pub used: usize,
    /// Unique frames seen in the ring.
    pub total: usize,
    /// Frames that agreed with the final fix.
    pub consistent: usize,
    /// Mean PnP inliers over the consistent frames.
    pub mean_inliers: f64,
    /// Seconds spent collecting.
    pub seconds: f64,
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

fn yaw_diff(a: f64, b: f64) -> f64 {
    let d = (a - b).abs();
    d.min(std::f64::consts::TAU - d)
}

/// The consistent fix: mean yaw and median translation of the frames that agree within 10 deg
/// and 0.5 m, or `None` when fewer than `min_keep` agree.
fn consistent_fix(
    yaws: &[f64],
    ts: &[[f64; 3]],
    min_keep: usize,
) -> Option<(f64, [f64; 3], Vec<usize>)> {
    if yaws.len() < min_keep {
        return None;
    }
    // Pick the yaw cluster with the most frames that also agree in translation. A plain mean
    // would let one bad frame pull the centre and reject the good ones.
    let mut best: Option<(usize, Vec<usize>)> = None;
    for &yc in yaws {
        let near: Vec<usize> = (0..yaws.len())
            .filter(|&i| yaw_diff(yaws[i], yc).to_degrees() < 10.0)
            .collect();
        if near.len() < min_keep {
            continue;
        }
        let tx = median(&mut near.iter().map(|&i| ts[i][0]).collect::<Vec<_>>());
        let ty = median(&mut near.iter().map(|&i| ts[i][1]).collect::<Vec<_>>());
        let tz = median(&mut near.iter().map(|&i| ts[i][2]).collect::<Vec<_>>());
        let center = [tx, ty, tz];
        let keep: Vec<usize> = near
            .into_iter()
            .filter(|&i| geom::norm(geom::sub(ts[i], center)) < 0.5)
            .collect();
        if keep.len() >= min_keep && best.as_ref().is_none_or(|b| keep.len() > b.0) {
            best = Some((keep.len(), keep));
        }
    }
    let (_, keep) = best?;
    let yaw = mean_yaw(&keep.iter().map(|&i| yaws[i]).collect::<Vec<_>>());
    let tx = median(&mut keep.iter().map(|&i| ts[i][0]).collect::<Vec<_>>());
    let ty = median(&mut keep.iter().map(|&i| ts[i][1]).collect::<Vec<_>>());
    let tz = median(&mut keep.iter().map(|&i| ts[i][2]).collect::<Vec<_>>());
    Some((yaw, [tx, ty, tz], keep))
}

/// Relocalize against `map` from the current frame and head rings, polling them for up to
/// `seconds`. Stops early once `min_frames` consistent frames span at least 0.5 s.
pub fn relocalize_live(
    map: &RoomMap,
    rig: &Rig,
    frames_path: &Path,
    ring_path: &Path,
    seconds: f64,
    min_frames: usize,
) -> Result<LiveFix, String> {
    let op = OrbParams::default();
    let rp = RelocParams::default();
    let mut seen = HashSet::new();
    let mut yaws = Vec::new();
    let mut ts: Vec<[f64; 3]> = Vec::new();
    let mut times: Vec<i64> = Vec::new();
    let mut inliers = Vec::new();
    let mut total = 0usize;
    let mut used = 0usize;
    let t0 = Instant::now();
    let mut last_err = String::new();
    let mut ring: Vec<headring::Sample> = Vec::new();
    loop {
        match headring::load(ring_path) {
            Ok(r) if !r.is_empty() => ring = r,
            Ok(_) => last_err = format!("{}: no head samples", ring_path.display()),
            Err(e) => last_err = e,
        }
        match frames::load_shm(frames_path, rig.cams.len()) {
            Ok(frames) => {
                for frame in &frames {
                    if !seen.insert(frame.index) {
                        continue;
                    }
                    total += 1;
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
                            times.push(ft);
                            inliers.push(r.inliers as f64);
                            used += 1;
                        }
                        None => {
                            eprintln!("frame {}: kps {:?} -> no reloc", frame.index, kps);
                        }
                    }
                }
            }
            Err(e) => last_err = e,
        }
        if let Some((_, _, keep)) = consistent_fix(&yaws, &ts, min_frames) {
            let span = keep
                .iter()
                .map(|&i| times[i])
                .max()
                .unwrap_or(0)
                .saturating_sub(keep.iter().map(|&i| times[i]).min().unwrap_or(0));
            if span >= 500_000_000 {
                return finish(
                    yaws, ts, inliers, ring_path, ring, total, used, t0, min_frames,
                );
            }
        }
        if t0.elapsed().as_secs_f64() >= seconds {
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    if total == 0 {
        return Err(format!(
            "no frames captured in {:.1} s ({last_err})",
            seconds
        ));
    }
    finish(
        yaws, ts, inliers, ring_path, ring, total, used, t0, min_frames,
    )
}

#[allow(clippy::too_many_arguments)]
fn finish(
    yaws: Vec<f64>,
    ts: Vec<[f64; 3]>,
    inliers: Vec<f64>,
    ring_path: &Path,
    ring: Vec<headring::Sample>,
    total: usize,
    used: usize,
    t0: Instant,
    min_frames: usize,
) -> Result<LiveFix, String> {
    if used == 0 {
        return Err(format!(
            "relocalization failed on every frame ({total} frames in {:.1} s)",
            t0.elapsed().as_secs_f64()
        ));
    }
    let Some((yaw, t, keep)) = consistent_fix(&yaws, &ts, min_frames) else {
        return Err(format!(
            "only {} of {} relocalized frames agree (need {}; {total} frames seen)",
            consistent_count(&yaws, &ts, min_frames),
            used,
            min_frames
        ));
    };
    let mean_inliers =
        keep.iter().map(|&i| inliers[i]).sum::<f64>() / keep.len().max(1) as f64;
    Ok(LiveFix {
        room_from_slam: Pose {
            r: mat_of(qyaw(yaw)),
            t,
        },
        used,
        total,
        consistent: keep.len(),
        mean_inliers,
        seconds: t0.elapsed().as_secs_f64(),
        ring_path: ring_path.to_path_buf(),
        ring,
    })
}

/// Count the largest consistent subset (for the error message).
fn consistent_count(yaws: &[f64], ts: &[[f64; 3]], min_keep: usize) -> usize {
    consistent_fix(yaws, ts, min_keep)
        .map(|(_, _, k)| k.len())
        .unwrap_or(0)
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
    let fix = relocalize_live(
        &map,
        &rig,
        &frames_path,
        &ring_path,
        a.seconds,
        a.min_frames.max(3),
    )?;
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
            "live: {}/{} frames, {} consistent, mean inliers {:.1}, yaw {:.2} deg, t [{:.3}, {:.3}, {:.3}] -> {}",
            fix.used,
            fix.total,
            fix.consistent,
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
            "live: {}/{} frames, {} consistent, mean inliers {:.1}, yaw {:.2} deg, t [{:.3}, {:.3}, {:.3}]",
            fix.used,
            fix.total,
            fix.consistent,
            fix.mean_inliers,
            yaw.to_degrees(),
            final_pose.t[0],
            final_pose.t[1],
            final_pose.t[2]
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn consistent_fix_keeps_the_agreeing_frames() {
        let yaws = [0.10, 0.11, 0.09, 2.50, 0.12];
        let ts = [
            [1.0, 0.0, 2.0],
            [1.01, 0.0, 2.01],
            [0.99, 0.0, 1.99],
            [9.0, 1.0, 9.0],
            [1.02, 0.0, 2.02],
        ];
        let (yaw, t, keep) = consistent_fix(&yaws, &ts, 3).expect("three agree");
        assert_eq!(keep.len(), 4);
        assert!((yaw - 0.105).abs() < 0.02);
        assert!((t[0] - 1.01).abs() < 0.02 && (t[2] - 2.01).abs() < 0.02);
    }

    #[test]
    fn consistent_fix_needs_enough_frames() {
        let yaws = [0.10, 0.11];
        let ts = [[0.0, 0.0, 0.0], [0.01, 0.0, 0.01]];
        assert!(consistent_fix(&yaws, &ts, 3).is_none());
    }
}
