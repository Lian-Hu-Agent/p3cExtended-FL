//! `p3c-roommap live-apply`: relocalize from fresh, stable, same-pid frame and head-ring
//! snapshots, then transactionally publish the offset and any configured stage bounds.

use crate::applycmd;
use crate::boundscmd;
use crate::calib;
use crate::frames;
use crate::geom::{self, Pose};
use crate::headring;
use crate::joint::{self, JointObs, JointParams, JointSolution};
use crate::map::{self, RelocParams, RoomMap};
use crate::orb::OrbParams;
use crate::pnp::{Corr, Pose4};
use crate::quat::{mat_of, quat_of, qyaw};
use crate::runtime;
use crate::setup::{self, RoomSetup};
use crate::stereo::{self, Rig};
use std::collections::{BTreeMap, HashSet};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// Live arguments.
pub struct Args {
    pub map: PathBuf,
    pub calib: PathBuf,
    pub frames: Option<PathBuf>,
    pub ring: Option<PathBuf>,
    pub apply: bool,
    pub seconds: f64,
    pub min_frames: usize,
    pub pid: Option<u32>,
    /// Enable drift-refresh mode when either minimum is set. Below both minimums no file is written.
    pub min_correction_cm: Option<f64>,
    pub min_correction_deg: Option<f64>,
    /// Reject implausibly large corrections instead of applying a bad map match.
    pub max_correction_cm: f64,
    pub max_correction_deg: f64,
}

#[derive(Clone, Copy, Debug)]
struct DriftThresholds {
    min_cm: f64,
    min_deg: f64,
    max_cm: f64,
    max_deg: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum DriftDecision {
    Apply { cm: f64, deg: f64 },
    Skip { cm: f64, deg: f64 },
    Reject { cm: f64, deg: f64 },
}

/// Position difference at the current head and yaw difference between two candidate offsets.
fn drift_metrics(candidate: &Pose, current: &Pose, raw_head: &Pose) -> (f64, f64) {
    let old_world = current.compose(raw_head);
    let new_world = candidate.compose(raw_head);
    let cm = geom::norm(geom::sub(new_world.t, old_world.t)) * 100.0;
    let delta_r = geom::mat_mul(&candidate.r, &geom::transpose(&current.r));
    let mut deg = map::yaw_of_mat(&delta_r).to_degrees().abs();
    if deg > 180.0 {
        deg = 360.0 - deg;
    }
    (cm, deg)
}

fn drift_decision(
    candidate: &Pose,
    current: &Pose,
    raw_head: &Pose,
    threshold: &DriftThresholds,
) -> DriftDecision {
    let (cm, deg) = drift_metrics(candidate, current, raw_head);
    if cm > threshold.max_cm || deg > threshold.max_deg {
        return DriftDecision::Reject { cm, deg };
    }
    if cm < threshold.min_cm && deg < threshold.min_deg {
        return DriftDecision::Skip { cm, deg };
    }
    DriftDecision::Apply { cm, deg }
}

/// One live relocalization: `room_from_slam` plus what the fix was made from.
#[derive(Debug)]
pub struct LiveFix {
    pub room_from_slam: Pose,
    pub used: usize,
    pub total: usize,
    pub consistent: usize,
    pub mean_inliers: f64,
    pub seconds: f64,
    pub ring_path: PathBuf,
    pub ring: Vec<headring::Sample>,
    /// Same Monado generation in both rings, including the final snapshot used by the fix.
    pub pid: u32,
    pub head_sequence: u32,
    pub frame_sequence: u32,
    /// Joint-fit precision verdict in drift mode; `None` for the legacy startup path.
    pub drift: Option<DriftQuality>,
}

/// A relocalized frame kept for the one joint `room_from_slam` fit.
#[derive(Debug)]
struct PrecisionFrame {
    ts_ns: i64,
    slam_from_body: Pose,
    seed_yaw: f64,
    seed_t: [f64; 3],
    corrs: Vec<Corr>,
}

/// Quality of the joint drift estimate and whether it may drive an automatic correction.
#[derive(Clone, Debug)]
pub struct DriftQuality {
    pub solution: JointSolution,
    pub frames: usize,
    pub half_pos_diff_cm: f64,
    pub half_yaw_diff_deg: f64,
    pub halves_ok: bool,
    pub reason: String,
}

impl DriftQuality {
    pub fn ok(&self) -> bool {
        self.reason.is_empty() && self.halves_ok && self.solution.passes_precision_budget()
    }

    fn describe(&self) -> String {
        format!(
            "joint {:.0} inliers from {} frames, rms {:.3} deg, 95% pos {:.2} cm / yaw {:.3} deg, half diff {:.2} cm / {:.3} deg{}",
            self.solution.inliers,
            self.frames,
            self.solution.rms_deg,
            self.solution.pos_95_m() * 100.0,
            self.solution.yaw_95_deg(),
            self.half_pos_diff_cm,
            self.half_yaw_diff_deg,
            if self.reason.is_empty() { String::new() } else { format!("; {}", self.reason) }
        )
    }
}

/// Real-headset repeatability and motion validation has not been recorded yet.  Keep automatic
/// writes behind an explicit acknowledgement so a locally precise fit cannot silently become a
/// production world correction before that acceptance exists.
fn drift_precision_acknowledged() -> bool {
    std::env::var("PIMAX_ROOMMAP_DRIFT_PRECISION_ACK")
        .map(|v| v == "1")
        .unwrap_or(false)
}

fn runtime_dir() -> Result<PathBuf, String> {
    runtime::dir()
}

fn mean_yaw(v: &[f64]) -> f64 {
    let s: f64 = v.iter().map(|y| y.sin()).sum();
    let c: f64 = v.iter().map(|y| y.cos()).sum();
    s.atan2(c)
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn yaw_diff(a: f64, b: f64) -> f64 {
    let d = (a - b).abs().rem_euclid(std::f64::consts::TAU);
    d.min(std::f64::consts::TAU - d)
}

/// The consistent fix: mean yaw and median translation of the frames that agree within 10 deg
/// and 0.5 m, or `None` when fewer than `min_keep` agree.
fn consistent_fix(
    yaws: &[f64],
    ts: &[[f64; 3]],
    min_keep: usize,
) -> Option<(f64, [f64; 3], Vec<usize>)> {
    if yaws.len() != ts.len()
        || yaws.len() < min_keep
        || min_keep == 0
        || !yaws.iter().all(|v| v.is_finite())
        || !ts.iter().flatten().all(|v| v.is_finite())
    {
        return None;
    }
    let mut best: Option<(usize, Vec<usize>)> = None;
    let mut tied = false;
    for &yc in yaws {
        let near: Vec<usize> = (0..yaws.len())
            .filter(|&i| yaw_diff(yaws[i], yc).to_degrees() < 10.0)
            .collect();
        if near.len() < min_keep {
            continue;
        }
        // Do not let a median of the whole yaw-near set choose one side of an equal spatial split.
        for &center_index in &near {
            let keep: Vec<usize> = near
                .iter()
                .copied()
                .filter(|&i| geom::norm(geom::sub(ts[i], ts[center_index])) < 0.5)
                .collect();
            if keep.len() < min_keep {
                continue;
            }
            match best.as_ref() {
                None => {
                    best = Some((keep.len(), keep));
                    tied = false;
                }
                Some((best_len, current)) if keep.len() > *best_len => {
                    best = Some((keep.len(), keep));
                    tied = false;
                }
                Some((best_len, current)) if keep.len() == *best_len && keep != *current => {
                    tied = true;
                }
                _ => {}
            }
        }
    }
    if tied {
        return None;
    }
    let (_, keep) = best?;
    let yaw = mean_yaw(&keep.iter().map(|&i| yaws[i]).collect::<Vec<_>>());
    let tx = median(&mut keep.iter().map(|&i| ts[i][0]).collect::<Vec<_>>());
    let ty = median(&mut keep.iter().map(|&i| ts[i][1]).collect::<Vec<_>>());
    let tz = median(&mut keep.iter().map(|&i| ts[i][2]).collect::<Vec<_>>());
    Some((yaw, [tx, ty, tz], keep))
}

#[derive(Clone, Copy)]
struct Baseline {
    pid: u32,
    max_frame: u64,
}

const MAX_PRECISION_FRAMES: usize = 10;

fn joint_observations(frames: &[&PrecisionFrame], bfc: &[Pose]) -> Vec<JointObs> {
    let mut obs = Vec::new();
    for (frame_id, f) in frames.iter().enumerate() {
        for c in &f.corrs {
            let Some(body_from_cam) = bfc.get(c.cam) else {
                continue;
            };
            obs.push(JointObs {
                cam_pose_slam: f.slam_from_body.compose(body_from_cam),
                bearing: c.bearing,
                point: c.point,
                frame: frame_id,
            });
        }
    }
    obs
}

/// Fit one transform to a set of frames from every per-frame seed and keep the lowest robust cost.
fn solve_joint_frames(
    frames: &[&PrecisionFrame],
    bfc: &[Pose],
    extra_seeds: &[Pose4],
) -> Option<JointSolution> {
    let obs = joint_observations(frames, bfc);
    if obs.is_empty() {
        return None;
    }
    let params = JointParams::default();
    let mut seeds: Vec<Pose4> = frames
        .iter()
        .map(|f| Pose4 {
            yaw: f.seed_yaw,
            t: f.seed_t,
        })
        .chain(extra_seeds.iter().copied())
        .collect();
    // Identical seeds would only repeat the same solve.
    seeds.sort_by(|a, b| a.yaw.total_cmp(&b.yaw).then(a.t[0].total_cmp(&b.t[0])));
    seeds.dedup_by(|a, b| yaw_diff(a.yaw, b.yaw) < 1e-9 && geom::norm(geom::sub(a.t, b.t)) < 1e-7);
    let mut best: Option<JointSolution> = None;
    for seed in seeds {
        let Some(sol) = joint::solve(&obs, &seed, &params) else {
            continue;
        };
        if sol.inliers < params.min_inliers.max(4) {
            continue;
        }
        if best.as_ref().is_none_or(|b| sol.cost < b.cost) {
            best = Some(sol);
        }
    }
    best
}

/// Fit a full window, drop frames with little support, then fit each time half independently.
fn assess_joint_drift(
    all_frames: &[PrecisionFrame],
    bfc: &[Pose],
) -> Result<(JointSolution, DriftQuality), String> {
    let mut ordered: Vec<&PrecisionFrame> = all_frames.iter().collect();
    ordered.sort_by_key(|f| f.ts_ns);
    let mut frames: Vec<&PrecisionFrame> = if ordered.len() > MAX_PRECISION_FRAMES {
        let last = ordered.len() - 1;
        let mut picked = Vec::with_capacity(MAX_PRECISION_FRAMES);
        for k in 0..MAX_PRECISION_FRAMES {
            let idx = k * last / (MAX_PRECISION_FRAMES - 1);
            picked.push(ordered[idx]);
        }
        picked
    } else {
        ordered
    };
    if frames.len() < 2 {
        return Err("not enough relocalized frames for a joint estimate".into());
    }
    let mut sol = solve_joint_frames(&frames, bfc, &[])
        .ok_or_else(|| "joint room registration failed on the full capture window".to_string())?;

    // Remove frames that disagree with the common transform, then fit again.
    let obs = joint_observations(&frames, bfc);
    let mut keep = Vec::new();
    for (fid, f) in frames.iter().enumerate() {
        let total = obs.iter().filter(|o| o.frame == fid).count();
        let good = obs
            .iter()
            .enumerate()
            .filter(|(i, o)| o.frame == fid && sol.inlier[*i])
            .count();
        if good >= 3 && good * 2 >= total {
            keep.push(*f);
        }
    }
    if keep.len() < frames.len() && keep.len() >= 2 {
        if let Some(retry) = solve_joint_frames(&keep, bfc, &[sol.pose]) {
            frames = keep;
            sol = retry;
        }
    }

    let mut reason = String::new();
    let kept_span = frames
        .iter()
        .map(|f| f.ts_ns)
        .max()
        .unwrap_or(0)
        .saturating_sub(frames.iter().map(|f| f.ts_ns).min().unwrap_or(0));
    if kept_span < 500_000_000 {
        reason = format!(
            "supported frames span only {:.3} s; need at least 0.500 s",
            kept_span as f64 / 1e9
        );
    }
    if !sol.passes_precision_budget() {
        if reason.is_empty() {
            reason = format!(
                "full-window 95% uncertainty {:.2} cm / {:.3} deg exceeds 1.00 cm / 0.150 deg",
                sol.pos_95_m() * 100.0,
                sol.yaw_95_deg()
            );
        }
    }
    let mid = frames.len() / 2;
    let mut half_pos_diff_cm = f64::NAN;
    let mut half_yaw_diff_deg = f64::NAN;
    let mut halves_ok = false;
    if mid >= 1 && frames.len() - mid >= 1 {
        let a = solve_joint_frames(&frames[..mid], bfc, &[sol.pose]);
        let b = solve_joint_frames(&frames[mid..], bfc, &[sol.pose]);
        if let (Some(a), Some(b)) = (a, b) {
            let dt = geom::norm(geom::sub(a.pose.t, b.pose.t));
            let dy = yaw_diff(a.pose.yaw, b.pose.yaw);
            half_pos_diff_cm = dt * 100.0;
            half_yaw_diff_deg = dy.to_degrees();
            let pos_tol = 0.5 * (a.pos_95_m() + b.pos_95_m());
            let yaw_tol = 0.5 * (a.yaw_95_deg() + b.yaw_95_deg());
            halves_ok = dt <= pos_tol.max(1e-9)
                && dy.to_degrees() <= yaw_tol.max(1e-9)
                && dt <= 0.01
                && dy.to_degrees() <= 0.15;
            if !halves_ok && reason.is_empty() {
                reason = format!(
                    "window halves disagree by {:.2} cm / {:.3} deg (allowed {:.2} cm / {:.3} deg)",
                    half_pos_diff_cm,
                    half_yaw_diff_deg,
                    pos_tol * 100.0,
                    yaw_tol
                );
            }
        } else if reason.is_empty() {
            reason = "a window half could not be fitted independently".into();
        }
    } else if reason.is_empty() {
        reason = "the capture window is too short for a split-half check".into();
    }
    let frames_n = frames.len();
    let quality = DriftQuality {
        solution: sol.clone(),
        frames: frames_n,
        half_pos_diff_cm,
        half_yaw_diff_deg,
        halves_ok,
        reason,
    };
    Ok((sol, quality))
}

/// Relocalize against `map`, using only frames and head samples newer than an initial snapshot.
pub fn relocalize_live(
    map: &RoomMap,
    rig: &Rig,
    frames_path: &Path,
    ring_path: &Path,
    seconds: f64,
    min_frames: usize,
) -> Result<LiveFix, String> {
    relocalize_live_for_pid(map, rig, frames_path, ring_path, seconds, min_frames, None)
}

/// Variant which additionally pins collection to an explicitly requested Monado pid.
pub fn relocalize_live_for_pid(
    map: &RoomMap,
    rig: &Rig,
    frames_path: &Path,
    ring_path: &Path,
    seconds: f64,
    min_frames: usize,
    target_pid: Option<u32>,
) -> Result<LiveFix, String> {
    relocalize_live_for_pid_mode(
        map,
        rig,
        frames_path,
        ring_path,
        seconds,
        min_frames,
        target_pid,
        false,
    )
}

/// Collection and estimation mode used by periodic drift correction.
///
/// In accuracy mode the whole requested capture window is collected and the result comes from the
/// joint fit with split-half validation, not from averaging independent per-frame poses.
pub fn relocalize_live_for_pid_mode(
    map: &RoomMap,
    rig: &Rig,
    frames_path: &Path,
    ring_path: &Path,
    seconds: f64,
    min_frames: usize,
    target_pid: Option<u32>,
    accuracy: bool,
) -> Result<LiveFix, String> {
    if !seconds.is_finite() || !(0.0..=3600.0).contains(&seconds) {
        return Err("live capture seconds must be finite and in 0..=3600".into());
    }
    if min_frames == 0 || target_pid == Some(0) {
        return Err("min_frames and pid must be non-zero".into());
    }
    map.validate_rig(rig)?;
    let op = OrbParams::default();
    let rp = RelocParams::default();
    let mut pending = BTreeMap::<u64, frames::Frame>::new();
    let mut completed = HashSet::<u64>::new();
    let mut baseline: Option<Baseline> = None;
    let mut previous: Option<(u32, i64, u32)> = None; // head seq, head timestamp, frame seq
    let mut yaws = Vec::new();
    let mut ts: Vec<[f64; 3]> = Vec::new();
    let mut times: Vec<i64> = Vec::new();
    let mut inliers = Vec::new();
    let mut precision_frames: Vec<PrecisionFrame> = Vec::new();
    let mut total = 0usize;
    let mut used = 0usize;
    let t0 = Instant::now();
    let mut last_err = String::new();

    loop {
        // Never retain the previous iteration's samples after a failed read.
        let head = match headring::load_snapshot(ring_path) {
            Ok(s) => s,
            Err(e) => {
                last_err = e;
                if t0.elapsed().as_secs_f64() >= seconds {
                    break;
                }
                std::thread::sleep(Duration::from_millis(50));
                continue;
            }
        };
        let frame_snapshot = match frames::load_shm_snapshot(frames_path, rig.cams.len()) {
            Ok(s) => s,
            Err(e) => {
                last_err = e;
                if t0.elapsed().as_secs_f64() >= seconds {
                    break;
                }
                std::thread::sleep(Duration::from_millis(50));
                continue;
            }
        };
        if head.pid != frame_snapshot.pid {
            last_err = format!("frame pid {} != head pid {}", frame_snapshot.pid, head.pid);
            if baseline.is_some() {
                return Err(format!("live Monado generation changed: {last_err}"));
            }
        } else if target_pid.is_some_and(|pid| pid != head.pid) {
            return Err(format!(
                "live rings belong to pid {}, not requested pid {}",
                head.pid,
                target_pid.unwrap()
            ));
        } else {
            let pid = head.pid;
            let max_frame = frame_snapshot
                .frames
                .iter()
                .map(|f| f.index)
                .max()
                .unwrap_or(0);
            let max_head_ts = head.samples.last().map(|s| s.ts_ns).unwrap_or(0);
            let base = match baseline {
                Some(b) => {
                    if b.pid != pid {
                        return Err(format!(
                            "Monado restarted during capture (pid {} -> {pid}); discarding fix",
                            b.pid
                        ));
                    }
                    b
                }
                None => {
                    baseline = Some(Baseline { pid, max_frame });
                    previous = Some((head.sequence, max_head_ts, frame_snapshot.sequence));
                    if t0.elapsed().as_secs_f64() >= seconds {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(20));
                    continue;
                }
            };

            let (previous_head_seq, previous_head_ts, previous_frame_seq) =
                previous.expect("baseline initializes sequence cursors");
            let head_advanced =
                head.sequence != previous_head_seq && max_head_ts > previous_head_ts;
            let frames_advanced = frame_snapshot.sequence != previous_frame_seq;
            if frames_advanced {
                let current: HashSet<u64> = frame_snapshot.frames.iter().map(|f| f.index).collect();
                let evicted: Vec<u64> = pending
                    .keys()
                    .filter(|index| !current.contains(*index))
                    .copied()
                    .collect();
                for index in evicted {
                    pending.remove(&index);
                    completed.remove(&index);
                }
                for frame in &frame_snapshot.frames {
                    if frame.index <= base.max_frame
                        || completed.contains(&frame.index)
                        || pending.contains_key(&frame.index)
                    {
                        continue;
                    }
                    total += 1;
                    pending.insert(frame.index, frame.clone());
                }
                previous = Some((previous_head_seq, previous_head_ts, frame_snapshot.sequence));
            }
            // Frames which arrived before their head sample stay pending and are retried whenever
            // the head writer advances.  A stalled head writer never consumes new camera frames.
            if head_advanced {
                previous = Some((head.sequence, max_head_ts, frame_snapshot.sequence));
                let indices: Vec<u64> = pending.keys().copied().collect();
                for index in indices {
                    let frame = pending.get(&index).expect("pending key");
                    let Some(ft) = frame.ts_ns else {
                        completed.insert(index);
                        pending.remove(&index);
                        continue;
                    };
                    // The frame carries the raw SLAM head pose at its own exposure time. Never
                    // substitute an asynchronous head-ring sample, which would turn motion into drift.
                    let Some(slam_body) = frame.slam_pose else {
                        eprintln!("frame {index}: no valid exposure-time SLAM pose; skipped");
                        completed.insert(index);
                        pending.remove(&index);
                        continue;
                    };
                    let imgs = match calib::frame_images(rig, &frame.images) {
                        Ok(v) => v,
                        Err(e) => return Err(format!("frame {index}: {e}")),
                    };
                    let feats: Vec<_> = rig
                        .cams
                        .iter()
                        .zip(&imgs)
                        .map(|(c, im)| stereo::features(im, c, &op))
                        .collect();
                    let kps: Vec<usize> = feats.iter().map(|f| f.kps.len()).collect();
                    let r_tilt = map::tilt_of(quat_of(&slam_body.r));
                    let result = map.relocalize_with_corrs(&feats, rig, &r_tilt, None, &rp);
                    match result {
                        Some((r, corrs)) => {
                            let (yaw, t) = map::room_from_slam(&r, &slam_body);
                            eprintln!(
                                "frame {}: kps {:?} -> ok, inliers {}",
                                frame.index, kps, r.inliers
                            );
                            if yaw.is_finite() && t.iter().all(|v| v.is_finite()) {
                                yaws.push(yaw);
                                ts.push(t);
                                times.push(ft);
                                inliers.push(r.inliers as f64);
                                if accuracy {
                                    precision_frames.push(PrecisionFrame {
                                        ts_ns: ft,
                                        slam_from_body: slam_body,
                                        seed_yaw: yaw,
                                        seed_t: t,
                                        corrs,
                                    });
                                }
                                used += 1;
                            }
                        }
                        None => eprintln!("frame {}: kps {:?} -> no reloc", frame.index, kps),
                    }
                    // PnP/image processing was completed.  Only lack of a valid head match retries.
                    completed.insert(index);
                    pending.remove(&index);
                }

                if !accuracy {
                    if let Some((_, _, keep)) = consistent_fix(&yaws, &ts, min_frames) {
                        let span = keep
                            .iter()
                            .map(|&i| times[i])
                            .max()
                            .unwrap_or(0)
                            .saturating_sub(keep.iter().map(|&i| times[i]).min().unwrap_or(0));
                        if span >= 500_000_000 {
                            return finish(
                                yaws,
                                ts,
                                times,
                                inliers,
                                ring_path,
                                head,
                                frame_snapshot.sequence,
                                total,
                                used,
                                t0,
                                min_frames,
                            );
                        }
                    }
                }
            }
        }
        if t0.elapsed().as_secs_f64() >= seconds {
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    if total == 0 {
        return Err(format!(
            "no fresh same-pid frames captured in {seconds:.1} s ({last_err})"
        ));
    }
    // Use one final stable snapshot; a read failure must not fall back to older samples.
    let head = headring::load_snapshot(ring_path)?;
    let fs = frames::load_shm_snapshot(frames_path, rig.cams.len())?;
    let base = baseline.ok_or("no same-pid live baseline was captured")?;
    if head.pid != base.pid || fs.pid != base.pid {
        return Err("Monado pid changed before the fix was finalized".into());
    }
    if accuracy {
        let bfc = rig.body_from_cams();
        finish_accurate(
            precision_frames,
            &bfc,
            ring_path,
            head,
            fs.sequence,
            total,
            used,
            t0,
            min_frames,
        )
    } else {
        finish(
            yaws,
            ts,
            times,
            inliers,
            ring_path,
            head,
            fs.sequence,
            total,
            used,
            t0,
            min_frames,
        )
    }
}

#[allow(clippy::too_many_arguments)]
fn finish_accurate(
    frames: Vec<PrecisionFrame>,
    bfc: &[Pose],
    ring_path: &Path,
    head: headring::Snapshot,
    frame_sequence: u32,
    total: usize,
    used: usize,
    t0: Instant,
    min_frames: usize,
) -> Result<LiveFix, String> {
    if used == 0 {
        return Err(format!(
            "relocalization failed on every frame ({total} fresh frames in {:.1} s)",
            t0.elapsed().as_secs_f64()
        ));
    }
    if frames.len() < min_frames.max(2) {
        return Err(format!(
            "only {} frames relocalized; need at least {} for a joint drift estimate",
            frames.len(),
            min_frames.max(2)
        ));
    }
    let min_ts = frames.iter().map(|f| f.ts_ns).min().unwrap_or(0);
    let max_ts = frames.iter().map(|f| f.ts_ns).max().unwrap_or(0);
    if max_ts.saturating_sub(min_ts) < 500_000_000 {
        return Err(format!(
            "relocalized frames span only {:.3} s; need at least 0.500 s",
            max_ts.saturating_sub(min_ts) as f64 / 1e9
        ));
    }
    let (solution, quality) = assess_joint_drift(&frames, bfc)?;
    let pose = Pose {
        r: mat_of(qyaw(solution.pose.yaw)),
        t: solution.pose.t,
    };
    applycmd::validate_pose(&pose)?;
    Ok(LiveFix {
        room_from_slam: pose,
        used,
        total,
        consistent: quality.frames,
        mean_inliers: quality.solution.inliers as f64,
        seconds: t0.elapsed().as_secs_f64(),
        ring_path: ring_path.to_path_buf(),
        ring: head.samples,
        pid: head.pid,
        head_sequence: head.sequence,
        frame_sequence,
        drift: Some(quality),
    })
}

#[allow(clippy::too_many_arguments)]
fn finish(
    yaws: Vec<f64>,
    ts: Vec<[f64; 3]>,
    times: Vec<i64>,
    inliers: Vec<f64>,
    ring_path: &Path,
    head: headring::Snapshot,
    frame_sequence: u32,
    total: usize,
    used: usize,
    t0: Instant,
    min_frames: usize,
) -> Result<LiveFix, String> {
    if used == 0 {
        return Err(format!(
            "relocalization failed on every frame ({total} fresh frames in {:.1} s)",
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
    if times.len() != yaws.len() {
        return Err("internal live timestamp/result length mismatch".into());
    }
    let span = keep
        .iter()
        .map(|&i| times[i])
        .max()
        .unwrap_or(0)
        .saturating_sub(keep.iter().map(|&i| times[i]).min().unwrap_or(0));
    if span < 500_000_000 {
        return Err(format!(
            "consistent live frames span only {:.3} s; need at least 0.500 s",
            span as f64 / 1e9
        ));
    }
    let pose = Pose {
        r: mat_of(qyaw(yaw)),
        t,
    };
    applycmd::validate_pose(&pose)?;
    let mean_inliers = keep.iter().map(|&i| inliers[i]).sum::<f64>() / keep.len().max(1) as f64;
    Ok(LiveFix {
        room_from_slam: pose,
        used,
        total,
        consistent: keep.len(),
        mean_inliers,
        seconds: t0.elapsed().as_secs_f64(),
        ring_path: ring_path.to_path_buf(),
        ring: head.samples,
        pid: head.pid,
        head_sequence: head.sequence,
        frame_sequence,
        drift: None,
    })
}

fn consistent_count(yaws: &[f64], ts: &[[f64; 3]], min_keep: usize) -> usize {
    consistent_fix(yaws, ts, min_keep)
        .map(|(_, _, k)| k.len())
        .unwrap_or(0)
}

/// Run live relocalization.
pub fn run(a: &Args) -> Result<(), String> {
    if a.pid == Some(0) {
        return Err("pid must be non-zero".into());
    }
    let rig = calib::load(&a.calib)?;
    let map = RoomMap::load(&a.map)?;
    map.validate_rig(&rig)?;
    let frames_path = match &a.frames {
        Some(p) => p.clone(),
        None => runtime_dir()?.join("p3c-cam.frames"),
    };
    let ring_path = match &a.ring {
        Some(p) => p.clone(),
        None => runtime_dir()?.join("pimax-anchor.head"),
    };
    let drift_mode = a.min_correction_cm.is_some() || a.min_correction_deg.is_some();
    let fix = relocalize_live_for_pid_mode(
        &map,
        &rig,
        &frames_path,
        &ring_path,
        a.seconds,
        a.min_frames.max(3),
        a.pid,
        drift_mode,
    )?;
    // A present but malformed setup is fatal, never equivalent to no setup.
    let setup = RoomSetup::load(&a.map)?;
    if let Some(s) = &setup {
        s.validate()?;
    }
    let final_pose = setup::final_offset(
        &fix.room_from_slam,
        setup.as_ref().map(|s| s.floor_y),
        setup.as_ref(),
    );
    applycmd::validate_pose(&final_pose)?;
    let yaw = map::yaw_of_mat(&final_pose.r);
    let pid = a.pid.unwrap_or(fix.pid);
    if pid == 0 || pid != fix.pid {
        return Err("Monado pid changed or was not captured".into());
    }
    if let Some(s) = &setup {
        eprintln!("room map: {}", s.describe());
    }
    if a.apply {
        let head = headring::load_snapshot(&ring_path)?;
        let frame_snapshot = frames::load_shm_snapshot(&frames_path, rig.cams.len())?;
        if head.pid != pid || frame_snapshot.pid != pid {
            return Err("Monado generation changed before commit; nothing was written".into());
        }
        let offset_path = applycmd::offset_path()?;
        let thresholds = DriftThresholds {
            min_cm: a.min_correction_cm.unwrap_or(0.0),
            min_deg: a.min_correction_deg.unwrap_or(0.0),
            max_cm: a.max_correction_cm,
            max_deg: a.max_correction_deg,
        };
        let mut smooth = false;
        let mut applied_drift = None;
        if drift_mode {
            let Some(quality) = fix.drift.as_ref() else {
                return Err(
                    "internal error: drift mode produced no joint precision estimate".into(),
                );
            };
            println!("live: recognition quality: {}", quality.describe());
            if !quality.ok() {
                println!("live: drift skip: recognition precision insufficient, nothing written");
                return Ok(());
            }
            if !map.trusted_for_drift() {
                println!(
                    "live: drift skip: map was not built with verified multi-view landmarks ({} multi-view landmarks, verified {}); rebuild the room map before enabling automatic correction, nothing written",
                    map.precision.multi_view_landmarks,
                    map.precision.verified
                );
                return Ok(());
            }
            if !drift_precision_acknowledged() {
                println!(
                    "live: drift skip: automatic writes await real-headset precision validation; set PIMAX_ROOMMAP_DRIFT_PRECISION_ACK=1 only for an acceptance run, nothing written"
                );
                return Ok(());
            }
            if let Some(current) = applycmd::read_offset_text(&offset_path, pid) {
                let raw_head = head
                    .samples
                    .iter()
                    .rev()
                    .find(|sample| sample.valid)
                    .map(|sample| sample.pose)
                    .ok_or_else(|| "no valid raw head sample for drift comparison".to_string())?;
                match drift_decision(&final_pose, &current.pose, &raw_head, &thresholds) {
                    DriftDecision::Skip { cm, deg } => {
                        println!(
                            "live: drift skip {cm:.2} cm / {deg:.2} deg below threshold ({:.2} cm / {:.2} deg), nothing written",
                            thresholds.min_cm, thresholds.min_deg
                        );
                        return Ok(());
                    }
                    DriftDecision::Reject { cm, deg } => {
                        return Err(format!(
                            "live: drift correction {cm:.2} cm / {deg:.2} deg exceeds safe maximum ({:.2} cm / {:.2} deg); refusing",
                            thresholds.max_cm, thresholds.max_deg
                        ));
                    }
                    DriftDecision::Apply { cm, deg } => {
                        // A correction must be larger than its own measured uncertainty, not
                        // merely larger than the fixed deadband.
                        let fit = &quality.solution;
                        if cm < 2.0 * fit.pos_95_m() * 100.0 && deg < 2.0 * fit.yaw_95_deg() {
                            println!(
                                "live: drift skip {cm:.2} cm / {deg:.2} deg: not distinguishable from measurement error, nothing written"
                            );
                            return Ok(());
                        }
                        smooth = true;
                        applied_drift = Some((cm, deg));
                    }
                }
            }
        }
        let offset = applycmd::offset_text_smooth(&final_pose, pid, smooth).into_bytes();
        if let Some(s) = &setup {
            let bounds_path = boundscmd::output_path(None)?;
            let bounds = boundscmd::bounds_text(s.play_area[0], s.play_area[1], pid)?.into_bytes();
            runtime::atomic_commit(&[(offset_path.clone(), offset), (bounds_path, bounds)])?;
        } else {
            runtime::atomic_write(&offset_path, offset)?;
        }
        if let Some((cm, deg)) = applied_drift {
            println!(
                "live: drift correction {cm:.2} cm / {deg:.2} deg (smooth), {}/{} frames, {} consistent, mean inliers {:.1} -> {}",
                fix.used,
                fix.total,
                fix.consistent,
                fix.mean_inliers,
                offset_path.display()
            );
        } else {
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
                offset_path.display()
            );
        }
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
    fn consistent_fix_rejects_equal_translation_clusters() {
        let yaws = [0.1; 6];
        let ts = [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
        ];
        assert!(consistent_fix(&yaws, &ts, 3).is_none());
    }

    #[test]
    fn consistent_fix_needs_enough_frames_and_finite_values() {
        let yaws = [0.10, 0.11];
        let ts = [[0.0, 0.0, 0.0], [0.01, 0.0, 0.01]];
        assert!(consistent_fix(&yaws, &ts, 3).is_none());
        assert!(consistent_fix(&[f64::NAN, 0.0], &ts, 1).is_none());
    }

    #[test]
    fn finish_rejects_short_consistent_burst_even_on_timeout_path() {
        let head = headring::Snapshot {
            pid: 1,
            sequence: 2,
            samples: Vec::new(),
        };
        let result = finish(
            vec![0.1; 3],
            vec![[0.0; 3]; 3],
            vec![0, 100_000_000, 200_000_000],
            vec![20.0; 3],
            Path::new("head"),
            head.clone(),
            2,
            3,
            3,
            Instant::now(),
            3,
        );
        assert!(result.unwrap_err().contains("span"));
        let accepted = finish(
            vec![0.1; 3],
            vec![[0.0; 3]; 3],
            vec![0, 250_000_000, 500_000_000],
            vec![20.0; 3],
            Path::new("head"),
            head,
            2,
            3,
            3,
            Instant::now(),
            3,
        );
        assert!(accepted.is_ok());
    }

    #[test]
    fn non_finite_duration_is_rejected_before_loop() {
        let map = RoomMap::default();
        let rig = calib::parse(&format!(
            "{{\"cams\":[{}]}}",
            r#"{"id":0,"width":8,"height":8,"fx":4.0,"fy":4.0,"cx":4.0,"cy":4.0,"k":[0,0,0,0],"body_from_cam":{"t":[0,0,0],"q":[0,0,0,1]}}"#
        ))
        .unwrap();
        assert!(relocalize_live(&map, &rig, Path::new("x"), Path::new("y"), f64::NAN, 3).is_err());
        assert!(
            relocalize_live(&map, &rig, Path::new("x"), Path::new("y"), f64::INFINITY, 3).is_err()
        );
    }

    fn drift_pose(x: f64, yaw_deg: f64) -> Pose {
        Pose {
            r: mat_of(qyaw(yaw_deg.to_radians())),
            t: [x, 0.0, 0.0],
        }
    }

    #[test]
    fn drift_metrics_are_measured_at_the_current_head() {
        let raw_head = Pose {
            r: geom::IDENTITY,
            t: [2.0, 0.0, 0.0],
        };
        let current = drift_pose(0.0, 0.0);
        let translated = drift_pose(0.05, 0.0);
        let (cm, deg) = drift_metrics(&translated, &current, &raw_head);
        assert!((cm - 5.0).abs() < 1e-6);
        assert!(deg.abs() < 1e-6);

        // A one-degree yaw of the world moves a head 2 m from the origin by about 3.49 cm.
        let yawed = drift_pose(0.0, 0.0);
        let mut rotated = yawed;
        rotated.r = mat_of(qyaw(1.0f64.to_radians()));
        let (cm, deg) = drift_metrics(&rotated, &current, &raw_head);
        assert!((cm - 2.0 * 2.0 * (0.5f64.to_radians()).sin() * 100.0).abs() < 1e-6);
        assert!((deg - 1.0).abs() < 1e-6);
    }

    #[test]
    fn drift_yaw_takes_the_short_path_across_pi() {
        let raw_head = drift_pose(0.0, 0.0);
        let current = drift_pose(0.0, 179.0);
        let candidate = drift_pose(0.0, -179.0);
        let (_, deg) = drift_metrics(&candidate, &current, &raw_head);
        assert!((deg - 2.0).abs() < 1e-6, "got {deg}");
    }

    #[test]
    fn drift_decision_skips_small_corrections_and_rejects_large_ones() {
        let raw_head = drift_pose(0.0, 0.0);
        let current = drift_pose(0.0, 0.0);
        let threshold = DriftThresholds {
            min_cm: 3.0,
            min_deg: 0.5,
            max_cm: 300.0,
            max_deg: 45.0,
        };
        let small = drift_pose(0.02, 0.2);
        assert!(matches!(
            drift_decision(&small, &current, &raw_head, &threshold),
            DriftDecision::Skip { .. }
        ));
        let enough_position = drift_pose(0.04, 0.2);
        assert!(matches!(
            drift_decision(&enough_position, &current, &raw_head, &threshold),
            DriftDecision::Apply { .. }
        ));
        let enough_yaw = drift_pose(0.01, 0.6);
        assert!(matches!(
            drift_decision(&enough_yaw, &current, &raw_head, &threshold),
            DriftDecision::Apply { .. }
        ));
        let too_far = drift_pose(3.01, 0.0);
        assert!(matches!(
            drift_decision(&too_far, &current, &raw_head, &threshold),
            DriftDecision::Reject { .. }
        ));
        let too_much_yaw = drift_pose(0.0, 46.0);
        assert!(matches!(
            drift_decision(&too_much_yaw, &current, &raw_head, &threshold),
            DriftDecision::Reject { .. }
        ));
    }

    fn precision_frames() -> (Vec<PrecisionFrame>, Pose4) {
        let truth = Pose4 {
            yaw: 0.2,
            t: [0.3, 0.0, -0.2],
        };
        let r_rs = crate::pnp::rot_y(truth.yaw);
        let inv = Pose {
            r: r_rs,
            t: truth.t,
        }
        .inverse();
        let mut frames = Vec::new();
        for f in 0..8 {
            let slam_from_body = Pose {
                r: mat_of(qyaw((f as f64) * 0.03 - 0.1)),
                t: [(f as f64) * 0.04, 0.01 * (f as f64), 0.02 * (f as f64)],
            };
            let mut corrs = Vec::new();
            for k in 0..24 {
                let point = [
                    (k as f64) * 0.13 - 1.4,
                    ((k * 5) % 7) as f64 * 0.15 - 0.3,
                    ((k * 3) % 9) as f64 * 0.25 + 1.8,
                ];
                let local = slam_from_body.inverse().apply(inv.apply(point));
                corrs.push(Corr {
                    cam: 0,
                    bearing: geom::normalize(local),
                    point,
                });
            }
            frames.push(PrecisionFrame {
                ts_ns: f as i64 * 100_000_000,
                slam_from_body,
                seed_yaw: truth.yaw + 0.0004 * ((f as f64) - 3.5),
                seed_t: [truth.t[0] + 0.001 * (f as f64), truth.t[1], truth.t[2]],
                corrs,
            });
        }
        (frames, truth)
    }

    #[test]
    fn joint_window_quality_accepts_a_consistent_fit() {
        let (frames, truth) = precision_frames();
        let bfc = vec![Pose::IDENTITY];
        let (sol, quality) = assess_joint_drift(&frames, &bfc).unwrap();
        assert!((sol.pose.yaw - truth.yaw).abs() < 1e-3);
        assert!(geom::norm(geom::sub(sol.pose.t, truth.t)) < 1e-3);
        assert!(quality.ok(), "{}", quality.reason);
        assert!(quality.halves_ok);
        assert!(quality.solution.passes_precision_budget());
    }

    #[test]
    fn drift_trust_requires_a_verified_precision_map() {
        let mut map = RoomMap::default();
        assert!(!map.trusted_for_drift());
        map.precision.verified = true;
        map.precision.multi_view_landmarks = 99;
        assert!(!map.trusted_for_drift());
        map.precision.multi_view_landmarks = 100;
        assert!(map.trusted_for_drift());
    }
}
