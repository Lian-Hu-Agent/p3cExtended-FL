//! `p3c-roommap live-build`: build a room map from fresh, stable, same-generation live rings.

use crate::calib;
use crate::frames;
use crate::headring;
use crate::mapbuild::{BuildProgress, FrameOutcome, MapBuilder, MIN_MULTI_VIEW_LANDMARKS};
use crate::runtime;
use std::collections::{BTreeMap, HashSet};
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// Early-stop policy: `--seconds` is the maximum window. After this minimum capture time we may
/// stop once there is substantial multi-view evidence and the user has actually looked around.
const EARLY_STOP_MIN_SECONDS: f64 = 15.0;
const EARLY_STOP_MIN_KEYFRAMES: usize = 8;
const EARLY_STOP_MIN_YAW_BINS: u32 = 6;
const EARLY_STOP_MIN_SPAN_M: f64 = 0.4;

fn should_stop_early(elapsed_s: f64, p: &BuildProgress) -> bool {
    elapsed_s >= EARLY_STOP_MIN_SECONDS
        && p.keyframes >= EARLY_STOP_MIN_KEYFRAMES
        && p.multi_view_candidates >= MIN_MULTI_VIEW_LANDMARKS * 2
        && p.yaw_bins >= EARLY_STOP_MIN_YAW_BINS
        && p.position_span_m >= EARLY_STOP_MIN_SPAN_M
}

/// Live-build arguments.
pub struct Args {
    pub out: PathBuf,
    pub calib: PathBuf,
    pub frames: Option<PathBuf>,
    pub ring: Option<PathBuf>,
    pub seconds: f64,
    pub min_dist: f64,
    pub min_angle: f64,
    pub min_points: usize,
}

#[derive(Clone, Copy)]
struct Baseline {
    pid: u32,
    max_frame: u64,
}

/// Run live build.
pub fn run(a: &Args) -> Result<(), String> {
    if !a.seconds.is_finite() || !(0.0..=3600.0).contains(&a.seconds) {
        return Err("live-build seconds must be finite and in 0..=3600".into());
    }
    if !a.min_dist.is_finite() || !(0.0..=100.0).contains(&a.min_dist) {
        return Err("min-dist must be finite and in 0..=100 m".into());
    }
    if !a.min_angle.is_finite() || !(0.0..=180.0).contains(&a.min_angle) {
        return Err("min-angle must be finite and in 0..=180 degrees".into());
    }
    let rig = calib::load(&a.calib)?;
    calib::require_stereo(&rig)?;
    let frames_path = match &a.frames {
        Some(p) => p.clone(),
        None => runtime::dir()?.join("p3c-cam.frames"),
    };
    let ring_path = match &a.ring {
        Some(p) => p.clone(),
        None => runtime::dir()?.join("pimax-anchor.head"),
    };
    let mut builder = MapBuilder::new(rig.clone(), a.min_dist, a.min_angle);
    let mut baseline: Option<Baseline> = None;
    let mut previous: Option<(u32, i64, u32)> = None;
    let mut pending = BTreeMap::<u64, frames::Frame>::new();
    let mut completed = HashSet::<u64>::new();
    let mut total = 0usize;
    let start = Instant::now();
    let mut last_err = String::new();
    let mut early_stop: Option<(BuildProgress, f64)> = None;
    let mut setup_ready = false;

    while start.elapsed().as_secs_f64() < a.seconds {
        let head = match headring::load_snapshot(&ring_path) {
            Ok(s) => s,
            Err(e) => {
                last_err = e;
                std::thread::sleep(Duration::from_millis(50));
                continue;
            }
        };
        let snapshot = match frames::load_shm_snapshot(&frames_path, rig.cams.len()) {
            Ok(s) => s,
            Err(e) => {
                last_err = e;
                std::thread::sleep(Duration::from_millis(50));
                continue;
            }
        };
        if head.pid != snapshot.pid {
            if baseline.is_some() {
                return Err("Monado pid changed during live-build; map was not saved".into());
            }
            last_err = format!("frame pid {} != head pid {}", snapshot.pid, head.pid);
            std::thread::sleep(Duration::from_millis(50));
            continue;
        }
        let max_head_ts = head.samples.last().map(|s| s.ts_ns).unwrap_or(0);
        let base = match baseline {
            Some(b) if b.pid == head.pid => b,
            Some(b) => {
                return Err(format!(
                    "Monado restarted during live-build (pid {} -> {}); map was not saved",
                    b.pid, head.pid
                ))
            }
            None => {
                baseline = Some(Baseline {
                    pid: head.pid,
                    max_frame: snapshot.frames.iter().map(|f| f.index).max().unwrap_or(0),
                });
                previous = Some((head.sequence, max_head_ts, snapshot.sequence));
                std::thread::sleep(Duration::from_millis(20));
                continue;
            }
        };
        let (previous_head_seq, previous_head_ts, previous_frame_seq) =
            previous.expect("baseline initializes sequence cursors");
        let head_advanced = head.sequence != previous_head_seq && max_head_ts > previous_head_ts;
        if snapshot.sequence != previous_frame_seq {
            let current: HashSet<u64> = snapshot.frames.iter().map(|f| f.index).collect();
            let evicted: Vec<u64> = pending
                .keys()
                .filter(|index| !current.contains(*index))
                .copied()
                .collect();
            for index in evicted {
                pending.remove(&index);
                completed.remove(&index);
            }
            for frame in &snapshot.frames {
                if frame.index <= base.max_frame
                    || completed.contains(&frame.index)
                    || pending.contains_key(&frame.index)
                {
                    continue;
                }
                total += 1;
                pending.insert(frame.index, frame.clone());
            }
        }
        if !head_advanced {
            previous = Some((head.sequence, max_head_ts, snapshot.sequence));
            std::thread::sleep(Duration::from_millis(50));
            continue;
        }
        previous = Some((head.sequence, max_head_ts, snapshot.sequence));
        let indices: Vec<u64> = pending.keys().copied().collect();
        let mut added_keyframe = false;
        for index in indices {
            let frame = pending.get(&index).expect("pending key");
            let Some(ft) = frame.ts_ns else {
                completed.insert(index);
                pending.remove(&index);
                continue;
            };
            let Some(slam_body) = frame.slam_pose else {
                eprintln!("frame {index}: no valid exposure-time SLAM pose; skipped");
                completed.insert(index);
                pending.remove(&index);
                continue;
            };
            match builder
                .add_frame(ft, frame, &slam_body)
                .map_err(|e| format!("frame {index}: {e}"))?
            {
                FrameOutcome::Added => added_keyframe = true,
                FrameOutcome::Skipped | FrameOutcome::Empty | FrameOutcome::InvalidPose => {}
            }
            completed.insert(index);
            pending.remove(&index);
        }
        if added_keyframe {
            setup_ready = builder.setup_ready();
        }
        let progress = builder.progress();
        if setup_ready && should_stop_early(start.elapsed().as_secs_f64(), &progress) {
            early_stop = Some((progress, start.elapsed().as_secs_f64()));
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    let refine_start = Instant::now();
    let (map, stats) = builder.finish();
    let refine_s = refine_start.elapsed().as_secs_f64();
    if let Some((p, elapsed)) = early_stop {
        println!(
            "live build: early stop after {:.1} s ({} keyframes, >= {} multi-view candidates, {} yaw bins, {:.2} m span)",
            elapsed,
            p.keyframes,
            p.multi_view_candidates,
            p.yaw_bins,
            p.position_span_m
        );
    }
    if stats.keyframes == 0 {
        return Err(format!(
            "no fresh same-pid keyframes captured ({total} frames tried; {last_err}); start Monado with PIMAX_ROOMMAP_FRAMES=1 and PIMAX_ANCHOR=1"
        ));
    }
    if map.points() < a.min_points {
        return Err(format!(
            "map only captured {} 3D points across {} keyframes (minimum {}); wear the headset and look around the room while building",
            map.points(),
            stats.keyframes,
            a.min_points,
        ));
    }
    map.save(&a.out).map_err(|e| e.to_string())?;
    println!(
        "live build: {} keyframes, {} points, {} multi-view landmarks, drift trusted {} (elapsed {:.1} s, refinement {:.1} s) -> {}",
        stats.keyframes,
        map.points(),
        stats.multi_view_landmarks,
        map.precision.verified,
        start.elapsed().as_secs_f64(),
        refine_s,
        a.out.display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ready() -> BuildProgress {
        BuildProgress {
            keyframes: 10,
            multi_view_candidates: 250,
            yaw_bins: 7,
            position_span_m: 0.6,
        }
    }

    #[test]
    fn early_stop_needs_time_landmarks_coverage_and_movement() {
        assert!(should_stop_early(15.0, &ready()));
        assert!(!should_stop_early(14.9, &ready()));
        let mut p = ready();
        p.multi_view_candidates = 199;
        assert!(!should_stop_early(20.0, &p));
        let mut p = ready();
        p.yaw_bins = 5;
        assert!(!should_stop_early(20.0, &p));
        let mut p = ready();
        p.position_span_m = 0.3;
        assert!(!should_stop_early(20.0, &p));
    }
}
