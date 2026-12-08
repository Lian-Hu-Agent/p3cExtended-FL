//! `p3c-roommap live-build`: build a room map from fresh, stable, same-generation live rings.

use crate::calib;
use crate::frames;
use crate::geom::Pose;
use crate::headring;
use crate::map::{self, RoomMap};
use crate::orb::OrbParams;
use crate::runtime;
use crate::stereo::{self, StereoParams};
use std::collections::{BTreeMap, HashSet};
use std::path::PathBuf;
use std::time::{Duration, Instant};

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
    let ids: Vec<usize> = rig.cams.iter().map(|c| c.id).collect();
    let mut map = RoomMap::new(&map::rig_device_uid(&rig), &ids);
    map.sessions = 1;
    let op = OrbParams::default();
    let sp = StereoParams::default();
    let mut origin: Option<Pose> = None;
    let mut baseline: Option<Baseline> = None;
    let mut previous: Option<(u32, i64, u32)> = None;
    let mut pending = BTreeMap::<u64, frames::Frame>::new();
    let mut completed = HashSet::<u64>::new();
    let mut added = 0usize;
    let mut total = 0usize;
    let start = Instant::now();
    let mut last_err = String::new();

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
        for index in indices {
            let frame = pending.get(&index).expect("pending key");
            let Some(ft) = frame.ts_ns else {
                completed.insert(index);
                pending.remove(&index);
                continue;
            };
            let Some(sample) = headring::nearest(&head.samples, ft, 20_000_000) else {
                // Keep the frame until its head sample arrives or capture ends.
                continue;
            };
            if !sample.valid || !sample.position_valid || !sample.orientation_valid {
                continue;
            }
            let room_from_body = match origin {
                Some(o) => o.compose(&sample.pose),
                None => {
                    let q = crate::quat::quat_of(&sample.pose.r);
                    let yaw = crate::quat::yaw_of(q);
                    let ry = crate::quat::mat_of(crate::quat::qyaw(-yaw));
                    let o = Pose {
                        r: ry,
                        t: crate::geom::scale(crate::geom::mat_vec(&ry, sample.pose.t), -1.0),
                    };
                    origin = Some(o);
                    // Keep the first frame's residual roll/pitch, exactly as later frames do.
                    o.compose(&sample.pose)
                }
            };
            let keep = map.wants_keyframe(&room_from_body, a.min_dist, a.min_angle);
            if keep {
                let imgs = calib::frame_images(&rig, &frame.images)
                    .map_err(|e| format!("frame {index}: {e}"))?;
                let feats: Vec<_> = rig
                    .cams
                    .iter()
                    .zip(&imgs)
                    .map(|(c, im)| stereo::features(im, c, &op))
                    .collect();
                let pts =
                    stereo::triangulate(&feats[0], &feats[1], &rig.cams[0], &rig.cams[1], &sp);
                if !pts.is_empty() {
                    map.add_keyframe(ft, room_from_body, &pts);
                    added += 1;
                }
            }
            completed.insert(index);
            pending.remove(&index);
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    if added == 0 {
        return Err(format!(
            "no fresh same-pid keyframes captured ({total} frames tried; {last_err}); start Monado with PIMAX_ROOMMAP_FRAMES=1 and PIMAX_ANCHOR=1"
        ));
    }
    if map.points() < a.min_points {
        return Err(format!(
            "map only captured {} 3D points across {added} keyframes (minimum {}); wear the headset and look around the room while building",
            map.points(),
            a.min_points,
        ));
    }
    map.save(&a.out).map_err(|e| e.to_string())?;
    println!(
        "live build: {added} keyframes, {} points -> {}",
        map.points(),
        a.out.display()
    );
    Ok(())
}
