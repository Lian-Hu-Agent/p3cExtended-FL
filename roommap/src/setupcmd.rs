//! `p3c-roommap setup`: measure and store room setup from the same fresh Monado generation used
//! for relocalization, with fail-closed dimensions and transactional apply.

use crate::applycmd;
use crate::boundscmd;
use crate::calib;
use crate::frames;
use crate::geom;
use crate::headring;
use crate::livecmd;
use crate::map;
use crate::runtime;
use crate::setup::{self, RoomSetup};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// Capture arguments.
pub struct CaptureArgs {
    pub map: PathBuf,
    pub calib: PathBuf,
    pub frames: Option<PathBuf>,
    pub ring: Option<PathBuf>,
    pub apply: bool,
    pub floor: Option<f64>,
    pub width: Option<f64>,
    pub depth: Option<f64>,
    pub seconds: f64,
    pub min_frames: usize,
    pub stand_seconds: f64,
    pub pid: Option<u32>,
}

fn validate_args(a: &CaptureArgs) -> Result<(), String> {
    if !a.seconds.is_finite() || !(0.0..=3600.0).contains(&a.seconds) || a.seconds == 0.0 {
        return Err("seconds must be finite and in (0, 3600]".into());
    }
    if !a.stand_seconds.is_finite()
        || !(0.0..=300.0).contains(&a.stand_seconds)
        || a.stand_seconds == 0.0
    {
        return Err("stand-seconds must be finite and in (0, 300]".into());
    }
    if a.min_frames == 0 || a.pid == Some(0) {
        return Err("min-frames and pid must be non-zero".into());
    }
    if a.floor.is_some_and(|v| !v.is_finite() || v.abs() > 1000.0) {
        return Err("floor must be finite and within 1000 m".into());
    }
    match (a.width, a.depth) {
        (None, None) => Ok(()),
        (Some(w), Some(d)) => boundscmd::validate(w, d, 1),
        _ => Err("--width and --depth must be supplied together".into()),
    }
}

fn check_stationary(samples: &[headring::Sample]) -> Result<headring::Sample, String> {
    if samples.len() < 3 {
        return Err("not enough fresh head samples to verify that you stood still".into());
    }
    if samples.iter().any(|s| {
        !s.valid
            || !s.position_valid
            || !s.orientation_valid
            || !s.pose.t.iter().all(|v| v.is_finite())
            || !s.pose.r.iter().flatten().all(|v| v.is_finite())
    }) {
        return Err(
            "position or orientation tracking was invalid during the standing window".into(),
        );
    }
    if samples.windows(2).any(|w| w[0].ts_ns > w[1].ts_ns) {
        return Err("head sample timestamps went backwards".into());
    }
    let n = samples.len() as f64;
    let mean = [
        samples.iter().map(|s| s.pose.t[0]).sum::<f64>() / n,
        samples.iter().map(|s| s.pose.t[1]).sum::<f64>() / n,
        samples.iter().map(|s| s.pose.t[2]).sum::<f64>() / n,
    ];
    let max_motion = samples
        .iter()
        .map(|s| geom::norm(geom::sub(s.pose.t, mean)))
        .fold(0.0f64, f64::max);
    if !max_motion.is_finite() || max_motion > 0.05 {
        return Err(format!(
            "head moved {max_motion:.3} m from the mean while standing (limit 0.05 m)"
        ));
    }
    let reference = samples[0].pose.r;
    for sample in samples.iter().skip(1) {
        let delta = geom::mat_mul(&sample.pose.r, &geom::transpose(&reference));
        let cosine = ((delta[0][0] + delta[1][1] + delta[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0);
        let angle = cosine.acos();
        if !angle.is_finite() || angle > 5.0f64.to_radians() {
            return Err("head orientation changed by more than 5 degrees while standing".into());
        }
    }
    Ok(samples.last().expect("nonempty").clone())
}

/// Collect throughout the standing window; the latest sample must have arrived just before return.
fn stationary_sample(ring_path: &Path, pid: u32, seconds: f64) -> Result<headring::Sample, String> {
    let baseline = headring::load_snapshot(ring_path)?;
    if baseline.pid != pid {
        return Err(format!(
            "head ring pid {} does not match relocalization pid {pid}",
            baseline.pid
        ));
    }
    let mut last_ts = baseline.samples.last().map(|s| s.ts_ns).unwrap_or(0);
    let start = Instant::now();
    let mut last_progress = start;
    let mut collected = Vec::<headring::Sample>::new();
    loop {
        let snapshot = headring::load_snapshot(ring_path)?;
        if snapshot.pid != pid {
            return Err("Monado restarted during setup capture; setup was not written".into());
        }
        for sample in snapshot.samples.iter().filter(|s| s.ts_ns > last_ts) {
            if !sample.valid || !sample.position_valid || !sample.orientation_valid {
                return Err("tracking became invalid during the standing window".into());
            }
            collected.push(sample.clone());
        }
        if let Some(latest) = snapshot.samples.last() {
            if latest.ts_ns > last_ts {
                last_ts = latest.ts_ns;
                last_progress = Instant::now();
            }
        }
        if last_progress.elapsed() > Duration::from_millis(300) {
            return Err("head pose is stale: no fresh valid sample for 300 ms".into());
        }
        if start.elapsed().as_secs_f64() >= seconds {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    if last_progress.elapsed() > Duration::from_millis(300) {
        return Err("latest head pose is not fresh".into());
    }
    check_stationary(&collected)
}

/// Run `setup capture`.
pub fn capture(a: &CaptureArgs) -> Result<(), String> {
    validate_args(a)?;
    let rig = calib::load(&a.calib)?;
    let room = map::RoomMap::load(&a.map)?;
    room.validate_rig(&rig)?;
    let frames_path = match &a.frames {
        Some(p) => p.clone(),
        None => runtime::dir()?.join("p3c-cam.frames"),
    };
    let ring_path = match &a.ring {
        Some(p) => p.clone(),
        None => runtime::dir()?.join("pimax-anchor.head"),
    };
    println!(
        "Capturing and relocalizing for up to {:.0} s; look around the room...",
        a.seconds
    );
    let fix = livecmd::relocalize_live_for_pid(
        &room,
        &rig,
        &frames_path,
        &ring_path,
        a.seconds,
        a.min_frames.max(3),
        a.pid,
    )?;
    let pid = a.pid.unwrap_or(fix.pid);
    if pid == 0 || pid != fix.pid {
        return Err("relocalization did not capture the requested Monado pid".into());
    }
    println!(
        "Room recognised. Stand still in the middle of the play space and look straight ahead for {:.1} s...",
        a.stand_seconds
    );
    let sample = stationary_sample(&ring_path, pid, a.stand_seconds)?;
    let room_from_body = fix.room_from_slam.compose(&sample.pose);
    if !room_from_body.t.iter().all(|v| v.is_finite())
        || !room_from_body.r.iter().flatten().all(|v| v.is_finite())
    {
        return Err("captured room pose is not finite".into());
    }
    let centre = [room_from_body.t[0], room_from_body.t[2]];
    let yaw = map::yaw_of_mat(&room_from_body.r);
    let head_y = room_from_body.t[1];
    let floor_y = match a.floor {
        Some(y) => {
            println!("floor {:+.3} m (from --floor)", y);
            y
        }
        None => {
            let layers = setup::floor_layers(&room, head_y);
            let pick = layers.first().copied().ok_or(
                "no floor found in the map points: look at the floor while mapping, or pass --floor Y",
            )?;
            println!(
                "floor {:+.3} m (support {} points, {:.1} x {:.1} m)",
                pick.y, pick.support, pick.width, pick.depth
            );
            for l in layers.iter().skip(1) {
                println!(
                    "  other layer {:+.3} m: support {} points, {:.1} x {:.1} m (higher, not used)",
                    l.y, l.support, l.width, l.depth
                );
            }
            pick.y
        }
    };
    println!(
        "head {:.3} m above the floor; check this against your real height",
        head_y - floor_y
    );
    let play_area = match (a.width, a.depth) {
        (Some(w), Some(d)) => [w, d],
        (None, None) => setup::free_area(&room, centre, yaw, floor_y)?,
        _ => return Err("--width and --depth must be supplied together".into()),
    };
    boundscmd::validate(play_area[0], play_area[1], pid)?;
    let label = a
        .map
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "room".into());
    let mut st = RoomSetup::new(&label, "fast");
    st.centre = centre;
    st.yaw = yaw;
    st.floor_y = floor_y;
    st.play_area = play_area;
    st.head_m = head_y - floor_y;
    st.validate()?;
    let pose = setup::final_offset(&fix.room_from_slam, Some(floor_y), Some(&st));
    applycmd::validate_pose(&pose)?;

    if a.apply {
        // Validate every destination and payload before saving setup or publishing either runtime file.
        let head = headring::load_snapshot(&ring_path)?;
        let frame_snapshot = frames::load_shm_snapshot(&frames_path, rig.cams.len())?;
        if head.pid != pid || frame_snapshot.pid != pid {
            return Err(
                "Monado generation changed before setup commit; nothing was written".into(),
            );
        }
        let setup_path = RoomSetup::path(&a.map);
        let offset_path = applycmd::offset_path()?;
        let bounds_path = boundscmd::output_path(None)?;
        let bounds = boundscmd::bounds_text(play_area[0], play_area[1], pid)?.into_bytes();
        let offset = applycmd::offset_text(&pose, pid).into_bytes();
        runtime::atomic_commit(&[
            (setup_path.clone(), st.to_toml().into_bytes()),
            (offset_path.clone(), offset),
            (bounds_path, bounds),
        ])?;
        println!("wrote {}", setup_path.display());
        println!("setup: {}", st.describe());
        println!("applied -> {}", offset_path.display());
    } else {
        st.save(&a.map)?;
        println!("wrote {}", RoomSetup::path(&a.map).display());
        println!("setup: {}", st.describe());
    }
    Ok(())
}

/// Run `setup show`.
pub fn show(dir: &Path) -> Result<(), String> {
    match RoomSetup::load(dir)? {
        Some(s) => {
            println!("{}: \"{}\" {}", dir.display(), s.label, s.describe());
            println!(
                "centre ({:+.3}, {:+.3}) m, forward {:.2} deg, floor {:+.3} m, head {:.3} m above the floor",
                s.centre[0], s.centre[1], s.yaw.to_degrees(), s.floor_y, s.head_m
            );
        }
        None => println!("{}: no room setup", dir.display()),
    }
    Ok(())
}

/// Run `setup clear`.
pub fn clear(dir: &Path) -> Result<(), String> {
    RoomSetup::remove(dir)?;
    println!("removed {}", RoomSetup::path(dir).display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(ts_ns: i64, t: [f64; 3]) -> headring::Sample {
        headring::Sample {
            ts_ns,
            pose: geom::Pose {
                r: geom::IDENTITY,
                t,
            },
            valid: true,
            position_valid: true,
            orientation_valid: true,
        }
    }

    #[test]
    fn stationary_capture_allows_duplicate_client_timestamps() {
        let samples: Vec<_> = (1..=4)
            .flat_map(|ts_ns| std::iter::repeat_n(sample(ts_ns, [0.0, 1.6, 0.0]), 5))
            .collect();
        assert!(check_stationary(&samples).is_ok());

        let mut backwards = samples.clone();
        backwards[7].ts_ns = 0;
        assert!(check_stationary(&backwards).is_err());
    }

    #[test]
    fn stationary_capture_rejects_motion_and_invalid_orientation() {
        let mut samples = vec![
            sample(1, [0.0, 1.6, 0.0]),
            sample(2, [0.01, 1.6, 0.0]),
            sample(3, [0.0, 1.6, 0.01]),
        ];
        assert!(check_stationary(&samples).is_ok());
        samples[1].pose.t[0] = 0.2;
        assert!(check_stationary(&samples).is_err());
        samples[1].pose.t[0] = 0.0;
        samples[1].orientation_valid = false;
        samples[1].valid = false;
        assert!(check_stationary(&samples).is_err());
    }

    #[test]
    fn capture_rejects_partial_dimensions_and_nonfinite_times() {
        let a = CaptureArgs {
            map: PathBuf::new(),
            calib: PathBuf::new(),
            frames: None,
            ring: None,
            apply: false,
            floor: None,
            width: Some(2.0),
            depth: None,
            seconds: f64::INFINITY,
            min_frames: 3,
            stand_seconds: 5.0,
            pid: None,
        };
        assert!(validate_args(&a).is_err());
        let mut b = a;
        b.seconds = 20.0;
        assert!(validate_args(&b).is_err());
    }
}
