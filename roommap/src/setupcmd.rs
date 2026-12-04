//! `p3c-roommap setup`: measure and store the room setup (floor, play-area centre, forward) and
//! apply it to the running Monado.
//!
//! `setup capture` relocalizes against the map from the live rings, takes the current head pose as
//! the play-area centre and forward, detects the floor from the map points (unless `--floor` is
//! given), derives the play area from the map (unless `--width`/`--depth` are given), saves
//! `room-setup.toml`, and with `--apply` writes the composed offset and the STAGE bounds.

use crate::boundscmd;
use crate::calib;
use crate::headring;
use crate::livecmd;
use crate::map;
use crate::setup::{self, RoomSetup};
use std::path::PathBuf;
use std::time::Duration;

/// Capture arguments.
pub struct CaptureArgs {
    /// Map directory.
    pub map: PathBuf,
    /// Calibration JSON.
    pub calib: PathBuf,
    /// Frame ring override.
    pub frames: Option<PathBuf>,
    /// Head ring override.
    pub ring: Option<PathBuf>,
    /// Write the offset and STAGE bounds.
    pub apply: bool,
    /// Floor height in the room frame (default: detected from the map).
    pub floor: Option<f64>,
    /// Play area width (default: from the map).
    pub width: Option<f64>,
    /// Play area depth (default: from the map).
    pub depth: Option<f64>,
    /// Seconds to keep trying to relocalize (default 20).
    pub seconds: f64,
    /// Consistent frames needed (default 3).
    pub min_frames: usize,
    /// Seconds to stand still at the centre before the head pose is read (default 5).
    pub stand_seconds: f64,
    /// Monado pid (default: the writer of the head ring).
    pub pid: Option<u32>,
}

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

/// Run `setup capture`.
pub fn capture(a: &CaptureArgs) -> Result<(), String> {
    let rig = calib::load(&a.calib)?;
    let room = map::RoomMap::load(&a.map)?;
    let frames_path = a
        .frames
        .clone()
        .unwrap_or_else(|| runtime_dir().join("p3c-cam.frames"));
    let ring_path = a
        .ring
        .clone()
        .unwrap_or_else(|| runtime_dir().join("pimax-anchor.head"));
    println!(
        "Capturing and relocalizing for up to {:.0} s; look around the room...",
        a.seconds
    );
    let fix = livecmd::relocalize_live(
        &room,
        &rig,
        &frames_path,
        &ring_path,
        a.seconds,
        a.min_frames.max(3),
    )?;
    println!(
        "Room recognised. Stand in the middle of the play space and look straight ahead; reading the head pose in {:.0} s...",
        a.stand_seconds
    );
    std::thread::sleep(Duration::from_secs_f64(a.stand_seconds.max(0.0)));
    let ring = headring::load(&ring_path)?;
    let sample = ring
        .iter()
        .rev()
        .find(|s| s.valid)
        .ok_or("no valid head sample in the ring")?;
    let room_from_body = fix.room_from_slam.compose(&sample.pose);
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
    if !floor_y.is_finite() {
        return Err("floor is not a finite number".into());
    }
    let play_area = match (a.width, a.depth) {
        (Some(w), Some(d)) => [w, d],
        _ => setup::free_area(&room, centre, yaw, floor_y),
    };
    if !play_area.iter().all(|v| (0.3..=50.0).contains(v)) {
        return Err(format!(
            "play area {:.2} x {:.2} m is out of range (0.3-50 m); pass --width/--depth",
            play_area[0], play_area[1]
        ));
    }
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
    st.save(&a.map)?;
    println!("wrote {}", RoomSetup::path(&a.map).display());
    println!("setup: {}", st.describe());
    if a.apply {
        let pid = a.pid.or_else(|| {
            let b = std::fs::read(&ring_path).ok()?;
            if b.len() < 16 {
                return None;
            }
            Some(u32::from_le_bytes(b[12..16].try_into().ok()?))
        });
        let pid = pid.ok_or("no Monado pid: pass --pid or start Monado with PIMAX_ANCHOR=1")?;
        let pose = setup::final_offset(&fix.room_from_slam, Some(floor_y), Some(&st));
        let p = crate::applycmd::write_offset(&pose, pid)?;
        boundscmd::run(&boundscmd::Args {
            width: play_area[0],
            depth: play_area[1],
            pid: Some(pid),
            file: None,
        })?;
        println!("applied -> {}", p.display());
    }
    Ok(())
}

/// Run `setup show`.
pub fn show(dir: &std::path::Path) -> Result<(), String> {
    match RoomSetup::load(dir)? {
        Some(s) => {
            println!("{}: \"{}\" {}", dir.display(), s.label, s.describe());
            println!(
                "centre ({:+.3}, {:+.3}) m, forward {:.2} deg, floor {:+.3} m, head {:.3} m above the floor",
                s.centre[0],
                s.centre[1],
                s.yaw.to_degrees(),
                s.floor_y,
                s.head_m
            );
        }
        None => println!("{}: no room setup", dir.display()),
    }
    Ok(())
}

/// Run `setup clear`.
pub fn clear(dir: &std::path::Path) -> Result<(), String> {
    RoomSetup::remove(dir)?;
    println!("removed {}", RoomSetup::path(dir).display());
    Ok(())
}
