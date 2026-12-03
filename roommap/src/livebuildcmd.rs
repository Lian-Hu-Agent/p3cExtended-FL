//! `p3c-roommap live-build`: build a room map from the live frame ring and head-pose ring.
//!
//! First session: run for `--seconds` while the user looks around the room. Later sessions use
//! `live-apply` against the saved map.

use crate::calib;
use crate::frames;
use crate::geom::Pose;
use crate::headring;
use crate::map::RoomMap;
use crate::orb::{Image, OrbParams};
use crate::stereo::{self, StereoParams};
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// Live-build arguments.
pub struct Args {
    /// Output directory.
    pub out: PathBuf,
    /// Calibration JSON.
    pub calib: PathBuf,
    /// Frame ring (default `$XDG_RUNTIME_DIR/p3c-cam.frames`).
    pub frames: Option<PathBuf>,
    /// Head ring (default `$XDG_RUNTIME_DIR/pimax-anchor.head`).
    pub ring: Option<PathBuf>,
    /// How long to capture (s).
    pub seconds: f64,
    /// Minimum distance between keyframes (m).
    pub min_dist: f64,
    /// Minimum angle between keyframes (deg).
    pub min_angle: f64,
}

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

/// Run live build.
pub fn run(a: &Args) -> Result<(), String> {
    let rig = calib::load(&a.calib)?;
    let frames_path = a
        .frames
        .clone()
        .unwrap_or_else(|| runtime_dir().join("p3c-cam.frames"));
    let ring_path = a
        .ring
        .clone()
        .unwrap_or_else(|| runtime_dir().join("pimax-anchor.head"));
    let ids: Vec<usize> = rig.cams.iter().map(|c| c.id).collect();
    let mut map = RoomMap::new("p3c", &ids);
    map.sessions = 1;
    let op = OrbParams::default();
    let sp = StereoParams::default();
    let mut origin: Option<Pose> = None;
    let mut last_ts = i64::MIN;
    let mut added = 0usize;
    let start = Instant::now();
    while start.elapsed().as_secs_f64() < a.seconds {
        let frames = frames::load_shm(&frames_path, rig.cams.len()).unwrap_or_default();
        let ring = headring::load(&ring_path).unwrap_or_default();
        for frame in &frames {
            let Some(ft) = frame.ts_ns else { continue };
            if ft <= last_ts {
                continue;
            }
            let Some(sample) = headring::nearest(&ring, ft, 20_000_000) else {
                continue;
            };
            if !sample.valid {
                continue;
            }
            last_ts = ft;
            let room_from_body = match origin {
                Some(o) => o.compose(&sample.pose),
                None => {
                    // Gravity-aligned room frame: only remove yaw, keep roll/pitch.
                    let q = crate::quat::quat_of(&sample.pose.r);
                    let yaw = crate::quat::yaw_of(q);
                    let ry = crate::quat::mat_of(crate::quat::qyaw(-yaw));
                    origin = Some(Pose {
                        r: ry,
                        t: crate::geom::scale(crate::geom::mat_vec(&ry, sample.pose.t), -1.0),
                    });
                    Pose::IDENTITY
                }
            };
            if !map.wants_keyframe(&room_from_body, a.min_dist, a.min_angle) {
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
            let pts = stereo::triangulate(&feats[0], &feats[1], &rig.cams[0], &rig.cams[1], &sp);
            map.add_keyframe(ft, room_from_body, &pts);
            added += 1;
        }
        std::thread::sleep(Duration::from_millis(150));
    }
    if added == 0 {
        return Err(
            "no frames captured: start the headset with PIMAX_ROOMMAP_FRAMES=1 and PIMAX_ANCHOR=1"
                .into(),
        );
    }
    map.save(&a.out).map_err(|e| e.to_string())?;
    println!(
        "live build: {added} keyframes, {} points -> {}",
        map.points(),
        a.out.display()
    );
    Ok(())
}
