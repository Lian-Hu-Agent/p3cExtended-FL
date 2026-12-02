//! End-to-end test: synthesize a room, build a map, relocalize the same trajectory.
//!
//! No headset, no camera: `synth::Room` renders the room through the KB4 model, the map is built
//! from a PGM frame sequence + tracking CSV, and relocalization must recover an offset close to
//! identity (the query session uses the same trajectory as the map session).

use p3c_roommap::geom::Pose;
use p3c_roommap::quat::{mat_of, qyaw};
use p3c_roommap::synth::Room;
use p3c_roommap::{buildcmd, reloccmd};
use std::path::{Path, PathBuf};

fn tmp(name: &str) -> PathBuf {
    let p = std::env::temp_dir().join(format!("p3c-roommap-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&p);
    std::fs::create_dir_all(&p).unwrap();
    p
}

fn write_pgm(path: &Path, w: usize, h: usize, data: &[u8]) {
    let mut out = format!("P5\n{w} {h}\n255\n").into_bytes();
    out.extend_from_slice(data);
    std::fs::write(path, out).unwrap();
}

fn calib_json() -> String {
    let cam = |id: usize, x: f64| {
        format!(
            r#"{{"id":{id},"width":640,"height":480,"fx":250.0,"fy":250.0,"cx":320.0,"cy":240.0,"k":[0.0,0.0,0.0,0.0],"body_from_cam":{{"t":[{x},0.0,0.0],"q":[1.0,0.0,0.0,0.0]}}}}"#
        )
    };
    format!(
        r#"{{"cams":[{}]}}"#,
        [cam(0, -0.055), cam(1, 0.055), cam(2, -0.055), cam(3, 0.055)].join(",")
    )
}

fn trajectory() -> Vec<Pose> {
    let mut out = Vec::new();
    for i in 0..24 {
        let yaw = (i as f64 - 12.0) * 0.02;
        let t = [
            0.15 * (i as f64 * 0.11).sin(),
            1.6,
            0.15 * (i as f64 * 0.07).cos(),
        ];
        out.push(Pose {
            r: mat_of(qyaw(yaw)),
            t,
        });
    }
    out
}

/// Write `frames/<idx>/camN.pgm` and a tracking CSV; returns (frames dir, tracking file).
/// `room_poses` place the cameras in the room; `tracking_poses` are what the tracker reports (slam frame).
fn write_session(
    dir: &Path,
    room_poses: &[Pose],
    tracking_poses: &[Pose],
    room: &Room,
) -> (PathBuf, PathBuf) {
    let frames = dir.join("frames");
    std::fs::create_dir_all(&frames).unwrap();
    let mut csv = String::from("time_ns,px,py,pz,qx,qy,qz,qw\n");
    for (i, pose) in room_poses.iter().enumerate() {
        let d = frames.join(format!("{i:06}"));
        std::fs::create_dir_all(&d).unwrap();
        let tp = &tracking_poses[i];
        let q = p3c_roommap::quat::quat_of(&tp.r);
        csv.push_str(&format!(
            "{},{},{},{},{},{},{},{}\n",
            i as i64 * 33_000_000,
            tp.t[0],
            tp.t[1],
            tp.t[2],
            q[0],
            q[1],
            q[2],
            q[3]
        ));
        for cam in 0..4 {
            // The synthetic camera rig: two forward-looking cameras at +-5.5 cm.
            let x = if cam % 2 == 0 { -0.055 } else { 0.055 };
            let body_from_cam = Pose {
                r: mat_of([1.0, 0.0, 0.0, 0.0]),
                t: [x, 0.0, 0.0],
            };
            let room_from_cam = pose.compose(&body_from_cam);
            let intr = p3c_roommap::kb4::Kb4::new(
                640,
                480,
                250.0,
                250.0,
                320.0,
                240.0,
                [0.0; 4],
                Vec::new(),
            );
            let img = room.render(&intr, &room_from_cam);
            write_pgm(&d.join(format!("cam{cam}.pgm")), 640, 480, &img);
        }
    }
    let tracking = dir.join("tracking.csv");
    std::fs::write(&tracking, csv).unwrap();
    (frames, tracking)
}

#[test]
fn build_and_relocalize_same_trajectory() {
    let dir = tmp("pipeline");
    let room = Room::default();
    let poses = trajectory();
    // The tracker's slam frame starts at the first frame: y = 0 there, not at the floor.
    let first_inv = poses[0].inverse();
    let slam: Vec<Pose> = poses.iter().map(|p| first_inv.compose(p)).collect();
    let (frames, tracking) = write_session(&dir, &poses, &slam, &room);
    let calib = dir.join("calib.json");
    std::fs::write(&calib, calib_json()).unwrap();

    let map_dir = dir.join("map");
    buildcmd::run(&buildcmd::Args {
        frames: frames.to_string_lossy().into_owned(),
        tracking: tracking.clone(),
        calib: calib.clone(),
        out: map_dir.clone(),
        min_dist: 0.0,
        min_angle: 0.0,
    })
    .expect("build");

    let out = dir.join("reloc.toml");
    reloccmd::run(&reloccmd::Args {
        frames: frames.to_string_lossy().into_owned(),
        tracking,
        calib,
        map: map_dir,
        out: out.clone(),
    })
    .expect("relocalize");

    let text = std::fs::read_to_string(&out).unwrap();
    let get = |k: &str| -> f64 {
        text.lines()
            .find_map(|l| l.strip_prefix(&format!("{k} = ")))
            .unwrap()
            .parse()
            .unwrap()
    };
    let (yaw, tx, ty, tz) = (get("yaw"), get("tx"), get("ty"), get("tz"));
    // Same trajectory as the map session: the offset must be (close to) identity.
    assert!(yaw.to_degrees().abs() < 2.0, "yaw {}", yaw.to_degrees());
    assert!(tx.abs() < 0.05 && ty.abs() < 0.05 && tz.abs() < 0.05, "t {tx} {ty} {tz}");
    let _ = std::fs::remove_dir_all(&dir);
}
