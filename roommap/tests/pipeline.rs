//! End-to-end test: synthesize a room, build a map, and relocalize a separate query trajectory.
//!
//! No headset, no camera: `synth::Room` renders the room through the KB4 model. The query uses a
//! different physical trajectory and a different SLAM origin, so the test must recover a known,
//! non-identity `room_from_slam`; a hard-coded identity result cannot pass.

use p3c_roommap::geom::Pose;
use p3c_roommap::map::RoomMap;
use p3c_roommap::quat::{mat_of, quat_of, qyaw, yaw_of};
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

/// A separate query path, with overlap but without copying the map trajectory frame-for-frame.
fn query_trajectory() -> Vec<Pose> {
    let mut out = Vec::new();
    for i in 0..24 {
        let yaw = (i as f64 - 12.0) * 0.018 + 0.035;
        let t = [
            0.14 * (i as f64 * 0.13).sin() + 0.015,
            1.6,
            0.14 * (i as f64 * 0.09).cos() - 0.01,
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
    assert_eq!(room_poses.len(), tracking_poses.len());
    std::fs::create_dir_all(dir).unwrap();
    let frames = dir.join("frames");
    std::fs::create_dir_all(&frames).unwrap();
    let mut csv = String::from("time_ns,px,py,pz,qx,qy,qz,qw\n");
    for (i, pose) in room_poses.iter().enumerate() {
        let d = frames.join(format!("{i:06}"));
        std::fs::create_dir_all(&d).unwrap();
        let tp = &tracking_poses[i];
        let q = quat_of(&tp.r);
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

fn result_value(text: &str, key: &str) -> f64 {
    text.lines()
        .find_map(|l| l.strip_prefix(&format!("{key} = ")))
        .unwrap()
        .parse()
        .unwrap()
}

#[test]
fn build_and_relocalize_separate_query_with_non_identity_offset() {
    let dir = tmp("pipeline");
    let room = Room::default();
    let map_room_poses = trajectory();

    // The map tracker's SLAM frame starts at the first map frame.
    let map_first_inv = map_room_poses[0].inverse();
    let map_slam: Vec<Pose> = map_room_poses
        .iter()
        .map(|p| map_first_inv.compose(p))
        .collect();
    let (map_frames, map_tracking) =
        write_session(&dir.join("map-session"), &map_room_poses, &map_slam, &room);
    let calib = dir.join("calib.json");
    std::fs::write(&calib, calib_json()).unwrap();

    let map_dir = dir.join("map");
    buildcmd::run(&buildcmd::Args {
        frames: map_frames.to_string_lossy().into_owned(),
        tracking: map_tracking,
        calib: calib.clone(),
        out: map_dir.clone(),
        min_dist: 0.0,
        min_angle: 0.0,
    })
    .expect("build");
    let built = RoomMap::load(&map_dir).expect("load built map");
    assert!(
        built.keyframes.len() >= 3,
        "too few keyframes: {}",
        built.keyframes.len()
    );
    assert!(
        built.points() >= 100,
        "too few landmarks: {}",
        built.points()
    );
    assert!(
        built.precision.multi_view_landmarks > 0,
        "no landmark was refined from multiple views"
    );
    assert_eq!(
        built.precision.verified,
        built.precision.multi_view_landmarks >= 100
    );

    // Reproduce the builder's gravity-aligned map origin to define the query in that saved map
    // frame. The expected transform is yaw-only, exactly like the command's 4-DoF output.
    let yaw0 = yaw_of(quat_of(&map_slam[0].r));
    let align = mat_of(qyaw(-yaw0));
    let map_origin = Pose {
        r: align,
        t: p3c_roommap::geom::scale(p3c_roommap::geom::mat_vec(&align, map_slam[0].t), -1.0),
    };
    let map_from_physical = map_origin.compose(&map_first_inv);
    let expected = Pose {
        r: mat_of(qyaw(0.55)),
        t: [0.35, -0.25, 0.45],
    };
    let expected_inv = expected.inverse();

    let query_room_poses = query_trajectory();
    let query_slam: Vec<Pose> = query_room_poses
        .iter()
        .map(|p| {
            // expected = map_from_query_slam, hence query_slam = expected^-1 * map_from_body.
            expected_inv.compose(&map_from_physical.compose(p))
        })
        .collect();
    let (query_frames, query_tracking) = write_session(
        &dir.join("query-session"),
        &query_room_poses,
        &query_slam,
        &room,
    );

    let out = dir.join("reloc.toml");
    reloccmd::run(&reloccmd::Args {
        frames: query_frames.to_string_lossy().into_owned(),
        tracking: query_tracking,
        calib,
        map: map_dir,
        out: out.clone(),
    })
    .expect("relocalize separate query");

    let text = std::fs::read_to_string(&out).unwrap();
    let (yaw, tx, ty, tz) = (
        result_value(&text, "yaw"),
        result_value(&text, "tx"),
        result_value(&text, "ty"),
        result_value(&text, "tz"),
    );
    assert!(
        result_value(&text, "frames") >= 3.0,
        "too few consistent frames: {text}"
    );
    assert!(
        (yaw - 0.55).abs().to_degrees() < 2.0,
        "yaw {}, expected {}",
        yaw.to_degrees(),
        0.55f64.to_degrees()
    );
    assert!(
        (tx - expected.t[0]).abs() < 0.08
            && (ty - expected.t[1]).abs() < 0.08
            && (tz - expected.t[2]).abs() < 0.08,
        "t [{tx} {ty} {tz}], expected {:?}",
        expected.t
    );
    let _ = std::fs::remove_dir_all(&dir);
}
