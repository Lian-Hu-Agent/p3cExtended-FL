//! Fast offline-command regressions that do not require the full synthetic pipeline.

use p3c_roommap::buildcmd;
use std::path::{Path, PathBuf};

fn tmp(name: &str) -> PathBuf {
    let path =
        std::env::temp_dir().join(format!("p3c-roommap-offline-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&path);
    std::fs::create_dir_all(&path).unwrap();
    path
}

fn calibration() -> String {
    let cam = |id: usize, x: f64| {
        format!(
            r#"{{"id":{id},"width":16,"height":16,"fx":12.0,"fy":12.0,"cx":8.0,"cy":8.0,"k":[0.0,0.0,0.0,0.0],"body_from_cam":{{"t":[{x},0.0,0.0],"q":[1.0,0.0,0.0,0.0]}}}}"#
        )
    };
    format!(r#"{{"cams":[{},{}]}}"#, cam(0, -0.055), cam(1, 0.055))
}

fn blank_frame(dir: &Path, index: usize) {
    let frame = dir.join(format!("{index:06}"));
    std::fs::create_dir_all(&frame).unwrap();
    for cam in 0..2 {
        let mut pgm = b"P5\n16 16\n255\n".to_vec();
        pgm.resize(pgm.len() + 16 * 16, 0);
        std::fs::write(frame.join(format!("cam{cam}.pgm")), pgm).unwrap();
    }
}

fn args(dir: &Path, frame_count: usize, timestamps: &[i64]) -> buildcmd::Args {
    let frames = dir.join("frames");
    std::fs::create_dir_all(&frames).unwrap();
    for i in 0..frame_count {
        blank_frame(&frames, i);
    }
    let tracking = dir.join("tracking.csv");
    let mut csv = String::from("time_ns,px,py,pz,qx,qy,qz,qw\n");
    for (i, ts) in timestamps.iter().enumerate() {
        csv.push_str(&format!("{ts},0,0,{},0,0,0,1\n", i as f64 * 0.1));
    }
    std::fs::write(&tracking, csv).unwrap();
    let calib = dir.join("calib.json");
    std::fs::write(&calib, calibration()).unwrap();
    buildcmd::Args {
        frames: frames.to_string_lossy().into_owned(),
        tracking,
        calib,
        out: dir.join("map"),
        min_dist: 0.0,
        min_angle: 0.0,
    }
}

#[test]
fn build_rejects_an_all_zero_point_map_without_saving_it() {
    let dir = tmp("zero-points");
    let args = args(&dir, 3, &[0, 33_000_000, 66_000_000]);
    let out = args.out.clone();
    let error = buildcmd::run(&args).expect_err("blank images must not produce a map");
    assert!(
        error.contains("triangulated points"),
        "unexpected error: {error}"
    );
    assert!(!out.join("map.bin").exists());
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn build_rejects_directory_count_mismatch_instead_of_truncating() {
    let dir = tmp("count-mismatch");
    let args = args(&dir, 2, &[0]);
    let error = buildcmd::run(&args).expect_err("mismatched inputs must fail");
    assert!(error.contains("one-to-one"), "unexpected error: {error}");
    assert!(!args.out.join("map.bin").exists());
    let _ = std::fs::remove_dir_all(dir);
}
