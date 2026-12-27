//! Regression tests for runtime-file atomicity and commit prevalidation.

use p3c_roommap::runtime;
use p3c_roommap::{calib, headring, livecmd, map};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

static NEXT: AtomicU64 = AtomicU64::new(0);

fn tmp(name: &str) -> PathBuf {
    let p = std::env::temp_dir().join(format!(
        "p3c-roommap-runtime-{name}-{}-{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    if p.exists() {
        std::fs::remove_dir_all(&p).unwrap();
    }
    std::fs::create_dir_all(&p).unwrap();
    p
}

#[test]
fn atomic_write_uses_unique_files_even_for_tmp_suffixed_target() {
    let dir = tmp("atomic");
    let target = dir.join("bounds.tmp");
    std::fs::write(&target, "old").unwrap();
    runtime::atomic_write(&target, "new bounds\n").unwrap();
    assert_eq!(std::fs::read_to_string(&target).unwrap(), "new bounds\n");
    assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn concurrent_writers_never_expose_partial_or_mixed_contents() {
    let dir = tmp("concurrent");
    let target = Arc::new(dir.join("pimax-anchor.offset"));
    let mut threads = Vec::new();
    for i in 0..8 {
        let target = Arc::clone(&target);
        threads.push(std::thread::spawn(move || {
            let text = format!(
                "pimax-anchor-offset 1\npid {}\npose {i} 0 0 0 0 0 1\n",
                i + 1
            );
            runtime::atomic_write(&target, text).unwrap();
        }));
    }
    for t in threads {
        t.join().unwrap();
    }
    let got = std::fs::read_to_string(target.as_ref()).unwrap();
    assert!(got.starts_with("pimax-anchor-offset 1\npid "));
    assert!(got.ends_with(" 0 0 0 0 0 1\n"));
    assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn invalid_later_output_leaves_all_previous_files_unchanged() {
    let dir = tmp("rollback");
    let setup = dir.join("room-setup.toml");
    let offset = dir.join("pimax-anchor.offset");
    let blocked = dir.join("bounds-is-a-directory");
    std::fs::write(&setup, "old setup").unwrap();
    std::fs::write(&offset, "old offset").unwrap();
    std::fs::create_dir(&blocked).unwrap();
    let result = runtime::atomic_commit(&[
        (setup.clone(), b"new setup".to_vec()),
        (offset.clone(), b"new offset".to_vec()),
        (blocked, b"new bounds".to_vec()),
    ]);
    assert!(result.is_err());
    assert_eq!(std::fs::read_to_string(setup).unwrap(), "old setup");
    assert_eq!(std::fs::read_to_string(offset).unwrap(), "old offset");
    assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 3);
    std::fs::remove_dir_all(dir).unwrap();
}

fn live_rig_and_map() -> (p3c_roommap::stereo::Rig, map::RoomMap) {
    let rig = calib::parse(
        r#"{"cams":[{"id":0,"width":8,"height":8,"fx":4.0,"fy":4.0,"cx":4.0,"cy":4.0,"k":[0,0,0,0],"body_from_cam":{"t":[0,0,0],"q":[0,0,0,1]}}]}"#,
    )
    .unwrap();
    let map = map::RoomMap::new(&map::rig_device_uid(&rig), &[0]);
    (rig, map)
}

fn frame_ring(pid: u32, sequence: u32, frame_sequence: u32, ts_ns: i64) -> Vec<u8> {
    let mut b = vec![0u8; 32 + 72 + 64];
    b[0..4].copy_from_slice(&0x3346_4350u32.to_le_bytes());
    b[4..8].copy_from_slice(&2u32.to_le_bytes());
    b[8..12].copy_from_slice(&sequence.to_le_bytes());
    b[12..16].copy_from_slice(&pid.to_le_bytes());
    b[16..20].copy_from_slice(&1u32.to_le_bytes());
    b[20..24].copy_from_slice(&8u32.to_le_bytes());
    b[24..28].copy_from_slice(&8u32.to_le_bytes());
    b[28..32].copy_from_slice(&1u32.to_le_bytes());
    b[32..40].copy_from_slice(&ts_ns.to_le_bytes());
    b[40..44].copy_from_slice(&frame_sequence.to_le_bytes());
    b[44..48].copy_from_slice(&1u32.to_le_bytes());
    for (i, v) in [0.0f64, 1.6, 0.0, 0.0, 0.0, 0.0, 1.0].iter().enumerate() {
        b[48 + i * 8..56 + i * 8].copy_from_slice(&v.to_le_bytes());
    }
    b
}

fn head_ring(pid: u32, sequence: u32, ts_ns: i64) -> Vec<u8> {
    let mut b = vec![0u8; 16 + 128 * 40];
    b[0..4].copy_from_slice(&0x434e_4150u32.to_le_bytes());
    b[4..8].copy_from_slice(&1u32.to_le_bytes());
    b[8..12].copy_from_slice(&sequence.to_le_bytes());
    b[12..16].copy_from_slice(&pid.to_le_bytes());
    b[16..24].copy_from_slice(&ts_ns.to_le_bytes());
    // xyzw identity at the first slot, position and orientation are valid.
    for (i, v) in [0.0f32, 1.6, 0.0].iter().enumerate() {
        b[24 + i * 4..28 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    for (i, v) in [0.0f32, 0.0, 0.0, 1.0].iter().enumerate() {
        b[36 + i * 4..40 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    b[16 + 36..16 + 40].copy_from_slice(&3u32.to_le_bytes());
    b
}

#[test]
fn live_capture_rejects_preexisting_frames_as_fresh() {
    let dir = tmp("stale-live");
    let frames = dir.join("frames.bin");
    let head = dir.join("head.bin");
    std::fs::write(&frames, frame_ring(42, 2, 1, 1_000)).unwrap();
    std::fs::write(&head, head_ring(42, 2, 1_000)).unwrap();
    let (rig, map) = live_rig_and_map();
    let err = livecmd::relocalize_live(&map, &rig, &frames, &head, 0.08, 3).unwrap_err();
    assert!(err.contains("no fresh same-pid frames"), "{err}");
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn live_capture_discards_the_round_on_pid_switch() {
    let dir = tmp("pid-switch");
    let frames = dir.join("frames.bin");
    let head = dir.join("head.bin");
    std::fs::write(&frames, frame_ring(42, 2, 1, 1_000)).unwrap();
    std::fs::write(&head, head_ring(42, 2, 1_000)).unwrap();
    let (rig, map) = live_rig_and_map();
    let frames_writer = frames.clone();
    let head_writer = head.clone();
    let writer = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(60));
        std::fs::write(&head_writer, head_ring(43, 4, 2_000)).unwrap();
        std::fs::write(&frames_writer, frame_ring(43, 4, 2, 2_000)).unwrap();
    });
    let err = livecmd::relocalize_live(&map, &rig, &frames, &head, 0.3, 3).unwrap_err();
    writer.join().unwrap();
    assert!(
        err.contains("generation changed") || err.contains("restarted"),
        "{err}"
    );
    let snapshot = headring::load_snapshot(&head).unwrap();
    assert_eq!(snapshot.pid, 43);
    std::fs::remove_dir_all(dir).unwrap();
}
