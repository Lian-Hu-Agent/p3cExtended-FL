//! `p3c-roommap migrate`: opt a legacy map into the current descriptor/calibration fingerprint
//! without recapturing it. Running the command is the user's explicit confirmation that the
//! headset and calibration have not changed.

use crate::{calib, map, runtime};
use std::path::{Path, PathBuf};

/// Migration arguments.
pub struct Args {
    /// Legacy map directory (or a `map.bin` path).
    pub map: PathBuf,
    /// Calibration JSON which must match the rig used to capture the map.
    pub calib: PathBuf,
}

fn directory(path: &Path) -> PathBuf {
    if path.is_dir() {
        path.to_path_buf()
    } else {
        path.parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."))
            .to_path_buf()
    }
}

/// Migrate one legacy map, preserving its original binary as `map.bin.legacy` on first migration.
pub fn run(a: &Args) -> Result<(), String> {
    let rig = calib::load(&a.calib)?;
    let mut room = map::RoomMap::load(&a.map)?;
    let dir = directory(&a.map);
    if !room.migrate_legacy_uid(&rig)? {
        println!("map is already compatible; nothing changed");
        return Ok(());
    }

    let source = if a.map.is_dir() {
        dir.join("map.bin")
    } else {
        a.map.clone()
    };
    let backup = dir.join("map.bin.legacy");
    if !backup.exists() {
        let original = std::fs::read(&source)
            .map_err(|e| format!("{}: cannot preserve legacy map: {e}", source.display()))?;
        runtime::atomic_write(&backup, original)?;
    }
    room.save(&dir).map_err(|e| e.to_string())?;
    room.validate_rig(&rig)?;
    println!(
        "migrated without recapture: {} keyframes, {} points, backup {} -> {}",
        room.keyframes.len(),
        room.points(),
        backup.display(),
        dir.join("map.bin").display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Pose;
    use crate::stereo::StereoPoint;
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT: AtomicU64 = AtomicU64::new(0);

    fn fixture(name: &str) -> (PathBuf, PathBuf) {
        let dir = std::env::temp_dir().join(format!(
            "p3c-roommap-migrate-{name}-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let calib = dir.join("calib.json");
        std::fs::write(
            &calib,
            r#"{"cams":[{"id":0,"width":8,"height":8,"fx":4.0,"fy":4.0,"cx":4.0,"cy":4.0,"k":[0,0,0,0],"body_from_cam":{"t":[0,0,0],"q":[0,0,0,1]}}]}"#,
        )
        .unwrap();
        (dir, calib)
    }

    #[test]
    fn migration_preserves_map_and_setup_and_is_idempotent() {
        let (dir, calib) = fixture("roundtrip");
        let room_dir = dir.join("room");
        let rig = calib::load(&calib).unwrap();
        let mut legacy = map::RoomMap::new("p3c", &[0]);
        legacy.sessions = 1;
        legacy
            .try_add_keyframe(
                123,
                Pose::IDENTITY,
                &[StereoPoint {
                    p_body: [1.0, 2.0, 3.0],
                    desc: [7; 32],
                    depth: 3.0,
                    ia: 0,
                }],
            )
            .unwrap();
        legacy.save(&room_dir).unwrap();
        let original = std::fs::read(room_dir.join("map.bin")).unwrap();
        let setup = b"user room setup must survive\n".to_vec();
        std::fs::write(room_dir.join("room-setup.toml"), &setup).unwrap();

        run(&Args {
            map: room_dir.clone(),
            calib: calib.clone(),
        })
        .unwrap();
        let migrated = map::RoomMap::load(&room_dir).unwrap();
        migrated.validate_rig(&rig).unwrap();
        assert_eq!(migrated.keyframes.len(), 1);
        assert_eq!(migrated.points(), 1);
        assert_eq!(migrated.keyframes[0].points[0].desc, [7; 32]);
        assert_eq!(
            std::fs::read(room_dir.join("map.bin.legacy")).unwrap(),
            original
        );
        assert_eq!(
            std::fs::read(room_dir.join("room-setup.toml")).unwrap(),
            setup
        );

        let current = std::fs::read(room_dir.join("map.bin")).unwrap();
        run(&Args {
            map: room_dir.clone(),
            calib,
        })
        .unwrap();
        assert_eq!(std::fs::read(room_dir.join("map.bin")).unwrap(), current);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn migration_rejects_camera_mismatch_and_foreign_uid() {
        let (dir, calib) = fixture("rejects");
        let rig = calib::load(&calib).unwrap();
        let mut wrong_cameras = map::RoomMap::new("p3c", &[1]);
        assert!(wrong_cameras.migrate_legacy_uid(&rig).is_err());
        assert_eq!(wrong_cameras.device_uid, "p3c");
        let mut foreign = map::RoomMap::new("some-other-rig", &[0]);
        assert!(foreign.migrate_legacy_uid(&rig).is_err());
        assert_eq!(foreign.device_uid, "some-other-rig");
        std::fs::remove_dir_all(dir).unwrap();
    }
}
