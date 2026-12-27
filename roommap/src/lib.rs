//! Room map and relocalization for Pimax Crystal on Linux.
//!
//! The room map lets a later session recognize the same room and restore the world origin, so
//! content (and SteamVR's chaperone) comes back to the same real place without redrawing it.
//!
//! Ported from [omarchyvr](https://github.com/laughtt/omarchyvr) (`rust/omarchyvr-room`), MIT/Apache-2.0:
//!
//! * [`orb`] — FAST-9 + steered BRIEF ORB features, pure Rust.
//! * [`kb4`] — Kannala-Brandt fisheye model.
//! * [`stereo`] — camera rig, undistorted pinhole views, stereo triangulation.
//! * [`pnp`] — gravity-aware 4-DoF (yaw + translation) absolute pose, RANSAC.
//! * [`map`] — the room map (stereo keyframes in room coordinates), file format, relocalization.
//! * [`geom`], [`quat`] — 3D and quaternion helpers.

pub mod applycmd;
pub mod boundscmd;
pub mod buildcmd;
pub mod calib;
pub mod frames;
pub mod geom;
pub mod headring;
pub mod joint;
pub mod kb4;
pub mod livebuildcmd;
pub mod livecmd;
pub mod map;
pub mod mapbuild;
pub mod migratecmd;
pub mod orb;
pub mod pngread;
pub mod pnp;
pub mod quat;
pub mod refine;
pub mod reloccmd;
pub mod setup;
pub mod setupcmd;
pub mod stereo;
pub mod synth;
pub mod tracking;

/// Small, dependency-free filesystem primitives shared by commands which write runtime state.
///
/// Runtime files are consumed by a live tracking process.  They must never be exposed partially
/// written, and temporary files must not be predictable shared names (which could follow an
/// attacker's symlink or let two roommap processes overwrite one another).
pub mod runtime {
    use std::collections::HashSet;
    use std::io::{Read, Write};
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT_TEMP: AtomicU64 = AtomicU64::new(0);

    /// Return the per-user runtime directory used for Monado's control files.
    pub fn dir() -> Result<PathBuf, String> {
        let dir = std::env::var_os("XDG_RUNTIME_DIR")
            .map(PathBuf::from)
            .ok_or("XDG_RUNTIME_DIR is not set; pass an explicit runtime directory environment")?;
        if !dir.is_absolute() {
            return Err("XDG_RUNTIME_DIR must be an absolute path".into());
        }
        let md = std::fs::metadata(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        if !md.is_dir() {
            return Err(format!("{}: not a directory", dir.display()));
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            if md.permissions().mode() & 0o022 != 0 {
                return Err(format!(
                    "{}: XDG_RUNTIME_DIR must not be group/world writable",
                    dir.display()
                ));
            }
        }
        Ok(dir)
    }

    /// Read at most `limit` bytes, rejecting oversized or non-terminating inputs.
    pub fn read_bounded(path: &Path, limit: u64) -> Result<Vec<u8>, String> {
        let f = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut out = Vec::new();
        f.take(limit.saturating_add(1))
            .read_to_end(&mut out)
            .map_err(|e| format!("{}: {e}", path.display()))?;
        if out.len() as u64 > limit {
            return Err(format!("{}: input exceeds {limit} bytes", path.display()));
        }
        Ok(out)
    }

    fn create_temp(target: &Path) -> Result<(PathBuf, std::fs::File), String> {
        let parent = target
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let name = target
            .file_name()
            .and_then(|s| s.to_str())
            .ok_or_else(|| format!("{}: invalid output file name", target.display()))?;
        if !parent.is_dir() {
            return Err(format!("{}: parent is not a directory", parent.display()));
        }
        for _ in 0..32 {
            let nonce = NEXT_TEMP.fetch_add(1, Ordering::Relaxed);
            let nanos = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos();
            let tmp = parent.join(format!(
                ".{name}.{}.{}.{nanos}.tmp",
                std::process::id(),
                nonce
            ));
            let mut opts = std::fs::OpenOptions::new();
            opts.write(true).create_new(true);
            #[cfg(unix)]
            {
                use std::os::unix::fs::OpenOptionsExt;
                opts.mode(0o600);
            }
            match opts.open(&tmp) {
                Ok(f) => return Ok((tmp, f)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(format!("{}: {e}", tmp.display())),
            }
        }
        Err(format!(
            "{}: could not allocate a unique temporary file",
            target.display()
        ))
    }

    fn restore(path: &Path, old: &Option<Vec<u8>>) -> Result<(), String> {
        fn replace(path: &Path, bytes: &[u8]) -> Result<(), String> {
            let (tmp, mut f) = create_temp(path)?;
            let result = f
                .write_all(bytes)
                .and_then(|_| f.sync_all())
                .map_err(|e| format!("{}: {e}", tmp.display()));
            drop(f);
            if let Err(e) = result {
                let _ = std::fs::remove_file(&tmp);
                return Err(e);
            }
            if let Err(e) = std::fs::rename(&tmp, path) {
                let _ = std::fs::remove_file(&tmp);
                return Err(format!("{}: rollback replace failed: {e}", path.display()));
            }
            Ok(())
        }

        match old {
            // Do not prevalidate or preserve the uncommitted current output during rollback. In
            // particular, a just-renamed payload may exceed the normal input limit.
            Some(bytes) => replace(path, bytes),
            None => match std::fs::remove_file(path) {
                Ok(()) => Ok(()),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
                Err(e) => Err(format!("{}: rollback remove failed: {e}", path.display())),
            },
        }
    }

    /// Atomically replace one file with `contents`.
    pub fn atomic_write(path: &Path, contents: impl AsRef<[u8]>) -> Result<(), String> {
        atomic_commit(&[(path.to_path_buf(), contents.as_ref().to_vec())])
    }

    /// Commit a small group of output files, rolling back already-renamed files on failure.
    ///
    /// All temporary files are completely written and synced before the first rename.  This is a
    /// rollback guard, not a cross-file atomic filesystem transaction; callers must still include
    /// the destination pid/generation in runtime payloads so a different writer ignores them.
    pub fn atomic_commit(files: &[(PathBuf, Vec<u8>)]) -> Result<(), String> {
        atomic_commit_with_limit(files, 256 * 1024 * 1024)
    }

    fn atomic_commit_with_limit(
        files: &[(PathBuf, Vec<u8>)],
        max_existing_bytes: u64,
    ) -> Result<(), String> {
        let mut unique = HashSet::new();
        for (path, bytes) in files {
            if bytes.len() as u64 > max_existing_bytes {
                return Err(format!(
                    "{}: new output exceeds {max_existing_bytes} bytes; nothing was written",
                    path.display()
                ));
            }
            if !unique.insert(path.clone()) {
                return Err(format!("{}: duplicate transaction output", path.display()));
            }
            // Read old state before exposing any new state so a later failure can be rolled back.
            match std::fs::symlink_metadata(path) {
                Ok(md) if md.file_type().is_symlink() || !md.is_file() => {
                    return Err(format!(
                        "{}: output must be a regular, non-symlink file",
                        path.display()
                    ))
                }
                Ok(md) if md.len() > max_existing_bytes => {
                    return Err(format!("{}: existing output is too large", path.display()))
                }
                Ok(_) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => return Err(format!("{}: {e}", path.display())),
            }
        }

        // Preserve every old output before creating even a temporary file.  A bad later path can
        // therefore never leave temporary clutter or alter an earlier destination.
        let mut old_states = Vec::with_capacity(files.len());
        for (target, _) in files {
            let old = match std::fs::File::open(target) {
                Ok(f) => {
                    let mut old = Vec::new();
                    f.take(max_existing_bytes.saturating_add(1))
                        .read_to_end(&mut old)
                        .map_err(|e| {
                            format!("{}: cannot preserve old output: {e}", target.display())
                        })?;
                    if old.len() as u64 > max_existing_bytes {
                        return Err(format!(
                            "{}: existing output grew beyond the limit",
                            target.display()
                        ));
                    }
                    Some(old)
                }
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
                Err(e) => {
                    return Err(format!(
                        "{}: cannot preserve old output: {e}",
                        target.display()
                    ))
                }
            };
            old_states.push(old);
        }

        struct Pending {
            target: PathBuf,
            tmp: PathBuf,
            old: Option<Vec<u8>>,
        }
        let mut pending: Vec<Pending> = Vec::new();
        for ((target, bytes), old) in files.iter().zip(old_states) {
            let (tmp, mut f) = match create_temp(target) {
                Ok(v) => v,
                Err(e) => {
                    for p in &pending {
                        let _ = std::fs::remove_file(&p.tmp);
                    }
                    return Err(e);
                }
            };
            let result = f
                .write_all(bytes)
                .and_then(|_| f.sync_all())
                .map_err(|e| format!("{}: {e}", tmp.display()));
            drop(f);
            if let Err(e) = result {
                let _ = std::fs::remove_file(&tmp);
                for p in &pending {
                    let _ = std::fs::remove_file(&p.tmp);
                }
                return Err(e);
            }
            pending.push(Pending {
                target: target.clone(),
                tmp,
                old,
            });
        }

        for (index, p) in pending.iter().enumerate() {
            if let Err(e) = std::fs::rename(&p.tmp, &p.target) {
                let mut rollback_errors = Vec::new();
                for old in pending[..index].iter().rev() {
                    if let Err(re) = restore(&old.target, &old.old) {
                        rollback_errors.push(re);
                    }
                }
                for left in pending.iter().skip(index) {
                    let _ = std::fs::remove_file(&left.tmp);
                }
                let mut msg = format!("{}: commit failed: {e}", p.target.display());
                if !rollback_errors.is_empty() {
                    msg.push_str(&format!(
                        "; rollback errors: {}",
                        rollback_errors.join("; ")
                    ));
                }
                return Err(msg);
            }
        }
        Ok(())
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        fn test_dir(name: &str) -> PathBuf {
            let dir = std::env::temp_dir().join(format!(
                "p3c-runtime-unit-{name}-{}-{}",
                std::process::id(),
                NEXT_TEMP.fetch_add(1, Ordering::Relaxed)
            ));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            dir
        }

        #[test]
        fn oversized_new_payload_is_rejected_before_any_rename() {
            let dir = test_dir("payload-limit");
            let target = dir.join("map.bin");
            std::fs::write(&target, b"old").unwrap();
            let err = atomic_commit_with_limit(&[(target.clone(), vec![0; 9])], 8).unwrap_err();
            assert!(err.contains("new output exceeds"), "{err}");
            assert_eq!(std::fs::read(&target).unwrap(), b"old");
            assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
            std::fs::remove_dir_all(dir).unwrap();
        }

        #[cfg(unix)]
        #[test]
        fn rollback_replace_does_not_prevalidate_the_uncommitted_output() {
            let dir = test_dir("rollback-replace");
            let target = dir.join("offset");
            let elsewhere = dir.join("elsewhere");
            std::fs::write(&elsewhere, b"must not change").unwrap();
            std::os::unix::fs::symlink(&elsewhere, &target).unwrap();
            restore(&target, &Some(b"old offset".to_vec())).unwrap();
            let md = std::fs::symlink_metadata(&target).unwrap();
            assert!(md.is_file() && !md.file_type().is_symlink());
            assert_eq!(std::fs::read(&target).unwrap(), b"old offset");
            assert_eq!(std::fs::read(&elsewhere).unwrap(), b"must not change");
            std::fs::remove_dir_all(dir).unwrap();
        }
    }
}
