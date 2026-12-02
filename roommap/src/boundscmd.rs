//! `p3c-roommap stage-bounds`: write the `pimax-stage-bounds` file read by Monado's
//! `PIMAX_STAGE_BOUNDS` hook (STAGE bounds = the play area).

use std::path::PathBuf;

/// Stage-bounds arguments.
pub struct Args {
    /// Play area width (m).
    pub width: f64,
    /// Play area depth (m).
    pub depth: f64,
    /// Monado pid (default: the pid in the head ring).
    pub pid: Option<u32>,
    /// Output file (default `$XDG_RUNTIME_DIR/pimax-stage-bounds`).
    pub file: Option<PathBuf>,
}

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

fn ring_pid() -> Option<u32> {
    let b = std::fs::read(runtime_dir().join("pimax-anchor.head")).ok()?;
    if b.len() < 16 {
        return None;
    }
    Some(u32::from_le_bytes(b[12..16].try_into().ok()?))
}

/// Run stage-bounds.
pub fn run(a: &Args) -> Result<(), String> {
    if !(0.3..=50.0).contains(&a.width) || !(0.3..=50.0).contains(&a.depth) {
        return Err("width and depth must be between 0.3 and 50 m".into());
    }
    let pid = a.pid.or_else(ring_pid).unwrap_or(0);
    if pid == 0 {
        return Err("no Monado pid: pass --pid or start Monado with PIMAX_ANCHOR=1".into());
    }
    let path = a
        .file
        .clone()
        .unwrap_or_else(|| runtime_dir().join("pimax-stage-bounds"));
    let text = format!(
        "pimax-stage-bounds 1\npid {pid}\nsize {:.3} {:.3}\n",
        a.width, a.depth
    );
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, text).map_err(|e| format!("{}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, &path).map_err(|e| format!("{}: {e}", path.display()))?;
    println!("wrote {}", path.display());
    Ok(())
}
