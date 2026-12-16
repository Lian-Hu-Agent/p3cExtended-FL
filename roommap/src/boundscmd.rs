//! `p3c-roommap stage-bounds`: write the `pimax-stage-bounds` file read by Monado's
//! `PIMAX_STAGE_BOUNDS` hook (STAGE bounds = the play area).

use crate::runtime;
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

fn ring_pid() -> Option<u32> {
    crate::headring::load_snapshot(&runtime::dir().ok()?.join("pimax-anchor.head"))
        .ok()
        .map(|s| s.pid)
        .filter(|pid| *pid != 0)
}

/// Validate all bounds inputs before creating any output.
pub fn validate(width: f64, depth: f64, pid: u32) -> Result<(), String> {
    if !width.is_finite()
        || !depth.is_finite()
        || !(0.3..=50.0).contains(&width)
        || !(0.3..=50.0).contains(&depth)
    {
        return Err("width and depth must be finite and between 0.3 and 50 m".into());
    }
    if pid == 0 {
        return Err("no Monado pid: pass --pid or start Monado with PIMAX_ANCHOR=1".into());
    }
    Ok(())
}

/// Resolve the destination without touching the filesystem output.
pub fn output_path(file: Option<&PathBuf>) -> Result<PathBuf, String> {
    match file {
        Some(p) => Ok(p.clone()),
        None => Ok(runtime::dir()?.join("pimax-stage-bounds")),
    }
}

/// Serialize validated bounds.
pub fn bounds_text(width: f64, depth: f64, pid: u32) -> Result<String, String> {
    validate(width, depth, pid)?;
    Ok(format!(
        "pimax-stage-bounds 1\npid {pid}\nsize {width:.3} {depth:.3}\n"
    ))
}

/// Run stage-bounds.
pub fn run(a: &Args) -> Result<(), String> {
    if let Some(0) = a.pid {
        return Err("pid must be non-zero".into());
    }
    let pid = a.pid.or_else(ring_pid).unwrap_or(0);
    let text = bounds_text(a.width, a.depth, pid)?;
    let path = output_path(a.file.as_ref())?;
    runtime::atomic_write(&path, text)?;
    println!("wrote {}", path.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounds_are_finite_and_pid_is_required() {
        assert!(bounds_text(f64::NAN, 2.0, 1).is_err());
        assert!(bounds_text(2.0, f64::INFINITY, 1).is_err());
        assert!(bounds_text(0.0, 2.0, 1).is_err());
        assert!(bounds_text(2.0, 2.0, 0).is_err());
        assert!(bounds_text(2.0, 2.0, 42).is_ok());
    }
}
