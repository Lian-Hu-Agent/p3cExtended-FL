//! `p3c-roommap apply`: write the `pimax-anchor.offset` file that Monado (`PIMAX_ANCHOR=1`)
//! applies to the head pose.

use crate::geom::Pose;
use crate::quat::{mat_of, qyaw, quat_of};
use std::path::PathBuf;

/// Apply arguments.
pub struct Args {
    /// Result file written by `relocalize`.
    pub result: PathBuf,
    /// Monado pid (default: the pid in the head ring, if present).
    pub pid: Option<u32>,
    /// Print the offset without writing it.
    pub dry_run: bool,
}

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

fn ring_pid() -> Option<u32> {
    let p = runtime_dir().join("pimax-anchor.head");
    let b = std::fs::read(p).ok()?;
    if b.len() < 16 {
        return None;
    }
    Some(u32::from_le_bytes(b[12..16].try_into().ok()?))
}

fn parse_result(text: &str) -> Result<(f64, [f64; 3]), String> {
    let mut yaw = 0.0;
    let mut t = [0.0; 3];
    for line in text.lines() {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let val: f64 = v
            .trim()
            .parse()
            .map_err(|e| format!("bad value for `{}`: {e}", k.trim()))?;
        match k.trim() {
            "yaw" => yaw = val,
            "tx" | "px" => t[0] = val,
            "ty" | "py" => t[1] = val,
            "tz" | "pz" => t[2] = val,
            _ => {}
        }
    }
    Ok((yaw, t))
}

/// The text of an offset file for Monado pid `pid`.
pub fn offset_text(pose: &Pose, pid: u32) -> String {
    let q = quat_of(&pose.r);
    format!(
        "pimax-anchor-offset 1\npid {pid}\npose {} {} {} {} {} {} {}\n",
        pose.t[0], pose.t[1], pose.t[2], q[0], q[1], q[2], q[3]
    )
}

/// Write the offset atomically to `$XDG_RUNTIME_DIR/pimax-anchor.offset`.
pub fn write_offset(pose: &Pose, pid: u32) -> Result<PathBuf, String> {
    let path = runtime_dir().join("pimax-anchor.offset");
    let tmp = runtime_dir().join("pimax-anchor.offset.tmp");
    std::fs::write(&tmp, offset_text(pose, pid)).map_err(|e| format!("{}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, &path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(path)
}

/// Run apply.
pub fn run(a: &Args) -> Result<(), String> {
    let text = std::fs::read_to_string(&a.result)
        .map_err(|e| format!("{}: {e}", a.result.display()))?;
    let (yaw, t) = parse_result(&text)?;
    let pose = Pose {
        r: mat_of(qyaw(yaw)),
        t,
    };
    let pid = a.pid.or_else(ring_pid).unwrap_or(0);
    if a.dry_run {
        print!("{}", offset_text(&pose, pid));
        return Ok(());
    }
    if pid == 0 {
        return Err("no Monado pid: pass --pid or start Monado with PIMAX_ANCHOR=1".into());
    }
    let path = write_offset(&pose, pid)?;
    println!("wrote {}", path.display());
    Ok(())
}
