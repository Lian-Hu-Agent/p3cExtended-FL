//! `p3c-roommap apply`: write the `pimax-anchor.offset` file that Monado (`PIMAX_ANCHOR=1`)
//! applies to the head pose.

use crate::geom::{self, Pose};
use crate::quat::{mat_of, quat_of, qyaw};
use crate::runtime;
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

fn ring_pid() -> Option<u32> {
    let dir = runtime::dir().ok()?;
    crate::headring::load_snapshot(&dir.join("pimax-anchor.head"))
        .ok()
        .map(|s| s.pid)
        .filter(|pid| *pid != 0)
}

fn parse_result(text: &str) -> Result<(f64, [f64; 3]), String> {
    let mut yaw = None;
    let mut t: [Option<f64>; 3] = [None, None, None];
    let mut optional = std::collections::HashMap::<String, f64>::new();
    for (line_no, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let Some((k, v)) = line.split_once('=') else {
            return Err(format!("result line {}: expected key = value", line_no + 1));
        };
        if v.contains('=') {
            return Err(format!(
                "result line {}: too many `=` separators",
                line_no + 1
            ));
        }
        let key = k.trim();
        let val: f64 = v
            .trim()
            .parse()
            .map_err(|e| format!("bad value for `{key}`: {e}"))?;
        if !val.is_finite() {
            return Err(format!("{key}: value must be finite"));
        }
        let slot = match key {
            "yaw" => &mut yaw,
            "tx" => &mut t[0],
            "ty" => &mut t[1],
            "tz" => &mut t[2],
            "px" | "py" | "pz" | "qx" | "qy" | "qz" | "qw" | "frames" => {
                if optional.insert(key.to_string(), val).is_some() {
                    return Err(format!("{key}: duplicate field"));
                }
                continue;
            }
            _ => {
                return Err(format!(
                    "result line {}: unknown field `{key}`",
                    line_no + 1
                ))
            }
        };
        if slot.replace(val).is_some() {
            return Err(format!("{key}: duplicate field"));
        }
    }
    let yaw = yaw.ok_or("result is missing `yaw`")?;
    if yaw.abs() > 2.0 * std::f64::consts::PI {
        return Err("yaw is outside the supported -2pi..2pi range".into());
    }
    let mut out = [0.0; 3];
    for (i, name) in ["tx", "ty", "tz"].iter().enumerate() {
        out[i] = t[i].ok_or_else(|| format!("result is missing `{name}`"))?;
        if out[i].abs() > 1000.0 {
            return Err(format!("{name}: translation exceeds 1000 m"));
        }
    }
    for (required, alias, value) in [
        ("tx", "px", out[0]),
        ("ty", "py", out[1]),
        ("tz", "pz", out[2]),
    ] {
        if let Some(alias_value) = optional.get(alias) {
            if alias_value != &value {
                return Err(format!("{alias} disagrees with required field {required}"));
            }
        }
    }
    let q_keys = ["qx", "qy", "qz", "qw"];
    let q_count = q_keys.iter().filter(|k| optional.contains_key(**k)).count();
    if q_count != 0 {
        if q_count != 4 {
            return Err("result quaternion must contain qx, qy, qz and qw".into());
        }
        let q = [
            optional["qx"],
            optional["qy"],
            optional["qz"],
            optional["qw"],
        ];
        let norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !norm.is_finite() || (norm - 1.0).abs() > 1e-4 {
            return Err("result quaternion must have unit norm".into());
        }
        let expected = qyaw(yaw);
        let dot: f64 = q.iter().zip(expected.iter()).map(|(a, b)| a * b).sum();
        if dot.abs() < 1.0 - 1e-4 {
            return Err("result quaternion disagrees with yaw".into());
        }
    }
    if let Some(frames) = optional.get("frames") {
        if *frames < 1.0 || frames.fract() != 0.0 {
            return Err("frames must be a positive integer".into());
        }
    }
    Ok((yaw, out))
}

/// Validate the rigid transform before it is printed or exposed to Monado.
pub fn validate_pose(pose: &Pose) -> Result<(), String> {
    if !pose.t.iter().all(|v| v.is_finite() && v.abs() <= 1000.0) {
        return Err("offset translation must be finite and within 1000 m".into());
    }
    if !pose.r.iter().flatten().all(|v| v.is_finite()) {
        return Err("offset rotation contains a non-finite value".into());
    }
    if geom::orthonormality_error(&pose.r) > 1e-4 || (geom::det(&pose.r) - 1.0).abs() > 1e-4 {
        return Err("offset rotation is not a proper rigid rotation".into());
    }
    let q = quat_of(&pose.r);
    let q_norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !q.iter().all(|v| v.is_finite()) || !q_norm.is_finite() || (q_norm - 1.0).abs() > 1e-4 {
        return Err("offset quaternion is invalid".into());
    }
    Ok(())
}

/// The text of an offset file for Monado pid `pid`.
pub fn offset_text(pose: &Pose, pid: u32) -> String {
    let q = quat_of(&pose.r);
    format!(
        "pimax-anchor-offset 1\npid {pid}\npose {} {} {} {} {} {} {}\n",
        pose.t[0], pose.t[1], pose.t[2], q[0], q[1], q[2], q[3]
    )
}

/// Default offset destination.
pub fn offset_path() -> Result<PathBuf, String> {
    Ok(runtime::dir()?.join("pimax-anchor.offset"))
}

/// Write the offset atomically to `$XDG_RUNTIME_DIR/pimax-anchor.offset`.
pub fn write_offset(pose: &Pose, pid: u32) -> Result<PathBuf, String> {
    if pid == 0 {
        return Err("offset pid must be non-zero".into());
    }
    validate_pose(pose)?;
    let path = offset_path()?;
    runtime::atomic_write(&path, offset_text(pose, pid))?;
    Ok(path)
}

/// Run apply.
pub fn run(a: &Args) -> Result<(), String> {
    let bytes = runtime::read_bounded(&a.result, 64 * 1024)?;
    let text = String::from_utf8(bytes).map_err(|_| "result is not valid UTF-8".to_string())?;
    let (yaw, t) = parse_result(&text)?;
    let pose = Pose {
        r: mat_of(qyaw(yaw)),
        t,
    };
    validate_pose(&pose)?;
    if let Some(0) = a.pid {
        return Err("pid must be non-zero".into());
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn result_requires_exact_finite_fields() {
        assert!(parse_result("").is_err());
        assert!(parse_result("yaw=0\ntx=1\nty=2\n").is_err());
        assert!(parse_result("yaw=0\ntx=1\nty=2\ntz=3\nunknown=1\n").is_err());
        assert!(parse_result("yaw=0\ntx=1\nty=2\ntz=3\npx=2\n").is_err());
        assert!(parse_result("yaw=0\ntx=1\nty=2\ntz=3\npx=1\npx=1\n").is_err());
        assert!(parse_result("yaw=0\nyaw=1\ntx=1\nty=2\ntz=3\n").is_err());
        assert!(parse_result("yaw=NaN\ntx=1\nty=2\ntz=3\n").is_err());
        assert!(parse_result("garbage\nyaw=0\ntx=1\nty=2\ntz=3\n").is_err());
        let (yaw, t) = parse_result("yaw=0.25\ntx=1\nty=2\ntz=3\n").unwrap();
        assert_eq!(yaw, 0.25);
        assert_eq!(t, [1.0, 2.0, 3.0]);
    }

    #[test]
    fn non_finite_pose_cannot_be_written() {
        let p = Pose {
            r: geom::IDENTITY,
            t: [f64::NAN, 0.0, 0.0],
        };
        assert!(validate_pose(&p).is_err());
        assert!(write_offset(&p, 123).is_err());
    }
}
