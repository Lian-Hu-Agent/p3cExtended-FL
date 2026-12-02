//! Tracker pose CSV: one row per frame, `time` plus a pose. Used for offline map building and
//! relocalization from a Basalt replay (`tracking.csv`).
//!
//! Header names are matched case-insensitively. Accepted time columns: `time_ns`, `timestamp`,
//! `time`, `ts`, `t`. Pose columns: `px py pz` (or `x y z`) and `qx qy qz qw` (or `qw qx qy qz`).
//! Without a header the columns are `time px py pz qx qy qz qw`.

use crate::geom::Pose;
use std::path::Path;

/// One tracker sample.
#[derive(Clone, Debug)]
pub struct Sample {
    /// Timestamp (ns).
    pub ts_ns: i64,
    /// `world_from_body` reported by the tracker.
    pub pose: Pose,
}

fn quat_to_mat(q: [f64; 4]) -> crate::geom::Mat3 {
    let [x, y, z, w] = q;
    let n = (x * x + y * y + z * z + w * w).sqrt();
    let (x, y, z, w) = if n > 0.0 {
        (x / n, y / n, z / n, w / n)
    } else {
        (0.0, 0.0, 0.0, 1.0)
    };
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

fn col(name: &str) -> Option<usize> {
    let n = name.trim().to_ascii_lowercase();
    match n.as_str() {
        "time_ns" | "timestamp_ns" | "timestamp" | "time" | "ts" | "t" => Some(0),
        "px" | "x" | "tx" => Some(1),
        "py" | "y" | "ty" => Some(2),
        "pz" | "z" | "tz" => Some(3),
        "qx" => Some(4),
        "qy" => Some(5),
        "qz" => Some(6),
        "qw" => Some(7),
        _ => None,
    }
}

fn is_header(line: &str) -> bool {
    line.chars().any(|c| c.is_ascii_alphabetic())
}

/// Parse a CSV from a string.
pub fn parse(text: &str) -> Result<Vec<Sample>, String> {
    let mut lines = text.lines().filter(|l| {
        let t = l.trim();
        !t.is_empty() && !t.starts_with('#') && !t.starts_with("//")
    });
    let first = lines.next().ok_or("empty tracking CSV")?;
    let (mut idx, body): (Option<[Option<usize>; 8]>, Vec<&str>) = if is_header(first) {
        let mut map = [None; 8];
        for (i, name) in first.split([',', ';', '\t']).enumerate() {
            if let Some(k) = col(name) {
                map[k] = Some(i);
            }
        }
        (Some(map), lines.collect())
    } else {
        (None, std::iter::once(first).chain(lines).collect())
    };
    let mut out = Vec::with_capacity(body.len());
    for (n, line) in body.iter().enumerate() {
        let f: Vec<&str> = line.split([',', ';', '\t']).map(str::trim).collect();
        let mut get = |k: usize| -> Result<f64, String> {
            let i = match &mut idx {
                Some(map) => map[k].ok_or_else(|| format!("line {}: no column for field {k}", n + 2))?,
                None => k,
            };
            f.get(i)
                .ok_or_else(|| format!("line {}: too few columns", n + 2))?
                .parse::<f64>()
                .map_err(|e| format!("line {}: bad number: {e}", n + 2))
        };
        let ts = get(0)?;
        let p = [get(1)?, get(2)?, get(3)?];
        let q = [get(4)?, get(5)?, get(6)?, get(7)?];
        out.push(Sample {
            ts_ns: ts as i64,
            pose: Pose { r: quat_to_mat(q), t: p },
        });
    }
    Ok(out)
}

/// Load a tracking CSV from disk.
pub fn load(path: &Path) -> Result<Vec<Sample>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse(&text)
}
