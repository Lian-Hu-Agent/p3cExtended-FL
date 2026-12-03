//! Reader for the raw head-pose ring written by `pimax_p3c` when `PIMAX_ANCHOR=1`.
//!
//! 16-byte header (u32 magic `0x434E4150`, u32 version 1, u32 seq, u32 pid) then 128 slots of 40
//! bytes: `ts_ns u64`, `pos f32[3]`, `quat f32[4]` (x y z w), `flags u32` (bit 0 = position valid).
//! Slots are round robin; empty ones have `ts_ns == 0`.

use crate::geom::{self, Pose};
use std::path::Path;

const MAGIC: u32 = 0x434E_4150;
const SLOTS: usize = 128;
const HDR: usize = 16;
const SLOT: usize = 40;

/// One head sample.
#[derive(Clone, Debug)]
pub struct Sample {
    /// Host timestamp (ns).
    pub ts_ns: i64,
    /// `world_from_head` (slam frame, before the room offset).
    pub pose: Pose,
    /// Position valid.
    pub valid: bool,
}

fn quat_to_mat(q: [f64; 4]) -> geom::Mat3 {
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

/// Load the ring; the samples are sorted by time.
pub fn load(path: &Path) -> Result<Vec<Sample>, String> {
    let b = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if b.len() < HDR {
        return Err(format!("{}: short header", path.display()));
    }
    let u32at = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap());
    if u32at(0) != MAGIC || u32at(4) != 1 {
        return Err(format!("{}: not a head ring", path.display()));
    }
    let f32at = |o: usize| f32::from_le_bytes(b[o..o + 4].try_into().unwrap()) as f64;
    let mut out = Vec::new();
    for i in 0..SLOTS {
        let o = HDR + i * SLOT;
        if b.len() < o + SLOT {
            break;
        }
        let ts = u64::from_le_bytes(b[o..o + 8].try_into().unwrap());
        if ts == 0 {
            continue;
        }
        let p = [f32at(o + 8), f32at(o + 12), f32at(o + 16)];
        let q = [f32at(o + 20), f32at(o + 24), f32at(o + 28), f32at(o + 32)];
        let flags = u32at(o + 36);
        out.push(Sample {
            ts_ns: ts as i64,
            pose: Pose {
                r: quat_to_mat(q),
                t: p,
            },
            valid: flags & 1 != 0,
        });
    }
    out.sort_by_key(|s| s.ts_ns);
    Ok(out)
}

/// The sample closest to `ts_ns` within `tol_ns`.
pub fn nearest<'a>(samples: &'a [Sample], ts_ns: i64, tol_ns: i64) -> Option<&'a Sample> {
    let idx = samples.partition_point(|s| s.ts_ns < ts_ns);
    let mut best: Option<&Sample> = None;
    for j in idx.saturating_sub(1)..=(idx + 1).min(samples.len().saturating_sub(1)) {
        if let Some(s) = samples.get(j) {
            if (s.ts_ns - ts_ns).abs() <= tol_ns {
                let better = best.map_or(true, |b| (s.ts_ns - ts_ns).abs() < (b.ts_ns - ts_ns).abs());
                if better {
                    best = Some(s);
                }
            }
        }
    }
    best
}
