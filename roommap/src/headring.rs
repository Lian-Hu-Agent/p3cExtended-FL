//! Reader for the raw head-pose ring written by `pimax_p3c` when `PIMAX_ANCHOR=1`.
//!
//! 16-byte header (u32 magic `0x434E4150`, u32 version 1, u32 seq, u32 pid) then 128 slots of 40
//! bytes: `ts_ns u64`, `pos f32[3]`, `quat f32[4]` (x y z w), `flags u32`.  The global sequence is
//! odd while a slot is being written.  Bit 0 records position validity and bit 1 records
//! orientation validity.  Both flags are required; a finite, non-zero quaternion is also checked
//! before any pose reaches mapping or relocalization.

use crate::geom::{self, Pose};
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;

const MAGIC: u32 = 0x434E_4150;
const SLOTS: usize = 128;
const HDR: usize = 16;
const SLOT: usize = 40;
const RING_LEN: usize = HDR + SLOTS * SLOT;
const READ_ATTEMPTS: usize = 16;

/// One head sample.
#[derive(Clone, Debug)]
pub struct Sample {
    /// Host timestamp (ns).
    pub ts_ns: i64,
    /// `world_from_head` (slam frame, before the room offset).
    pub pose: Pose,
    /// Position and orientation are both valid and safe to consume.
    pub valid: bool,
    /// Position-valid flag and finite position.
    pub position_valid: bool,
    /// Orientation-valid flag and a finite, non-zero, proper quaternion.
    pub orientation_valid: bool,
}

/// A stable, same-writer snapshot of the complete head ring.
#[derive(Clone, Debug)]
pub struct Snapshot {
    /// Monado process which wrote this ring.
    pub pid: u32,
    /// Even, stable global sequence from the ring header.
    pub sequence: u32,
    /// Samples sorted by timestamp.
    pub samples: Vec<Sample>,
}

/// Descriptive alias for users which also handle frame snapshots.
pub type HeadSnapshot = Snapshot;

fn quat_to_mat(q: [f64; 4]) -> Option<geom::Mat3> {
    if !q.iter().all(|v| v.is_finite()) {
        return None;
    }
    let [x, y, z, w] = q;
    let n2 = x * x + y * y + z * z + w * w;
    let n = n2.sqrt();
    if !n.is_finite() || !(1e-6..=1e6).contains(&n) {
        return None;
    }
    let (x, y, z, w) = (x / n, y / n, z / n, w / n);
    let r = [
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
    ];
    (r.iter().flatten().all(|v| v.is_finite())
        && geom::orthonormality_error(&r) < 1e-5
        && (geom::det(&r) - 1.0).abs() < 1e-5)
        .then_some(r)
}

fn decode_header(b: &[u8]) -> Result<(u32, u32), String> {
    if b.len() < HDR {
        return Err("short head-ring header".into());
    }
    let magic = u32::from_le_bytes(b[0..4].try_into().unwrap());
    let version = u32::from_le_bytes(b[4..8].try_into().unwrap());
    if magic != MAGIC || version != 1 {
        return Err("not a version-1 head ring".into());
    }
    let sequence = u32::from_le_bytes(b[8..12].try_into().unwrap());
    let pid = u32::from_le_bytes(b[12..16].try_into().unwrap());
    if pid == 0 {
        return Err("head ring has pid 0".into());
    }
    Ok((sequence, pid))
}

fn header(b: &[u8]) -> Result<(u32, u32), String> {
    let (sequence, pid) = decode_header(b)?;
    if sequence & 1 != 0 {
        return Err("head ring is being written".into());
    }
    Ok((sequence, pid))
}

fn parse(path: &Path, b: &[u8]) -> Result<Snapshot, String> {
    let (sequence, pid) = header(b).map_err(|e| format!("{}: {e}", path.display()))?;
    if b.len() != RING_LEN {
        return Err(format!(
            "{}: expected {RING_LEN} bytes, got {}",
            path.display(),
            b.len()
        ));
    }
    let u32at = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap());
    let f32at = |o: usize| f32::from_le_bytes(b[o..o + 4].try_into().unwrap()) as f64;
    let mut out = Vec::new();
    for i in 0..SLOTS {
        let o = HDR + i * SLOT;
        let ts = u64::from_le_bytes(b[o..o + 8].try_into().unwrap());
        if ts == 0 {
            continue;
        }
        let ts_ns =
            i64::try_from(ts).map_err(|_| format!("{}: timestamp exceeds i64", path.display()))?;
        let p = [f32at(o + 8), f32at(o + 12), f32at(o + 16)];
        let q = [f32at(o + 20), f32at(o + 24), f32at(o + 28), f32at(o + 32)];
        let flags = u32at(o + 36);
        let position_valid = flags & 1 != 0 && p.iter().all(|v| v.is_finite());
        let orientation = quat_to_mat(q);
        let orientation_valid = flags & 2 != 0 && orientation.is_some();
        let r = orientation.unwrap_or(geom::IDENTITY);
        out.push(Sample {
            ts_ns,
            pose: Pose {
                r,
                t: if position_valid { p } else { [0.0; 3] },
            },
            valid: position_valid && orientation_valid,
            position_valid,
            orientation_valid,
        });
    }
    out.sort_by_key(|s| s.ts_ns);
    Ok(Snapshot {
        pid,
        sequence,
        samples: out,
    })
}

fn read_snapshot(f: &mut std::fs::File, path: &Path) -> Result<Option<Snapshot>, String> {
    let mut before = [0u8; HDR];
    f.read_exact(&mut before)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    let (seq_before, pid_before) =
        decode_header(&before).map_err(|e| format!("{}: {e}", path.display()))?;
    if seq_before & 1 != 0 {
        return Ok(None);
    }

    f.seek(SeekFrom::Start(0))
        .map_err(|e| format!("{}: {e}", path.display()))?;
    let mut b = Vec::with_capacity(RING_LEN);
    f.by_ref()
        .take((RING_LEN + 1) as u64)
        .read_to_end(&mut b)
        .map_err(|e| format!("{}: {e}", path.display()))?;

    let mut after = [0u8; HDR];
    f.seek(SeekFrom::Start(0))
        .map_err(|e| format!("{}: {e}", path.display()))?;
    f.read_exact(&mut after)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    let (seq_after, pid_after) =
        decode_header(&after).map_err(|e| format!("{}: unstable header: {e}", path.display()))?;
    let (seq_body, pid_body) = decode_header(&b).map_err(|e| format!("{}: {e}", path.display()))?;
    if seq_body & 1 != 0 || seq_after & 1 != 0 {
        return Ok(None);
    }
    if seq_before != seq_body
        || seq_body != seq_after
        || pid_before != pid_body
        || pid_body != pid_after
    {
        return Ok(None);
    }
    parse(path, &b).map(Some)
}

/// Load a stable snapshot, retrying transient writer busy states and sequence/pid changes.
pub fn load_snapshot(path: &Path) -> Result<Snapshot, String> {
    let mut f = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    for attempt in 0..READ_ATTEMPTS {
        f.seek(SeekFrom::Start(0))
            .map_err(|e| format!("{}: {e}", path.display()))?;
        if let Some(snapshot) = read_snapshot(&mut f, path)? {
            return Ok(snapshot);
        }
        if attempt + 1 < READ_ATTEMPTS {
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }
    Err(format!(
        "{}: head ring did not reach a stable even sequence after {READ_ATTEMPTS} attempts",
        path.display()
    ))
}

/// Load the samples from a stable snapshot.
pub fn load(path: &Path) -> Result<Vec<Sample>, String> {
    Ok(load_snapshot(path)?.samples)
}

/// The sample closest to `ts_ns` within `tol_ns`.
pub fn nearest(samples: &[Sample], ts_ns: i64, tol_ns: i64) -> Option<&Sample> {
    if samples.is_empty() || tol_ns < 0 {
        return None;
    }
    let idx = samples.partition_point(|s| s.ts_ns < ts_ns);
    let mut best: Option<&Sample> = None;
    for j in [idx.checked_sub(1), Some(idx), idx.checked_add(1)]
        .into_iter()
        .flatten()
    {
        if let Some(s) = samples.get(j) {
            let distance = s.ts_ns.abs_diff(ts_ns);
            if distance <= tol_ns as u64 && best.is_none_or(|b| distance < b.ts_ns.abs_diff(ts_ns))
            {
                best = Some(s);
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn ring(sequence: u32, pid: u32) -> Vec<u8> {
        let mut b = vec![0u8; RING_LEN];
        b[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        b[4..8].copy_from_slice(&1u32.to_le_bytes());
        b[8..12].copy_from_slice(&sequence.to_le_bytes());
        b[12..16].copy_from_slice(&pid.to_le_bytes());
        b
    }

    fn sample(b: &mut [u8], slot: usize, ts: i64, q: [f32; 4], flags: u32) {
        let o = HDR + slot * SLOT;
        b[o..o + 8].copy_from_slice(&ts.to_le_bytes());
        b[o + 8..o + 20].copy_from_slice(&[0.0f32; 3].map(f32::to_le_bytes).concat());
        for (i, v) in q.iter().enumerate() {
            b[o + 20 + i * 4..o + 24 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        b[o + 36..o + 40].copy_from_slice(&flags.to_le_bytes());
    }

    #[test]
    fn snapshot_requires_stable_even_sequence_and_pid() {
        let path = std::env::temp_dir().join(format!(
            "p3c-headring-{}-{:?}.bin",
            std::process::id(),
            std::thread::current().id()
        ));
        let mut b = ring(2, 42);
        sample(&mut b, 0, 100, [0.0, 0.0, 0.0, 1.0], 3);
        std::fs::write(&path, &b).unwrap();
        let s = load_snapshot(&path).unwrap();
        assert_eq!((s.pid, s.sequence), (42, 2));
        assert!(s.samples[0].valid);
        b[8..12].copy_from_slice(&3u32.to_le_bytes());
        std::fs::write(&path, &b).unwrap();
        assert!(load_snapshot(&path).is_err());
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn snapshot_retries_until_writer_publishes_an_even_sequence() {
        let path = std::env::temp_dir().join(format!(
            "p3c-headring-retry-{}-{:?}.bin",
            std::process::id(),
            std::thread::current().id()
        ));
        let mut b = ring(1, 42);
        sample(&mut b, 0, 100, [0.0, 0.0, 0.0, 1.0], 3);
        std::fs::write(&path, &b).unwrap();
        let writer_path = path.clone();
        let writer = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(3));
            let mut file = std::fs::OpenOptions::new()
                .write(true)
                .open(writer_path)
                .unwrap();
            file.seek(SeekFrom::Start(8)).unwrap();
            file.write_all(&2u32.to_le_bytes()).unwrap();
            file.sync_all().unwrap();
        });
        let result = load_snapshot(&path);
        writer.join().unwrap();
        let snapshot = result.unwrap();
        assert_eq!(snapshot.sequence, 2);
        assert!(snapshot.samples[0].valid);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn position_and_orientation_must_both_be_valid() {
        let path =
            std::env::temp_dir().join(format!("p3c-headring-validity-{}.bin", std::process::id()));
        let mut b = ring(2, 42);
        sample(&mut b, 0, 100, [0.0; 4], 3);
        sample(&mut b, 1, 101, [0.0, 0.0, 0.0, 1.0], 0);
        sample(&mut b, 2, 102, [f32::NAN, 0.0, 0.0, 1.0], 3);
        // A well-formed quaternion is not enough when the producer marks orientation invalid.
        sample(&mut b, 3, 103, [0.0, 0.0, 0.0, 1.0], 1);
        sample(&mut b, 4, 104, [0.0, 0.0, 0.0, 1.0], 2);
        std::fs::write(&path, &b).unwrap();
        let s = load_snapshot(&path).unwrap();
        assert!(s.samples.iter().all(|s| !s.valid));
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn nearest_does_not_overflow_on_extreme_timestamps() {
        let samples = vec![Sample {
            ts_ns: i64::MIN,
            pose: Pose::IDENTITY,
            valid: true,
            position_valid: true,
            orientation_valid: true,
        }];
        assert!(nearest(&samples, i64::MAX, 20).is_none());
    }
}
