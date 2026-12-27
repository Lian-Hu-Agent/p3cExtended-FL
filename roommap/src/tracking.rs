//! Tracker pose CSV: one row per frame, `time` plus a pose. Used for offline map building and
//! relocalization from a Basalt replay (`tracking.csv`).
//!
//! Header names are matched case-insensitively, including commented EuRoC headers written by
//! Basalt and Monado. Accepted time columns: `time_ns`, `timestamp`, `time`, `ts`, `t`. Pose
//! columns: `px py pz` (or `x y z`), `p_RS_R_*`, and quaternions in either `qx qy qz qw` or
//! `qw qx qy qz` order (including `q_RS_*`). Without a header the columns are
//! `time px py pz qx qy qz qw`.

use crate::frames::Frame;
use crate::geom::Pose;
use std::path::Path;

/// Maximum difference between a shared-memory frame and its nearest tracker sample (20 ms).
pub const SHM_TIMESTAMP_TOLERANCE_NS: u64 = 20_000_000;

/// One tracker sample.
#[derive(Clone, Debug)]
pub struct Sample {
    /// Timestamp (ns).
    pub ts_ns: i64,
    /// `world_from_body` reported by the tracker.
    pub pose: Pose,
}

/// One frame and the tracker sample associated with it.
#[derive(Clone, Debug)]
pub struct FrameSample<'a> {
    /// Camera frame.
    pub frame: &'a Frame,
    /// Tracker pose interpolated at the frame timestamp (or the nearest sample at the ends).
    pub sample: Sample,
}

fn slerp(qa: [f64; 4], qb: [f64; 4], t: f64) -> [f64; 4] {
    let mut b = qb;
    let dot = qa[0] * b[0] + qa[1] * b[1] + qa[2] * b[2] + qa[3] * b[3];
    if dot < 0.0 {
        for v in &mut b {
            *v = -*v;
        }
    }
    let dot = (qa[0] * b[0] + qa[1] * b[1] + qa[2] * b[2] + qa[3] * b[3]).clamp(-1.0, 1.0);
    let (wa, wb) = if dot > 0.9995 {
        (1.0 - t, t)
    } else {
        let theta = dot.acos();
        let s = theta.sin();
        (((1.0 - t) * theta).sin() / s, (t * theta).sin() / s)
    };
    let q = [
        wa * qa[0] + wb * b[0],
        wa * qa[1] + wb * b[1],
        wa * qa[2] + wb * b[2],
        wa * qa[3] + wb * b[3],
    ];
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
}

fn interpolate(a: &Sample, b: &Sample, ts: i64) -> Option<Sample> {
    if b.ts_ns <= a.ts_ns || ts < a.ts_ns || ts > b.ts_ns {
        return None;
    }
    let t = (ts - a.ts_ns) as f64 / (b.ts_ns - a.ts_ns) as f64;
    let qa = crate::quat::quat_of(&a.pose.r);
    let qb = crate::quat::quat_of(&b.pose.r);
    let q = slerp(qa, qb, t);
    let p = [
        a.pose.t[0] + (b.pose.t[0] - a.pose.t[0]) * t,
        a.pose.t[1] + (b.pose.t[1] - a.pose.t[1]) * t,
        a.pose.t[2] + (b.pose.t[2] - a.pose.t[2]) * t,
    ];
    Some(Sample {
        ts_ns: ts,
        pose: Pose {
            r: crate::quat::mat_of(q),
            t: p,
        },
    })
}

fn quat_to_mat(q: [f64; 4]) -> Option<crate::geom::Mat3> {
    let [x, y, z, w] = q;
    if !q.iter().all(|v| v.is_finite()) {
        return None;
    }
    // `hypot` avoids the overflow/underflow of a naive sum of squares. A zero (or effectively
    // zero) quaternion is invalid input, not an identity rotation.
    let n = x.hypot(y).hypot(z).hypot(w);
    if !n.is_finite() || n < 1e-12 {
        return None;
    }
    let (x, y, z, w) = (x / n, y / n, z / n, w / n);
    Some([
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
    ])
}

fn col(name: &str) -> Option<usize> {
    // EuRoC writers append units, for example `p_RS_R_x [m]` and `q_RS_w []`.
    let name = name.trim_start_matches(|c: char| c == '#' || c.is_whitespace());
    let n = name
        .split_whitespace()
        .next()
        .unwrap_or("")
        .to_ascii_lowercase();
    match n.as_str() {
        "time_ns" | "timestamp_ns" | "timestamp" | "time" | "ts" | "t" => Some(0),
        "px" | "x" | "tx" | "p_rs_r_x" => Some(1),
        "py" | "y" | "ty" | "p_rs_r_y" => Some(2),
        "pz" | "z" | "tz" | "p_rs_r_z" => Some(3),
        "qx" | "q_rs_x" => Some(4),
        "qy" | "q_rs_y" => Some(5),
        "qz" | "q_rs_z" => Some(6),
        "qw" | "q_rs_w" => Some(7),
        _ => None,
    }
}

/// Recognize a header only by known column names, never merely by the presence of letters. In
/// particular, a headerless timestamp such as `1e3` must remain a data row.
fn header(line: &str) -> Option<[Option<usize>; 8]> {
    let mut map = [None; 8];
    let mut found = false;
    for (i, name) in line.split([',', ';', '\t']).enumerate() {
        if let Some(k) = col(name) {
            map[k] = Some(i);
            found = true;
        }
    }
    found.then_some(map)
}

/// Parse an integer-nanosecond timestamp exactly. Decimal and scientific notation are accepted
/// only when the represented value is an integer number of nanoseconds (`1.0` and `1e3` are valid,
/// `1.5` is not). This deliberately does not pass through `f64`.
fn timestamp_ns(text: &str) -> Result<i64, String> {
    let text = text.trim();
    if text.is_empty() {
        return Err("empty timestamp".into());
    }
    let (negative, unsigned) = match text.as_bytes()[0] {
        b'-' => (true, &text[1..]),
        b'+' => (false, &text[1..]),
        _ => (false, text),
    };
    let mut exponent_split = unsigned.split(['e', 'E']);
    let mantissa = exponent_split.next().unwrap_or("");
    let exponent_text = exponent_split.next();
    if exponent_split.next().is_some() {
        return Err("bad timestamp exponent".into());
    }
    let exponent: i64 = match exponent_text {
        Some(e) if !e.is_empty() => e
            .parse()
            .map_err(|_| "bad timestamp exponent".to_string())?,
        Some(_) => return Err("bad timestamp exponent".into()),
        None => 0,
    };

    let mut decimal_split = mantissa.split('.');
    let whole = decimal_split.next().unwrap_or("");
    let fraction = decimal_split.next();
    if decimal_split.next().is_some()
        || (whole.is_empty() && fraction.unwrap_or("").is_empty())
        || !whole.bytes().all(|b| b.is_ascii_digit())
        || !fraction.unwrap_or("").bytes().all(|b| b.is_ascii_digit())
    {
        return Err("bad decimal timestamp".into());
    }

    let fraction_len = fraction.unwrap_or("").len() as i64;
    let mut digits = String::with_capacity(whole.len() + fraction.unwrap_or("").len());
    digits.push_str(whole);
    digits.push_str(fraction.unwrap_or(""));
    let trimmed = digits.trim_start_matches('0');
    if trimmed.is_empty() {
        return Ok(0);
    }
    digits = trimmed.to_string();
    let mut scale = exponent
        .checked_sub(fraction_len)
        .ok_or("timestamp out of range")?;

    // Discard only decimal zeroes that cannot affect the value. Any remaining negative scale
    // would truncate a fractional nanosecond and is therefore rejected.
    while scale < 0 && digits.ends_with('0') {
        digits.pop();
        scale += 1;
    }
    if scale < 0 {
        return Err("timestamp has fractional nanoseconds".into());
    }
    if i64::try_from(digits.len())
        .ok()
        .and_then(|len| len.checked_add(scale))
        .is_none_or(|decimal_digits| decimal_digits > 19)
    {
        return Err("timestamp out of range".into());
    }
    let mut magnitude = 0u64;
    for digit in digits.bytes() {
        magnitude = magnitude
            .checked_mul(10)
            .and_then(|v| v.checked_add((digit - b'0') as u64))
            .ok_or("timestamp out of range")?;
    }
    for _ in 0..scale {
        magnitude = magnitude.checked_mul(10).ok_or("timestamp out of range")?;
    }
    if negative {
        let minimum_magnitude = (i64::MAX as u64) + 1;
        if magnitude > minimum_magnitude {
            return Err("timestamp out of range".into());
        }
        if magnitude == minimum_magnitude {
            Ok(i64::MIN)
        } else {
            Ok(-(magnitude as i64))
        }
    } else {
        i64::try_from(magnitude).map_err(|_| "timestamp out of range".into())
    }
}

/// Parse a CSV from a string.
pub fn parse(text: &str) -> Result<Vec<Sample>, String> {
    let mut idx: Option<[Option<usize>; 8]> = None;
    let mut body: Vec<(usize, &str)> = Vec::new();
    for (line_index, raw) in text.lines().enumerate() {
        let line_number = line_index + 1;
        let line = raw.trim();
        if line.is_empty() {
            continue;
        }
        let commented = line.starts_with('#') || line.starts_with("//");
        let header_text = line
            .strip_prefix('#')
            .or_else(|| line.strip_prefix("//"))
            .unwrap_or(line);
        // A real Basalt/Monado schema is itself a comment, so inspect it before discarding comments.
        if body.is_empty() {
            if let Some(map) = header(header_text) {
                if idx.is_some() {
                    return Err(format!("line {line_number}: duplicate tracking header"));
                }
                const NAMES: [&str; 8] = ["timestamp", "px", "py", "pz", "qx", "qy", "qz", "qw"];
                if let Some(k) = map.iter().position(Option::is_none) {
                    return Err(format!("line {line_number}: no column for {}", NAMES[k]));
                }
                idx = Some(map);
                continue;
            }
        }
        if commented {
            continue;
        }
        body.push((line_number, line));
    }
    if body.is_empty() {
        return Err("empty tracking CSV".into());
    }

    let mut out: Vec<Sample> = Vec::with_capacity(body.len());
    for (line_number, line) in body {
        let f: Vec<&str> = line.split([',', ';', '\t']).map(str::trim).collect();
        let field = |k: usize| -> Result<&str, String> {
            let i = match &idx {
                Some(map) => {
                    map[k].ok_or_else(|| format!("line {line_number}: no column for field {k}"))?
                }
                None => k,
            };
            f.get(i)
                .copied()
                .ok_or_else(|| format!("line {line_number}: too few columns"))
        };
        let number = |k: usize| -> Result<f64, String> {
            let value = field(k)?
                .parse::<f64>()
                .map_err(|e| format!("line {line_number}: bad number: {e}"))?;
            if !value.is_finite() {
                return Err(format!("line {line_number}: pose field {k} is not finite"));
            }
            Ok(value)
        };
        let ts_ns = timestamp_ns(field(0)?)
            .map_err(|e| format!("line {line_number}: bad timestamp: {e}"))?;
        let p = [number(1)?, number(2)?, number(3)?];
        let q = [number(4)?, number(5)?, number(6)?, number(7)?];
        let r = quat_to_mat(q)
            .ok_or_else(|| format!("line {line_number}: quaternion must be finite and non-zero"))?;
        if let Some(last) = out.last() {
            let last_ts = last.ts_ns;
            if ts_ns <= last_ts {
                return Err(format!(
                    "line {line_number}: timestamps must be strictly increasing (previous {last_ts}, got {ts_ns})"
                ));
            }
        }
        out.push(Sample {
            ts_ns,
            pose: Pose { r, t: p },
        });
    }
    Ok(out)
}

/// Associate loaded frames with tracker samples without array-index truncation.
///
/// Shared-memory frames carry timestamps and are matched to the nearest sample within 20 ms;
/// unmatched frames are omitted so callers can report their count. Directory frames have no
/// timestamps and are accepted only as an explicit ordered one-to-one sequence: any count mismatch
/// is an error rather than silently dropping frames or samples.
pub fn associate_frames<'a>(
    frames: &'a [Frame],
    samples: &'a [Sample],
) -> Result<Vec<FrameSample<'a>>, String> {
    if frames.is_empty() || samples.is_empty() {
        return Err("no frames or no tracking samples".into());
    }
    if samples.windows(2).any(|w| w[0].ts_ns >= w[1].ts_ns) {
        return Err("tracking timestamps must be strictly increasing".into());
    }
    let timestamped = frames.iter().filter(|f| f.ts_ns.is_some()).count();
    if timestamped == 0 {
        if frames.windows(2).any(|w| w[0].index >= w[1].index) {
            return Err("directory frame indices must be strictly increasing".into());
        }
        if frames.len() != samples.len() {
            return Err(format!(
                "directory frames have no timestamps; expected explicit one-to-one ordered input, got {} frames and {} tracking samples",
                frames.len(),
                samples.len()
            ));
        }
        return Ok(frames
            .iter()
            .zip(samples)
            .map(|(frame, sample)| FrameSample {
                frame,
                sample: sample.clone(),
            })
            .collect());
    }
    if timestamped != frames.len() {
        return Err("cannot mix timestamped and untimestamped frames".into());
    }
    if frames.windows(2).any(|w| match (w[0].ts_ns, w[1].ts_ns) {
        (Some(a), Some(b)) => a >= b,
        _ => true,
    }) {
        return Err("frame timestamps must be strictly increasing".into());
    }

    let mut out = Vec::with_capacity(frames.len());
    for frame in frames {
        let ts = frame.ts_ns.expect("timestamped frame checked above");
        let insertion = samples.partition_point(|s| s.ts_ns < ts);
        let mut nearest: Option<&Sample> = None;
        let mut nearest_diff = u64::MAX;
        for candidate_index in [insertion.checked_sub(1), Some(insertion)]
            .into_iter()
            .flatten()
        {
            if let Some(candidate) = samples.get(candidate_index) {
                let diff = candidate.ts_ns.abs_diff(ts);
                if diff < nearest_diff {
                    nearest = Some(candidate);
                    nearest_diff = diff;
                }
            }
        }
        if nearest_diff <= SHM_TIMESTAMP_TOLERANCE_NS {
            let prev = insertion.checked_sub(1).and_then(|i| samples.get(i));
            let next = samples.get(insertion);
            let interpolated = match (prev, next) {
                (Some(a), Some(b)) if b.ts_ns.saturating_sub(a.ts_ns) <= 100_000_000 => {
                    interpolate(a, b, ts)
                }
                _ => None,
            };
            out.push(FrameSample {
                frame,
                sample: interpolated.unwrap_or_else(|| {
                    nearest
                        .expect("a finite nearest difference has a sample")
                        .clone()
                }),
            });
        }
    }
    if out.is_empty() {
        return Err(format!(
            "no frame/tracking pairs within {} ms",
            SHM_TIMESTAMP_TOLERANCE_NS / 1_000_000
        ));
    }
    Ok(out)
}

/// Load a tracking CSV from disk.
pub fn load(path: &Path) -> Result<Vec<Sample>, String> {
    // Large enough for long recordings, but still bounded before any CSV schema validation.
    const MAX_TRACKING_BYTES: u64 = 256 * 1024 * 1024;
    let bytes = crate::runtime::read_bounded(path, MAX_TRACKING_BYTES)?;
    let text = String::from_utf8(bytes).map_err(|e| format!("{}: {e}", path.display()))?;
    parse(&text)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::IDENTITY;
    use crate::pngread::Grey;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn commented_euroc_quaternion_order_is_respected() {
        let text = "#timestamp [ns],p_RS_R_x [m],p_RS_R_y [m],p_RS_R_z [m],q_RS_w [],q_RS_x [],q_RS_y [],q_RS_z []\n\
                    1,0,0,0,1,0,0,0\n\
                    2,1,2,3,0.5,0.5,0.5,0.5\n";
        let samples = parse(text).unwrap();
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].pose.r, IDENTITY);
        let expected = quat_to_mat([0.5, 0.5, 0.5, 0.5]).unwrap();
        assert!(samples[1]
            .pose
            .r
            .iter()
            .flatten()
            .zip(expected.iter().flatten())
            .all(|(a, b)| close(*a, *b)));
    }

    #[test]
    fn non_unit_euroc_quaternion_is_normalized_without_reordering() {
        let text = "# timestamp,p_RS_R_x,p_RS_R_y,p_RS_R_z,q_RS_w,q_RS_x,q_RS_y,q_RS_z\n\
                    1,0,0,0,2,1,0.5,0.25\n";
        let samples = parse(text).unwrap();
        let expected = quat_to_mat([1.0, 0.5, 0.25, 2.0]).unwrap();
        assert!(samples[0]
            .pose
            .r
            .iter()
            .flatten()
            .zip(expected.iter().flatten())
            .all(|(a, b)| close(*a, *b)));
    }

    #[test]
    fn scientific_notation_is_data_not_a_header() {
        let samples = parse("1e3,1e0,2.5e-1,0,0,0,0,1e0\n").unwrap();
        assert_eq!(samples[0].ts_ns, 1000);
        assert_eq!(samples[0].pose.t, [1.0, 0.25, 0.0]);
    }

    #[test]
    fn timestamps_are_exact_checked_integers() {
        let samples = parse("1700000000000000001,0,0,0,0,0,0,1\n").unwrap();
        assert_eq!(samples[0].ts_ns, 1_700_000_000_000_000_001);
        assert_eq!(timestamp_ns("1.000").unwrap(), 1);
        assert_eq!(timestamp_ns("1.2e1").unwrap(), 12);
        assert_eq!(timestamp_ns("-9223372036854775808").unwrap(), i64::MIN);
        assert!(timestamp_ns("1.5").is_err());
        assert!(timestamp_ns("9223372036854775808").is_err());
        assert!(timestamp_ns("NaN").is_err());
    }

    #[test]
    fn non_finite_and_zero_quaternion_poses_are_rejected() {
        for text in [
            "1,NaN,0,0,0,0,0,1\n",
            "1,0,0,inf,0,0,0,1\n",
            "1,0,0,0,NaN,0,0,1\n",
            "1,0,0,0,0,0,0,0\n",
        ] {
            assert!(parse(text).is_err(), "accepted {text:?}");
        }
    }

    #[test]
    fn duplicate_or_unordered_timestamps_are_rejected() {
        assert!(parse("1,0,0,0,0,0,0,1\n1,0,0,0,0,0,0,1\n").is_err());
        assert!(parse("2,0,0,0,0,0,0,1\n1,0,0,0,0,0,0,1\n").is_err());
    }

    fn frame(index: u64, ts_ns: Option<i64>) -> Frame {
        Frame {
            index,
            ts_ns,
            slam_pose: None,
            images: vec![Grey {
                w: 1,
                h: 1,
                data: vec![0],
            }],
        }
    }

    fn sample(ts_ns: i64) -> Sample {
        Sample {
            ts_ns,
            pose: Pose::IDENTITY,
        }
    }

    #[test]
    fn shm_frames_use_interpolated_timestamp_and_skip_unmatched() {
        let frames = vec![
            frame(0, Some(10_000_000)),
            frame(1, Some(30_000_000)),
            frame(2, Some(100_000_000)),
        ];
        let samples = vec![sample(0), sample(32_000_000), sample(200_000_000)];
        let associated = associate_frames(&frames, &samples).unwrap();
        assert_eq!(associated.len(), 2);
        assert_eq!(associated[0].frame.index, 0);
        assert_eq!(associated[0].sample.ts_ns, 10_000_000);
        assert_eq!(associated[1].frame.index, 1);
        assert_eq!(associated[1].sample.ts_ns, 30_000_000);
    }

    #[test]
    fn interpolation_blends_translation_and_rotation() {
        let yaw = |a: f64| crate::quat::mat_of(crate::quat::qyaw(a));
        let a = Sample {
            ts_ns: 0,
            pose: Pose {
                r: yaw(0.0),
                t: [0.0, 0.0, 0.0],
            },
        };
        let b = Sample {
            ts_ns: 40_000_000,
            pose: Pose {
                r: yaw(0.4),
                t: [0.4, 0.0, 0.0],
            },
        };
        let mid = interpolate(&a, &b, 20_000_000).unwrap();
        assert!((mid.pose.t[0] - 0.2).abs() < 1e-12);
        let yaw = crate::quat::yaw_of(crate::quat::quat_of(&mid.pose.r));
        assert!((yaw - 0.2).abs() < 1e-9, "{yaw}");
    }

    #[test]
    fn shm_frames_beyond_tolerance_are_not_truncated_into_a_match() {
        let frames = vec![frame(0, Some(100_000_000))];
        let samples = vec![sample(0), sample(200_000_000)];
        assert!(associate_frames(&frames, &samples).is_err());
    }

    #[test]
    fn directory_frames_require_ordered_one_to_one_counts() {
        let frames = vec![frame(0, None), frame(1, None)];
        let samples = vec![sample(10), sample(20)];
        let associated = associate_frames(&frames, &samples).unwrap();
        assert_eq!(associated.len(), 2);
        assert_eq!(associated[1].sample.ts_ns, 20);
        assert!(associate_frames(&frames, &samples[..1]).is_err());
        assert!(associate_frames(&frames[..1], &samples).is_err());
    }
}
