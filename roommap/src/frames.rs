//! Frame sequences: a directory of grey images, one sub-directory or file prefix per frame.
//!
//! Two layouts are accepted:
//!
//! ```text
//! frames/000000/cam0.png frames/000000/cam1.png ...
//! frames/000000_cam0.png frames/000000_cam1.png ...
//! ```
//!
//! `.png` (8-bit grey, or colour converted to grey) and binary `.pgm` (P5) are supported.

use crate::geom::Pose;
use crate::pngread;
pub use crate::pngread::Grey;
use crate::quat::mat_of;
use std::collections::BTreeMap;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;

const MAX_IMAGE_FILE_BYTES: u64 = 256 * 1024 * 1024;
const SHM_HEADER_LEN: usize = 32;
const SHM_VERSION: u32 = 2;
const SHM_SLOT_HEADER_LEN: usize = 72;
const SHM_MAGIC: u32 = 0x3346_4350;
const MAX_SHM_BYTES: usize = 512 * 1024 * 1024;
const SHM_READ_ATTEMPTS: usize = 16;

/// One frame: the images of every camera, in rig order.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// Frame index (the numeric prefix, or the writer sequence for shared memory).
    pub index: u64,
    /// Host timestamp (ns), when the source provides one.
    pub ts_ns: Option<i64>,
    /// Raw SLAM head pose at the frame's exposure time, captured by the frame tap.
    pub slam_pose: Option<Pose>,
    /// Images, one per camera.
    pub images: Vec<Grey>,
}

/// A consistent snapshot of the shared-memory frame ring.
#[derive(Clone, Debug)]
pub struct ShmSnapshot {
    /// Process that wrote every frame in this snapshot.
    pub pid: u32,
    /// Stable, even global writer sequence observed before and after the payload read.
    pub sequence: u32,
    /// Complete frames present in the ring.
    pub frames: Vec<Frame>,
}

fn read_image_file(path: &Path) -> Result<Vec<u8>, String> {
    let f = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut b = Vec::new();
    f.take(MAX_IMAGE_FILE_BYTES + 1)
        .read_to_end(&mut b)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if b.len() as u64 > MAX_IMAGE_FILE_BYTES {
        return Err(format!("{}: image file is too large", path.display()));
    }
    Ok(b)
}

fn read_grey(path: &Path) -> Result<Grey, String> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "png" => pngread::read(path).map_err(|e| format!("{}: {e}", path.display())),
        "pgm" => {
            let b = read_image_file(path)?;
            parse_pgm(&b).ok_or_else(|| format!("{}: not a binary PGM", path.display()))
        }
        _ => Err(format!("{}: unsupported image type", path.display())),
    }
}

/// Minimal binary PGM (P5) parser.
fn parse_pgm(b: &[u8]) -> Option<Grey> {
    fn next_token<'a>(b: &'a [u8], i: &mut usize) -> Option<&'a [u8]> {
        loop {
            while *i < b.len() && b[*i].is_ascii_whitespace() {
                *i += 1;
            }
            if *i < b.len() && b[*i] == b'#' {
                while *i < b.len() && b[*i] != b'\n' {
                    *i += 1;
                }
                continue;
            }
            let s = *i;
            while *i < b.len() && !b[*i].is_ascii_whitespace() {
                *i += 1;
            }
            return (s != *i).then_some(&b[s..*i]);
        }
    }
    fn number(b: &[u8]) -> Option<usize> {
        std::str::from_utf8(b).ok()?.parse().ok()
    }

    let mut i = 0;
    if next_token(b, &mut i)? != b"P5" {
        return None;
    }
    let w = number(next_token(b, &mut i)?)?;
    let h = number(next_token(b, &mut i)?)?;
    let max = number(next_token(b, &mut i)?)?;
    if w == 0 || h == 0 || max == 0 || max > 255 {
        return None;
    }

    // Exactly one header separator follows maxval. Further whitespace is raster, not header.
    // Treat the conventional CRLF pair as one separator, but never skip arbitrary whitespace.
    if i >= b.len() || !b[i].is_ascii_whitespace() {
        return None;
    }
    if b[i] == b'\r' && b.get(i + 1) == Some(&b'\n') {
        i += 2;
    } else {
        i += 1;
    }

    let n = w.checked_mul(h)?;
    let end = i.checked_add(n)?;
    let samples = b.get(i..end)?;
    if end != b.len() || samples.iter().any(|&v| v as usize > max) {
        return None;
    }
    let data = if max == 255 {
        samples.to_vec()
    } else {
        samples
            .iter()
            .map(|&v| ((v as usize * 255 + max / 2) / max) as u8)
            .collect()
    };
    Some(Grey { w, h, data })
}

fn cam_index(name: &str) -> Option<usize> {
    let n = name.to_ascii_lowercase();
    let rest = n.strip_prefix("camera").or_else(|| n.strip_prefix("cam"))?;
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse().ok()
}

fn frame_index(name: &str) -> Option<u64> {
    let digits: String = name.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        None
    } else {
        digits.parse().ok()
    }
}

/// Load a frame directory with `cams` cameras per frame.
pub fn load(dir: &Path, cams: usize) -> Result<Vec<Frame>, String> {
    let rd = std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let mut subdirs: Vec<(u64, std::path::PathBuf)> = Vec::new();
    let mut files: Vec<(u64, usize, std::path::PathBuf)> = Vec::new();
    for ent in rd {
        let ent = ent.map_err(|e| e.to_string())?;
        let path = ent.path();
        let name = ent.file_name().to_string_lossy().into_owned();
        if path.is_dir() {
            if let Some(i) = frame_index(&name) {
                subdirs.push((i, path));
            }
        } else if let Some(ext) = path.extension().and_then(|e| e.to_str()) {
            if !ext.eq_ignore_ascii_case("png") && !ext.eq_ignore_ascii_case("pgm") {
                continue;
            }
            let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("");
            let (fi, cam) = if let Some((a, b)) = stem.split_once('_') {
                (frame_index(a), cam_index(b))
            } else {
                (None, None)
            };
            if let (Some(fi), Some(cam)) = (fi, cam) {
                if cam < cams {
                    files.push((fi, cam, path));
                }
            }
        }
    }
    let mut frames: Vec<Frame> = if !subdirs.is_empty() {
        subdirs.sort_by_key(|(i, _)| *i);
        let mut out = Vec::new();
        for (i, d) in subdirs {
            let mut imgs = vec![None; cams];
            let rd = std::fs::read_dir(&d).map_err(|e| format!("{}: {e}", d.display()))?;
            for ent in rd {
                let ent = ent.map_err(|e| e.to_string())?;
                let path = ent.path();
                let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("");
                if let Some(c) = cam_index(stem) {
                    if c < cams {
                        if imgs[c].is_some() {
                            return Err(format!("{}: duplicate cam{c}", d.display()));
                        }
                        imgs[c] = Some(read_grey(&path)?);
                    }
                }
            }
            let images: Result<Vec<_>, _> = imgs
                .into_iter()
                .enumerate()
                .map(|(c, im)| im.ok_or_else(|| format!("{}: missing cam{c}", d.display())))
                .collect();
            out.push(Frame {
                index: i,
                ts_ns: None,
                slam_pose: None,
                images: images?,
            });
        }
        out
    } else {
        files.sort_by(|a, b| (&a.0, &a.1, &a.2).cmp(&(&b.0, &b.1, &b.2)));
        let mut grouped: BTreeMap<u64, Vec<Option<Grey>>> = BTreeMap::new();
        for (i, c, p) in files {
            let imgs = grouped.entry(i).or_insert_with(|| vec![None; cams]);
            if imgs[c].is_some() {
                return Err(format!("frame {i}: duplicate cam{c}"));
            }
            imgs[c] = Some(read_grey(&p)?);
        }
        let mut out = Vec::new();
        for (i, imgs) in grouped {
            let images: Result<Vec<_>, _> = imgs
                .into_iter()
                .enumerate()
                .map(|(c, im)| im.ok_or_else(|| format!("frame {i}: missing cam{c}")))
                .collect();
            let images = images?;
            if images.iter().any(|im| im.w == 0 || im.h == 0) {
                return Err(format!("frame {i}: expected {cams} non-empty cameras"));
            }
            out.push(Frame {
                index: i,
                ts_ns: None,
                slam_pose: None,
                images,
            });
        }
        out
    };
    if frames.is_empty() {
        return Err(format!("{}: no frames found", dir.display()));
    }
    frames.sort_by_key(|f| f.index);
    Ok(frames)
}

#[derive(Clone, Copy)]
struct ShmLayout {
    pid: u32,
    sequence: u32,
    n_cams: usize,
    w: usize,
    h: usize,
    slots: usize,
    image_len: usize,
    slot_len: usize,
    total_len: usize,
}

fn shm_layout(
    header: &[u8; SHM_HEADER_LEN],
    path: &Path,
    cams: usize,
) -> Result<ShmLayout, String> {
    let u32at = |o: usize| u32::from_le_bytes(header[o..o + 4].try_into().unwrap());
    if u32at(0) != SHM_MAGIC {
        return Err(format!("{}: not a frame ring", path.display()));
    }
    let version = u32at(4);
    if version != SHM_VERSION {
        return Err(format!(
            "{}: unsupported frame-ring version {version} (expected {SHM_VERSION})",
            path.display()
        ));
    }
    let sequence = u32at(8);
    let pid = u32at(12);
    let n_cams = u32at(16) as usize;
    let w = u32at(20) as usize;
    let h = u32at(24) as usize;
    let slots = u32at(28) as usize;
    if pid == 0 {
        return Err(format!("{}: frame ring has no writer pid", path.display()));
    }
    if n_cams != cams || n_cams == 0 || w == 0 || h == 0 || slots == 0 {
        return Err(format!(
            "{}: ring has {n_cams} cams {w}x{h}, expected {cams}",
            path.display()
        ));
    }
    let image_len = w
        .checked_mul(h)
        .ok_or_else(|| format!("{}: frame dimensions overflow", path.display()))?;
    let images_len = n_cams
        .checked_mul(image_len)
        .ok_or_else(|| format!("{}: camera payload size overflow", path.display()))?;
    let slot_len = images_len
        .checked_add(SHM_SLOT_HEADER_LEN)
        .ok_or_else(|| format!("{}: slot size overflow", path.display()))?;
    let payload_len = slots
        .checked_mul(slot_len)
        .ok_or_else(|| format!("{}: ring size overflow", path.display()))?;
    let total_len = SHM_HEADER_LEN
        .checked_add(payload_len)
        .ok_or_else(|| format!("{}: ring size overflow", path.display()))?;
    if total_len > MAX_SHM_BYTES {
        return Err(format!(
            "{}: frame ring is too large ({total_len} bytes, limit {MAX_SHM_BYTES})",
            path.display()
        ));
    }
    Ok(ShmLayout {
        pid,
        sequence,
        n_cams,
        w,
        h,
        slots,
        image_len,
        slot_len,
        total_len,
    })
}

fn decode_shm_payload(
    path: &Path,
    layout: ShmLayout,
    payload: &[u8],
) -> Result<ShmSnapshot, String> {
    let mut frames = Vec::new();
    for s in 0..layout.slots {
        let base = s * layout.slot_len;
        let head = payload
            .get(base..base + SHM_SLOT_HEADER_LEN)
            .ok_or_else(|| format!("{}: truncated slot header", path.display()))?;
        let ts = i64::from_le_bytes(head[..8].try_into().unwrap());
        let seq = u32::from_le_bytes(head[8..12].try_into().unwrap());
        if seq == 0 || ts <= 0 {
            continue;
        }
        let flags = u32::from_le_bytes(head[12..16].try_into().unwrap());
        let mut slam_pose = None;
        if flags & 1 != 0 {
            let mut v = [0.0f64; 7];
            for (i, x) in v.iter_mut().enumerate() {
                *x = f64::from_le_bytes(head[16 + i * 8..24 + i * 8].try_into().unwrap());
            }
            let q = [v[3], v[4], v[5], v[6]];
            let n2: f64 = q.iter().map(|x| x * x).sum();
            if v.iter().all(|x| x.is_finite()) && (1e-6..=1e6).contains(&n2) {
                let n = n2.sqrt();
                let q = [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
                slam_pose = Some(Pose {
                    r: mat_of(q),
                    t: [v[0], v[1], v[2]],
                });
            }
        }
        let data_start = base + SHM_SLOT_HEADER_LEN;
        let data_end = data_start + layout.n_cams * layout.image_len;
        let data = payload
            .get(data_start..data_end)
            .ok_or_else(|| format!("{}: truncated slot payload", path.display()))?;
        let mut images = Vec::with_capacity(layout.n_cams);
        for c in 0..layout.n_cams {
            images.push(Grey {
                w: layout.w,
                h: layout.h,
                data: data[c * layout.image_len..(c + 1) * layout.image_len].to_vec(),
            });
        }
        frames.push(Frame {
            index: seq as u64,
            ts_ns: Some(ts),
            slam_pose,
            images,
        });
    }
    if frames.is_empty() {
        return Err(format!("{}: no complete frame yet", path.display()));
    }
    frames.sort_by_key(|f| f.ts_ns);
    Ok(ShmSnapshot {
        pid: layout.pid,
        sequence: layout.sequence,
        frames,
    })
}

/// Read a stable snapshot of the live frame ring written by `pimax_p3c`.
///
/// Header: magic `PCF3`, version 1, seq, pid, n_cams, width, height, slots. Each slot:
/// `ts_ns i64`, `seq u32`, pad, then the images of every camera. A snapshot is returned only when
/// the complete header is identical before and after the payload read and its sequence is even.
/// An odd sequence means that a slot is being copied; the whole snapshot is retried, rather than
/// guessing which slot is busy from the published sequence.
pub fn load_shm_snapshot(path: &Path, cams: usize) -> Result<ShmSnapshot, String> {
    let mut file = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    for attempt in 0..SHM_READ_ATTEMPTS {
        file.seek(SeekFrom::Start(0))
            .map_err(|e| format!("{}: could not seek ring: {e}", path.display()))?;
        let mut before = [0u8; SHM_HEADER_LEN];
        file.read_exact(&mut before)
            .map_err(|e| format!("{}: short header: {e}", path.display()))?;
        let layout = shm_layout(&before, path, cams)?;
        if layout.sequence & 1 == 0 {
            let mut payload = vec![0u8; layout.total_len - SHM_HEADER_LEN];
            file.read_exact(&mut payload)
                .map_err(|e| format!("{}: truncated ring: {e}", path.display()))?;
            file.seek(SeekFrom::Start(0))
                .map_err(|e| format!("{}: could not verify ring: {e}", path.display()))?;
            let mut after = [0u8; SHM_HEADER_LEN];
            file.read_exact(&mut after)
                .map_err(|e| format!("{}: could not verify ring header: {e}", path.display()))?;
            if after == before {
                return decode_shm_payload(path, layout, &payload);
            }
        }
        if attempt + 1 < SHM_READ_ATTEMPTS {
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }
    Err(format!(
        "{}: frame ring did not reach a stable even sequence after {SHM_READ_ATTEMPTS} attempts",
        path.display()
    ))
}

/// Read only the frames of a stable shared-memory snapshot.
pub fn load_shm(path: &Path, cams: usize) -> Result<Vec<Frame>, String> {
    load_shm_snapshot(path, cams).map(|snapshot| snapshot.frames)
}

/// Load frames from a path or from a `shm:` spec (`shm:/run/user/1000/p3c-cam.frames`).
pub fn load_source(spec: &str, cams: usize) -> Result<Vec<Frame>, String> {
    match spec.strip_prefix("shm:") {
        Some(p) => load_shm(Path::new(p), cams),
        None => load(Path::new(spec), cams),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT_TMP: AtomicU64 = AtomicU64::new(0);

    fn tmp_path(name: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!(
            "p3c-frames-test-{}-{}-{name}",
            std::process::id(),
            NEXT_TMP.fetch_add(1, Ordering::Relaxed)
        ))
    }

    fn ring(
        version: u32,
        sequence: u32,
        pid: u32,
        w: usize,
        h: usize,
        cams: usize,
        slots: usize,
    ) -> Vec<u8> {
        let slot = SHM_SLOT_HEADER_LEN + w * h * cams;
        let mut b = vec![0u8; SHM_HEADER_LEN + slots * slot];
        b[0..4].copy_from_slice(&SHM_MAGIC.to_le_bytes());
        b[4..8].copy_from_slice(&version.to_le_bytes());
        b[8..12].copy_from_slice(&sequence.to_le_bytes());
        b[12..16].copy_from_slice(&pid.to_le_bytes());
        b[16..20].copy_from_slice(&(cams as u32).to_le_bytes());
        b[20..24].copy_from_slice(&(w as u32).to_le_bytes());
        b[24..28].copy_from_slice(&(h as u32).to_le_bytes());
        b[28..32].copy_from_slice(&(slots as u32).to_le_bytes());
        b
    }

    fn put_slot(b: &mut [u8], slot: usize, seq: u32, ts: i64, pixels: &[u8]) {
        let image_len = pixels.len();
        let slot_len = SHM_SLOT_HEADER_LEN + image_len;
        let base = SHM_HEADER_LEN + slot * slot_len;
        b[base..base + 8].copy_from_slice(&ts.to_le_bytes());
        b[base + 8..base + 12].copy_from_slice(&seq.to_le_bytes());
        b[base + SHM_SLOT_HEADER_LEN..base + SHM_SLOT_HEADER_LEN + image_len]
            .copy_from_slice(pixels);
    }

    #[test]
    fn shm_roundtrip_includes_pid_and_sequence() {
        let mut b = ring(2, 2, 42, 2, 2, 1, 1);
        put_slot(&mut b, 0, 1, 123456, &[1, 2, 3, 4]);
        let path = tmp_path("ring.bin");
        std::fs::write(&path, &b).unwrap();
        let snapshot = load_shm_snapshot(&path, 1).unwrap();
        assert_eq!(snapshot.pid, 42);
        assert_eq!(snapshot.sequence, 2);
        assert_eq!(snapshot.frames.len(), 1);
        assert_eq!(snapshot.frames[0].ts_ns, Some(123456));
        assert_eq!(snapshot.frames[0].images[0].data, vec![1, 2, 3, 4]);
        assert_eq!(load_shm(&path, 1).unwrap(), snapshot.frames);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn shm_frame_carries_the_exposure_time_head_pose() {
        let mut b = ring(2, 2, 42, 1, 1, 1, 1);
        put_slot(&mut b, 0, 1, 123456, &[7]);
        let base = SHM_HEADER_LEN;
        b[base + 12..base + 16].copy_from_slice(&1u32.to_le_bytes());
        // The ring stores f32-derived values and need not be exactly unit length.
        let pose = [0.25f64, -0.5, 1.0, 0.0, 0.0, 0.0, 2.0];
        for (i, v) in pose.iter().enumerate() {
            b[base + 16 + i * 8..base + 24 + i * 8].copy_from_slice(&v.to_le_bytes());
        }
        let path = tmp_path("pose-ring.bin");
        std::fs::write(&path, &b).unwrap();
        let snapshot = load_shm_snapshot(&path, 1).unwrap();
        let pose = snapshot.frames[0].slam_pose.unwrap();
        assert_eq!(pose.t, [0.25, -0.5, 1.0]);
        assert!((pose.r[0][0] - 1.0).abs() < 1e-12);
        assert!(crate::geom::orthonormality_error(&pose.r) < 1e-12);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn odd_writer_sequence_rejects_the_whole_snapshot() {
        // Raw writer sequence 6 writes slot 6 and publishes 6 | 1 = 7. The old
        // reader skipped slot 7 and returned the actively-written slot 6.
        let mut b = ring(2, 7, 42, 1, 1, 1, 8);
        put_slot(&mut b, 6, 6, 600, &[60]);
        put_slot(&mut b, 7, 5, 500, &[50]);
        let path = tmp_path("busy-ring.bin");
        std::fs::write(&path, &b).unwrap();
        assert!(load_shm_snapshot(&path, 1)
            .unwrap_err()
            .contains("stable even"));
        let _ = std::fs::remove_file(&path);

        b[8..12].copy_from_slice(&8u32.to_le_bytes());
        std::fs::write(&path, &b).unwrap();
        let snapshot = load_shm_snapshot(&path, 1).unwrap();
        assert_eq!(snapshot.frames.len(), 2);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn shm_retries_until_writer_publishes_an_even_sequence() {
        let mut b = ring(2, 7, 42, 1, 1, 1, 8);
        put_slot(&mut b, 6, 6, 600, &[60]);
        let path = tmp_path("retry-ring.bin");
        std::fs::write(&path, &b).unwrap();
        let writer_path = path.clone();
        let writer = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(3));
            let mut file = std::fs::OpenOptions::new()
                .write(true)
                .open(writer_path)
                .unwrap();
            file.seek(SeekFrom::Start(8)).unwrap();
            file.write_all(&8u32.to_le_bytes()).unwrap();
            file.sync_all().unwrap();
        });
        let snapshot = load_shm_snapshot(&path, 1).unwrap();
        writer.join().unwrap();
        assert_eq!(snapshot.sequence, 8);
        assert_eq!(snapshot.frames[0].images[0].data, vec![60]);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn shm_rejects_bad_version_pid_and_sizes_without_overflow() {
        let path = tmp_path("bad-ring.bin");
        let mut bad = vec![ring(999, 2, 42, 1, 1, 1, 1), ring(2, 2, 0, 1, 1, 1, 1)];
        let mut huge = ring(2, 2, 42, 1, 1, 1, 1);
        huge[20..24].copy_from_slice(&u32::MAX.to_le_bytes());
        huge[24..28].copy_from_slice(&u32::MAX.to_le_bytes());
        bad.push(huge);
        for mut b in bad {
            put_slot(&mut b, 0, 1, 1, &[1]);
            std::fs::write(&path, &b).unwrap();
            assert!(load_shm_snapshot(&path, 1).is_err());
        }
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn pgm_preserves_whitespace_raster_prefixes() {
        for first in [b'\t', b'\n', b'\r', b' ', 0, 255] {
            let mut b = b"P5\n2 1\n255\n".to_vec();
            b.extend_from_slice(&[first, 17]);
            let image = parse_pgm(&b).unwrap();
            assert_eq!(image.data, vec![first, 17]);
        }
        let image = parse_pgm(b"P5\r\n1 1\r\n255\r\n\x20").unwrap();
        assert_eq!(image.data, vec![0x20]);
    }

    #[test]
    fn pgm_scales_maxval_and_checks_lengths() {
        let image = parse_pgm(b"P5\n3 1\n15\n\x00\x07\x0f").unwrap();
        assert_eq!(image.data, vec![0, 119, 255]);
        assert!(parse_pgm(b"P5\n1 1\n255\n\x20\x00").is_none());
        assert!(parse_pgm(b"P5\n1 1\n255\n").is_none());
        assert!(parse_pgm(b"P5\n1 1\n15\n\x10").is_none());
        assert!(parse_pgm(format!("P5\n{} 2\n255\n", usize::MAX).as_bytes()).is_none());
    }

    #[test]
    fn flat_layout_rejects_duplicate_and_missing_cameras() {
        let dir = tmp_path("duplicate-cams");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("000000_cam0.pgm"), b"P5\n1 1\n255\n\x10").unwrap();
        std::fs::write(dir.join("000000_camera0.pgm"), b"P5\n1 1\n255\n\x20").unwrap();
        let err = load(&dir, 2).unwrap_err();
        assert!(err.contains("duplicate cam0"), "{err}");
        let _ = std::fs::remove_dir_all(dir);
    }
}
