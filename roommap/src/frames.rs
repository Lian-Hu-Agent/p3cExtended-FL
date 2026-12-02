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

use crate::pngread::{self, Grey};
use std::path::Path;

/// One frame: the images of every camera, in rig order.
#[derive(Clone, Debug)]
pub struct Frame {
    /// Frame index (the numeric prefix).
    pub index: u64,
    /// Images, one per camera.
    pub images: Vec<Grey>,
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
            let b = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
            parse_pgm(&b).ok_or_else(|| format!("{}: not a binary PGM", path.display()))
        }
        _ => Err(format!("{}: unsupported image type", path.display())),
    }
}

/// Minimal binary PGM (P5) parser.
fn parse_pgm(b: &[u8]) -> Option<Grey> {
    let mut i = 0;
    fn next_token(b: &[u8], i: &mut usize) -> Option<String> {
        while *i < b.len() && b[*i].is_ascii_whitespace() {
            *i += 1;
        }
        if *i < b.len() && b[*i] == b'#' {
            while *i < b.len() && b[*i] != b'\n' {
                *i += 1;
            }
            return next_token(b, i);
        }
        let s = *i;
        while *i < b.len() && !b[*i].is_ascii_whitespace() {
            *i += 1;
        }
        if s == *i {
            None
        } else {
            Some(String::from_utf8_lossy(&b[s..*i]).into_owned())
        }
    }
    if next_token(b, &mut i)? != "P5" {
        return None;
    }
    let w: usize = next_token(b, &mut i)?.parse().ok()?;
    let h: usize = next_token(b, &mut i)?.parse().ok()?;
    let max: usize = next_token(b, &mut i)?.parse().ok()?;
    if max == 0 || max > 255 {
        return None;
    }
    while i < b.len() && b[i].is_ascii_whitespace() {
        i += 1;
    }
    let n = w.checked_mul(h)?;
    if b.len() < i + n {
        return None;
    }
    Some(Grey {
        w,
        h,
        data: b[i..i + n].to_vec(),
    })
}

fn cam_index(name: &str) -> Option<usize> {
    let n = name.to_ascii_lowercase();
    let rest = n.strip_prefix("cam").or_else(|| n.strip_prefix("camera"))?;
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
                images: images?,
            });
        }
        out
    } else {
        files.sort_by_key(|(i, c, _)| (*i, *c));
        let mut out: Vec<Frame> = Vec::new();
        for (i, c, p) in files {
            if out.last().map(|f| f.index) != Some(i) {
                out.push(Frame {
                    index: i,
                    images: Vec::new(),
                });
            }
            let f = out.last_mut().unwrap();
            while f.images.len() < c {
                f.images.push(Grey {
                    w: 0,
                    h: 0,
                    data: Vec::new(),
                });
            }
            f.images.push(read_grey(&p)?);
        }
        for f in &mut out {
            if f.images.len() != cams || f.images.iter().any(|im| im.w == 0) {
                return Err(format!("frame {}: expected {cams} cameras", f.index));
            }
        }
        out
    };
    if frames.is_empty() {
        return Err(format!("{}: no frames found", dir.display()));
    }
    frames.sort_by_key(|f| f.index);
    Ok(frames)
}
