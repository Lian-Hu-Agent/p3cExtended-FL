//! Minimal PNG reader for the 8-bit greyscale frames of EuRoC recordings (non-interlaced; colour type 0, or 2/6
//! converted to grey). Enough for the datasets Monado's recorder and `omarchyvr-slam smoke-euroc` write.

use std::io::Read;
use std::path::Path;

const MAX_PNG_FILE_BYTES: u64 = 64 * 1024 * 1024;
const MAX_PNG_RAW_BYTES: usize = 64 * 1024 * 1024;

/// A decoded grey image.
#[derive(Clone, Debug, PartialEq)]
pub struct Grey {
    /// Width.
    pub w: usize,
    /// Height.
    pub h: usize,
    /// Pixels, row-major, `w` bytes per row.
    pub data: Vec<u8>,
}

fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let (a, b, c) = (a as i16, b as i16, c as i16);
    let p = a + b - c;
    let (pa, pb, pc) = ((p - a).abs(), (p - b).abs(), (p - c).abs());
    if pa <= pb && pa <= pc {
        a as u8
    } else if pb <= pc {
        b as u8
    } else {
        c as u8
    }
}

fn crc32(kind: &[u8], body: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &byte in kind.iter().chain(body) {
        crc ^= byte as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & (0u32.wrapping_sub(crc & 1)));
        }
    }
    !crc
}

fn is_critical(kind: &[u8]) -> bool {
    kind.first().is_some_and(|b| b & 0x20 == 0)
}

/// Decode PNG bytes.
pub fn decode(b: &[u8]) -> Result<Grey, String> {
    if b.len() < 8 || &b[..8] != b"\x89PNG\r\n\x1a\n" {
        return Err("not a PNG".into());
    }
    if b.len() as u64 > MAX_PNG_FILE_BYTES {
        return Err("PNG file is too large".into());
    }

    let mut i = 8usize;
    let mut idat = Vec::new();
    let mut ihdr: Option<(usize, usize, u8, u8, u8)> = None;
    let mut seen_idat = false;
    let mut idat_finished = false;
    let mut seen_iend = false;
    while i < b.len() {
        let header_end = i.checked_add(8).ok_or("PNG chunk offset overflow")?;
        let chunk_header = b.get(i..header_end).ok_or("truncated PNG chunk header")?;
        let len = u32::from_be_bytes(chunk_header[..4].try_into().unwrap()) as usize;
        let kind = &chunk_header[4..8];
        let body_start = i.checked_add(8).ok_or("PNG chunk offset overflow")?;
        let body_end = body_start
            .checked_add(len)
            .ok_or("PNG chunk length overflow")?;
        let chunk_end = body_end.checked_add(4).ok_or("PNG chunk length overflow")?;
        let body = b
            .get(body_start..body_end)
            .ok_or("truncated PNG chunk body")?;
        let crc_bytes = b
            .get(body_end..chunk_end)
            .ok_or("truncated PNG chunk CRC")?;
        let expected = u32::from_be_bytes(crc_bytes.try_into().unwrap());
        let actual = crc32(kind, body);
        if expected != actual {
            return Err(format!(
                "PNG chunk {} has bad CRC (expected {expected:08x}, computed {actual:08x})",
                String::from_utf8_lossy(kind)
            ));
        }

        if seen_idat && kind != b"IDAT" {
            idat_finished = true;
        }
        match kind {
            b"IHDR" => {
                if i != 8 || ihdr.is_some() || len != 13 {
                    return Err("PNG IHDR must be first, unique, and exactly 13 bytes".into());
                }
                let w = u32::from_be_bytes(body[0..4].try_into().unwrap()) as usize;
                let h = u32::from_be_bytes(body[4..8].try_into().unwrap()) as usize;
                if body[10] != 0 || body[11] != 0 {
                    return Err("unsupported PNG compression or filter method".into());
                }
                ihdr = Some((w, h, body[8], body[9], body[12]));
            }
            b"IDAT" => {
                if ihdr.is_none() || idat_finished || seen_iend {
                    return Err("PNG IDAT is out of order".into());
                }
                let new_len = idat
                    .len()
                    .checked_add(body.len())
                    .ok_or("PNG compressed size overflow")?;
                if new_len as u64 > MAX_PNG_FILE_BYTES {
                    return Err("PNG compressed data is too large".into());
                }
                idat.extend_from_slice(body);
                seen_idat = true;
            }
            b"IEND" => {
                if len != 0 || ihdr.is_none() || !seen_idat {
                    return Err("PNG IEND must be empty and follow IHDR/IDAT".into());
                }
                seen_iend = true;
                i = chunk_end;
                if i != b.len() {
                    return Err("trailing data after PNG IEND".into());
                }
                break;
            }
            b"PLTE" => {}
            _ if is_critical(kind) => {
                return Err(format!(
                    "unsupported critical PNG chunk {}",
                    String::from_utf8_lossy(kind)
                ));
            }
            _ => {}
        }
        i = chunk_end;
    }
    if !seen_iend {
        return Err("PNG has no IEND".into());
    }

    let (w, h, depth, ctype, interlace) = ihdr.ok_or("PNG has no IHDR")?;
    if depth != 8 || interlace != 0 || !matches!(ctype, 0 | 2 | 6) || w == 0 || h == 0 {
        return Err(format!(
            "unsupported PNG (depth {depth}, colour type {ctype}, interlace {interlace})"
        ));
    }
    let bpp = match ctype {
        0 => 1,
        2 => 3,
        _ => 4,
    };
    let stride = w.checked_mul(bpp).ok_or("PNG row size overflow")?;
    let row_len = stride.checked_add(1).ok_or("PNG row size overflow")?;
    let raw_len = h.checked_mul(row_len).ok_or("PNG data size overflow")?;
    let out_len = w.checked_mul(h).ok_or("PNG image size overflow")?;
    if raw_len > MAX_PNG_RAW_BYTES || out_len > MAX_PNG_RAW_BYTES {
        return Err(format!(
            "PNG decoded data is too large ({raw_len} bytes, limit {MAX_PNG_RAW_BYTES})"
        ));
    }
    let raw = miniz_oxide::inflate::decompress_to_vec_zlib_with_limit(&idat, raw_len)
        .map_err(|e| format!("PNG inflate failed or exceeded {raw_len} bytes: {e:?}"))?;
    if raw.len() != raw_len {
        return Err(format!(
            "PNG data length mismatch (expected {raw_len}, got {})",
            raw.len()
        ));
    }

    let mut prev = vec![0u8; stride];
    let mut cur = vec![0u8; stride];
    let mut out = Vec::with_capacity(out_len);
    for y in 0..h {
        let row = &raw[y * row_len..(y + 1) * row_len];
        let f = row[0];
        for x in 0..stride {
            let a = if x >= bpp { cur[x - bpp] } else { 0 };
            let up = prev[x];
            let c = if x >= bpp { prev[x - bpp] } else { 0 };
            let v = row[1 + x];
            cur[x] = match f {
                0 => v,
                1 => v.wrapping_add(a),
                2 => v.wrapping_add(up),
                3 => v.wrapping_add(((a as u16 + up as u16) / 2) as u8),
                4 => v.wrapping_add(paeth(a, up, c)),
                _ => return Err(format!("bad PNG filter {f}")),
            };
        }
        if bpp == 1 {
            out.extend_from_slice(&cur);
        } else {
            out.extend(
                cur.chunks_exact(bpp).map(|p| {
                    ((p[0] as u16 * 77 + p[1] as u16 * 150 + p[2] as u16 * 29) >> 8) as u8
                }),
            );
        }
        std::mem::swap(&mut prev, &mut cur);
    }
    Ok(Grey { w, h, data: out })
}

/// Read a PNG file, with limits on both compressed input and decompressed output.
pub fn read(path: &Path) -> Result<Grey, String> {
    let f = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut b = Vec::new();
    f.take(MAX_PNG_FILE_BYTES + 1)
        .read_to_end(&mut b)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if b.len() as u64 > MAX_PNG_FILE_BYTES {
        return Err(format!("{}: PNG file is too large", path.display()));
    }
    decode(&b).map_err(|e| format!("{}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], body: &[u8]) {
        out.extend_from_slice(&(body.len() as u32).to_be_bytes());
        out.extend_from_slice(kind);
        out.extend_from_slice(body);
        out.extend_from_slice(&crc32(kind, body).to_be_bytes());
    }

    fn png(raw: &[u8], w: u32, h: u32, include_iend: bool) -> Vec<u8> {
        let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
        let mut ihdr = Vec::new();
        ihdr.extend_from_slice(&w.to_be_bytes());
        ihdr.extend_from_slice(&h.to_be_bytes());
        ihdr.extend_from_slice(&[8, 0, 0, 0, 0]);
        chunk(&mut out, b"IHDR", &ihdr);
        chunk(
            &mut out,
            b"IDAT",
            &miniz_oxide::deflate::compress_to_vec_zlib(raw, 6),
        );
        if include_iend {
            chunk(&mut out, b"IEND", &[]);
        }
        out
    }

    #[test]
    fn decodes_a_checked_png() {
        assert_eq!(crc32(b"IEND", &[]), 0xae42_6082);
        let image = decode(&png(&[0, 42], 1, 1, true)).unwrap();
        assert_eq!(
            image,
            Grey {
                w: 1,
                h: 1,
                data: vec![42]
            }
        );
    }

    #[test]
    fn rejects_short_ihdr_and_bad_or_missing_crc() {
        let mut short = b"\x89PNG\r\n\x1a\n".to_vec();
        chunk(&mut short, b"IHDR", &[]);
        chunk(&mut short, b"IEND", &[]);
        assert!(decode(&short).unwrap_err().contains("IHDR"));

        let mut bad_crc = png(&[0, 42], 1, 1, true);
        bad_crc[29..33].fill(0);
        assert!(decode(&bad_crc).unwrap_err().contains("CRC"));

        let mut truncated = png(&[0, 42], 1, 1, true);
        truncated.truncate(truncated.len() - 1);
        assert!(decode(&truncated).is_err());
    }

    #[test]
    fn requires_complete_idat_and_iend() {
        let missing_iend = png(&[0, 42], 1, 1, false);
        assert!(decode(&missing_iend).unwrap_err().contains("IEND"));

        let mut trailing = png(&[0, 42], 1, 1, true);
        trailing.push(0);
        assert!(decode(&trailing).unwrap_err().contains("trailing"));

        let too_short = png(&[0], 1, 1, true);
        assert!(decode(&too_short).unwrap_err().contains("length mismatch"));
        let too_long = png(&[0, 42, 99], 1, 1, true);
        assert!(decode(&too_long).is_err());
    }

    #[test]
    fn rejects_dimension_overflow_and_huge_output_before_allocating() {
        let huge = png(&[0], u32::MAX, u32::MAX, true);
        assert!(decode(&huge).is_err());
        let invalid_filter = png(&[5, 42], 1, 1, true);
        assert!(decode(&invalid_filter).unwrap_err().contains("filter 5"));
    }
}
