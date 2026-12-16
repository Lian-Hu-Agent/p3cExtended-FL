//! Calibration bridge: turns a JSON description of the headset cameras into a [`Rig`].
//!
//! Native (`cams`, metres, quaternion `x y z w`) and Basalt (`intrinsics` + `T_imu_cam`) layouts
//! are accepted.  Every camera is validated before pinhole lookup tables are allocated.

use crate::geom::{self, Pose};
use crate::kb4::Kb4;
use crate::orb::Image;
use crate::runtime;
use crate::stereo::Rig;
use serde_json::Value;
use std::path::Path;

const MAX_CALIBRATION_BYTES: u64 = 4 * 1024 * 1024;
const MAX_DIMENSION: u32 = 16_384;
const MAX_PIXELS: u64 = 32 * 1024 * 1024;
const MAX_CAMERAS: usize = 8;
const MAX_TOTAL_PIXELS: u64 = 16 * 1024 * 1024;

/// Load a rig from a JSON calibration file with an explicit input bound.
pub fn load(path: &Path) -> Result<Rig, String> {
    let bytes = runtime::read_bounded(path, MAX_CALIBRATION_BYTES)?;
    let text = String::from_utf8(bytes)
        .map_err(|_| format!("{}: calibration is not valid UTF-8", path.display()))?;
    parse(&text)
}

/// Parse and validate a rig from JSON text.  One camera is valid for relocalization; builders must
/// additionally call [`require_stereo`].
pub fn parse(text: &str) -> Result<Rig, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| format!("calibration JSON: {e}"))?;
    let parts = if v.get("cams").is_some() {
        parse_native(&v)?
    } else {
        parse_basalt(&v)?
    };
    validate_parts(&parts)?;
    Rig::from_parts(parts)
}

/// Stereo builders unconditionally use cameras 0 and 1, so reject a one-camera rig up front.
pub fn require_stereo(rig: &Rig) -> Result<(), String> {
    if rig.cams.len() < 2 {
        Err("room-map builders require at least two calibrated cameras".into())
    } else {
        Ok(())
    }
}

/// Strictly convert shared-memory images to ORB images and check calibration dimensions.
pub fn frame_images<'a>(
    rig: &Rig,
    images: &'a [crate::pngread::Grey],
) -> Result<Vec<Image<'a>>, String> {
    if images.len() != rig.cams.len() {
        return Err(format!(
            "frame has {} cameras, calibration has {}",
            images.len(),
            rig.cams.len()
        ));
    }
    images
        .iter()
        .zip(&rig.cams)
        .enumerate()
        .map(|(i, (g, c))| {
            if g.w != c.intr.width as usize || g.h != c.intr.height as usize {
                return Err(format!(
                    "camera {} (id {}): image is {}x{}, calibration is {}x{}",
                    i, c.id, g.w, g.h, c.intr.width, c.intr.height
                ));
            }
            Image::new(g.w, g.h, &g.data)
                .ok_or_else(|| format!("camera {}: invalid image buffer length", i))
        })
        .collect()
}

fn f64_of(v: &Value, key: &str) -> Result<f64, String> {
    let n = v
        .get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| format!("missing number `{key}`"))?;
    if !n.is_finite() {
        return Err(format!("`{key}` must be finite"));
    }
    Ok(n)
}

fn dimension(v: Option<&Value>, name: &str) -> Result<u32, String> {
    let n = v
        .and_then(Value::as_u64)
        .ok_or_else(|| format!("missing positive integer `{name}`"))?;
    let n = u32::try_from(n).map_err(|_| format!("`{name}` is too large"))?;
    if n == 0 || n > MAX_DIMENSION {
        return Err(format!("`{name}` must be in 1..={MAX_DIMENSION}"));
    }
    Ok(n)
}

fn arr3(v: &Value, key: &str) -> Result<[f64; 3], String> {
    let a = v
        .get(key)
        .and_then(Value::as_array)
        .ok_or_else(|| format!("missing array `{key}`"))?;
    if a.len() != 3 {
        return Err(format!("`{key}` must have 3 numbers"));
    }
    let mut out = [0.0; 3];
    for (i, x) in a.iter().enumerate() {
        out[i] = x
            .as_f64()
            .filter(|v| v.is_finite())
            .ok_or_else(|| format!("`{key}[{i}]` must be a finite number"))?;
    }
    Ok(out)
}

fn arr4(v: &Value, key: &str) -> Result<[f64; 4], String> {
    let a = v
        .get(key)
        .and_then(Value::as_array)
        .ok_or_else(|| format!("missing array `{key}`"))?;
    if a.len() != 4 {
        return Err(format!("`{key}` must have 4 numbers"));
    }
    let mut out = [0.0; 4];
    for (i, x) in a.iter().enumerate() {
        out[i] = x
            .as_f64()
            .filter(|v| v.is_finite())
            .ok_or_else(|| format!("`{key}[{i}]` must be a finite number"))?;
    }
    Ok(out)
}

/// Quaternion (x y z w) to a checked rotation matrix.
fn quat_to_mat(q: [f64; 4]) -> Result<geom::Mat3, String> {
    if !q.iter().all(|v| v.is_finite()) {
        return Err("camera quaternion must be finite".into());
    }
    let [x, y, z, w] = q;
    let n = (x * x + y * y + z * z + w * w).sqrt();
    if !n.is_finite() || !(1e-6..=1e6).contains(&n) {
        return Err("camera quaternion has zero or invalid norm".into());
    }
    let (x, y, z, w) = (x / n, y / n, z / n, w / n);
    Ok([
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

fn parse_native(v: &Value) -> Result<Vec<(usize, Kb4, Pose)>, String> {
    let cams = v["cams"].as_array().ok_or("`cams` must be an array")?;
    let mut out = Vec::new();
    for (i, c) in cams.iter().enumerate() {
        let id = match c.get("id") {
            Some(v) => usize::try_from(
                v.as_u64()
                    .ok_or_else(|| format!("camera {i}: `id` must be a non-negative integer"))?,
            )
            .map_err(|_| format!("camera {i}: `id` is too large"))?,
            None => i,
        };
        let width = dimension(c.get("width"), "width")?;
        let height = dimension(c.get("height"), "height")?;
        let fx = f64_of(c, "fx")?;
        let fy = if c.get("fy").is_some() {
            f64_of(c, "fy")?
        } else {
            fx
        };
        let cx = if c.get("cx").is_some() {
            f64_of(c, "cx")?
        } else {
            width as f64 / 2.0
        };
        let cy = if c.get("cy").is_some() {
            f64_of(c, "cy")?
        } else {
            height as f64 / 2.0
        };
        let k = match c.get("k") {
            Some(v) => {
                let a = v.as_array().ok_or("camera `k` must be an array")?;
                if a.len() != 4 {
                    return Err(format!("camera {id}: `k` must contain four numbers"));
                }
                let mut k = [0.0; 4];
                for (j, x) in a.iter().enumerate() {
                    k[j] = x
                        .as_f64()
                        .filter(|v| v.is_finite())
                        .ok_or_else(|| format!("camera {id}: invalid distortion k{j}"))?;
                }
                k
            }
            None => [0.0; 4],
        };
        let intr = Kb4::new(width, height, fx, fy, cx, cy, k, Vec::new());
        let bc = c
            .get("body_from_cam")
            .ok_or_else(|| format!("camera {id}: missing `body_from_cam`"))?;
        let t = arr3(bc, "t")?;
        let q = arr4(bc, "q")?;
        out.push((
            id,
            intr,
            Pose {
                r: quat_to_mat(q).map_err(|e| format!("camera {id}: {e}"))?,
                t,
            },
        ));
    }
    Ok(out)
}

/// 4x4 row-major matrix (camera -> IMU) to a pose.
fn mat4_to_pose(m: &[f64; 16]) -> Result<Pose, String> {
    if m[12] != 0.0 || m[13] != 0.0 || m[14] != 0.0 || m[15] != 1.0 {
        return Err("T_imu_cam last row must be [0, 0, 0, 1]".into());
    }
    Ok(Pose {
        r: [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]],
        t: [m[3], m[7], m[11]],
    })
}

fn parse_basalt(v: &Value) -> Result<Vec<(usize, Kb4, Pose)>, String> {
    let v = v.get("value0").unwrap_or(v);
    let intr = v
        .get("intrinsics")
        .and_then(Value::as_array)
        .ok_or("missing `intrinsics` (or `cams`)")?;
    let t_imu_cam = v
        .get("T_imu_cam")
        .and_then(Value::as_array)
        .ok_or("missing `T_imu_cam`")?;
    if intr.len() != t_imu_cam.len() {
        return Err("`intrinsics` and `T_imu_cam` lengths differ".into());
    }
    let res = v.get("resolution").and_then(Value::as_array);
    if res.is_some_and(|r| r.len() != intr.len()) {
        return Err("`resolution` and `intrinsics` lengths differ".into());
    }
    let mut out = Vec::new();
    for (i, (c, t)) in intr.iter().zip(t_imu_cam.iter()).enumerate() {
        let res_i = res.and_then(|r| r.get(i)).and_then(Value::as_array);
        if res_i.is_some_and(|a| a.len() != 2) {
            return Err(format!("resolution[{i}] must contain width and height"));
        }
        let width = dimension(
            res_i.and_then(|a| a.first()).or_else(|| c.get("width")),
            "width",
        )?;
        let height = dimension(
            res_i.and_then(|a| a.get(1)).or_else(|| c.get("height")),
            "height",
        )?;
        let (fx, fy, cx, cy, k) = if let Some(p) = c.get("parameters").and_then(Value::as_array) {
            if p.len() < 8 {
                return Err(format!(
                    "intrinsic {i}: parameters must contain fx fy cx cy k1 k2 k3 k4"
                ));
            }
            let g = |j: usize| {
                p.get(j)
                    .and_then(Value::as_f64)
                    .filter(|v| v.is_finite())
                    .ok_or_else(|| format!("intrinsic {i}: parameter {j} must be finite"))
            };
            (g(0)?, g(1)?, g(2)?, g(3)?, [g(4)?, g(5)?, g(6)?, g(7)?])
        } else if let Some(k) = c.get("intrinsics") {
            let f = |name: &str| f64_of(k, name).map_err(|e| format!("intrinsic {i}: {e}"));
            (
                f("fx")?,
                f("fy")?,
                f("cx")?,
                f("cy")?,
                [f("k1")?, f("k2")?, f("k3")?, f("k4")?],
            )
        } else {
            return Err(format!(
                "intrinsic {i}: missing `parameters` or `intrinsics`"
            ));
        };
        let intr = Kb4::new(width, height, fx, fy, cx, cy, k, Vec::new());
        let pose = if let Some(a) = t.as_array() {
            if a.len() != 16 {
                return Err(format!("T_imu_cam[{i}]: expected 16 numbers"));
            }
            let mut m = [0.0; 16];
            for (j, x) in a.iter().enumerate() {
                m[j] = x
                    .as_f64()
                    .filter(|v| v.is_finite())
                    .ok_or_else(|| format!("T_imu_cam[{i}][{j}] must be a finite number"))?;
            }
            mat4_to_pose(&m).map_err(|e| format!("T_imu_cam[{i}]: {e}"))?
        } else if t.get("px").is_some() {
            let f = |name: &str| f64_of(t, name).map_err(|e| format!("T_imu_cam[{i}]: {e}"));
            Pose {
                r: quat_to_mat([f("qx")?, f("qy")?, f("qz")?, f("qw")?])?,
                t: [f("px")?, f("py")?, f("pz")?],
            }
        } else if t.is_object() {
            let tt = arr3(t, "t")?;
            let q = arr4(t, "q")?;
            Pose {
                r: quat_to_mat(q)?,
                t: tt,
            }
        } else {
            return Err(format!("T_imu_cam[{i}]: expected an array or object"));
        };
        out.push((i, intr, pose));
    }
    Ok(out)
}

fn validate_parts(parts: &[(usize, Kb4, Pose)]) -> Result<(), String> {
    if parts.is_empty() {
        return Err("empty camera rig".into());
    }
    if parts.len() > MAX_CAMERAS {
        return Err(format!(
            "calibration supports at most {MAX_CAMERAS} cameras"
        ));
    }
    let mut previous = None;
    let mut total_pixels = 0u64;
    for (id, intr, pose) in parts {
        if *id > u32::MAX as usize {
            return Err(format!(
                "camera {id}: id exceeds the map format's u32 limit"
            ));
        }
        if previous.is_some_and(|p| *id <= p) {
            return Err("camera ids must be unique and in strictly increasing rig order".into());
        }
        previous = Some(*id);
        let pixels = intr.width as u64 * intr.height as u64;
        if intr.width == 0
            || intr.height == 0
            || intr.width > MAX_DIMENSION
            || intr.height > MAX_DIMENSION
            || pixels > MAX_PIXELS
        {
            return Err(format!(
                "camera {id}: invalid or excessive image dimensions"
            ));
        }
        total_pixels = total_pixels
            .checked_add(pixels)
            .ok_or("calibration image size overflow")?;
        if total_pixels > MAX_TOTAL_PIXELS {
            return Err(format!(
                "calibration cameras exceed the combined {MAX_TOTAL_PIXELS}-pixel limit"
            ));
        }
        if !intr.fx.is_finite()
            || !intr.fy.is_finite()
            || intr.fx <= 0.0
            || intr.fy <= 0.0
            || intr.fx > 1e6
            || intr.fy > 1e6
        {
            return Err(format!(
                "camera {id}: focal lengths must be finite and positive"
            ));
        }
        if !intr.cx.is_finite()
            || !intr.cy.is_finite()
            || intr.cx.abs() > 2.0 * intr.width as f64
            || intr.cy.abs() > 2.0 * intr.height as f64
        {
            return Err(format!("camera {id}: invalid principal point"));
        }
        if !intr.k.iter().all(|v| v.is_finite())
            || !intr.theta_limit.is_finite()
            || intr.theta_limit <= 0.0
        {
            return Err(format!("camera {id}: invalid KB4 distortion model"));
        }
        if !pose.t.iter().all(|v| v.is_finite() && v.abs() < 100.0)
            || !pose.r.iter().flatten().all(|v| v.is_finite())
            || geom::orthonormality_error(&pose.r) > 1e-3
            || (geom::det(&pose.r) - 1.0).abs() > 1e-3
        {
            return Err(format!(
                "camera {id}: body_from_cam is not a finite rigid pose"
            ));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn native_cam(id: usize) -> String {
        format!(
            r#"{{"id":{id},"width":64,"height":48,"fx":25.0,"fy":25.0,"cx":32.0,"cy":24.0,"k":[0,0,0,0],"body_from_cam":{{"t":[0,0,0],"q":[0,0,0,1]}}}}"#
        )
    }

    #[test]
    fn parses_p3c_calibration_shape() {
        let text = r#"{"value0":{
            "T_imu_cam":[{"px":0.0,"py":0.0,"pz":0.0,"qx":0.0,"qy":0.0,"qz":0.0,"qw":1.0}],
            "intrinsics":[{"camera_type":"kb4","intrinsics":{"fx":250.0,"fy":251.0,"cx":320.0,"cy":240.0,"k1":0.1,"k2":0.0,"k3":0.0,"k4":0.0}}],
            "resolution":[[640,480]]
        }}"#;
        let rig = parse(text).unwrap();
        assert_eq!(rig.cams.len(), 1);
        assert_eq!(rig.cams[0].intr.width, 640);
        assert_eq!(rig.cams[0].intr.fx, 250.0);
        assert_eq!(rig.cams[0].intr.k[0], 0.1);
        assert!(require_stereo(&rig).is_err());
    }

    #[test]
    fn invalid_rigs_fail_before_builder_access() {
        let one = format!("{{\"cams\":[{}]}}", native_cam(0));
        assert!(require_stereo(&parse(&one).unwrap()).is_err());
        let duplicate = format!("{{\"cams\":[{},{}]}}", native_cam(0), native_cam(0));
        assert!(parse(&duplicate).is_err());
        let zero_q = format!(
            "{{\"cams\":[{}]}}",
            native_cam(0).replace("[0,0,0,1]", "[0,0,0,0]")
        );
        assert!(parse(&zero_q).is_err());
        let zero_f = format!("{{\"cams\":[{}]}}", native_cam(0).replace("25.0", "0.0"));
        assert!(parse(&zero_f).is_err());
    }

    #[test]
    fn frame_dimensions_must_match_calibration() {
        let text = format!("{{\"cams\":[{}]}}", native_cam(0));
        let rig = parse(&text).unwrap();
        let bad = [crate::pngread::Grey {
            w: 32,
            h: 48,
            data: vec![0; 32 * 48],
        }];
        assert!(frame_images(&rig, &bad).is_err());
        let good = [crate::frames::Grey {
            w: 64,
            h: 48,
            data: vec![0; 64 * 48],
        }];
        assert_eq!(frame_images(&rig, &good).unwrap().len(), 1);
    }

    #[test]
    fn calibration_rejects_too_many_cameras_and_excessive_total_pixels() {
        let many = (0..=MAX_CAMERAS)
            .map(native_cam)
            .collect::<Vec<_>>()
            .join(",");
        assert!(parse(&format!("{{\"cams\":[{many}]}}")).is_err());
        let huge = native_cam(0)
            .replace("\"width\":64", "\"width\":16384")
            .replace("\"height\":48", "\"height\":1088");
        assert!(parse(&format!("{{\"cams\":[{huge}]}}")).is_err());
    }
}
