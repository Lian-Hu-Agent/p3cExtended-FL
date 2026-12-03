//! Calibration bridge: turns a JSON description of the headset cameras into a [`Rig`].
//!
//! Two layouts are accepted.
//!
//! Native (`cams`, metres, quaternion `x y z w`):
//!
//! ```json
//! {"cams": [
//!   {"id": 0, "width": 640, "height": 480,
//!    "fx": 250.0, "fy": 250.0, "cx": 320.0, "cy": 240.0,
//!    "k": [0.1, -0.05, 0.01, -0.002],
//!    "body_from_cam": {"t": [0.0, 0.0, 0.0], "q": [0.0, 0.0, 0.0, 1.0]}}
//! ]}
//! ```
//!
//! Basalt (`intrinsics` + `T_imu_cam`), the format of Basalt's `calibration.json`:
//! `intrinsics[i].parameters = [fx, fy, cx, cy, k1, k2, k3, k4]` and `T_imu_cam[i]` a 4x4 row-major
//! matrix (camera coordinates -> IMU coordinates).

use crate::geom::{self, Pose};
use crate::kb4::Kb4;
use crate::stereo::Rig;
use serde_json::Value;
use std::path::Path;

/// Load a rig from a JSON calibration file.
pub fn load(path: &Path) -> Result<Rig, String> {
    let text =
        std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse(&text)
}

/// Parse a rig from JSON text.
pub fn parse(text: &str) -> Result<Rig, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| format!("calibration JSON: {e}"))?;
    let parts = if v.get("cams").is_some() {
        parse_native(&v)?
    } else {
        parse_basalt(&v)?
    };
    Rig::from_parts(parts)
}

fn f64_of(v: &Value, key: &str) -> Result<f64, String> {
    v.get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| format!("missing number `{key}`"))
}

fn arr3(v: &Value, key: &str) -> Result<[f64; 3], String> {
    let a = v
        .get(key)
        .and_then(Value::as_array)
        .ok_or_else(|| format!("missing array `{key}`"))?;
    if a.len() != 3 {
        return Err(format!("`{key}` must have 3 numbers"));
    }
    Ok([
        a[0].as_f64().ok_or("bad number")?,
        a[1].as_f64().ok_or("bad number")?,
        a[2].as_f64().ok_or("bad number")?,
    ])
}

fn arr4(v: &Value, key: &str) -> Result<[f64; 4], String> {
    let a = v
        .get(key)
        .and_then(Value::as_array)
        .ok_or_else(|| format!("missing array `{key}`"))?;
    if a.len() != 4 {
        return Err(format!("`{key}` must have 4 numbers"));
    }
    Ok([
        a[0].as_f64().ok_or("bad number")?,
        a[1].as_f64().ok_or("bad number")?,
        a[2].as_f64().ok_or("bad number")?,
        a[3].as_f64().ok_or("bad number")?,
    ])
}

/// Quaternion (x y z w) to a rotation matrix.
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

fn parse_native(v: &Value) -> Result<Vec<(usize, Kb4, Pose)>, String> {
    let cams = v["cams"].as_array().ok_or("`cams` must be an array")?;
    let mut out = Vec::new();
    for (i, c) in cams.iter().enumerate() {
        let id = c.get("id").and_then(Value::as_u64).unwrap_or(i as u64) as usize;
        let width = c.get("width").and_then(Value::as_u64).unwrap_or(640) as u32;
        let height = c.get("height").and_then(Value::as_u64).unwrap_or(480) as u32;
        let fx = f64_of(c, "fx")?;
        let fy = f64_of(c, "fy").unwrap_or(fx);
        let cx = f64_of(c, "cx").unwrap_or(width as f64 / 2.0);
        let cy = f64_of(c, "cy").unwrap_or(height as f64 / 2.0);
        let k = c
            .get("k")
            .and_then(Value::as_array)
            .map(|a| {
                let mut k = [0.0; 4];
                for (j, x) in a.iter().take(4).enumerate() {
                    k[j] = x.as_f64().unwrap_or(0.0);
                }
                k
            })
            .unwrap_or([0.0; 4]);
        let intr = Kb4::new(width, height, fx, fy, cx, cy, k, Vec::new());
        let bc = c
            .get("body_from_cam")
            .ok_or_else(|| format!("camera {id}: missing `body_from_cam`"))?;
        let t = arr3(bc, "t")?;
        let q = arr4(bc, "q")?;
        out.push((id, intr, Pose { r: quat_to_mat(q), t }));
    }
    Ok(out)
}

/// 4x4 row-major matrix (camera -> IMU) to a pose.
fn mat4_to_pose(m: &[f64; 16]) -> Pose {
    let r = [
        [m[0], m[1], m[2]],
        [m[4], m[5], m[6]],
        [m[8], m[9], m[10]],
    ];
    Pose {
        r,
        t: [m[3], m[7], m[11]],
    }
}

fn parse_basalt(v: &Value) -> Result<Vec<(usize, Kb4, Pose)>, String> {
    // Basalt's cereal JSON wraps the fields in `value0`; native Basalt files and the
    // pimax_p3c writer both do this.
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
    let mut out = Vec::new();
    for (i, (c, t)) in intr.iter().zip(t_imu_cam.iter()).enumerate() {
        let res_i = res.and_then(|r| r.get(i)).and_then(Value::as_array);
        let width = res_i
            .and_then(|a| a.first())
            .and_then(Value::as_u64)
            .or_else(|| c.get("width").and_then(Value::as_u64))
            .unwrap_or(640) as u32;
        let height = res_i
            .and_then(|a| a.get(1))
            .and_then(Value::as_u64)
            .or_else(|| c.get("height").and_then(Value::as_u64))
            .unwrap_or(480) as u32;
        let (fx, fy, cx, cy, k) = if let Some(p) = c.get("parameters").and_then(Value::as_array) {
            if p.len() < 4 {
                return Err(format!("intrinsic {i}: need at least fx fy cx cy"));
            }
            let g = |j: usize| p.get(j).and_then(Value::as_f64).unwrap_or(0.0);
            (g(0), g(1), g(2), g(3), [g(4), g(5), g(6), g(7)])
        } else if let Some(k) = c.get("intrinsics") {
            // pimax_p3c: {"camera_type": "kb4", "intrinsics": {"fx":..,"k1":..}}
            let f = |name: &str| k.get(name).and_then(Value::as_f64).unwrap_or(0.0);
            (
                f("fx"),
                f("fy"),
                f("cx"),
                f("cy"),
                [f("k1"), f("k2"), f("k3"), f("k4")],
            )
        } else {
            return Err(format!(
                "intrinsic {i}: missing `parameters` or `intrinsics`"
            ));
        };
        let intr = Kb4::new(width, height, fx, fy, cx, cy, k, Vec::new());
        let pose = if let Some(a) = t.as_array() {
            if a.len() == 16 {
                let mut m = [0.0; 16];
                for (j, x) in a.iter().enumerate() {
                    m[j] = x.as_f64().unwrap_or(0.0);
                }
                mat4_to_pose(&m)
            } else {
                return Err(format!("T_imu_cam[{i}]: expected 16 numbers"));
            }
        } else if t.get("px").is_some() {
            // pimax_p3c: {"px":..,"py":..,"pz":..,"qx":..,"qy":..,"qz":..,"qw":..}
            let g = |name: &str| t.get(name).and_then(Value::as_f64).unwrap_or(0.0);
            Pose {
                r: quat_to_mat([g("qx"), g("qy"), g("qz"), g("qw")]),
                t: [g("px"), g("py"), g("pz")],
            }
        } else if t.is_object() {
            let tt = arr3(t, "t")?;
            let q = arr4(t, "q")?;
            Pose {
                r: quat_to_mat(q),
                t: tt,
            }
        } else {
            return Err(format!("T_imu_cam[{i}]: expected an array or object"));
        };
        out.push((i, intr, pose));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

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
    }
}
