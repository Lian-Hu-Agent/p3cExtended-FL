//! Quaternion helpers shared by the room map (ported from omarchyvr, MIT/Apache-2.0).
use crate::geom::{self, Mat3, Vec3};

/// Quaternion `[x, y, z, w]`.
pub type Quat = [f64; 4];

/// Identity quaternion.
pub const QUAT_ID: Quat = [0.0, 0.0, 0.0, 1.0];

/// Hamilton product `a * b` (apply `b` first).
pub fn qmul(a: Quat, b: Quat) -> Quat {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// Conjugate (inverse of a unit quaternion).
pub fn qconj(q: Quat) -> Quat {
    [-q[0], -q[1], -q[2], q[3]]
}

/// Normalise (identity for a zero quaternion).
pub fn qnorm(q: Quat) -> Quat {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n < 1e-12 || !n.is_finite() {
        QUAT_ID
    } else {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    }
}

/// Rotate a vector.
pub fn qrot(q: Quat, v: Vec3) -> Vec3 {
    let u = [q[0], q[1], q[2]];
    let uv = geom::cross(u, v);
    let uuv = geom::cross(u, uv);
    geom::add(
        v,
        geom::add(geom::scale(uv, 2.0 * q[3]), geom::scale(uuv, 2.0)),
    )
}

/// Rotation angle in degrees.
pub fn qangle_deg(q: Quat) -> f64 {
    let q = qnorm(q);
    (2.0 * q[3].abs().min(1.0).acos()).to_degrees()
}

/// Rotation about +Y (up) by `rad`.
pub fn qyaw(rad: f64) -> Quat {
    [0.0, (rad / 2.0).sin(), 0.0, (rad / 2.0).cos()]
}

/// Yaw (rotation about +Y) part of `q`: the angle that takes forward (-Z) to `q`'s forward projected on the
/// floor. Gravity-aligned frames only differ by such a yaw.
pub fn yaw_of(q: Quat) -> f64 {
    let d = qrot(q, [0.0, 0.0, -1.0]);
    if d[0].abs() < 1e-9 && d[2].abs() < 1e-9 {
        // Looking straight up/down: use the up vector's tilt direction instead.
        let u = qrot(q, [0.0, 1.0, 0.0]);
        if d[1] > 0.0 {
            // Straight up, Ry(yaw) * Rx(+90 deg) maps up to [sin(yaw), 0, cos(yaw)].
            return u[0].atan2(u[2]);
        }
        // Straight down has the opposite up-vector convention.
        return (-u[0]).atan2(-u[2]);
    }
    (-d[0]).atan2(-d[2])
}

/// Matrix to quaternion (re-export for the C side).
pub fn quat_of(m: &Mat3) -> Quat {
    geom::quat_from_mat(m)
}

/// Quaternion to a row-major matrix.
pub fn mat_of(q: Quat) -> Mat3 {
    let c0 = qrot(q, [1.0, 0.0, 0.0]);
    let c1 = qrot(q, [0.0, 1.0, 0.0]);
    let c2 = qrot(q, [0.0, 0.0, 1.0]);
    geom::from_cols(c0, c1, c2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn yaw_pitch(yaw: f64, pitch_deg: f64) -> Quat {
        qmul(qyaw(yaw), quat_of(&geom::rot_x(pitch_deg)))
    }

    fn assert_yaw(actual: f64, expected: f64, eps: f64) {
        let err = (actual - expected + PI).rem_euclid(2.0 * PI) - PI;
        assert!(err.abs() < eps, "yaw {actual}, expected {expected}");
    }

    #[test]
    fn straight_up_and_down_preserve_yaw() {
        for yaw in [-2.8, -1.2, 0.0, 0.4, 2.8] {
            assert_yaw(yaw_of(yaw_pitch(yaw, 90.0)), yaw, 1e-10);
            assert_yaw(yaw_of(yaw_pitch(yaw, -90.0)), yaw, 1e-10);
        }
    }

    #[test]
    fn yaw_is_continuous_as_forward_approaches_vertical() {
        for yaw in [-1.2, 0.4] {
            for pitch in [80.0, 89.0, 89.999999, 90.0] {
                assert_yaw(yaw_of(yaw_pitch(yaw, pitch)), yaw, 1e-7);
            }
            for pitch in [-80.0, -89.0, -89.999999, -90.0] {
                assert_yaw(yaw_of(yaw_pitch(yaw, pitch)), yaw, 1e-7);
            }
        }
    }
}
