//! Joint registration of several camera frames against one room map.
//!
//! A drift check captures a short window of frames while the wearer moves.  Their relative poses are
//! known from SLAM, so every 2D-3D correspondence observes the same four degree-of-freedom transform
//! `room_from_slam` (yaw and translation; roll/pitch come from gravity).  This module fits that one
//! transform to all frames at once instead of averaging independent per-frame PnP poses, and reports
//! the covariance of the result so callers can refuse corrections that are not precise enough.

use crate::geom::{self, Pose, Vec3};
use crate::pnp::{rot_y, Pose4};

/// One bearing/landmark observation from a frame whose camera pose in the SLAM frame is known.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointObs {
    /// Camera pose in the SLAM frame (`slam_from_cam`).
    pub cam_pose_slam: Pose,
    /// Observed unit ray in the camera frame.
    pub bearing: Vec3,
    /// Landmark position in the room frame (metres).
    pub point: Vec3,
    /// Caller-assigned frame number, used to reject whole frames and to split a window in half.
    pub frame: usize,
}

/// Parameters of [`solve`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointParams {
    /// Huber scale and final inlier cutoff, degrees.
    pub cutoff_deg: f64,
    /// Maximum Levenberg-Marquardt iterations per seed.
    pub max_iters: usize,
    /// Minimum accepted inlier observations.
    pub min_inliers: usize,
}

impl Default for JointParams {
    fn default() -> Self {
        JointParams {
            cutoff_deg: 0.75,
            max_iters: 40,
            min_inliers: 12,
        }
    }
}

/// Result of a joint fit.
#[derive(Clone, Debug)]
pub struct JointSolution {
    /// Fitted `room_from_slam`.
    pub pose: Pose4,
    /// Covariance of `[yaw, tx, ty, tz]` (rad, m, m, m).
    pub cov: [[f64; 4]; 4],
    /// Standard deviations of the parameters.
    pub sigma: [f64; 4],
    /// Inlier flag per input observation.
    pub inlier: Vec<bool>,
    /// Accepted observations.
    pub inliers: usize,
    /// RMS angular residual of accepted observations, degrees.
    pub rms_deg: f64,
    /// Robust objective at the solution.
    pub cost: f64,
}

impl JointSolution {
    /// Conservative 95 % position radius from the covariance trace (metres).
    pub fn pos_95_m(&self) -> f64 {
        2.0 * (self.cov[1][1] + self.cov[2][2] + self.cov[3][3])
            .max(0.0)
            .sqrt()
    }

    /// Conservative 95 % yaw interval (degrees).
    pub fn yaw_95_deg(&self) -> f64 {
        2.0 * self.cov[0][0].max(0.0).sqrt().to_degrees()
    }

    /// Whether this fit meets the provisional precision budget for an automatic drift correction.
    pub fn passes_precision_budget(&self) -> bool {
        self.pos_95_m().is_finite()
            && self.yaw_95_deg().is_finite()
            && self.pos_95_m() <= 0.01
            && self.yaw_95_deg() <= 0.15
    }
}

fn normalize(v: Vec3) -> Option<Vec3> {
    let n = geom::norm(v);
    (n.is_finite() && n > 1e-12).then(|| geom::scale(v, 1.0 / n))
}

fn tangent(d: Vec3) -> [Vec3; 2] {
    let a = if d[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let t1 = geom::normalize(geom::cross(d, a));
    let t2 = geom::cross(d, t1);
    [t1, t2]
}

/// Two-component angular residual of one observation, in radians, or `None` for invalid/behind input.
fn residual(obs: &JointObs, d: Vec3, basis: &[Vec3; 2], p: &Pose4) -> Option<[f64; 2]> {
    let r_rs = rot_y(p.yaw);
    let r_rc = geom::mat_mul(&r_rs, &obs.cam_pose_slam.r);
    let t_rc = geom::add(geom::mat_vec(&r_rs, obs.cam_pose_slam.t), p.t);
    let delta = geom::sub(obs.point, t_rc);
    let xc = geom::mat_vec(&geom::transpose(&r_rc), delta);
    let pred = normalize(xc)?;
    let c = geom::dot(pred, d);
    if !c.is_finite() || c <= 0.05 {
        return None;
    }
    let s = geom::dot(pred, basis[0]);
    let t = geom::dot(pred, basis[1]);
    let sn = (s * s + t * t).sqrt();
    if sn <= 1e-15 {
        return Some([0.0, 0.0]);
    }
    let angle = sn.atan2(c);
    Some([s * angle / sn, t * angle / sn])
}

fn huber_cost(r: [f64; 2], delta: f64) -> f64 {
    let n = (r[0] * r[0] + r[1] * r[1]).sqrt();
    if n <= delta {
        0.5 * n * n
    } else {
        delta * (n - 0.5 * delta)
    }
}

fn weight(r: [f64; 2], delta: f64) -> f64 {
    let n = (r[0] * r[0] + r[1] * r[1]).sqrt();
    if n <= delta || n == 0.0 {
        1.0
    } else {
        delta / n
    }
}

fn solve4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut pivot = col;
        for row in col + 1..4 {
            if a[row][col].abs() > a[pivot][col].abs() {
                pivot = row;
            }
        }
        if !a[pivot][col].is_finite() || a[pivot][col].abs() < 1e-18 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        let d = a[col][col];
        for j in col..4 {
            a[col][j] /= d;
        }
        b[col] /= d;
        for row in 0..4 {
            if row == col {
                continue;
            }
            let f = a[row][col];
            for j in col..4 {
                a[row][j] -= f * a[col][j];
            }
            b[row] -= f * b[col];
        }
    }
    b.iter().all(|v| v.is_finite()).then_some(b)
}

fn wrap_pi(mut a: f64) -> f64 {
    while a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    while a <= -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

fn prepared(obs: &[JointObs]) -> (Vec<Vec3>, Vec<[Vec3; 2]>) {
    let mut dirs = Vec::with_capacity(obs.len());
    let mut bases = Vec::with_capacity(obs.len());
    for o in obs {
        let d = normalize(o.bearing).unwrap_or([0.0, 0.0, 0.0]);
        dirs.push(d);
        bases.push(tangent(d));
    }
    (dirs, bases)
}

fn jacobian(obs: &JointObs, d: Vec3, basis: &[Vec3; 2], p: &Pose4) -> Option<[[f64; 4]; 2]> {
    let r0 = residual(obs, d, basis, p)?;
    let _ = r0;
    let mut j = [[0.0; 4]; 2];
    const H: [f64; 4] = [1e-6, 1e-5, 1e-5, 1e-5];
    for k in 0..4 {
        let mut plus = *p;
        let mut minus = *p;
        let add = |q: &mut Pose4, s: f64| match k {
            0 => q.yaw = wrap_pi(q.yaw + s),
            _ => q.t[k - 1] += s,
        };
        add(&mut plus, H[k]);
        add(&mut minus, -H[k]);
        let rp = residual(obs, d, basis, &plus)?;
        let rm = residual(obs, d, basis, &minus)?;
        for row in 0..2 {
            j[row][k] = (rp[row] - rm[row]) / (2.0 * H[k]);
        }
    }
    Some(j)
}

fn evaluate(
    obs: &[JointObs],
    dirs: &[Vec3],
    bases: &[[Vec3; 2]],
    p: &Pose4,
    delta: f64,
) -> Option<f64> {
    let mut cost = 0.0;
    for (i, o) in obs.iter().enumerate() {
        let r = residual(o, dirs[i], &bases[i], p)?;
        cost += huber_cost(r, delta);
    }
    cost.is_finite().then_some(cost)
}

/// Fit `room_from_slam` to all observations, starting from `init`.
///
/// Observations farther than `cutoff_deg` from the fitted model are excluded and the fit is repeated
/// once.  The returned covariance is derived from the final weighted Jacobian and residual scale; a
/// tiny residual floor prevents a numerically perfect synthetic fit from reporting zero uncertainty.
pub fn solve(obs: &[JointObs], init: &Pose4, params: &JointParams) -> Option<JointSolution> {
    if obs.len() < params.min_inliers.max(4)
        || !params.cutoff_deg.is_finite()
        || params.cutoff_deg <= 0.0
        || !init.yaw.is_finite()
        || init.t.iter().any(|v| !v.is_finite())
    {
        return None;
    }
    let cutoff = params.cutoff_deg.min(10.0).to_radians();
    let delta = cutoff;
    let (dirs, bases) = prepared(obs);
    let mut active: Vec<usize> = (0..obs.len())
        .filter(|&i| normalize(obs[i].bearing).is_some() && dirs[i] != [0.0, 0.0, 0.0])
        .collect();
    let mut best: Option<JointSolution> = None;
    for pass in 0..2 {
        if active.len() < params.min_inliers.max(4) {
            break;
        }
        let sub: Vec<JointObs> = active.iter().map(|&i| obs[i]).collect();
        let sd: Vec<Vec3> = active.iter().map(|&i| dirs[i]).collect();
        let sb: Vec<[Vec3; 2]> = active.iter().map(|&i| bases[i]).collect();
        let mut pose = if let Some(prev) = &best {
            prev.pose
        } else {
            *init
        };
        let mut lambda = 1e-6;
        let mut cost = evaluate(&sub, &sd, &sb, &pose, delta)?;
        for _ in 0..params.max_iters {
            let mut h = [[0.0; 4]; 4];
            let mut g = [0.0; 4];
            for (i, o) in sub.iter().enumerate() {
                let Some(r) = residual(o, sd[i], &sb[i], &pose) else {
                    continue;
                };
                let w = weight(r, delta);
                let Some(j) = jacobian(o, sd[i], &sb[i], &pose) else {
                    continue;
                };
                for row in 0..2 {
                    for a in 0..4 {
                        g[a] += j[row][a] * w * r[row];
                        for b in 0..4 {
                            h[a][b] += j[row][a] * w * j[row][b];
                        }
                    }
                }
            }
            let mut accepted = false;
            for _ in 0..8 {
                let mut d = h;
                for a in 0..4 {
                    d[a][a] += lambda * h[a][a].max(1e-12);
                }
                let Some(step) = solve4(d, [-g[0], -g[1], -g[2], -g[3]]) else {
                    lambda *= 10.0;
                    continue;
                };
                let mut next = pose;
                next.yaw = wrap_pi(pose.yaw + step[0]);
                for a in 0..3 {
                    next.t[a] = pose.t[a] + step[a + 1];
                }
                if let Some(c) = evaluate(&sub, &sd, &sb, &next, delta) {
                    if c < cost {
                        pose = next;
                        cost = c;
                        lambda = (lambda * 0.3).max(1e-12);
                        accepted = true;
                        break;
                    }
                }
                lambda *= 10.0;
            }
            if !accepted {
                break;
            }
        }
        // Collect inliers and compute the weighted covariance at the fitted pose.
        let mut inlier = vec![false; obs.len()];
        let mut h = [[0.0; 4]; 4];
        let mut weighted_sq = 0.0;
        let mut rms_sq = 0.0;
        let mut n = 0usize;
        for (i, o) in sub.iter().enumerate() {
            let Some(r) = residual(o, sd[i], &sb[i], &pose) else {
                continue;
            };
            let angle = (r[0] * r[0] + r[1] * r[1]).sqrt();
            if angle > cutoff {
                continue;
            }
            let Some(j) = jacobian(o, sd[i], &sb[i], &pose) else {
                continue;
            };
            let w = weight(r, delta);
            for row in 0..2 {
                for a in 0..4 {
                    for b in 0..4 {
                        h[a][b] += j[row][a] * w * j[row][b];
                    }
                }
            }
            weighted_sq += w * (r[0] * r[0] + r[1] * r[1]);
            rms_sq += r[0] * r[0] + r[1] * r[1];
            inlier[active[i]] = true;
            n += 1;
        }
        if n < params.min_inliers.max(4) {
            break;
        }
        let dof = (2 * n).saturating_sub(4).max(1) as f64;
        let floor = 0.02f64.to_radians();
        let variance = (weighted_sq / dof).max(floor * floor);
        let mut cov = [[0.0; 4]; 4];
        for col in 0..4 {
            let mut rhs = [0.0; 4];
            rhs[col] = 1.0;
            let inv = solve4(h, rhs)?;
            for row in 0..4 {
                cov[row][col] = inv[row] * variance;
            }
        }
        let mut sigma = [0.0; 4];
        for a in 0..4 {
            sigma[a] = cov[a][a].max(0.0).sqrt();
        }
        let sol = JointSolution {
            pose,
            cov,
            sigma,
            inlier,
            inliers: n,
            rms_deg: (rms_sq / n as f64).sqrt().to_degrees(),
            cost,
        };
        if pass == 0 {
            active = active.into_iter().filter(|&i| sol.inlier[i]).collect();
            best = Some(sol);
        } else {
            best = Some(sol);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quat::{mat_of, qyaw};

    fn pose(yaw: f64, t: Vec3) -> Pose4 {
        Pose4 { yaw, t }
    }

    fn synthetic(truth: &Pose4, frames: usize, per_frame: usize) -> Vec<JointObs> {
        let r_rs = rot_y(truth.yaw);
        let mut out = Vec::new();
        for f in 0..frames {
            let yaw = (f as f64) * 0.04 - 0.2;
            let cam_pose_slam = Pose {
                r: mat_of(qyaw(yaw)),
                t: [0.1 * (f as f64), 0.02 * (f as f64), 0.05 * (f % 3) as f64],
            };
            let cam_room = Pose {
                r: geom::mat_mul(&r_rs, &cam_pose_slam.r),
                t: geom::add(geom::mat_vec(&r_rs, cam_pose_slam.t), truth.t),
            };
            let inv = cam_room.inverse();
            for k in 0..per_frame {
                let x = (k as f64) * 0.11 - 1.0 + 0.01 * f as f64;
                let y = ((k * 7) % 5) as f64 * 0.13 - 0.2;
                let z = ((k * 3) % 7) as f64 * 0.2 + 2.0;
                let point = [x, y, z];
                let bearing = normalize(inv.apply(point)).unwrap();
                out.push(JointObs {
                    cam_pose_slam,
                    bearing,
                    point,
                    frame: f,
                });
            }
        }
        out
    }

    #[test]
    fn joint_fit_recovers_one_transform_for_all_frames() {
        let truth = pose(0.12, [0.4, 0.1, -0.3]);
        let obs = synthetic(&truth, 6, 30);
        let sol = solve(&obs, &pose(0.08, [0.3, 0.0, -0.1]), &JointParams::default()).unwrap();
        assert!((sol.pose.yaw - truth.yaw).abs() < 1e-5, "{}", sol.pose.yaw);
        assert!(geom::norm(geom::sub(sol.pose.t, truth.t)) < 1e-4);
        assert!(
            sol.passes_precision_budget(),
            "pos95 {} yaw95 {}",
            sol.pos_95_m(),
            sol.yaw_95_deg()
        );
        assert_eq!(sol.inliers, obs.len());
    }

    #[test]
    fn joint_fit_rejects_outlier_observations() {
        let truth = pose(-0.3, [1.0, -0.2, 0.5]);
        let mut obs = synthetic(&truth, 4, 25);
        for i in (0..obs.len()).step_by(17) {
            let r = obs[i].cam_pose_slam.r;
            obs[i].bearing = geom::normalize(geom::mat_vec(&r, [0.2, 0.1, 1.0]));
        }
        let sol = solve(
            &obs,
            &pose(-0.25, [0.9, -0.1, 0.4]),
            &JointParams::default(),
        )
        .unwrap();
        assert!(sol.pose.t[0] - truth.t[0] < 2e-3);
        assert!(sol.inlier.iter().any(|v| !*v));
        assert!(sol.inliers < obs.len());
    }

    #[test]
    fn degenerate_observations_do_not_claim_precision() {
        let truth = pose(0.1, [0.2, 0.0, 0.0]);
        let mut obs = synthetic(&truth, 3, 4);
        for o in &mut obs {
            o.point = [o.point[0], 0.0, 3.0];
        }
        let params = JointParams {
            min_inliers: 4,
            ..Default::default()
        };
        if let Some(sol) = solve(&obs, &truth, &params) {
            assert!(!sol.passes_precision_budget(), "sigma {:?}", sol.sigma);
        }
    }
}
