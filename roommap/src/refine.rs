//! Multi-view refinement of a landmark observed from several known camera poses.

use crate::geom::{self, Pose, Vec3};

/// One angular observation of a landmark from a known camera pose in the room frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LandmarkObs {
    /// Camera pose in the room frame.
    pub room_from_cam: Pose,
    /// Observed unit ray in the camera frame.
    pub bearing: Vec3,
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
    [t1, geom::cross(d, t1)]
}

fn angle_deg(obs: &LandmarkObs, p: Vec3) -> Option<f64> {
    let d = normalize(obs.bearing)?;
    let xc = obs.room_from_cam.inverse().apply(p);
    let v = normalize(xc)?;
    let c = geom::dot(d, v).clamp(-1.0, 1.0);
    Some(c.acos().to_degrees())
}

fn residual(obs: &LandmarkObs, d: Vec3, basis: &[Vec3; 2], p: Vec3) -> Option<[f64; 2]> {
    let xc = obs.room_from_cam.inverse().apply(p);
    let v = normalize(xc)?;
    let c = geom::dot(v, d);
    if !c.is_finite() || c <= 0.05 {
        return None;
    }
    let s = geom::dot(v, basis[0]);
    let t = geom::dot(v, basis[1]);
    let sn = (s * s + t * t).sqrt();
    if sn <= 1e-15 {
        return Some([0.0, 0.0]);
    }
    let a = sn.atan2(c);
    Some([s * a / sn, t * a / sn])
}

fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut pivot = col;
        for row in col + 1..3 {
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
        for j in col..3 {
            a[col][j] /= d;
        }
        b[col] /= d;
        for row in 0..3 {
            if row == col {
                continue;
            }
            let f = a[row][col];
            for j in col..3 {
                a[row][j] -= f * a[col][j];
            }
            b[row] -= f * b[col];
        }
    }
    b.iter().all(|v| v.is_finite()).then_some(b)
}

/// Refine a landmark from at least two observations.  Returns `(position, rms_deg, kept)`.
///
/// Observations more than `cutoff_deg` from the robust fit are excluded.  The initial position
/// must be finite and in front of at least one observation.
pub fn refine(
    observations: &[LandmarkObs],
    init: Vec3,
    cutoff_deg: f64,
) -> Option<(Vec3, f64, usize)> {
    if observations.len() < 2
        || init.iter().any(|v| !v.is_finite())
        || !cutoff_deg.is_finite()
        || cutoff_deg <= 0.0
    {
        return None;
    }
    let delta = cutoff_deg.to_radians();
    let huber_cost = |r: [f64; 2]| {
        let n = (r[0] * r[0] + r[1] * r[1]).sqrt();
        if n <= delta {
            0.5 * n * n
        } else {
            delta * (n - 0.5 * delta)
        }
    };
    let weight = |r: [f64; 2]| {
        let n = (r[0] * r[0] + r[1] * r[1]).sqrt();
        if n <= delta || n == 0.0 {
            1.0
        } else {
            delta / n
        }
    };
    let prep: Vec<(Vec3, [Vec3; 2])> = observations
        .iter()
        .map(|o| {
            let d = normalize(o.bearing).unwrap_or([0.0; 3]);
            (d, tangent(d))
        })
        .collect();
    let mut active: Vec<usize> = (0..observations.len())
        .filter(|&i| prep[i].0 != [0.0; 3])
        .collect();
    let mut best: Option<(Vec3, f64, usize, Vec<bool>)> = None;
    for pass in 0..2 {
        if active.len() < 2 {
            break;
        }
        let mut p = best.as_ref().map(|b| b.0).unwrap_or(init);
        let eval = |p: Vec3, ids: &[usize]| -> Option<f64> {
            let mut c = 0.0;
            for &i in ids {
                let r = residual(&observations[i], prep[i].0, &prep[i].1, p)?;
                c += huber_cost(r);
            }
            c.is_finite().then_some(c)
        };
        let mut cost = eval(p, &active)?;
        let mut lambda = 1e-6;
        for _ in 0..30 {
            let mut h = [[0.0; 3]; 3];
            let mut g = [0.0; 3];
            for &i in &active {
                let Some(r) = residual(&observations[i], prep[i].0, &prep[i].1, p) else {
                    continue;
                };
                let w = weight(r);
                let mut j = [[0.0; 3]; 2];
                for col in 0..3 {
                    let hstep = 1e-5;
                    let mut pp = p;
                    let mut pm = p;
                    pp[col] += hstep;
                    pm[col] -= hstep;
                    let Some(rp) = residual(&observations[i], prep[i].0, &prep[i].1, pp) else {
                        continue;
                    };
                    let Some(rm) = residual(&observations[i], prep[i].0, &prep[i].1, pm) else {
                        continue;
                    };
                    for row in 0..2 {
                        j[row][col] = (rp[row] - rm[row]) / (2.0 * hstep);
                    }
                }
                for row in 0..2 {
                    for a in 0..3 {
                        g[a] += j[row][a] * w * r[row];
                        for b in 0..3 {
                            h[a][b] += j[row][a] * w * j[row][b];
                        }
                    }
                }
            }
            let mut accepted = false;
            for _ in 0..8 {
                let mut d = h;
                for a in 0..3 {
                    d[a][a] += lambda * h[a][a].max(1e-12);
                }
                let Some(step) = solve3(d, [-g[0], -g[1], -g[2]]) else {
                    lambda *= 10.0;
                    continue;
                };
                let mut np = p;
                for a in 0..3 {
                    np[a] += step[a];
                }
                if let Some(c) = eval(np, &active) {
                    if c < cost {
                        p = np;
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
        let mut kept = vec![false; observations.len()];
        let mut sq = 0.0;
        let mut n = 0usize;
        for &i in &active {
            if let Some(a) = angle_deg(&observations[i], p) {
                if a <= cutoff_deg {
                    kept[i] = true;
                    sq += a * a;
                    n += 1;
                }
            }
        }
        if n < 2 {
            break;
        }
        let rms = (sq / n as f64).sqrt();
        if pass == 0 {
            active = active.into_iter().filter(|&i| kept[i]).collect();
            best = Some((p, rms, n, kept));
        } else {
            best = Some((p, rms, n, kept));
        }
    }
    best.map(|(p, rms, n, _)| (p, rms, n))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quat::{mat_of, qyaw};

    fn observations(truth: Vec3, bad: bool) -> Vec<LandmarkObs> {
        let mut out = Vec::new();
        for i in 0..8 {
            let yaw = (i as f64) * 0.35 - 1.2;
            let pose = Pose {
                r: mat_of(qyaw(yaw)),
                t: [
                    ((i * 3) % 5) as f64 * 0.2 - 0.4,
                    0.1,
                    ((i * 7) % 4) as f64 * 0.25,
                ],
            };
            let local = pose.inverse().apply(truth);
            let mut b = normalize(local).unwrap();
            if bad && i == 3 {
                b = normalize([0.5, 0.2, 1.0]).unwrap();
            }
            out.push(LandmarkObs {
                room_from_cam: pose,
                bearing: b,
            });
        }
        out
    }

    #[test]
    fn refinement_recovers_a_landmark_and_rejects_a_bad_view() {
        let truth = [0.4, 0.2, 2.3];
        let obs = observations(truth, true);
        let (p, rms, kept) = refine(&obs, [0.3, 0.1, 2.7], 0.5).unwrap();
        assert!(geom::norm(geom::sub(p, truth)) < 2e-3, "p={p:?}");
        assert!(rms < 0.05, "rms={rms}");
        assert_eq!(kept, 7);
    }

    #[test]
    fn refinement_rejects_invalid_input() {
        assert!(refine(&[], [0.0; 3], 0.5).is_none());
        assert!(refine(
            &observations([0.0, 0.0, 2.0], false),
            [f64::NAN, 0.0, 0.0],
            0.5
        )
        .is_none());
        assert!(refine(&observations([0.0, 0.0, 2.0], false), [0.0, 0.0, 2.0], 0.0).is_none());
    }
}
