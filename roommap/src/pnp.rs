//! Gravity-aware absolute pose of a multi-camera fisheye rig against a 3D map (4 DoF: yaw + translation).
//!
//! The headset's VIO supplies roll and pitch (the gravity direction), so relocalising against a saved room map only
//! has to find the heading and the position: four unknowns instead of six. Every 2D-3D correspondence constrains two of
//! them, so two correspondences are a minimal sample ([`solve_p2`]); [`ransac`] samples pairs, scores the hypotheses by
//! angular reprojection error over all cameras and polishes the winner with a robust Levenberg-Marquardt fit
//! ([`refine`]).
//!
//! # Conventions
//!
//! * `body_from_cam[c]` is the [`Pose`] `body_from_cam_c` (`p_body = R p_cam + t`); body is the IMU frame = OpenXR head
//!   axes (x right, y up, z back), camera axes are OpenCV (x right, y down, z forward). Index `c` is the camera index
//!   stored in [`Corr::cam`], so one slice describes the whole rig (e.g. `pimax_cam::slam::t_imu_cam` per camera).
//! * The map frame is gravity aligned with +Y up. The unknown is `map_from_body = (R, t)` with
//!   `R = Ry(yaw) * R_tilt`: `Ry` is the rotation about +Y (same as `pimax_cam::slam::qyaw`) and `R_tilt`
//!   (roll and pitch) is known. `p_map = R p_body + t`. `R_tilt` does not have to be free of yaw: passing the
//!   full gravity-aligned VIO orientation `R_vio` makes `yaw` the heading offset between the VIO world and the map,
//!   and `Pose4::to_pose` then gives the body pose in the map.
//! * A correspondence is a camera index, a bearing (the unit ray of the observed pixel in that camera, e.g.
//!   `Kb4::unproject`) and the 3D map point. The residual is the angle between the bearing and the direction in which
//!   the camera sees the map point under a pose: `X_c = body_from_cam_c^-1 (R^T (X - t))`.
//!
//! # The minimal solver
//!
//! Substitute `u = Ry^T t`. Then `Ry^T (X - t) = Ry^T X - u` is linear in `[cos yaw, sin yaw, u, 1]`, hence so is the
//! camera point `X_c`, and the two rows of `[f]x` per correspondence give four linear equations in the five unknowns
//! `[cos, sin, u]`: a one-dimensional affine family. Written in the *level frame* `l = Ry^T (map - t) = R_tilt * body`
//! (body centred, yaw free) a correspondence reads `Ry^T X - u = p + lambda d`: `p = R_tilt t_bc` is the camera centre,
//! `d = R_tilt R_bc f` the unit ray and `lambda > 0` the depth along it. Both rays are perpendicular to
//! `n = d_a x d_b`, so projecting the two equations on `n` and subtracting them removes `u` and leaves one equation
//! `cos * alpha + sin * beta = gamma` in the yaw alone (the affine family, `alpha`, `beta` and `gamma` follow from the
//! point difference and the camera offset). Intersecting that line with `cos^2 + sin^2 = 1` is a quadratic with zero,
//! one or two roots; each root gives the two depths by a 2x2 least squares problem and `t` from the points, and roots
//! with a non-positive depth (the point behind the camera) are dropped.
//!
//! # Typical use
//!
//! ```text
//! let body_from_cam: Vec<Pose> = (0..4).map(|i| t_imu_cam(&cal, i).unwrap()).collect();
//! let corrs: Vec<Corr> = ...;   // bearing = Kb4::unproject(u, v) of a feature, point = its landmark in the map
//! let r_tilt = ...;             // roll/pitch (or the whole gravity-aligned VIO orientation) of this frame
//! if let Some(res) = ransac(&corrs, &body_from_cam, &r_tilt, &PnpParams::default()) {
//!     let map_from_body = res.pose.to_pose(&r_tilt);   // res.inliers: indices into corrs, res.rms_deg: fit quality
//! }
//! ```
//!
//! # Degenerate input
//!
//! Nothing here panics on bad data: invalid correspondences (camera index outside the rig, zero or non-finite bearing
//! or point) are ignored, and the minimal solver returns no solution for identical points, parallel rays, two points
//! on a vertical line, rays whose plane is horizontal (yaw is unobservable) and configurations with no real root.

#![warn(missing_docs)]

use crate::geom::{add, cross, dot, mat_mul, mat_vec, norm, scale, sub, Mat3, Pose, Vec3};
use std::f64::consts::{FRAC_PI_2, PI};

/// Smallest `|d_a x d_b|` (sine of the angle between the two level-frame rays) the minimal solver accepts.
const MIN_RAY_SIN: f64 = 1e-6;
/// Smallest `|alpha, beta|` (metres: the horizontal extent of the point pair seen through the ray plane, i.e. the
/// lever arm the heading acts on) the solver accepts.
const MIN_YAW_LEVER: f64 = 1e-6;
/// Smallest distance (squared, m^2) between the two map points of a minimal sample.
const MIN_POINT_SEP2: f64 = 1e-12;
/// Smallest accepted depth (m) along a ray for a minimal-solver solution.
const MIN_DEPTH: f64 = 1e-6;
/// How far above 1 `gamma^2 / (alpha^2 + beta^2)` may be and still count as a double root (round-off).
const TANGENT_TOL: f64 = 1e-9;
/// Levenberg-Marquardt: linearisations per `refine`.
const LM_MAX_ITERS: usize = 60;
/// Levenberg-Marquardt: damping retries per linearisation.
const LM_MAX_RETRIES: usize = 14;

/// One 2D-3D correspondence of the rig.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Corr {
    /// Index of the camera in the `body_from_cam` slice given to the solvers.
    pub cam: usize,
    /// Observed ray in that camera's frame (OpenCV axes), normally a unit vector from `Kb4::unproject`; it is
    /// normalised internally, zero or non-finite bearings make the correspondence invalid.
    pub bearing: Vec3,
    /// The matching 3D point in the map frame (metres).
    pub point: Vec3,
}

/// The four unknowns: heading and position of the body in the map. With a known `R_tilt` the body pose is
/// `map_from_body = (Ry(yaw) * R_tilt, t)`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose4 {
    /// Rotation about +Y (up) in radians, in `(-pi, pi]`.
    pub yaw: f64,
    /// Body origin in the map frame (metres).
    pub t: Vec3,
}

impl Pose4 {
    /// `map_from_body` for a given roll/pitch rotation: `R = Ry(yaw) * r_tilt`, translation `t`.
    pub fn to_pose(&self, r_tilt: &Mat3) -> Pose {
        Pose {
            r: mat_mul(&rot_y(self.yaw), r_tilt),
            t: self.t,
        }
    }
}

/// Rotation about +Y by `yaw` radians (`Ry`; the same convention as `pimax_cam::slam::qyaw`).
pub fn rot_y(yaw: f64) -> Mat3 {
    let (s, c) = yaw.sin_cos();
    rot_y_cs(c, s)
}

/// `Ry` from the cosine and sine of the angle.
fn rot_y_cs(c: f64, s: f64) -> Mat3 {
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}

/// RANSAC settings; [`PnpParams::default`] gives the values in the field docs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PnpParams {
    /// Inlier threshold: angle between the observed and the predicted ray, degrees (default 1.0; must be positive,
    /// values above 89 act as 89). Also the Huber scale of the refinement.
    pub thresh_deg: f64,
    /// Upper bound on the number of minimal samples drawn (default 300).
    pub max_iters: usize,
    /// Probability of having drawn at least one all-inlier sample; sets the adaptive iteration count from the best
    /// inlier ratio so far (default 0.999; values outside `(0, 1)` act as the default).
    pub confidence: f64,
    /// A pose is only returned with at least this many inliers (default 15; values below 2 act as 2).
    pub min_inliers: usize,
    /// Seed of the sampler; equal seeds and inputs give identical results (default a fixed constant).
    pub seed: u64,
}

impl Default for PnpParams {
    fn default() -> PnpParams {
        PnpParams {
            thresh_deg: 1.0,
            max_iters: 300,
            confidence: 0.999,
            min_inliers: 15,
            seed: 0x9E37_79B9_7F4A_7C15,
        }
    }
}

/// Outcome of [`ransac`].
#[derive(Clone, Debug, PartialEq)]
pub struct PnpResult {
    /// Refined body pose.
    pub pose: Pose4,
    /// Indices into the input `corrs` that agree with `pose` within the threshold, ascending.
    pub inliers: Vec<usize>,
    /// RMS angular residual of the inliers under `pose`, degrees.
    pub rms_deg: f64,
    /// Number of minimal samples drawn (including samples that gave no hypothesis).
    pub iterations: usize,
}

/// Small deterministic generator (splitmix64); the sampler must not depend on external crates.
struct SplitMix64(u64);

impl SplitMix64 {
    fn new(seed: u64) -> SplitMix64 {
        SplitMix64(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform integer in `0..n` (multiply-shift, bias below 2^-40 for any realistic `n`).
    fn below(&mut self, n: usize) -> usize {
        ((u128::from(self.next_u64()) * n as u128) >> 64) as usize
    }
}

/// Angle wrapped to `(-pi, pi]`.
fn wrap_pi(a: f64) -> f64 {
    let mut x = a % (2.0 * PI);
    if x > PI {
        x -= 2.0 * PI;
    } else if x <= -PI {
        x += 2.0 * PI;
    }
    x
}

fn finite3(v: Vec3) -> bool {
    v.iter().all(|x| x.is_finite())
}

/// A correspondence in the level frame `l = Ry^T (map - t)` (see the module docs): everything that does not depend
/// on the unknowns is rotated by `R_tilt` once.
#[derive(Clone, Copy, Debug)]
struct Ray {
    /// Camera centre relative to the body origin, `R_tilt * t_body_cam`.
    p: Vec3,
    /// Unit viewing direction, `R_tilt * R_body_cam * bearing`.
    d: Vec3,
    /// Map point.
    x: Vec3,
}

impl Ray {
    /// `None` if the camera index is outside the rig or the bearing / point are unusable.
    fn new(c: &Corr, body_from_cam: &[Pose], r_tilt: &Mat3) -> Option<Ray> {
        let b = body_from_cam.get(c.cam)?;
        if !finite3(c.bearing) || !finite3(c.point) {
            return None;
        }
        let d = mat_vec(r_tilt, mat_vec(&b.r, c.bearing));
        let n = norm(d);
        let p = mat_vec(r_tilt, b.t);
        if !n.is_finite() || n < 1e-12 || !finite3(p) {
            return None;
        }
        Some(Ray {
            p,
            d: scale(d, 1.0 / n),
            x: c.point,
        })
    }

    /// Vector from the camera centre to the map point in the level frame, for `c = cos yaw`, `s = sin yaw`.
    fn offset(&self, c: f64, s: f64, t: Vec3) -> Vec3 {
        let y = sub(self.x, t);
        [
            c * y[0] - s * y[2] - self.p[0],
            y[1] - self.p[1],
            s * y[0] + c * y[2] - self.p[2],
        ]
    }

    /// Cosine of the angle between the observed and the predicted ray; `None` if the point sits on the camera.
    fn cos_angle(&self, c: f64, s: f64, t: Vec3) -> Option<f64> {
        let v = self.offset(c, s, t);
        let n = norm(v);
        if !n.is_finite() || n <= 1e-12 {
            return None;
        }
        let cosine = dot(self.d, v) / n;
        cosine.is_finite().then_some(cosine)
    }

    /// Angle between the observed and the predicted ray in radians (`inf` if undefined).
    fn angle(&self, c: f64, s: f64, t: Vec3) -> f64 {
        let v = self.offset(c, s, t);
        let n = norm(v);
        if !n.is_finite() || n <= 1e-12 {
            return f64::INFINITY;
        }
        let angle = norm(cross(self.d, v)).atan2(dot(self.d, v));
        if angle.is_finite() {
            angle
        } else {
            f64::INFINITY
        }
    }
}

/// Valid correspondences as rays, with their index in `corrs`.
fn build_rays(
    corrs: &[Corr],
    idx: impl Iterator<Item = usize>,
    body_from_cam: &[Pose],
    r_tilt: &Mat3,
) -> (Vec<Ray>, Vec<usize>) {
    let mut rays = Vec::new();
    let mut ids = Vec::new();
    for i in idx {
        if let Some(r) = corrs
            .get(i)
            .and_then(|c| Ray::new(c, body_from_cam, r_tilt))
        {
            rays.push(r);
            ids.push(i);
        }
    }
    (rays, ids)
}

// ------------------------------------------------------------------------------------------------------------------
// Minimal solver
// ------------------------------------------------------------------------------------------------------------------

/// Minimal solver: two correspondences give up to two poses.
///
/// With `u = Ry^T t` the camera point `X_c` is linear in `[cos yaw, sin yaw, u, 1]`; two rows of `[f]x` per
/// correspondence give four equations in the five unknowns `[cos, sin, u]`, i.e. a one-dimensional affine family. The
/// part of it that is free of `u` is `cos * alpha + sin * beta = gamma`; intersecting that line with
/// `cos^2 + sin^2 = 1` (a quadratic) gives the yaw candidates, and the depths and `t` follow in closed form (module
/// docs). Candidates that put a sampled point behind its camera (non-positive depth along the bearing, which for
/// bearings in the front half space is `X_c.z <= 0`) are rejected.
///
/// Returns an empty vector for degenerate samples (identical points, parallel rays, a vertical point pair, a
/// horizontal ray plane, an invalid correspondence or no real solution); never panics. `Corr::cam` indexes
/// `body_from_cam`; `r_tilt` is the known roll/pitch rotation (`R = Ry(yaw) * r_tilt`).
pub fn solve_p2(c: &[Corr; 2], body_from_cam: &[Pose], r_tilt: &Mat3) -> Vec<Pose4> {
    match (
        Ray::new(&c[0], body_from_cam, r_tilt),
        Ray::new(&c[1], body_from_cam, r_tilt),
    ) {
        (Some(a), Some(b)) => {
            let (sols, n) = solve_rays(&a, &b);
            sols[..n].to_vec()
        }
        _ => Vec::new(),
    }
}

/// [`solve_p2`] on prepared rays: up to two solutions and their count.
fn solve_rays(a: &Ray, b: &Ray) -> ([Pose4; 2], usize) {
    let none = ([Pose4::default(); 2], 0);
    let n = cross(a.d, b.d);
    let nn2 = dot(n, n);
    if nn2.is_nan() || nn2 <= MIN_RAY_SIN * MIN_RAY_SIN {
        return none;
    }
    let dx = sub(a.x, b.x);
    if dot(dx, dx).is_nan() || dot(dx, dx) <= MIN_POINT_SEP2 {
        return none;
    }
    let dp = sub(a.p, b.p);
    // Unit normal of the ray plane; n . (Ry^T dx - dp) = 0 is the u-free equation  cos*alpha + sin*beta = gamma.
    let m = scale(n, 1.0 / nn2.sqrt());
    let alpha = m[0] * dx[0] + m[2] * dx[2];
    let beta = m[2] * dx[0] - m[0] * dx[2];
    let gamma = dot(m, dp) - m[1] * dx[1];
    let r2 = alpha * alpha + beta * beta;
    if r2.is_nan() || r2 <= MIN_YAW_LEVER * MIN_YAW_LEVER || gamma.is_nan() {
        return none;
    }
    let ratio2 = gamma * gamma / r2;
    if ratio2 > 1.0 + TANGENT_TOL {
        return none;
    }
    // Line-circle intersection: foot point (c0, s0) of the line, half chord h along the direction (lx, ly).
    let h = (1.0 - ratio2).max(0.0).sqrt();
    let r = r2.sqrt();
    let (c0, s0) = (gamma * alpha / r2, gamma * beta / r2);
    let (lx, ly) = (-beta / r, alpha / r);
    let mut out = [Pose4::default(); 2];
    let mut count = 0;
    let signs: &[f64] = if h < 1e-12 { &[0.0] } else { &[1.0, -1.0] };
    for &sg in signs {
        let (cy, sy) = (c0 + sg * h * lx, s0 + sg * h * ly);
        let nrm = cy.hypot(sy);
        if let Some(pose) = complete(a, b, nn2, cy / nrm, sy / nrm) {
            out[count] = pose;
            count += 1;
        }
    }
    (out, count)
}

/// Depths and translation for one yaw root (`c = cos`, `s = sin`); `None` if a depth is not positive.
fn complete(a: &Ray, b: &Ray, nn2: f64, c: f64, s: f64) -> Option<Pose4> {
    let dx = sub(a.x, b.x);
    let dp = sub(a.p, b.p);
    // Ry^T dx - dp = la * d_a - lb * d_b: least squares for the depths la, lb (nn2 = 1 - (d_a . d_b)^2).
    let w = [
        c * dx[0] - s * dx[2] - dp[0],
        dx[1] - dp[1],
        s * dx[0] + c * dx[2] - dp[2],
    ];
    let k = dot(a.d, b.d);
    let (wa, wb) = (dot(a.d, w), dot(b.d, w));
    let la = (wa - k * wb) / nn2;
    let lb = (k * wa - wb) / nn2;
    if la.is_nan() || lb.is_nan() || la <= MIN_DEPTH || lb <= MIN_DEPTH {
        return None;
    }
    // Ry^T (X - t) = p + lambda d  =>  t = X - Ry (p + lambda d); the two points agree up to round-off.
    let ry = rot_y_cs(c, s);
    let ta = sub(a.x, mat_vec(&ry, add(a.p, scale(a.d, la))));
    let tb = sub(b.x, mat_vec(&ry, add(b.p, scale(b.d, lb))));
    let t = scale(add(ta, tb), 0.5);
    finite3(t).then_some(Pose4 { yaw: s.atan2(c), t })
}

// ------------------------------------------------------------------------------------------------------------------
// Scoring and RANSAC
// ------------------------------------------------------------------------------------------------------------------

/// Hypothesis quality: truncated cost (MSAC, `1 - cos(angle)` capped at the threshold) and inlier count.
#[derive(Clone, Copy, Debug)]
struct Score {
    count: usize,
    cost: f64,
}

impl Score {
    fn better_than(&self, other: &Score) -> bool {
        self.cost < other.cost || (self.cost == other.cost && self.count > other.count)
    }
}

fn score(rays: &[Ray], pose: &Pose4, cos_thr: f64) -> Score {
    let (s, c) = pose.yaw.sin_cos();
    let cap = 1.0 - cos_thr;
    let mut sc = Score {
        count: 0,
        cost: 0.0,
    };
    for r in rays {
        let e = r.cos_angle(c, s, pose.t).map_or(2.0, |ca| 1.0 - ca);
        if e <= cap {
            sc.count += 1;
        }
        sc.cost += e.min(cap);
    }
    sc
}

/// Indices (into `rays`) of the rays within the threshold of the pose.
fn inlier_ids(rays: &[Ray], pose: &Pose4, cos_thr: f64) -> Vec<usize> {
    let (s, c) = pose.yaw.sin_cos();
    rays.iter()
        .enumerate()
        .filter(|(_, r)| r.cos_angle(c, s, pose.t).is_some_and(|ca| ca >= cos_thr))
        .map(|(i, _)| i)
        .collect()
}

/// Local optimisation of a promising hypothesis: refine on its inliers, keep the result if the cost improves.
fn local_opt(rays: &[Ray], start: &Pose4, cos_thr: f64, huber_rad: f64) -> (Pose4, Score) {
    let mut pose = *start;
    let mut best = score(rays, &pose, cos_thr);
    for _ in 0..2 {
        let sel: Vec<Ray> = inlier_ids(rays, &pose, cos_thr)
            .into_iter()
            .map(|i| rays[i])
            .collect();
        if sel.len() < 3 {
            break;
        }
        let cand = refine_rays(&sel, &pose, huber_rad);
        let sc = score(rays, &cand, cos_thr);
        if !sc.better_than(&best) {
            break;
        }
        pose = cand;
        best = sc;
    }
    (pose, best)
}

/// Samples needed to draw an all-inlier pair without replacement with probability `confidence`.
fn iterations_needed(k: usize, m: usize, confidence: f64) -> usize {
    let conf = if confidence > 0.0 && confidence < 1.0 {
        confidence
    } else {
        0.999
    };
    if m < 2 || k < 2 {
        return usize::MAX;
    }
    if k >= m {
        return 1;
    }
    // One draw is an unordered pair sampled without replacement, not two independent draws with replacement.
    let all_inlier = (k as f64 * (k - 1) as f64) / (m as f64 * (m - 1) as f64);
    let n = ((1.0 - conf).ln() / (-all_inlier).ln_1p()).ceil();
    if n.is_finite() && n >= 1.0 {
        n as usize
    } else {
        usize::MAX
    }
}

/// RANSAC with [`solve_p2`] as the hypothesis generator.
///
/// Pairs of correspondences are drawn at random (all cameras together; invalid correspondences are skipped), each
/// hypothesis is scored by the truncated angular error over all correspondences, and promising ones are polished on
/// their inliers. The loop stops after `p.max_iters` samples or earlier once the iteration count implied by the best
/// inlier count and `p.confidence` is reached (`log(1 - confidence) / log(1 - k(k-1)/(m(m-1)))`). The winner is then
/// refined on its inliers ([`refine`], Huber scale `p.thresh_deg`), the inliers are collected again, refined once more,
/// and collected a last time for the report.
///
/// Returns `None` if there are fewer than `p.min_inliers` valid correspondences, if no hypothesis is found or the
/// final pose has fewer than `p.min_inliers` inliers, or if `p.thresh_deg` is not positive.
pub fn ransac(
    corrs: &[Corr],
    body_from_cam: &[Pose],
    r_tilt: &Mat3,
    p: &PnpParams,
) -> Option<PnpResult> {
    let min_inliers = p.min_inliers.max(2);
    if !(p.thresh_deg.is_finite() && p.thresh_deg > 0.0) || p.max_iters == 0 {
        return None;
    }
    let (rays, ids) = build_rays(corrs, 0..corrs.len(), body_from_cam, r_tilt);
    let m = rays.len();
    if m < min_inliers {
        return None;
    }
    let thresh_rad = p.thresh_deg.min(89.0).to_radians();
    let cos_thr = thresh_rad.cos();

    let mut rng = SplitMix64::new(p.seed);
    // `best` is the best polished hypothesis; local optimisation is triggered by records of the raw score so that a
    // polished wrong model can never keep a better raw hypothesis from being polished in turn.
    let mut best: Option<(Pose4, Score)> = None;
    let mut best_raw: Option<Score> = None;
    let mut needed = p.max_iters;
    let mut iterations = 0;
    while iterations < needed.min(p.max_iters) {
        iterations += 1;
        let i = rng.below(m);
        let mut j = rng.below(m - 1);
        if j >= i {
            j += 1;
        }
        let (sols, ns) = solve_rays(&rays[i], &rays[j]);
        for sol in &sols[..ns] {
            let raw = score(&rays, sol, cos_thr);
            if best_raw.is_some_and(|b| !raw.better_than(&b)) {
                continue;
            }
            best_raw = Some(raw);
            let (pose, polished) = local_opt(&rays, sol, cos_thr, thresh_rad);
            if best.is_some_and(|(_, b)| !polished.better_than(&b)) {
                continue;
            }
            needed = iterations_needed(polished.count, m, p.confidence);
            best = Some((pose, polished));
        }
    }
    let (mut pose, _) = best?;

    // Refine on the inliers, re-collect, refine again; accept a step only if the truncated cost does not rise.
    let mut cost = score(&rays, &pose, cos_thr).cost;
    for _ in 0..2 {
        let sel: Vec<Ray> = inlier_ids(&rays, &pose, cos_thr)
            .into_iter()
            .map(|i| rays[i])
            .collect();
        if sel.len() < 2 {
            break;
        }
        let cand = refine_rays(&sel, &pose, thresh_rad);
        let c2 = score(&rays, &cand, cos_thr).cost;
        if c2 <= cost {
            pose = cand;
            cost = c2;
        }
    }
    let inl = inlier_ids(&rays, &pose, cos_thr);
    if inl.len() < min_inliers {
        return None;
    }
    let (s, c) = pose.yaw.sin_cos();
    let sum2: f64 = inl
        .iter()
        .map(|&i| rays[i].angle(c, s, pose.t).powi(2))
        .sum();
    Some(PnpResult {
        pose,
        rms_deg: (sum2 / inl.len() as f64).sqrt().to_degrees(),
        inliers: inl.into_iter().map(|i| ids[i]).collect(),
        iterations,
    })
}

// ------------------------------------------------------------------------------------------------------------------
// Refinement
// ------------------------------------------------------------------------------------------------------------------

/// Angular residual (degrees) of one correspondence for a pose: the angle between the bearing and the direction in
/// which the camera sees the map point. `inf` for invalid correspondences (camera index outside the rig, bad
/// numbers) and for a point at the camera centre.
pub fn residual_deg(c: &Corr, body_from_cam: &[Pose], r_tilt: &Mat3, pose: &Pose4) -> f64 {
    match Ray::new(c, body_from_cam, r_tilt) {
        Some(r) => {
            let (s, cy) = pose.yaw.sin_cos();
            r.angle(cy, s, pose.t).to_degrees()
        }
        None => f64::INFINITY,
    }
}

/// Gauss-Newton / Levenberg-Marquardt on `(yaw, tx, ty, tz)` over the correspondences `idx`.
///
/// Minimises the Huber cost of the angular residuals (quadratic below `huber_deg`, linear above; a non-positive or
/// non-finite `huber_deg` means plain least squares) with Marquardt-scaled damping and step rejection, so the cost
/// never increases. The residual vector is `f x normalize(X_c)` (norm = sine of the angle, two independent
/// components, analytic Jacobian); points behind the camera carry no gradient. Entries of `idx` that are out of range
/// and invalid correspondences are ignored.
///
/// Returns the refined pose (yaw wrapped to `(-pi, pi]`) and the RMS of the plain angular residuals in degrees over
/// the valid entries (`NaN` if there are none, in which case the pose is `init`). An undefined residual, such as a
/// point at its camera centre, makes the RMS infinite rather than being silently excluded.
pub fn refine(
    corrs: &[Corr],
    idx: &[usize],
    body_from_cam: &[Pose],
    r_tilt: &Mat3,
    init: &Pose4,
    huber_deg: f64,
) -> (Pose4, f64) {
    let (rays, _) = build_rays(corrs, idx.iter().copied(), body_from_cam, r_tilt);
    let huber_rad = if huber_deg.is_finite() && huber_deg > 0.0 {
        huber_deg.to_radians()
    } else {
        0.0
    };
    let pose = refine_rays(&rays, init, huber_rad);
    let (s, c) = pose.yaw.sin_cos();
    let sum2: f64 = rays
        .iter()
        .map(|r| r.angle(c, s, pose.t))
        .map(|a| a * a)
        .sum();
    let rms = if rays.is_empty() {
        f64::NAN
    } else {
        (sum2 / rays.len() as f64).sqrt().to_degrees()
    };
    (pose, rms)
}

/// Residual `r = d x normalize(v)` (norm = sine of the angle) and its Jacobian with respect to
/// `(yaw, tx, ty, tz)`.
struct Lin {
    r: Vec3,
    j: [[f64; 4]; 3],
    cos: f64,
}

fn linearize(ray: &Ray, c: f64, s: f64, t: Vec3) -> Option<Lin> {
    let y = sub(ray.x, t);
    let v = ray.offset(c, s, t);
    let nv = norm(v);
    if !nv.is_finite() || nv <= 1e-9 {
        return None;
    }
    let vh = scale(v, 1.0 / nv);
    // dv/dyaw, dv/dt (= minus the columns of Ry^T)
    let dv = [
        [-s * y[0] - c * y[2], 0.0, c * y[0] - s * y[2]],
        [-c, 0.0, -s],
        [0.0, -1.0, 0.0],
        [s, 0.0, -c],
    ];
    let mut j = [[0.0; 4]; 3];
    for (k, dvk) in dv.iter().enumerate() {
        // d(vh) = (I - vh vh^T) dv / |v|
        let dvh = scale(sub(*dvk, scale(vh, dot(vh, *dvk))), 1.0 / nv);
        let col = cross(ray.d, dvh);
        for (row, jr) in j.iter_mut().enumerate() {
            jr[k] = col[row];
        }
    }
    let lin = Lin {
        r: cross(ray.d, vh),
        j,
        cos: dot(ray.d, vh),
    };
    (finite3(lin.r) && lin.cos.is_finite() && lin.j.iter().flatten().all(|v| v.is_finite()))
        .then_some(lin)
}

fn huber(rn: f64, delta: f64) -> f64 {
    if rn <= delta {
        0.5 * rn * rn
    } else {
        delta * (rn - 0.5 * delta)
    }
}

/// Robust cost of a pose; points behind the camera (or on it) count with the saturated residual 1.
fn robust_cost(rays: &[Ray], pose: &Pose4, delta: f64) -> f64 {
    let (s, c) = pose.yaw.sin_cos();
    rays.iter()
        .map(|ray| match linearize_cost(ray, c, s, pose.t) {
            Some(rn) => huber(rn, delta),
            None => huber(1.0, delta),
        })
        .sum()
}

/// Sine of the angle for points in front of the camera, `None` otherwise.
fn linearize_cost(ray: &Ray, c: f64, s: f64, t: Vec3) -> Option<f64> {
    let v = ray.offset(c, s, t);
    let nv = norm(v);
    if !nv.is_finite() || nv <= 1e-9 || dot(ray.d, v) <= 0.0 {
        return None;
    }
    let residual = norm(cross(ray.d, v)) / nv;
    residual.is_finite().then_some(residual.min(1.0))
}

fn normal_equations(rays: &[Ray], pose: &Pose4, delta: f64) -> ([[f64; 4]; 4], [f64; 4]) {
    let (s, c) = pose.yaw.sin_cos();
    let mut h = [[0.0; 4]; 4];
    let mut g = [0.0; 4];
    for ray in rays {
        let Some(l) = linearize(ray, c, s, pose.t) else {
            continue;
        };
        if l.cos <= 0.0 {
            continue;
        }
        let rn = norm(l.r);
        let w = if rn <= delta { 1.0 } else { delta / rn };
        for (jr, &rr) in l.j.iter().zip(l.r.iter()) {
            for (a, &ja) in jr.iter().enumerate() {
                g[a] += w * ja * rr;
                for (b, &jb) in jr.iter().enumerate() {
                    h[a][b] += w * ja * jb;
                }
            }
        }
    }
    (h, g)
}

/// Solve a 4x4 system (partial pivoting); `None` if singular or the result is not finite.
fn solve4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut piv = col;
        for row in col + 1..4 {
            if a[row][col].abs() > a[piv][col].abs() {
                piv = row;
            }
        }
        let p = a[piv][col];
        if p.is_nan() || p.abs() <= 1e-300 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for row in col + 1..4 {
            let f = a[row][col] / a[col][col];
            let pivot_row = a[col];
            for (x, pv) in a[row].iter_mut().zip(pivot_row.iter()).skip(col) {
                *x -= f * pv;
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 4];
    for row in (0..4).rev() {
        let tail: f64 = a[row][row + 1..]
            .iter()
            .zip(x[row + 1..].iter())
            .map(|(av, xv)| av * xv)
            .sum();
        x[row] = (b[row] - tail) / a[row][row];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// Levenberg-Marquardt on prepared rays (`huber_rad <= 0`: plain least squares).
fn refine_rays(rays: &[Ray], init: &Pose4, huber_rad: f64) -> Pose4 {
    let mut pose = *init;
    if rays.is_empty() || !pose.yaw.is_finite() || !finite3(pose.t) {
        return pose;
    }
    // The residual magnitude is the sine of the angle, so the Huber scale is the sine of the threshold.
    let delta = if huber_rad > 0.0 {
        huber_rad.min(FRAC_PI_2).sin()
    } else {
        f64::INFINITY
    };
    let mut cost = robust_cost(rays, &pose, delta);
    let mut mu = 1e-3;
    for _ in 0..LM_MAX_ITERS {
        let (h, g) = normal_equations(rays, &pose, delta);
        let mut accepted = None;
        for _ in 0..LM_MAX_RETRIES {
            let mut a = h;
            for (i, row) in a.iter_mut().enumerate() {
                row[i] += mu * h[i][i].max(1e-9);
            }
            let Some(step) = solve4(a, [-g[0], -g[1], -g[2], -g[3]]) else {
                mu *= 10.0;
                continue;
            };
            let cand = Pose4 {
                yaw: pose.yaw + step[0],
                t: [
                    pose.t[0] + step[1],
                    pose.t[1] + step[2],
                    pose.t[2] + step[3],
                ],
            };
            let c2 = robust_cost(rays, &cand, delta);
            if c2 <= cost {
                accepted = Some((cand, c2, step));
                mu = (mu * 0.3).max(1e-12);
                break;
            }
            mu *= 4.0;
        }
        let Some((cand, c2, step)) = accepted else {
            break;
        };
        let decrease = cost - c2;
        pose = cand;
        cost = c2;
        let step_size = step[0].abs().max(norm([step[1], step[2], step[3]]));
        if step_size < 1e-11 || decrease <= 1e-15 * cost {
            break;
        }
    }
    pose.yaw = wrap_pi(pose.yaw);
    pose
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{normalize, IDENTITY};

    #[test]
    fn adaptive_stopping_uses_exact_without_replacement_probability() {
        // k(k-1)/(m(m-1)) = 20*19/(100*99), which requires 177 draws at confidence 0.999.
        assert_eq!(iterations_needed(20, 100, 0.999), 177);
        assert_eq!(iterations_needed(20, 100, f64::NAN), 177);
        assert_eq!(iterations_needed(100, 100, 0.999), 1);
        assert_eq!(iterations_needed(2, 2, 0.999), 1);
        assert_eq!(iterations_needed(1, 100, 0.999), usize::MAX);
        assert_eq!(iterations_needed(0, 100, 0.999), usize::MAX);
        assert_eq!(iterations_needed(2, 1, 0.999), usize::MAX);
    }

    #[test]
    fn refinement_recovers_a_known_pose() {
        let expected = Pose4 {
            yaw: 0.3,
            t: [0.4, -0.2, 0.7],
        };
        let pose = expected.to_pose(&IDENTITY);
        let bearings = [
            [-0.25, 0.1, 1.0],
            [0.3, -0.15, 1.0],
            [0.1, 0.25, 1.0],
            [-0.3, -0.2, 1.0],
            [0.0, 0.0, 1.0],
            [0.4, 0.1, 1.0],
        ];
        let corrs: Vec<Corr> = bearings
            .iter()
            .enumerate()
            .map(|(i, &bearing)| {
                let bearing = normalize(bearing);
                Corr {
                    cam: 0,
                    bearing,
                    point: pose.apply(scale(bearing, 2.0 + i as f64 * 0.5)),
                }
            })
            .collect();
        let idx: Vec<usize> = (0..corrs.len()).collect();
        let init = Pose4 {
            yaw: 0.1,
            t: [0.1, 0.0, -0.2],
        };
        let (actual, rms) = refine(&corrs, &idx, &[Pose::IDENTITY], &IDENTITY, &init, 0.0);
        assert!(
            (actual.yaw - expected.yaw).abs() < 1e-7,
            "yaw {}",
            actual.yaw
        );
        assert!(norm(sub(actual.t, expected.t)) < 1e-6, "t {:?}", actual.t);
        assert!(rms < 1e-6, "RMS {rms}");
    }

    #[test]
    fn refinement_rms_does_not_hide_an_infinite_residual() {
        let corrs = [
            Corr {
                cam: 0,
                bearing: [0.0, 0.0, 1.0],
                point: [0.0, 0.0, 0.0],
            },
            Corr {
                cam: 0,
                bearing: [0.0, 0.0, 1.0],
                point: [0.0, 0.0, 2.0],
            },
        ];
        let init = Pose4::default();
        assert!(residual_deg(&corrs[0], &[Pose::IDENTITY], &IDENTITY, &init).is_infinite());
        assert_eq!(
            residual_deg(&corrs[1], &[Pose::IDENTITY], &IDENTITY, &init),
            0.0
        );
        let (_, rms) = refine(&corrs, &[0, 1], &[Pose::IDENTITY], &IDENTITY, &init, 1.0);
        assert!(
            rms.is_infinite(),
            "RMS concealed an infinite residual: {rms}"
        );
    }
}
