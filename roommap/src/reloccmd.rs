//! `p3c-roommap relocalize`: recognize a saved room in a new frame sequence and write the
//! `room_from_slam` offset (yaw + translation).

use crate::calib;
use crate::frames;
use crate::geom;
use crate::map::{self, RelocParams, RoomMap};
use crate::orb::OrbParams;
use crate::quat::{mat_of, quat_of, qyaw};
use crate::stereo;
use crate::tracking;
use std::path::PathBuf;

const MIN_CONSISTENT_FRAMES: usize = 3;
const MIN_CONSISTENT_SPAN_NS: i64 = 500_000_000;
const YAW_CLUSTER_DEG: f64 = 10.0;
const TRANSLATION_CLUSTER_M: f64 = 0.5;
const MIN_YAW_CONCENTRATION: f64 = 0.995;

/// Relocalization arguments.
pub struct Args {
    /// Frames directory or `shm:<path>`.
    pub frames: String,
    /// Tracker CSV.
    pub tracking: PathBuf,
    /// Calibration JSON.
    pub calib: PathBuf,
    /// Saved map (directory or `map.bin`).
    pub map: PathBuf,
    /// Output result file.
    pub out: PathBuf,
}

#[derive(Debug)]
struct ConsistentFix {
    yaw: f64,
    t: [f64; 3],
    frames: usize,
    mean_inliers: f64,
}

fn yaw_diff(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    d.min(std::f64::consts::TAU - d)
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(|a, b| a.total_cmp(b));
    v[v.len() / 2]
}

/// Select one dominant yaw/translation cluster and aggregate only its members. A circular mean
/// over all successful PnP frames is unsafe: opposite outliers can produce a plausible identity
/// result even when no actual frame supports it.
fn consistent_fix(
    yaws: &[f64],
    translations: &[[f64; 3]],
    times: &[i64],
    inliers: &[usize],
) -> Result<ConsistentFix, String> {
    if yaws.len() != translations.len() || yaws.len() != times.len() || yaws.len() != inliers.len()
    {
        return Err("internal relocalization aggregate length mismatch".into());
    }
    if yaws.iter().any(|v| !v.is_finite()) || translations.iter().flatten().any(|v| !v.is_finite())
    {
        return Err("non-finite relocalization result".into());
    }
    if yaws.len() < MIN_CONSISTENT_FRAMES {
        return Err(format!(
            "only {} frames relocalized; need a dominant cluster of at least {MIN_CONSISTENT_FRAMES}",
            yaws.len()
        ));
    }

    let mut best: Option<Vec<usize>> = None;
    let mut tied = false;
    for &center_yaw in yaws {
        let near: Vec<usize> = (0..yaws.len())
            .filter(|&i| yaw_diff(yaws[i], center_yaw).to_degrees() < YAW_CLUSTER_DEG)
            .collect();
        if near.len() < MIN_CONSISTENT_FRAMES {
            continue;
        }
        // A median of the whole yaw-near set can select one side of two equal-sized spatial
        // clusters and hide the tie. Enumerate every translation-centred candidate instead.
        for &center_index in &near {
            let keep: Vec<usize> = near
                .iter()
                .copied()
                .filter(|&i| {
                    geom::norm(geom::sub(translations[i], translations[center_index]))
                        < TRANSLATION_CLUSTER_M
                })
                .collect();
            if keep.len() < MIN_CONSISTENT_FRAMES {
                continue;
            }
            match best.as_ref() {
                None => {
                    best = Some(keep);
                    tied = false;
                }
                Some(current) if keep.len() > current.len() => {
                    best = Some(keep);
                    tied = false;
                }
                Some(current) if keep.len() == current.len() && keep != *current => {
                    tied = true;
                }
                _ => {}
            }
        }
    }
    if tied {
        return Err("relocalization has no unique dominant yaw/translation cluster".into());
    }
    let keep = best.ok_or_else(|| {
        format!(
            "no yaw/translation cluster contains at least {MIN_CONSISTENT_FRAMES} frames ({} relocalized)",
            yaws.len()
        )
    })?;

    let min_time = keep.iter().map(|&i| times[i]).min().unwrap_or(0);
    let max_time = keep.iter().map(|&i| times[i]).max().unwrap_or(0);
    let span = i128::from(max_time) - i128::from(min_time);
    if span < i128::from(MIN_CONSISTENT_SPAN_NS) {
        return Err(format!(
            "consistent relocalization spans only {:.3} s; need at least {:.3} s",
            span as f64 / 1e9,
            MIN_CONSISTENT_SPAN_NS as f64 / 1e9
        ));
    }

    let (sin_sum, cos_sum) = keep.iter().fold((0.0, 0.0), |(s, c), &i| {
        (s + yaws[i].sin(), c + yaws[i].cos())
    });
    let concentration = sin_sum.hypot(cos_sum) / keep.len() as f64;
    if !concentration.is_finite() || concentration < MIN_YAW_CONCENTRATION {
        return Err(format!(
            "consistent cluster yaw concentration {concentration:.4} is below {MIN_YAW_CONCENTRATION:.4}"
        ));
    }
    let yaw = sin_sum.atan2(cos_sum);
    let t = [
        median(&mut keep.iter().map(|&i| translations[i][0]).collect::<Vec<_>>()),
        median(&mut keep.iter().map(|&i| translations[i][1]).collect::<Vec<_>>()),
        median(&mut keep.iter().map(|&i| translations[i][2]).collect::<Vec<_>>()),
    ];
    let mean_inliers = keep.iter().map(|&i| inliers[i]).sum::<usize>() as f64 / keep.len() as f64;
    Ok(ConsistentFix {
        yaw,
        t,
        frames: keep.len(),
        mean_inliers,
    })
}

/// Run relocalization.
pub fn run(a: &Args) -> Result<(), String> {
    let rig = calib::load(&a.calib)?;
    let samples = tracking::load(&a.tracking)?;
    let frames = frames::load_source(&a.frames, rig.cams.len())?;
    let map = RoomMap::load(&a.map)?;
    map.validate_rig(&rig)?;
    let associated = tracking::associate_frames(&frames, &samples)?;
    let total_frames = frames.len();
    let associated_frames = associated.len();
    let op = OrbParams::default();
    let rp = RelocParams::default();
    let mut yaws = Vec::new();
    let mut translations = Vec::new();
    let mut times = Vec::new();
    let mut inliers = Vec::new();
    for pair in associated {
        let imgs = calib::frame_images(&rig, &pair.frame.images)?;
        let feats: Vec<_> = rig
            .cams
            .iter()
            .zip(&imgs)
            .map(|(c, im)| stereo::features(im, c, &op))
            .collect();
        let sample = pair.sample;
        let r_tilt = map::tilt_of(quat_of(&sample.pose.r));
        if let Some(r) = map.relocalize(&feats, &rig, &r_tilt, None, &rp) {
            let (yaw, t) = map::room_from_slam(&r, &sample.pose);
            yaws.push(yaw);
            translations.push(t);
            times.push(pair.frame.ts_ns.unwrap_or(sample.ts_ns));
            inliers.push(r.inliers);
        }
    }
    if yaws.is_empty() {
        return Err("relocalization failed on every frame".into());
    }
    let fix = consistent_fix(&yaws, &translations, &times, &inliers)?;
    let pose = geom::Pose {
        r: mat_of(qyaw(fix.yaw)),
        t: fix.t,
    };
    let q = quat_of(&pose.r);
    let text = format!(
        "yaw = {:.9}\ntx = {:.9}\nty = {:.9}\ntz = {:.9}\npx = {:.9}\npy = {:.9}\npz = {:.9}\nqx = {:.9}\nqy = {:.9}\nqz = {:.9}\nqw = {:.9}\nframes = {}\n",
        fix.yaw,
        fix.t[0],
        fix.t[1],
        fix.t[2],
        pose.t[0],
        pose.t[1],
        pose.t[2],
        q[0],
        q[1],
        q[2],
        q[3],
        fix.frames
    );
    crate::runtime::atomic_write(&a.out, text).map_err(|e| format!("{}: {e}", a.out.display()))?;
    println!(
        "relocalized: {} consistent of {} PnP successes, {} associated/{} total frames, mean inliers {:.1}, yaw {:.2} deg, t [{:.3}, {:.3}, {:.3}] -> {}",
        fix.frames,
        yaws.len(),
        associated_frames,
        total_frames,
        fix.mean_inliers,
        fix.yaw.to_degrees(),
        fix.t[0],
        fix.t[1],
        fix.t[2],
        a.out.display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn aggregate(yaws: &[f64], translations: &[[f64; 3]]) -> Result<ConsistentFix, String> {
        let times: Vec<i64> = (0..yaws.len()).map(|i| i as i64 * 250_000_000).collect();
        let inliers = vec![20; yaws.len()];
        consistent_fix(yaws, translations, &times, &inliers)
    }

    #[test]
    fn dominant_cluster_excludes_outliers() {
        let yaws = [0.10, 2.50, 0.11, 0.09, -2.0];
        let translations = [
            [1.0, 0.0, 2.0],
            [8.0, 2.0, 8.0],
            [1.01, 0.0, 2.01],
            [0.99, 0.0, 1.99],
            [-8.0, -2.0, -8.0],
        ];
        let fix = aggregate(&yaws, &translations).unwrap();
        assert_eq!(fix.frames, 3);
        assert!((fix.yaw - 0.10).abs() < 1e-9);
        assert!((fix.t[0] - 1.0).abs() < 0.02);
        assert!((fix.t[2] - 2.0).abs() < 0.02);
        assert_eq!(fix.mean_inliers, 20.0);
    }

    #[test]
    fn one_success_and_multiple_errors_cannot_make_a_fix() {
        let yaws = [0.1, 1.0, -1.0, 2.5];
        let translations = [
            [1.0, 0.0, 2.0],
            [5.0, 0.0, 5.0],
            [-5.0, 0.0, -5.0],
            [9.0, 0.0, 9.0],
        ];
        assert!(aggregate(&yaws, &translations).is_err());
        assert!(aggregate(&yaws[..1], &translations[..1]).is_err());
    }

    #[test]
    fn plausible_average_of_wrong_frames_is_rejected() {
        let d = 30.0f64.to_radians();
        let yaws = [-d, d, -d, d];
        let translations = [
            [-2.0, 0.0, -2.0],
            [2.0, 0.0, 2.0],
            [-2.0, 0.0, -2.0],
            [2.0, 0.0, 2.0],
        ];
        // Their old arithmetic/circular aggregate would look like a near-identity fix.
        assert!(aggregate(&yaws, &translations).is_err());
    }

    #[test]
    fn equal_sized_clusters_are_not_dominant() {
        let yaws = [0.0, 0.01, -0.01, 1.5, 1.51, 1.49];
        let translations = [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [3.0, 0.0, 3.0],
            [3.0, 0.0, 3.0],
            [3.0, 0.0, 3.0],
        ];
        assert!(aggregate(&yaws, &translations).is_err());
    }

    #[test]
    fn cluster_requires_time_span_and_yaw_concentration() {
        let yaws = [0.1, 0.1, 0.1];
        let translations = [[0.0; 3]; 3];
        let times = [0, 100_000_000, 200_000_000];
        assert!(consistent_fix(&yaws, &translations, &times, &[20; 3]).is_err());

        let dispersed = [0.0, 9.9f64.to_radians(), -9.9f64.to_radians()];
        let times = [0, 250_000_000, 500_000_000];
        assert!(consistent_fix(&dispersed, &translations, &times, &[20; 3]).is_err());
    }

    #[test]
    fn equal_translation_clusters_cannot_be_hidden_by_a_median() {
        let yaws = [0.1; 6];
        let translations = [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
        ];
        assert!(aggregate(&yaws, &translations).is_err());
    }

    #[test]
    fn translation_outliers_cannot_form_a_cluster() {
        let yaws = [0.1, 0.1, 0.1, 0.1];
        let translations = [
            [0.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
            [-3.0, 0.0, 0.0],
            [0.0, 5.0, 0.0],
        ];
        assert!(aggregate(&yaws, &translations).is_err());
    }
}
