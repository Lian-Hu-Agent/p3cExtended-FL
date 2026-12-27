//! Shared room-map construction: keyframe selection, stereo triangulation, landmark association
//! across frames and multi-view refinement.

use crate::calib;
use crate::frames::Frame;
use crate::geom::{self, Pose};
use crate::map::RoomMap;
use crate::orb::{self, Descriptor, OrbParams};
use crate::refine::{self, LandmarkObs};
use crate::stereo::{self, Rig, StereoParams, StereoPoint};
use std::collections::{HashMap, HashSet};

/// Multi-view landmarks needed before a map is eligible to drive automatic drift correction.
pub const MIN_MULTI_VIEW_LANDMARKS: usize = 100;
const ASSOC_DIST: u32 = 64;
const ASSOC_ANGLE_DEG: f64 = 1.0;
const REFINE_CUTOFF_DEG: f64 = 0.75;
const VERIFY_MAX_RMS_DEG: f64 = 0.5;

/// Outcome of offering one frame to the builder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameOutcome {
    /// A keyframe was added.
    Added,
    /// The pose was too close to an existing keyframe.
    Skipped,
    /// No stereo points were triangulated.
    Empty,
    /// The exposure-time tracker pose was non-finite or not a rotation.
    InvalidPose,
}

/// Final construction statistics.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BuildStats {
    pub keyframes: usize,
    pub multi_view_landmarks: usize,
    pub skipped: usize,
    pub empty: usize,
}

/// Live progress used by callers to decide whether enough of the room has been captured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BuildProgress {
    pub keyframes: usize,
    /// Landmarks that already have at least three observations (refinement still runs at finish).
    pub multi_view_candidates: usize,
    /// Number of 30-degree heading buckets covered by keyframes (0-12).
    pub yaw_bins: u32,
    /// Diagonal of the keyframe-position bounding box (metres).
    pub position_span_m: f64,
}

fn coverage(poses: &[Pose]) -> (u32, f64) {
    let mut bins = 0u32;
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in poses {
        let forward = geom::mat_vec(&p.r, [0.0, 0.0, -1.0]);
        let yaw = forward[0].atan2(-forward[2]).rem_euclid(std::f64::consts::TAU);
        bins |= 1 << ((yaw / std::f64::consts::TAU * 12.0).floor() as u8 % 12);
        for i in 0..3 {
            lo[i] = lo[i].min(p.t[i]);
            hi[i] = hi[i].max(p.t[i]);
        }
    }
    let span = if poses.is_empty() {
        0.0
    } else {
        ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt()
    };
    (bins.count_ones(), span)
}

struct Track {
    p: [f64; 3],
    desc: Descriptor,
    obs: Vec<LandmarkObs>,
}

fn cell(p: [f64; 3]) -> (i32, i32, i32) {
    const CELL: f64 = 0.5;
    (
        (p[0] / CELL).floor() as i32,
        (p[1] / CELL).floor() as i32,
        (p[2] / CELL).floor() as i32,
    )
}

fn associate(
    tracks: &HashMap<u32, Track>,
    buckets: &HashMap<(i32, i32, i32), Vec<u32>>,
    used: &HashSet<u32>,
    p: [f64; 3],
    desc: Descriptor,
    room_from_cam0: &Pose,
    bearing: [f64; 3],
) -> Option<u32> {
    let (cx, cy, cz) = cell(p);
    let inv = room_from_cam0.inverse();
    let mut best: Option<(u32, u32, f64)> = None;
    for dx in -1..=1 {
        for dy in -1..=1 {
            for dz in -1..=1 {
                let Some(ids) = buckets.get(&(cx + dx, cy + dy, cz + dz)) else {
                    continue;
                };
                for &id in ids {
                    if used.contains(&id) {
                        continue;
                    }
                    let Some(t) = tracks.get(&id) else { continue };
                    let dist = orb::hamming(&desc, &t.desc);
                    if dist > ASSOC_DIST || geom::norm(geom::sub(p, t.p)) > 0.75 {
                        continue;
                    }
                    let local = inv.apply(t.p);
                    let n = geom::norm(local);
                    if !n.is_finite() || n <= 0.2 {
                        continue;
                    }
                    let pred = geom::scale(local, 1.0 / n);
                    let a = geom::dot(pred, bearing)
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees();
                    if !a.is_finite() || a > ASSOC_ANGLE_DEG {
                        continue;
                    }
                    if best.is_none_or(|(_, bd, ba)| a < ba || (a == ba && dist < bd)) {
                        best = Some((id, dist, a));
                    }
                }
            }
        }
    }
    best.map(|(id, _, _)| id)
}

/// Incremental map builder shared by offline and live capture.
pub struct MapBuilder {
    rig: Rig,
    map: RoomMap,
    min_dist: f64,
    min_angle: f64,
    origin: Option<Pose>,
    tracks: HashMap<u32, Track>,
    buckets: HashMap<(i32, i32, i32), Vec<u32>>,
    next_landmark: u32,
    skipped: usize,
    empty: usize,
}

impl MapBuilder {
    /// Create a builder in a gravity-aligned room frame anchored at the first accepted frame.
    pub fn new(rig: Rig, min_dist: f64, min_angle: f64) -> MapBuilder {
        let ids: Vec<usize> = rig.cams.iter().map(|c| c.id).collect();
        let mut map = RoomMap::new(&crate::map::rig_device_uid(&rig), &ids);
        map.sessions = 1;
        MapBuilder {
            rig,
            map,
            min_dist,
            min_angle,
            origin: None,
            tracks: HashMap::new(),
            buckets: HashMap::new(),
            next_landmark: 1,
            skipped: 0,
            empty: 0,
        }
    }

    /// Offer a captured frame and its exposure-time SLAM body pose.
    pub fn add_frame(
        &mut self,
        ts_ns: i64,
        frame: &Frame,
        slam_from_body: &Pose,
    ) -> Result<FrameOutcome, String> {
        let ortho = geom::orthonormality_error(&slam_from_body.r);
        if !ortho.is_finite()
            || ortho > 1e-6
            || slam_from_body.t.iter().any(|v| !v.is_finite())
        {
            self.skipped += 1;
            return Ok(FrameOutcome::InvalidPose);
        }
        let room_from_body = match self.origin {
            Some(o) => o.compose(slam_from_body),
            None => {
                let q = crate::quat::quat_of(&slam_from_body.r);
                let yaw = crate::quat::yaw_of(q);
                let ry = crate::quat::mat_of(crate::quat::qyaw(-yaw));
                let o = Pose {
                    r: ry,
                    t: geom::scale(geom::mat_vec(&ry, slam_from_body.t), -1.0),
                };
                self.origin = Some(o);
                o.compose(slam_from_body)
            }
        };
        if !self
            .map
            .wants_keyframe(&room_from_body, self.min_dist, self.min_angle)
        {
            self.skipped += 1;
            return Ok(FrameOutcome::Skipped);
        }
        let imgs = calib::frame_images(&self.rig, &frame.images)?;
        let op = OrbParams::default();
        let feats: Vec<_> = if self.rig.cams.len() <= 1 {
            self.rig
                .cams
                .iter()
                .zip(&imgs)
                .map(|(c, im)| stereo::features(im, c, &op))
                .collect()
        } else {
            // Feature extraction dominates keyframe time and cameras are independent.
            let mut slots: Vec<Option<_>> = (0..self.rig.cams.len()).map(|_| None).collect();
            let op_ref = &op;
            std::thread::scope(|scope| {
                let handles: Vec<_> = self
                    .rig
                    .cams
                    .iter()
                    .zip(&imgs)
                    .enumerate()
                    .map(|(i, (c, im))| {
                        scope.spawn(move || (i, stereo::features(im, c, op_ref)))
                    })
                    .collect();
                for handle in handles {
                    let (i, f) = handle.join().expect("feature worker panicked");
                    slots[i] = Some(f);
                }
            });
            slots.into_iter().map(|f| f.expect("camera feature slot")).collect()
        };
        let pts = stereo::triangulate(
            &feats[0],
            &feats[1],
            &self.rig.cams[0],
            &self.rig.cams[1],
            &StereoParams::default(),
        );
        if pts.is_empty() {
            self.empty += 1;
            return Ok(FrameOutcome::Empty);
        }
        let room_from_cam0 = room_from_body.compose(&self.rig.cams[0].body_from_cam);
        let mut used = HashSet::new();
        let mut assigned: Vec<(StereoPoint, Option<u32>)> = Vec::with_capacity(pts.len());
        let mut additions: Vec<(u32, LandmarkObs, bool, [f64; 3], Descriptor)> = Vec::new();
        for s in &pts {
            let bearing = feats[0].bearings.get(s.ia).copied().unwrap_or([0.0; 3]);
            let p_room = room_from_body.apply(s.p_body);
            let id = match associate(
                &self.tracks,
                &self.buckets,
                &used,
                p_room,
                s.desc,
                &room_from_cam0,
                bearing,
            ) {
                Some(id) => id,
                None => {
                    let id = self.next_landmark;
                    self.next_landmark = self
                        .next_landmark
                        .checked_add(1)
                        .filter(|&v| v < u32::MAX)
                        .ok_or("landmark ids exhausted")?;
                    id
                }
            };
            used.insert(id);
            assigned.push((*s, Some(id)));
            additions.push((
                id,
                LandmarkObs {
                    room_from_cam: room_from_cam0,
                    bearing,
                },
                !self.tracks.contains_key(&id),
                p_room,
                s.desc,
            ));
        }
        self.map
            .try_add_keyframe_landmarks(ts_ns, room_from_body, &assigned)?;
        for (id, obs, is_new, p, desc) in additions {
            if is_new {
                self.buckets.entry(cell(p)).or_default().push(id);
                self.tracks.insert(
                    id,
                    Track {
                        p,
                        desc,
                        obs: vec![obs],
                    },
                );
            } else if let Some(t) = self.tracks.get_mut(&id) {
                t.obs.push(obs);
            }
        }
        Ok(FrameOutcome::Added)
    }

    /// Refine landmarks, mark whether the map meets the drift-correction precision gate, and return it.
    pub fn finish(mut self) -> (RoomMap, BuildStats) {
        let mut ids: Vec<u32> = self.tracks.keys().copied().collect();
        ids.sort_unstable();
        let work: Vec<(u32, &Track)> = ids
            .into_iter()
            .filter_map(|id| {
                let t = self.tracks.get(&id)?;
                (t.obs.len() >= 3).then_some((id, t))
            })
            .collect();
        let threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .min(work.len().max(1));
        let refined: Vec<(u32, Option<([f64; 3], f64, usize)>)> = if threads <= 1 {
            work.iter()
                .map(|(id, t)| {
                    (*id, refine::refine(&t.obs, t.p, REFINE_CUTOFF_DEG))
                })
                .collect()
        } else {
            let chunk = work.len().div_ceil(threads);
            std::thread::scope(|scope| {
                let handles: Vec<_> = work
                    .chunks(chunk)
                    .map(|chunk| {
                        scope.spawn(move || {
                            chunk
                                .iter()
                                .map(|(id, t)| {
                                    (*id, refine::refine(&t.obs, t.p, REFINE_CUTOFF_DEG))
                                })
                                .collect::<Vec<_>>()
                        })
                    })
                    .collect();
                let mut out = Vec::with_capacity(work.len());
                for handle in handles {
                    out.extend(handle.join().expect("refinement worker panicked"));
                }
                out
            })
        };
        drop(work);
        let mut multi_view = 0u32;
        for (id, result) in refined {
            if let Some((p, rms, kept)) = result {
                if kept >= 3 && rms.is_finite() && rms <= VERIFY_MAX_RMS_DEG {
                    self.map.set_landmark_position(id, p);
                    multi_view += 1;
                }
            }
        }
        self.map.precision.multi_view_landmarks = multi_view;
        self.map.precision.verified = multi_view >= MIN_MULTI_VIEW_LANDMARKS as u32;
        let stats = BuildStats {
            keyframes: self.map.keyframes.len(),
            multi_view_landmarks: multi_view as usize,
            skipped: self.skipped,
            empty: self.empty,
        };
        (self.map, stats)
    }

    /// Cheap snapshot of how much evidence has accumulated so far (no refinement work).
    pub fn progress(&self) -> BuildProgress {
        let poses: Vec<Pose> = self.map.keyframes.iter().map(|k| k.pose).collect();
        let (yaw_bins, position_span_m) = coverage(&poses);
        BuildProgress {
            keyframes: self.map.keyframes.len(),
            multi_view_candidates: self.tracks.values().filter(|t| t.obs.len() >= 3).count(),
            yaw_bins,
            position_span_m,
        }
    }

    /// Whether the map accumulated so far is already good enough for the room-setup flow to
    /// find a floor and infer a free play area from the latest head position.
    pub fn setup_ready(&self) -> bool {
        let Some(last) = self.map.keyframes.last() else {
            return false;
        };
        let Some(floor) = crate::setup::floor_layers(&self.map, last.pose.t[1])
            .into_iter()
            .next()
        else {
            return false;
        };
        let yaw = crate::quat::yaw_of(crate::quat::quat_of(&last.pose.r));
        crate::setup::free_area(
            &self.map,
            [last.pose.t[0], last.pose.t[2]],
            yaw,
            floor.y,
        )
        .is_ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib;
    use crate::frames::Frame;
    use crate::quat::{mat_of, qyaw};

    #[test]
    fn coverage_counts_heading_buckets_and_position_span() {
        let poses = vec![
            Pose { r: mat_of(qyaw(0.0)), t: [0.0, 0.0, 0.0] },
            Pose { r: mat_of(qyaw(1.0)), t: [0.3, 0.0, 0.4] },
        ];
        let (bins, span) = coverage(&poses);
        assert_eq!(bins, 2);
        assert!((span - 0.5).abs() < 1e-9);
        assert_eq!(coverage(&[]), (0, 0.0));
    }

    #[test]
    fn invalid_tracker_pose_is_skipped_instead_of_poisoning_the_map() {
        let rig = calib::parse(
            r#"{"cams":[{"id":0,"width":8,"height":8,"fx":4.0,"fy":4.0,"cx":4.0,"cy":4.0,"k":[0,0,0,0],"body_from_cam":{"t":[0,0,0],"q":[0,0,0,1]}},{"id":1,"width":8,"height":8,"fx":4.0,"fy":4.0,"cx":4.0,"cy":4.0,"k":[0,0,0,0],"body_from_cam":{"t":[0.1,0,0],"q":[0,0,0,1]}}]}"#,
        )
        .unwrap();
        let mut builder = MapBuilder::new(rig, 0.2, 15.0);
        assert!(!builder.setup_ready());
        let frame = Frame {
            index: 1,
            ts_ns: Some(1),
            slam_pose: None,
            images: Vec::new(),
        };
        let bad = Pose { r: [[0.0; 3]; 3], t: [0.0; 3] };
        assert_eq!(
            builder.add_frame(1, &frame, &bad).unwrap(),
            FrameOutcome::InvalidPose
        );
        let (map, _) = builder.finish();
        assert!(map.keyframes.is_empty());
        assert!(map.try_encode().is_ok());
    }
}
