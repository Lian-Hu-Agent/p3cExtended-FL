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
}

/// Final construction statistics.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BuildStats {
    pub keyframes: usize,
    pub multi_view_landmarks: usize,
    pub skipped: usize,
    pub empty: usize,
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
        let feats: Vec<_> = self
            .rig
            .cams
            .iter()
            .zip(&imgs)
            .map(|(c, im)| stereo::features(im, c, &OrbParams::default()))
            .collect();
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
        let mut multi_view = 0u32;
        let mut ids: Vec<u32> = self.tracks.keys().copied().collect();
        ids.sort_unstable();
        for id in ids {
            let Some(t) = self.tracks.get(&id) else {
                continue;
            };
            if t.obs.len() < 3 {
                continue;
            }
            if let Some((p, rms, kept)) = refine::refine(&t.obs, t.p, REFINE_CUTOFF_DEG) {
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
}
