//! The room map: stereo keyframes (pose in the room frame + their triangulated ORB points in room
//! coordinates), saved per room, and relocalisation of a new frame against it (descriptor matching on the best
//! keyframes, then gravity-aware 4-DoF PnP over all rig cameras). Anchors are named poses in the same room
//! frame, so they come back where they were when a later session relocalises.
//!
//! Room frame: gravity aligned, y up (the frame the driver reports to Monado). A session's tracker world
//! ("slam" frame, also y up) is tied to it by `room_from_slam` = yaw + translation.

use crate::geom::{self, Mat3, Pose, Vec3};
use crate::orb::{self, Descriptor};
use crate::pnp::{self, Corr, PnpParams};
use crate::quat::{mat_of, qmul, quat_of, qyaw, yaw_of, Quat};
use crate::stereo::{Features, Rig, StereoPoint};
use std::collections::HashSet;
use std::io::{self, Read};
use std::path::{Path, PathBuf};

/// File magic.
pub const MAGIC: &[u8; 4] = b"PXRM";
/// File format version.
pub const VERSION: u32 = 2;
/// Version read for legacy maps; they are never trusted for automatic drift correction.
pub const LEGACY_VERSION: u32 = 1;
/// Largest map file accepted by [`RoomMap::load`] or [`RoomMap::decode`].
pub const MAX_MAP_BYTES: usize = 256 * 1024 * 1024;
const MAX_STRING_BYTES: usize = 4096;
const MAX_CAMERAS: usize = 8;
const MIN_KEYFRAME_BYTES: usize = 4 + 8 + 4 + 7 * 8 + 4;
const MAP_POINT_BYTES: usize = 3 * 4 + 32 + 4;
const LEGACY_MAP_POINT_BYTES: usize = 3 * 4 + 32;
const MIN_ANCHOR_BYTES: usize = 4 + 7 * 8;
const MAX_KEYFRAMES: usize = MAX_MAP_BYTES / MIN_KEYFRAME_BYTES;
const MAX_POINTS_PER_KEYFRAME: usize = MAX_MAP_BYTES / MAP_POINT_BYTES;
const MAX_ANCHORS: usize = MAX_MAP_BYTES / MIN_ANCHOR_BYTES;

/// Stable identifier for the descriptor schema and ordered calibration used to build a map.
///
/// The fingerprint is FNV-1a over an explicit little-endian representation, rather than Rust's
/// `Hash` implementation, so its value does not depend on process-randomised hash keys.
pub fn rig_device_uid(rig: &Rig) -> String {
    fn bytes(hash: &mut u64, b: &[u8]) {
        for &v in b {
            *hash ^= v as u64;
            *hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
    fn u64_at(hash: &mut u64, v: u64) {
        bytes(hash, &v.to_le_bytes());
    }
    fn f64_at(hash: &mut u64, v: f64) {
        u64_at(hash, v.to_bits());
    }

    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    bytes(&mut hash, b"p3c-roommap-rig-v1\0");
    bytes(&mut hash, &orb::DESCRIPTOR_VERSION.to_le_bytes());
    u64_at(&mut hash, rig.cams.len() as u64);
    for cam in &rig.cams {
        u64_at(&mut hash, cam.id as u64);
        bytes(&mut hash, &cam.intr.width.to_le_bytes());
        bytes(&mut hash, &cam.intr.height.to_le_bytes());
        for v in [cam.intr.fx, cam.intr.fy, cam.intr.cx, cam.intr.cy] {
            f64_at(&mut hash, v);
        }
        for v in cam.intr.k {
            f64_at(&mut hash, v);
        }
        u64_at(&mut hash, cam.intr.extra.len() as u64);
        for v in &cam.intr.extra {
            f64_at(&mut hash, *v);
        }
        u64_at(&mut hash, cam.intr.use_extra as u64);
        for row in cam.body_from_cam.r {
            for v in row {
                f64_at(&mut hash, v);
            }
        }
        for v in cam.body_from_cam.t {
            f64_at(&mut hash, v);
        }
    }
    format!("p3c-orb{}-{hash:016x}", orb::DESCRIPTOR_VERSION)
}

/// One map point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapPoint {
    /// Position in the room frame (m).
    pub p: Vec3,
    /// ORB descriptor.
    pub desc: Descriptor,
    /// Stable landmark id shared by observations of the same physical point.
    pub landmark: u32,
}

/// One keyframe.
#[derive(Clone, Debug, PartialEq)]
pub struct Keyframe {
    /// Id (unique in the map).
    pub id: u32,
    /// Capture time (ns, the session's clock; informative).
    pub ts_ns: i64,
    /// Session counter when it was added.
    pub session: u32,
    /// `room_from_body` at capture.
    pub pose: Pose,
    /// Points seen in this keyframe (room frame).
    pub points: Vec<MapPoint>,
}

/// A named pose in the room frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Anchor {
    /// Name.
    pub name: String,
    /// Position (m).
    pub p: Vec3,
    /// Orientation x y z w.
    pub q: Quat,
}

/// The map of one room.
#[derive(Clone, Debug, PartialEq)]
pub struct RoomMap {
    /// Headset calibration uid the map was built with.
    pub device_uid: String,
    /// Factory camera ids of the rig.
    pub cams: Vec<u32>,
    /// Sessions merged into the map.
    pub sessions: u32,
    /// Keyframes.
    pub keyframes: Vec<Keyframe>,
    /// Anchors.
    pub anchors: Vec<Anchor>,
    /// Construction quality metadata used to decide whether the map may drive automatic drift
    /// correction.  Maps built before the landmark-precision format have `verified == false`.
    pub precision: MapPrecision,
    /// Next landmark id handed out for points added without an assigned id.
    next_landmark: u32,
    next_id: u32,
}

impl Default for RoomMap {
    fn default() -> Self {
        RoomMap {
            device_uid: String::new(),
            cams: Vec::new(),
            sessions: 0,
            keyframes: Vec::new(),
            anchors: Vec::new(),
            precision: MapPrecision::default(),
            next_landmark: 1,
            next_id: 0,
        }
    }
}

/// Precision metadata recorded by the map builder.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct MapPrecision {
    /// Landmarks observed and refined in at least three views.
    pub multi_view_landmarks: u32,
    /// Builder completed the multi-view refinement pass and the map passed its quality checks.
    pub verified: bool,
}

impl RoomMap {
    /// Whether periodic drift correction is allowed to publish offsets from this map.
    pub fn trusted_for_drift(&self) -> bool {
        self.precision.verified && self.precision.multi_view_landmarks >= 100
    }
}

/// Rotation of a gravity-aligned orientation without its yaw (roll/pitch only): `q = Ry(yaw_of(q)) * tilt`.
pub fn tilt_of(q: Quat) -> Mat3 {
    mat_of(qmul(qyaw(-yaw_of(q)), q))
}

/// Yaw-only part of a rotation matrix (gravity-aligned frames differ by a yaw).
pub fn yaw_of_mat(r: &Mat3) -> f64 {
    yaw_of(quat_of(r))
}

/// Relocalisation parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct RelocParams {
    /// Keyframes matched in full after ranking.
    pub top_k: usize,
    /// Query descriptors used for ranking.
    pub rank_sample: usize,
    /// Descriptor distance for ranking hits.
    pub rank_dist: u32,
    /// Matching distance / ratio.
    pub max_dist: u32,
    /// Lowe ratio.
    pub ratio: f32,
    /// PnP.
    pub pnp: PnpParams,
    /// Inliers needed.
    pub min_inliers: usize,
    /// Inlier fraction of the correspondences needed.
    pub min_inlier_frac: f64,
}

impl Default for RelocParams {
    fn default() -> Self {
        RelocParams {
            top_k: 3,
            rank_sample: 200,
            rank_dist: 45,
            max_dist: 80,
            ratio: 0.9,
            pnp: PnpParams {
                thresh_deg: 1.5,
                max_iters: 800,
                confidence: 0.999,
                min_inliers: 10,
                seed: 7,
            },
            min_inliers: 15,
            min_inlier_frac: 0.1,
        }
    }
}

/// A relocalisation.
#[derive(Clone, Debug, PartialEq)]
pub struct Reloc {
    /// `room_from_body` of the query.
    pub room_from_body: Pose,
    /// Inliers.
    pub inliers: usize,
    /// Correspondences tried.
    pub corrs: usize,
    /// RMS angular residual (deg).
    pub rms_deg: f64,
    /// Keyframes used.
    pub keyframes: Vec<u32>,
}

/// Session alignment from one relocalisation: `room_from_slam` (yaw, translation) given the tracker's pose of
/// the same frame (`slam_from_body`).
pub fn room_from_slam(r: &Reloc, slam_from_body: &Pose) -> (f64, Vec3) {
    let m = r.room_from_body.compose(&slam_from_body.inverse());
    let yaw = yaw_of_mat(&m.r);
    // Re-derive the translation for the yaw-only rotation so the body lands exactly on the relocalised position.
    let ry = mat_of(qyaw(yaw));
    let t = geom::sub(r.room_from_body.t, geom::mat_vec(&ry, slam_from_body.t));
    (yaw, t)
}

impl RoomMap {
    /// New, empty map.
    pub fn new(device_uid: &str, cams: &[usize]) -> RoomMap {
        RoomMap {
            device_uid: device_uid.to_string(),
            cams: cams.iter().map(|&c| c as u32).collect(),
            ..Default::default()
        }
    }

    fn validate_camera_ids(&self, rig: &Rig) -> Result<(), String> {
        let ids: Result<Vec<u32>, String> = rig
            .cams
            .iter()
            .map(|c| {
                u32::try_from(c.id)
                    .map_err(|_| format!("camera id {} does not fit the map format", c.id))
            })
            .collect();
        let ids = ids?;
        if self.cams != ids {
            return Err(format!(
                "room map camera order/ids {:?} do not match current rig {:?}",
                self.cams, ids
            ));
        }
        Ok(())
    }

    /// Check that this map's descriptor/calibration fingerprint and ordered camera IDs match `rig`.
    pub fn validate_rig(&self, rig: &Rig) -> Result<(), String> {
        let expected = rig_device_uid(rig);
        if self.device_uid != expected {
            return Err(format!(
                "room map calibration/descriptor mismatch (map `{}`, current `{expected}`)",
                self.device_uid
            ));
        }
        self.validate_camera_ids(rig)
    }

    /// Upgrade a legacy `p3c` UID after the user explicitly confirms that the headset and
    /// calibration have not changed. Returns `false` when the map was already current.
    pub fn migrate_legacy_uid(&mut self, rig: &Rig) -> Result<bool, String> {
        let expected = rig_device_uid(rig);
        if self.device_uid == expected {
            self.validate_camera_ids(rig)?;
            return Ok(false);
        }
        if self.device_uid != "p3c" {
            return Err(format!(
                "refusing to migrate non-legacy UID `{}`; expected `p3c` or `{expected}`",
                self.device_uid
            ));
        }
        self.validate_camera_ids(rig)?;
        self.validate_contents()?;
        self.device_uid = expected;
        self.validate_rig(rig)?;
        Ok(true)
    }

    /// Total map points.
    pub fn points(&self) -> usize {
        self.keyframes.iter().map(|k| k.points.len()).sum()
    }

    /// A compact JSON summary of the map (anchors, counts, camera ids).
    ///
    /// This compatibility wrapper panics for a programmatically-constructed invalid map. Use
    /// [`RoomMap::try_export_json`] when the map did not come from [`RoomMap::decode`].
    pub fn export_json(&self) -> String {
        self.try_export_json()
            .expect("cannot export invalid room map")
    }

    /// Fallible JSON export that refuses non-finite poses, points, or anchors.
    pub fn try_export_json(&self) -> Result<String, String> {
        self.validate_contents()?;
        let mut s = String::new();
        s.push_str("{\n");
        s.push_str(&format!(
            "  \"device_uid\": {},\n",
            json_quote(&self.device_uid)
        ));
        s.push_str(&format!("  \"cams\": {:?},\n", self.cams));
        s.push_str(&format!("  \"sessions\": {},\n", self.sessions));
        s.push_str(&format!("  \"keyframes\": {},\n", self.keyframes.len()));
        s.push_str(&format!("  \"points\": {},\n", self.points()));
        s.push_str("  \"anchors\": [");
        for (i, a) in self.anchors.iter().enumerate() {
            if i > 0 {
                s.push(',');
            }
            s.push_str(&format!(
                "\n    {{\"name\": {}, \"p\": [{}, {}, {}], \"q\": [{}, {}, {}, {}]}}",
                json_quote(&a.name),
                a.p[0],
                a.p[1],
                a.p[2],
                a.q[0],
                a.q[1],
                a.q[2],
                a.q[3]
            ));
        }
        s.push_str("\n  ]\n}\n");
        Ok(s)
    }

    /// True when no keyframe is within `min_dist` metres *and* `min_angle_deg` of viewing direction.
    pub fn wants_keyframe(&self, room_from_body: &Pose, min_dist: f64, min_angle_deg: f64) -> bool {
        self.wants_keyframe_in(room_from_body, min_dist, min_angle_deg, None)
    }

    /// [`RoomMap::wants_keyframe`] counting only the keyframes of `session` (None: all keyframes).
    pub fn wants_keyframe_in(
        &self,
        room_from_body: &Pose,
        min_dist: f64,
        min_angle_deg: f64,
        session: Option<u32>,
    ) -> bool {
        let fwd = geom::mat_vec(&room_from_body.r, [0.0, 0.0, -1.0]);
        !self
            .keyframes
            .iter()
            .filter(|k| session.is_none_or(|s| k.session == s))
            .any(|k| {
                let d = geom::norm(geom::sub(k.pose.t, room_from_body.t));
                let kf = geom::mat_vec(&k.pose.r, [0.0, 0.0, -1.0]);
                d < min_dist && geom::angle_deg(fwd, kf) < min_angle_deg
            })
    }

    /// Add a keyframe from stereo points (body frame) at `room_from_body`. Returns its id.
    ///
    /// This compatibility wrapper panics only if the process has exhausted the 32-bit ID space or
    /// constructed a conflicting `next_id`. [`RoomMap::try_add_keyframe`] exposes those errors.
    pub fn add_keyframe(&mut self, ts_ns: i64, room_from_body: Pose, pts: &[StereoPoint]) -> u32 {
        self.try_add_keyframe(ts_ns, room_from_body, pts)
            .expect("could not allocate a keyframe id")
    }

    /// Fallible keyframe insertion with checked, unique IDs.
    pub fn try_add_keyframe(
        &mut self,
        ts_ns: i64,
        room_from_body: Pose,
        pts: &[StereoPoint],
    ) -> Result<u32, String> {
        let assigned: Vec<(StereoPoint, Option<u32>)> = pts.iter().map(|p| (*p, None)).collect();
        self.try_add_keyframe_landmarks(ts_ns, room_from_body, &assigned)
            .map(|(id, _)| id)
    }

    /// Add a keyframe whose points may reference existing landmarks or allocate new ids.
    pub fn try_add_keyframe_landmarks(
        &mut self,
        ts_ns: i64,
        room_from_body: Pose,
        pts: &[(StereoPoint, Option<u32>)],
    ) -> Result<(u32, Vec<u32>), String> {
        let id = self.next_id;
        if self.keyframes.iter().any(|k| k.id == id) {
            return Err(format!("keyframe id {id} is already in use"));
        }
        let next = id
            .checked_add(1)
            .filter(|&next| next < u32::MAX)
            .ok_or("no keyframe IDs remain")?;
        let mut next_landmark = self.next_landmark.max(1);
        let mut ids = Vec::with_capacity(pts.len());
        let mut points = Vec::with_capacity(pts.len());
        for (s, assigned) in pts {
            let landmark = match assigned {
                Some(l) => {
                    if *l == 0 || *l == u32::MAX {
                        return Err("invalid landmark id".into());
                    }
                    *l
                }
                None => {
                    let l = next_landmark;
                    next_landmark = next_landmark
                        .checked_add(1)
                        .filter(|&v| v < u32::MAX)
                        .ok_or("landmark ids exhausted")?;
                    l
                }
            };
            if landmark >= next_landmark {
                next_landmark = landmark
                    .checked_add(1)
                    .filter(|&v| v < u32::MAX)
                    .ok_or("landmark ids exhausted")?;
            }
            ids.push(landmark);
            points.push(MapPoint {
                p: room_from_body.apply(s.p_body),
                desc: s.desc,
                landmark,
            });
        }
        self.keyframes.push(Keyframe {
            id,
            ts_ns,
            session: self.sessions,
            pose: room_from_body,
            points,
        });
        self.next_id = next;
        self.next_landmark = next_landmark;
        Ok((id, ids))
    }

    /// Replace every observation position of one landmark after multi-view refinement.
    pub fn set_landmark_position(&mut self, landmark: u32, p: Vec3) {
        for keyframe in &mut self.keyframes {
            for point in &mut keyframe.points {
                if point.landmark == landmark {
                    point.p = p;
                }
            }
        }
    }

    /// Relocalise a frame: `query[i]` = features of rig camera i; `r_tilt` = the body's roll/pitch (from the
    /// tracker or the IMU); `prior` = (room position, radius) to restrict the keyframes searched.
    pub fn relocalize(
        &self,
        query: &[Features],
        rig: &Rig,
        r_tilt: &Mat3,
        prior: Option<(Vec3, f64)>,
        p: &RelocParams,
    ) -> Option<Reloc> {
        self.relocalize_with_corrs(query, rig, r_tilt, prior, p)
            .map(|(reloc, _)| reloc)
    }

    /// Relocalise a frame and also return its accepted 2D-3D correspondences, for a joint
    /// multi-frame fit.  The correspondences are the RANSAC inliers of this frame only.
    pub fn relocalize_with_corrs(
        &self,
        query: &[Features],
        rig: &Rig,
        r_tilt: &Mat3,
        prior: Option<(Vec3, f64)>,
        p: &RelocParams,
    ) -> Option<(Reloc, Vec<Corr>)> {
        let cands: Vec<&Keyframe> = self
            .keyframes
            .iter()
            .filter(|k| prior.is_none_or(|(c, r)| geom::norm(geom::sub(k.pose.t, c)) <= r))
            .collect();
        if cands.is_empty() {
            return None;
        }
        // Rank keyframes by quick hits of a sample of query descriptors.
        let all_q: Vec<(usize, usize)> = query
            .iter()
            .enumerate()
            .flat_map(|(c, f)| (0..f.desc.len()).map(move |i| (c, i)))
            .collect();
        if all_q.is_empty() {
            return None;
        }
        let stride = (all_q.len() / p.rank_sample.max(1)).max(1);
        let sample: Vec<&Descriptor> = all_q
            .iter()
            .step_by(stride)
            .map(|&(c, i)| &query[c].desc[i])
            .collect();
        let mut scored: Vec<(usize, &Keyframe)> = cands
            .iter()
            .map(|k| {
                let hits = sample
                    .iter()
                    .filter(|q| {
                        k.points
                            .iter()
                            .any(|m| orb::hamming(q, &m.desc) <= p.rank_dist)
                    })
                    .count();
                (hits, *k)
            })
            .collect();
        scored.sort_by_key(|s| std::cmp::Reverse(s.0));
        eprintln!(
            "reloc: cands {} best_hits {} (rank_dist {})",
            cands.len(),
            scored.first().map(|s| s.0).unwrap_or(0),
            p.rank_dist
        );
        let top: Vec<&Keyframe> = scored
            .iter()
            .take(p.top_k.max(1))
            .filter(|s| s.0 > 0)
            .map(|s| s.1)
            .collect();
        if top.is_empty() {
            eprintln!("reloc: no top keyframe");
            return None;
        }
        // Match keyframes independently, then retain the best observation per query feature.
        // Pooling equal descriptors first would make a landmark its own second-best match and
        // reject it under the strict Lowe ratio (0 < ratio * 0 is false).
        let corrs = match_keyframes(query, &top, p);
        eprintln!("reloc: top {} corrs {}", top.len(), corrs.len());
        if corrs.len() < p.min_inliers {
            return None;
        }
        let bfc = rig.body_from_cams();
        let res = match pnp::ransac(&corrs, &bfc, r_tilt, &p.pnp) {
            Some(r) => r,
            None => {
                eprintln!("reloc: pnp ransac none");
                return None;
            }
        };
        eprintln!(
            "reloc: ransac inliers {}/{}",
            res.inliers.len(),
            corrs.len()
        );
        if res.inliers.len() < p.min_inliers
            || (res.inliers.len() as f64) < p.min_inlier_frac * corrs.len() as f64
        {
            return None;
        }
        let kept: Vec<Corr> = res.inliers.iter().map(|&i| corrs[i]).collect();
        Some((
            Reloc {
                room_from_body: res.pose.to_pose(r_tilt),
                inliers: res.inliers.len(),
                corrs: corrs.len(),
                rms_deg: res.rms_deg,
                keyframes: top.iter().map(|k| k.id).collect(),
            },
            kept,
        ))
    }

    /// Set or replace an anchor.
    pub fn set_anchor(&mut self, name: &str, p: Vec3, q: Quat) {
        self.anchors.retain(|a| a.name != name);
        self.anchors.push(Anchor {
            name: name.to_string(),
            p,
            q,
        });
    }

    /// Remove an anchor; true if it existed.
    pub fn remove_anchor(&mut self, name: &str) -> bool {
        let n = self.anchors.len();
        self.anchors.retain(|a| a.name != name);
        n != self.anchors.len()
    }

    fn validate_contents(&self) -> Result<(), String> {
        if self.device_uid.len() > MAX_STRING_BYTES {
            return Err(format!("device UID exceeds {MAX_STRING_BYTES} bytes"));
        }
        if self.cams.len() > MAX_CAMERAS {
            return Err(format!("map format supports at most {MAX_CAMERAS} cameras"));
        }
        let camera_ids: HashSet<u32> = self.cams.iter().copied().collect();
        if camera_ids.len() != self.cams.len() {
            return Err("duplicate camera id in room map".into());
        }
        if self.keyframes.len() > MAX_KEYFRAMES {
            return Err("too many keyframes in room map".into());
        }
        let mut ids = HashSet::new();
        for k in &self.keyframes {
            if k.id == u32::MAX || !ids.insert(k.id) {
                return Err(format!("invalid or duplicate keyframe id {}", k.id));
            }
            validate_pose(&k.pose)?;
            if k.points.len() > MAX_POINTS_PER_KEYFRAME {
                return Err(format!("keyframe {} has too many points", k.id));
            }
            for point in &k.points {
                if point
                    .p
                    .iter()
                    .any(|v| !v.is_finite() || !(*v as f32).is_finite())
                {
                    return Err(format!("keyframe {} has a non-finite point", k.id));
                }
            }
        }
        next_id_for(&self.keyframes)?;
        if self.anchors.len() > MAX_ANCHORS {
            return Err("too many anchors in room map".into());
        }
        for a in &self.anchors {
            if a.name.len() > MAX_STRING_BYTES {
                return Err(format!("anchor name exceeds {MAX_STRING_BYTES} bytes"));
            }
            if a.p.iter().any(|v| !v.is_finite()) {
                return Err(format!("anchor `{}` has a non-finite position", a.name));
            }
            validate_quat(a.q).map_err(|e| format!("anchor `{}`: {e}", a.name))?;
        }
        Ok(())
    }

    /// Binary encoding (little endian).
    ///
    /// This compatibility wrapper panics for an invalid map. Use [`RoomMap::try_encode`] for
    /// untrusted or programmatically-constructed maps.
    pub fn encode(&self) -> Vec<u8> {
        self.try_encode().expect("cannot encode invalid room map")
    }

    /// Fallible binary encoding with the same size and schema limits as the decoder.
    pub fn try_encode(&self) -> Result<Vec<u8>, String> {
        self.validate_contents()?;
        let next_id = next_id_for(&self.keyframes)?;
        let mut b = Vec::new();
        b.extend_from_slice(MAGIC);
        put_u32(&mut b, VERSION);
        put_str(&mut b, &self.device_uid);
        put_u32(&mut b, self.cams.len() as u32);
        for &c in &self.cams {
            put_u32(&mut b, c);
        }
        put_u32(&mut b, self.sessions);
        put_u32(&mut b, next_id);
        put_u32(&mut b, self.keyframes.len() as u32);
        for k in &self.keyframes {
            put_u32(&mut b, k.id);
            b.extend_from_slice(&k.ts_ns.to_le_bytes());
            put_u32(&mut b, k.session);
            put_pose(&mut b, &k.pose);
            put_u32(&mut b, k.points.len() as u32);
            for m in &k.points {
                for x in m.p {
                    b.extend_from_slice(&(x as f32).to_le_bytes());
                }
                b.extend_from_slice(&m.desc);
                put_u32(&mut b, m.landmark);
            }
        }
        put_u32(&mut b, self.precision.multi_view_landmarks);
        put_u32(&mut b, self.precision.verified as u32);
        put_u32(&mut b, self.next_landmark.max(1));
        put_u32(&mut b, self.anchors.len() as u32);
        for a in &self.anchors {
            put_str(&mut b, &a.name);
            for x in a.p.iter().chain(a.q.iter()) {
                b.extend_from_slice(&x.to_le_bytes());
            }
        }
        if b.len() > MAX_MAP_BYTES {
            return Err(format!("encoded room map exceeds {MAX_MAP_BYTES} bytes"));
        }
        Ok(b)
    }

    /// Decode [`RoomMap::encode`] output, requiring exactly one complete, finite map.
    pub fn decode(data: &[u8]) -> Result<RoomMap, String> {
        if data.len() > MAX_MAP_BYTES {
            return Err(format!("room map exceeds {MAX_MAP_BYTES} bytes"));
        }
        let mut r = Cursor { d: data, i: 0 };
        if r.take(4)? != MAGIC {
            return Err("not a pimax room map (magic)".into());
        }
        let v = r.u32()?;
        if v != VERSION && v != LEGACY_VERSION {
            return Err(format!(
                "room map version {v}, this build reads {LEGACY_VERSION} and {VERSION}"
            ));
        }
        let mut m = RoomMap {
            device_uid: r.string()?,
            ..Default::default()
        };
        let nc = r.u32()? as usize;
        if nc > MAX_CAMERAS || nc > r.remaining() / 4 {
            return Err(format!("invalid camera count {nc} in room map"));
        }
        for _ in 0..nc {
            m.cams.push(r.u32()?);
        }
        if m.cams.iter().copied().collect::<HashSet<_>>().len() != nc {
            return Err("duplicate camera id in room map".into());
        }
        m.sessions = r.u32()?;
        let stored_next_id = r.u32()?;
        if stored_next_id == u32::MAX {
            return Err("room map has no usable next keyframe id".into());
        }
        let nk = r.u32()? as usize;
        if nk > MAX_KEYFRAMES || nk > r.remaining() / MIN_KEYFRAME_BYTES {
            return Err(format!("invalid keyframe count {nk} in room map"));
        }
        m.keyframes.reserve(nk.min(4096));
        let mut ids = HashSet::new();
        for _ in 0..nk {
            let id = r.u32()?;
            if id == u32::MAX || !ids.insert(id) {
                return Err(format!("invalid or duplicate keyframe id {id}"));
            }
            let ts_ns = i64::from_le_bytes(r.take(8)?.try_into().unwrap());
            let session = r.u32()?;
            let pose = r.pose()?;
            let np = r.u32()? as usize;
            let point_bytes = if v == LEGACY_VERSION {
                LEGACY_MAP_POINT_BYTES
            } else {
                MAP_POINT_BYTES
            };
            if np > MAX_POINTS_PER_KEYFRAME || np > r.remaining() / point_bytes {
                return Err(format!("invalid point count {np} in keyframe {id}"));
            }
            let mut points = Vec::with_capacity(np.min(100_000));
            for _ in 0..np {
                let p = [r.f32()? as f64, r.f32()? as f64, r.f32()? as f64];
                if p.iter().any(|v| !v.is_finite()) {
                    return Err(format!("non-finite point in keyframe {id}"));
                }
                let desc: Descriptor = r.take(32)?.try_into().unwrap();
                let landmark = if v == LEGACY_VERSION { 0 } else { r.u32()? };
                if landmark == u32::MAX {
                    return Err(format!("invalid landmark id in keyframe {id}"));
                }
                points.push(MapPoint { p, desc, landmark });
            }
            m.keyframes.push(Keyframe {
                id,
                ts_ns,
                session,
                pose,
                points,
            });
        }
        m.next_id = next_id_for(&m.keyframes)?;
        if v == LEGACY_VERSION {
            let mut next = 1u32;
            for k in &mut m.keyframes {
                for p in &mut k.points {
                    p.landmark = next;
                    next = next.checked_add(1).ok_or("too many legacy landmarks")?;
                }
            }
            m.next_landmark = next;
        } else {
            m.precision.multi_view_landmarks = r.u32()?;
            let verified = r.u32()?;
            if verified > 1 {
                return Err("invalid precision verification flag in room map".into());
            }
            m.precision.verified = verified == 1;
            let next_landmark = r.u32()?;
            if next_landmark == 0 || next_landmark == u32::MAX {
                return Err("invalid next landmark id in room map".into());
            }
            let max_used = m
                .keyframes
                .iter()
                .flat_map(|k| k.points.iter().map(|p| p.landmark))
                .max()
                .unwrap_or(0);
            if next_landmark <= max_used {
                return Err("next landmark id does not follow stored landmarks".into());
            }
            m.next_landmark = next_landmark;
        }
        let na = r.u32()? as usize;
        if na > MAX_ANCHORS || na > r.remaining() / MIN_ANCHOR_BYTES {
            return Err(format!("invalid anchor count {na} in room map"));
        }
        m.anchors.reserve(na.min(4096));
        for _ in 0..na {
            let name = r.string()?;
            let mut v = [0.0; 7];
            for x in v.iter_mut() {
                *x = r.f64()?;
            }
            if v.iter().any(|x| !x.is_finite()) {
                return Err(format!("anchor `{name}` contains a non-finite value"));
            }
            let q = [v[3], v[4], v[5], v[6]];
            validate_quat(q).map_err(|e| format!("anchor `{name}`: {e}"))?;
            m.anchors.push(Anchor {
                name,
                p: [v[0], v[1], v[2]],
                q,
            });
        }
        r.finish()?;
        Ok(m)
    }

    /// Save to `dir/map.bin` and `dir/room.json` as one rollback-protected commit.
    /// All validation and serialization happens before either destination changes.
    pub fn save(&self, dir: &Path) -> io::Result<PathBuf> {
        let encoded = self.try_encode().map_err(io::Error::other)?;
        let summary = self.try_export_json().map_err(io::Error::other)?;
        std::fs::create_dir_all(dir)?;
        let path = dir.join("map.bin");
        crate::runtime::atomic_commit(&[
            (path.clone(), encoded),
            (dir.join("room.json"), summary.into_bytes()),
        ])
        .map_err(io::Error::other)?;
        Ok(path)
    }

    /// Load `dir/map.bin` (or a file path).
    pub fn load(path: &Path) -> Result<RoomMap, String> {
        let p = if path.is_dir() {
            path.join("map.bin")
        } else {
            path.to_path_buf()
        };
        let f = std::fs::File::open(&p).map_err(|e| format!("{}: {e}", p.display()))?;
        let mut d = Vec::new();
        f.take(MAX_MAP_BYTES as u64 + 1)
            .read_to_end(&mut d)
            .map_err(|e| format!("{}: {e}", p.display()))?;
        if d.len() > MAX_MAP_BYTES {
            return Err(format!(
                "{}: room map exceeds {MAX_MAP_BYTES} bytes",
                p.display()
            ));
        }
        RoomMap::decode(&d).map_err(|e| format!("{}: {e}", p.display()))
    }
}

fn match_keyframes(query: &[Features], top: &[&Keyframe], p: &RelocParams) -> Vec<Corr> {
    // One observation per landmark per query: keyframes viewing the same physical landmark must not
    // count as independent evidence in the joint fit or its covariance.
    let mut seen = HashSet::new();
    let mut descriptors = Vec::new();
    let mut points = Vec::new();
    for keyframe in top {
        for point in &keyframe.points {
            if seen.insert(point.landmark) {
                descriptors.push(point.desc);
                points.push(point);
            }
        }
    }
    let mut best: Vec<Vec<Option<(u32, Vec3, u32)>>> =
        query.iter().map(|f| vec![None; f.desc.len()]).collect();
    for (cam, features) in query.iter().enumerate() {
        for (query_index, point_index, distance) in
            orb::match_bf(&features.desc, &descriptors, p.max_dist, p.ratio)
        {
            let candidate = best[cam][query_index];
            if candidate.is_none_or(|(best_distance, _, _)| distance < best_distance) {
                let m = points[point_index];
                best[cam][query_index] = Some((distance, m.p, m.landmark));
            }
        }
    }
    let mut candidates = Vec::new();
    for (cam, features) in query.iter().enumerate() {
        for (query_index, candidate) in best[cam].iter().enumerate() {
            if let (Some(&bearing), Some((distance, point, landmark))) =
                (features.bearings.get(query_index), candidate)
            {
                candidates.push((
                    *distance,
                    *landmark,
                    Corr {
                        cam,
                        bearing,
                        point: *point,
                    },
                ));
            }
        }
    }
    candidates.sort_by_key(|c| c.0);
    let mut used = HashSet::new();
    let mut corrs = Vec::new();
    for (_, landmark, corr) in candidates {
        if used.insert(landmark) {
            corrs.push(corr);
        }
    }
    corrs
}

fn validate_quat(q: Quat) -> Result<(), String> {
    if q.iter().any(|v| !v.is_finite()) {
        return Err("non-finite quaternion".into());
    }
    let norm = q.iter().fold(0.0f64, |n, &v| n.hypot(v));
    if !norm.is_finite() || norm < 1e-12 {
        return Err("zero or invalid quaternion norm".into());
    }
    Ok(())
}

fn validate_pose(p: &Pose) -> Result<(), String> {
    if p.t.iter().any(|v| !v.is_finite()) || p.r.iter().flatten().any(|v| !v.is_finite()) {
        return Err("keyframe pose contains a non-finite value".into());
    }
    if geom::orthonormality_error(&p.r) > 1e-6 || (geom::det(&p.r) - 1.0).abs() > 1e-6 {
        return Err("keyframe pose rotation is not orthonormal".into());
    }
    validate_quat(quat_of(&p.r))?;
    Ok(())
}

fn next_id_for(keyframes: &[Keyframe]) -> Result<u32, String> {
    let next = keyframes
        .iter()
        .map(|k| k.id)
        .max()
        .map_or(Some(0), |id| id.checked_add(1))
        .filter(|&next| next < u32::MAX)
        .ok_or("no usable keyframe IDs remain")?;
    Ok(next)
}

/// Default room directory: `~/.local/share/omarchyvr/rooms/<name>`.
pub fn room_dir(name: &str) -> PathBuf {
    let home = std::env::var_os("HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    home.join(".local/share/omarchyvr/rooms").join(name)
}

fn put_u32(b: &mut Vec<u8>, v: u32) {
    b.extend_from_slice(&v.to_le_bytes());
}

fn put_str(b: &mut Vec<u8>, s: &str) {
    put_u32(b, s.len() as u32);
    b.extend_from_slice(s.as_bytes());
}

fn put_pose(b: &mut Vec<u8>, p: &Pose) {
    let q = quat_of(&p.r);
    for x in p.t.iter().chain(q.iter()) {
        b.extend_from_slice(&x.to_le_bytes());
    }
}

struct Cursor<'a> {
    d: &'a [u8],
    i: usize,
}

impl Cursor<'_> {
    fn remaining(&self) -> usize {
        self.d.len() - self.i
    }

    fn take(&mut self, n: usize) -> Result<&[u8], String> {
        let end = self.i.checked_add(n).ok_or("room map offset overflow")?;
        let s = self.d.get(self.i..end).ok_or("truncated room map")?;
        self.i = end;
        Ok(s)
    }
    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }
    fn string(&mut self) -> Result<String, String> {
        let n = self.u32()? as usize;
        if n > MAX_STRING_BYTES {
            return Err("bad string length in room map".into());
        }
        String::from_utf8(self.take(n)?.to_vec())
            .map_err(|_| "room map string is not valid UTF-8".into())
    }
    fn pose(&mut self) -> Result<Pose, String> {
        let mut v = [0.0; 7];
        for x in v.iter_mut() {
            *x = self.f64()?;
        }
        if v.iter().any(|x| !x.is_finite()) {
            return Err("keyframe pose contains a non-finite value".into());
        }
        let q = [v[3], v[4], v[5], v[6]];
        validate_quat(q)?;
        // Encoding always writes a unit quaternion. Avoid silently turning a corrupt zero norm
        // into identity, and normalise small floating-point round-trip drift explicitly.
        let n = q.iter().map(|x| x * x).sum::<f64>().sqrt();
        if !n.is_finite() {
            return Err("keyframe quaternion norm overflow".into());
        }
        let q = [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
        Ok(Pose {
            r: mat_of(q),
            t: [v[0], v[1], v[2]],
        })
    }

    fn finish(&self) -> Result<(), String> {
        if self.i == self.d.len() {
            Ok(())
        } else {
            Err(format!(
                "{} trailing bytes after room map",
                self.d.len() - self.i
            ))
        }
    }
}

/// Quote a string as a JSON string literal.
fn json_quote(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kb4::Kb4;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    fn keyframe(id: u32) -> Keyframe {
        Keyframe {
            id,
            ts_ns: 123,
            session: 1,
            pose: Pose::IDENTITY,
            points: Vec::new(),
        }
    }

    fn test_rig(ids: &[usize]) -> Rig {
        Rig::from_parts(
            ids.iter()
                .map(|&id| {
                    (
                        id,
                        Kb4::new(4, 4, 2.0, 2.0, 1.5, 1.5, [0.0; 4], Vec::new()),
                        Pose::IDENTITY,
                    )
                })
                .collect(),
        )
        .unwrap()
    }

    fn test_dir(name: &str) -> PathBuf {
        let serial = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "p3c-map-test-{name}-{}-{serial}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn camera_and_string_limits_are_symmetric() {
        for count in [0usize, 1, 8] {
            let ids: Vec<usize> = (0..count).collect();
            let map = RoomMap::new("test", &ids);
            let decoded = RoomMap::decode(&map.encode()).unwrap();
            assert_eq!(decoded, map);
        }
        let too_many = RoomMap::new("test", &(0..9).collect::<Vec<_>>());
        assert!(too_many.try_encode().unwrap_err().contains("at most 8"));

        let max = RoomMap::new(&"u".repeat(MAX_STRING_BYTES), &[]);
        assert_eq!(
            RoomMap::decode(&max.encode()).unwrap().device_uid.len(),
            4096
        );
        let over = RoomMap::new(&"u".repeat(MAX_STRING_BYTES + 1), &[]);
        assert!(over.try_encode().is_err());

        let mut max_anchor = RoomMap::new("test", &[]);
        max_anchor.set_anchor(
            &"a".repeat(MAX_STRING_BYTES),
            [0.0; 3],
            [0.0, 0.0, 0.0, 1.0],
        );
        assert!(RoomMap::decode(&max_anchor.encode()).is_ok());
        max_anchor.anchors[0].name.push('a');
        assert!(max_anchor.try_encode().is_err());
    }

    #[test]
    fn decoder_rejects_trailing_garbage_lossy_utf8_and_non_finite_anchors() {
        let mut map = RoomMap::new("x", &[0]);
        map.set_anchor("origin", [1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 1.0]);
        let encoded = map.encode();
        let mut trailing = encoded.clone();
        trailing.push(0);
        assert!(RoomMap::decode(&trailing).unwrap_err().contains("trailing"));

        let mut bad_utf8 = encoded.clone();
        bad_utf8[12] = 0xff;
        assert!(RoomMap::decode(&bad_utf8).unwrap_err().contains("UTF-8"));

        let mut nan_anchor = encoded.clone();
        let start = nan_anchor.len() - 7 * 8;
        nan_anchor[start..start + 8].copy_from_slice(&f64::NAN.to_le_bytes());
        assert!(RoomMap::decode(&nan_anchor)
            .unwrap_err()
            .contains("non-finite"));

        let mut zero_q = encoded;
        let q_start = zero_q.len() - 4 * 8;
        zero_q[q_start..].fill(0);
        assert!(RoomMap::decode(&zero_q).is_err());
        map.anchors[0].p[0] = f64::INFINITY;
        assert!(map.try_export_json().is_err());
    }

    #[test]
    fn decoder_enforces_unique_ids_and_rebuilds_next_id() {
        let mut map = RoomMap::new("x", &[]);
        map.keyframes = vec![keyframe(2), keyframe(5)];
        let encoded = map.encode();
        let next_offset = 20 + map.device_uid.len() + 4 * map.cams.len();
        let keyframes_offset = next_offset + 8;

        let mut stale_next = encoded.clone();
        stale_next[next_offset..next_offset + 4].copy_from_slice(&0u32.to_le_bytes());
        let mut decoded = RoomMap::decode(&stale_next).unwrap();
        assert_eq!(decoded.next_id, 6);
        assert_eq!(decoded.add_keyframe(0, Pose::IDENTITY, &[]), 6);

        let mut duplicate = encoded.clone();
        duplicate[keyframes_offset + MIN_KEYFRAME_BYTES..keyframes_offset + MIN_KEYFRAME_BYTES + 4]
            .copy_from_slice(&2u32.to_le_bytes());
        assert!(RoomMap::decode(&duplicate)
            .unwrap_err()
            .contains("duplicate"));

        let mut exhausted = encoded.clone();
        exhausted[next_offset..next_offset + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(RoomMap::decode(&exhausted).is_err());

        let mut max_id = encoded;
        max_id[keyframes_offset..keyframes_offset + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(RoomMap::decode(&max_id).is_err());
    }

    #[test]
    fn decoder_rejects_nonfinite_keyframes_and_impossible_counts() {
        let mut map = RoomMap::new("x", &[]);
        let mut k = keyframe(0);
        k.points.push(MapPoint {
            p: [1.0, 2.0, 3.0],
            desc: [0; 32],
            landmark: 1,
        });
        map.keyframes.push(k);
        let encoded = map.encode();
        let next_offset = 20 + map.device_uid.len();
        let keyframe_offset = next_offset + 8;

        let mut bad_pose = encoded.clone();
        bad_pose[keyframe_offset + 16..keyframe_offset + 24]
            .copy_from_slice(&f64::NAN.to_le_bytes());
        assert!(RoomMap::decode(&bad_pose).is_err());

        let mut zero_pose_q = encoded.clone();
        let q = keyframe_offset + 16 + 3 * 8;
        zero_pose_q[q..q + 32].fill(0);
        assert!(RoomMap::decode(&zero_pose_q).is_err());

        let mut bad_point = encoded.clone();
        let point = keyframe_offset + MIN_KEYFRAME_BYTES;
        bad_point[point..point + 4].copy_from_slice(&f32::INFINITY.to_le_bytes());
        assert!(RoomMap::decode(&bad_point).is_err());

        let mut impossible_points = encoded;
        let count = keyframe_offset + MIN_KEYFRAME_BYTES - 4;
        impossible_points[count..count + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(RoomMap::decode(&impossible_points)
            .unwrap_err()
            .contains("point count"));

        let mut nine_cams = Vec::new();
        nine_cams.extend_from_slice(MAGIC);
        nine_cams.extend_from_slice(&VERSION.to_le_bytes());
        put_str(&mut nine_cams, "x");
        put_u32(&mut nine_cams, 9);
        for id in 0..9 {
            put_u32(&mut nine_cams, id);
        }
        assert!(RoomMap::decode(&nine_cams)
            .unwrap_err()
            .contains("camera count"));
    }

    #[test]
    fn pooled_duplicate_landmark_observation_still_matches() {
        let desc = [0x5a; 32];
        let point = MapPoint {
            p: [1.0, 2.0, 3.0],
            desc,
            landmark: 1,
        };
        let mut a = keyframe(0);
        let mut b = keyframe(1);
        a.points.push(point);
        b.points.push(point);
        let top = vec![&a, &b];
        let query = vec![Features {
            desc: vec![desc],
            bearings: vec![[0.0, 0.0, 1.0]],
            ..Default::default()
        }];
        let corrs = match_keyframes(&query, &top, &RelocParams::default());
        assert_eq!(corrs.len(), 1);
        assert_eq!(corrs[0].point, point.p);
    }

    #[test]
    fn rig_uid_tracks_descriptor_calibration_and_camera_order() {
        let rig = test_rig(&[0, 1]);
        assert_eq!(rig_device_uid(&rig), rig_device_uid(&rig));
        assert!(rig_device_uid(&rig).contains(&format!("orb{}", orb::DESCRIPTOR_VERSION)));

        let uid = rig_device_uid(&rig);
        let map = RoomMap::new(&uid, &[0, 1]);
        map.validate_rig(&rig).unwrap();
        let reversed = test_rig(&[1, 0]);
        assert_ne!(uid, rig_device_uid(&reversed));
        assert!(map.validate_rig(&reversed).is_err());

        let mut wrong_cams = map.clone();
        wrong_cams.cams.reverse();
        assert!(wrong_cams
            .validate_rig(&rig)
            .unwrap_err()
            .contains("camera"));

        let mut changed = test_rig(&[0, 1]);
        changed.cams[0].intr.fx += 1.0;
        assert_ne!(uid, rig_device_uid(&changed));
        assert!(map.validate_rig(&changed).is_err());
    }

    #[test]
    fn save_uses_complete_atomic_files_and_invalid_update_changes_nothing() {
        let dir = test_dir("atomic");
        let mut map = RoomMap::new("device", &[0, 1]);
        map.keyframes.push(keyframe(0));
        map.next_id = 1;
        map.set_anchor("origin", [1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 1.0]);
        map.save(&dir).unwrap();
        let old_map = std::fs::read(dir.join("map.bin")).unwrap();
        let old_json = std::fs::read(dir.join("room.json")).unwrap();
        serde_json::from_slice::<serde_json::Value>(&old_json).unwrap();
        assert_eq!(RoomMap::decode(&old_map).unwrap(), map);
        assert!(!dir.join("map.bin.tmp").exists());

        let mut bad = map.clone();
        bad.anchors[0].q[0] = f64::NAN;
        assert!(bad.save(&dir).is_err());
        assert_eq!(std::fs::read(dir.join("map.bin")).unwrap(), old_map);
        assert_eq!(std::fs::read(dir.join("room.json")).unwrap(), old_json);
        assert!(std::fs::read_dir(&dir).unwrap().all(|entry| {
            !entry
                .unwrap()
                .file_name()
                .to_string_lossy()
                .ends_with(".tmp")
        }));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn landmark_metadata_roundtrips_and_legacy_maps_are_untrusted() {
        let rig = test_rig(&[0, 1]);
        let mut map = RoomMap::new("device", &[0, 1]);
        let sp = |x: f64| crate::stereo::StereoPoint {
            p_body: [x, 0.0, 0.0],
            desc: [0x11; 32],
            depth: 1.0,
            ia: 0,
        };
        map.try_add_keyframe_landmarks(10, Pose::IDENTITY, &[(sp(0.0), Some(7)), (sp(1.0), None)])
            .unwrap();
        map.set_landmark_position(7, [2.0, 0.0, 0.0]);
        map.precision = MapPrecision {
            multi_view_landmarks: 150,
            verified: true,
        };
        let decoded = RoomMap::decode(&map.encode()).unwrap();
        assert_eq!(decoded, map);
        assert!(decoded.trusted_for_drift());
        assert_eq!(decoded.keyframes[0].points[0].p, [2.0, 0.0, 0.0]);

        // Minimal version-1 file: no landmark ids and no precision section.
        let mut legacy = Vec::new();
        legacy.extend_from_slice(MAGIC);
        put_u32(&mut legacy, LEGACY_VERSION);
        put_str(&mut legacy, &rig_device_uid(&rig));
        put_u32(&mut legacy, 2);
        put_u32(&mut legacy, 0);
        put_u32(&mut legacy, 1);
        put_u32(&mut legacy, 1);
        put_u32(&mut legacy, 1);
        put_u32(&mut legacy, 1);
        put_u32(&mut legacy, 0);
        legacy.extend_from_slice(&0i64.to_le_bytes());
        put_u32(&mut legacy, 1);
        put_pose(&mut legacy, &Pose::IDENTITY);
        put_u32(&mut legacy, 1);
        for x in [1.0f32, 2.0, 3.0] {
            legacy.extend_from_slice(&x.to_le_bytes());
        }
        legacy.extend_from_slice(&[0x22; 32]);
        put_u32(&mut legacy, 0);
        let old = RoomMap::decode(&legacy).unwrap();
        assert_eq!(old.keyframes[0].points[0].landmark, 1);
        assert!(!old.precision.verified);
        assert!(!old.trusted_for_drift());
    }
}
