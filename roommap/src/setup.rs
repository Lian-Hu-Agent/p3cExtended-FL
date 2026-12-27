//! Room setup: where the play area is in the room map, which way forward is, and where the floor is.
//!
//! Stored as `room-setup.toml` next to `map.bin` (the map/room frame, y up). `live-apply` composes
//! `setup_from_room * floor_shift * room_from_slam`, so the app frame is the play-area centre on the
//! floor with -Z forward, and writes the play area to Monado's `pimax-stage-bounds` file.
//!
//! The values are measured with `p3c-roommap setup capture`: stand in the middle of the play space,
//! look where games should face, and run it while Monado is up. The floor is detected from the map
//! points unless `--floor` is given.

use crate::geom::Pose;
use crate::map::RoomMap;
use crate::quat::{mat_of, qyaw};
use crate::runtime;
use std::io::Read;
use std::path::{Path, PathBuf};

/// File name in the map directory.
pub const FILE: &str = "room-setup.toml";

/// Room setup of one map.
#[derive(Clone, Debug, PartialEq)]
pub struct RoomSetup {
    /// Name for people; the map directory name is the id.
    pub label: String,
    /// `fast` or `full` (informative).
    pub mode: String,
    /// Play-area centre in the room frame (x, z), metres.
    pub centre: [f64; 2],
    /// Forward heading in the room frame, radians: the rotation about +y that turns -Z into forward.
    pub yaw: f64,
    /// Floor height in the room frame, metres.
    pub floor_y: f64,
    /// Play area: width (x) and depth (z) in the setup frame, metres.
    pub play_area: [f64; 2],
    /// Head height above the floor when forward was confirmed, metres.
    pub head_m: f64,
    /// Unix time.
    pub when: u64,
}

fn now_unix() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

/// Horizontal direction to a heading: the rotation about +y that turns -Z into `dir` (x, z).
pub fn heading(dir_x: f64, dir_z: f64) -> f64 {
    (-dir_x).atan2(-dir_z)
}

impl RoomSetup {
    /// A setup with defaults (no play area; call `finish` after measuring).
    pub fn new(label: &str, mode: &str) -> Self {
        RoomSetup {
            label: label.to_string(),
            mode: mode.to_string(),
            centre: [0.0; 2],
            yaw: 0.0,
            floor_y: 0.0,
            play_area: [0.0; 2],
            head_m: f64::NAN,
            when: now_unix(),
        }
    }

    /// `room_from_setup`: setup frame -> room frame (yaw about +y, centre on the floor).
    pub fn room_from_setup(&self) -> Pose {
        Pose {
            r: mat_of(qyaw(self.yaw)),
            t: [self.centre[0], 0.0, self.centre[1]],
        }
    }

    /// `setup_from_room`: room frame -> setup frame.
    pub fn setup_from_room(&self) -> Pose {
        self.room_from_setup().inverse()
    }

    /// File in a map directory.
    pub fn path(dir: &Path) -> PathBuf {
        dir.join(FILE)
    }

    /// Load; `Ok(None)` when the file is absent.
    pub fn load(dir: &Path) -> Result<Option<RoomSetup>, String> {
        let p = Self::path(dir);
        let f = match std::fs::File::open(&p) {
            Ok(f) => f,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(format!("{}: {e}", p.display())),
        };
        let mut bytes = Vec::new();
        f.take(64 * 1024 + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| format!("{}: {e}", p.display()))?;
        if bytes.len() > 64 * 1024 {
            return Err(format!("{}: setup exceeds 65536 bytes", p.display()));
        }
        let s = String::from_utf8(bytes)
            .map_err(|_| format!("{}: setup is not valid UTF-8", p.display()))?;
        Ok(Some(RoomSetup::parse(&s)?))
    }

    /// Validate every persisted field before the setup is used or saved.
    pub fn validate(&self) -> Result<(), String> {
        if !self
            .centre
            .iter()
            .all(|v| v.is_finite() && v.abs() <= 1000.0)
            || !self.yaw.is_finite()
            || !self.floor_y.is_finite()
            || self.floor_y.abs() > 1000.0
        {
            return Err(format!("{FILE}: non-finite or implausible room transform"));
        }
        if !self
            .play_area
            .iter()
            .all(|v| v.is_finite() && (0.3..=50.0).contains(v))
        {
            return Err(format!(
                "{FILE}: play_area must be finite and in 0.3..=50 m"
            ));
        }
        if !self.head_m.is_finite() || !(0.3..=3.0).contains(&self.head_m) {
            return Err(format!("{FILE}: head_m must be finite and in 0.3..=3.0 m"));
        }
        if self.label.contains(['\n', '\r']) || self.mode.contains(['\n', '\r']) {
            return Err(format!(
                "{FILE}: label and mode must be single-line strings"
            ));
        }
        Ok(())
    }

    /// Save atomically.
    pub fn save(&self, dir: &Path) -> Result<(), String> {
        self.validate()?;
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let p = Self::path(dir);
        runtime::atomic_write(&p, self.to_toml())
    }

    /// Remove the file (no error when absent).
    pub fn remove(dir: &Path) -> Result<(), String> {
        let p = Self::path(dir);
        match std::fs::remove_file(&p) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            Err(e) => Err(format!("{}: {e}", p.display())),
        }
    }

    /// The file text.
    pub fn to_toml(&self) -> String {
        format!(
            "# p3c-roommap room setup: room frame of the map (y up); setup frame = play-area centre on the floor, -Z forward\n\
             label = \"{}\"\nmode = \"{}\"\ncentre = [{:.4}, {:.4}]\nyaw_deg = {:.4}\nfloor_y = {:.4}\nplay_area = [{:.3}, {:.3}]\nhead_m = {:.4}\nwhen = {}\n",
            self.label.replace(['"', '\\', '\n'], " "),
            self.mode.replace(['"', '\\', '\n'], " "),
            self.centre[0],
            self.centre[1],
            self.yaw.to_degrees(),
            self.floor_y,
            self.play_area[0],
            self.play_area[1],
            self.head_m,
            self.when
        )
    }

    /// Parse the simple TOML subset written by `to_toml`.
    pub fn parse(s: &str) -> Result<RoomSetup, String> {
        let mut r = RoomSetup::new("", "fast");
        let mut seen = std::collections::HashSet::new();
        fn nums(v: &str) -> Result<[f64; 2], String> {
            let inner = v
                .trim()
                .strip_prefix('[')
                .and_then(|v| v.strip_suffix(']'))
                .ok_or("expected an array of two numbers")?;
            let fields: Vec<&str> = inner.split(',').collect();
            if fields.len() != 2 {
                return Err("expected exactly two numbers".into());
            }
            let mut out = [0.0; 2];
            for (i, field) in fields.iter().enumerate() {
                out[i] = field
                    .trim()
                    .parse::<f64>()
                    .map_err(|e| format!("bad number: {e}"))?;
                if !out[i].is_finite() {
                    return Err("number must be finite".into());
                }
            }
            Ok(out)
        }
        fn quoted(v: &str) -> Result<String, String> {
            if v.len() < 2 || !v.starts_with('"') || !v.ends_with('"') {
                return Err("expected a quoted string".into());
            }
            let inner = &v[1..v.len() - 1];
            if inner.contains(['"', '\\', '\n', '\r']) {
                return Err("escaped or embedded quotes are not supported".into());
            }
            Ok(inner.to_string())
        }
        for (line_no, line) in s.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                return Err(format!("{FILE}: line {} has no `=`", line_no + 1));
            };
            let (k, v) = (k.trim(), v.trim());
            if !matches!(
                k,
                "label"
                    | "mode"
                    | "centre"
                    | "yaw_deg"
                    | "floor_y"
                    | "play_area"
                    | "head_m"
                    | "when"
            ) {
                return Err(format!("{FILE}: unknown field `{k}`"));
            }
            if !seen.insert(k.to_string()) {
                return Err(format!("{FILE}: duplicate field `{k}`"));
            }
            match k {
                "label" => r.label = quoted(v).map_err(|e| format!("label: {e}"))?,
                "mode" => r.mode = quoted(v).map_err(|e| format!("mode: {e}"))?,
                "centre" => r.centre = nums(v).map_err(|e| format!("centre: {e}"))?,
                "yaw_deg" => {
                    r.yaw = v
                        .parse::<f64>()
                        .map_err(|e| format!("yaw_deg: {e}"))?
                        .to_radians();
                }
                "floor_y" => r.floor_y = v.parse::<f64>().map_err(|e| format!("floor_y: {e}"))?,
                "play_area" => r.play_area = nums(v).map_err(|e| format!("play_area: {e}"))?,
                "head_m" => r.head_m = v.parse().map_err(|e| format!("head_m: {e}"))?,
                "when" => r.when = v.parse().map_err(|e| format!("when: {e}"))?,
                _ => unreachable!(),
            }
        }
        for key in [
            "label",
            "mode",
            "centre",
            "yaw_deg",
            "floor_y",
            "play_area",
            "head_m",
            "when",
        ] {
            if !seen.contains(key) {
                return Err(format!("{FILE}: missing required field `{key}`"));
            }
        }
        r.validate()?;
        Ok(r)
    }

    /// For people: "play area 2.4 x 2.0 m, floor -1.612 m, forward 27.5 deg".
    pub fn describe(&self) -> String {
        format!(
            "play area {:.1} x {:.1} m, floor {:+.3} m, forward {:.1} deg",
            self.play_area[0],
            self.play_area[1],
            self.floor_y,
            self.yaw.to_degrees()
        )
    }
}

/// Compose the offset Monado applies: `setup_from_room * floor_shift * room_from_slam`.
///
/// `floor_shift` moves the floor in the room frame to y = 0. Without a setup only the floor is
/// applied; without a floor (NaN) the room is left at the map origin.
pub fn final_offset(
    room_from_slam: &Pose,
    floor_y: Option<f64>,
    setup: Option<&RoomSetup>,
) -> Pose {
    let mut a = *room_from_slam;
    if let Some(fy) = floor_y {
        if fy.is_finite() {
            a.t[1] -= fy;
        }
    }
    match setup {
        Some(s) => s.setup_from_room().compose(&a),
        None => a,
    }
}

/// One horizontal layer of map points, in the room frame.
#[derive(Clone, Copy, Debug)]
pub struct FloorLayer {
    /// Height of the layer (median of the thin slice), metres.
    pub y: f64,
    /// Points within the 14 cm band around the layer.
    pub support: usize,
    /// p10-p90 width along x, metres.
    pub width: f64,
    /// p10-p90 depth along z, metres.
    pub depth: f64,
}

impl FloorLayer {
    pub fn area(&self) -> f64 {
        self.width * self.depth
    }
}

/// Horizontal layers in the map, lowest first, with the plausibility filter applied.
///
/// The band is 14 cm wide, not 4: a sparse SLAM floor scatters over 10 cm or more, and a narrow band
/// splits it below the support threshold, which let furniture win as "the lowest layer". The height
/// of a layer is still the median of a thin 5 cm slice, so the band width does not bias it.
pub fn floor_layers(map: &RoomMap, head_y: f64) -> Vec<FloorLayer> {
    let pts: Vec<[f64; 3]> = map
        .keyframes
        .iter()
        .flat_map(|k| k.points.iter().map(|p| p.p))
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .collect();
    if pts.is_empty() {
        return Vec::new();
    }
    const BIN: f64 = 0.02;
    const BAND_BINS: i64 = 3;
    const SLICE: f64 = 0.05;
    let bin_of = |y: f64| (y / BIN).floor() as i64;
    let mut counts = std::collections::BTreeMap::<i64, usize>::new();
    for p in &pts {
        *counts.entry(bin_of(p[1])).or_default() += 1;
    }
    // Every bin that could be the centre of a layer, with the support of its band.
    let mut bands: Vec<(i64, usize)> = Vec::new();
    for &b in counts.keys() {
        let support: usize = (-BAND_BINS..=BAND_BINS)
            .filter_map(|d| counts.get(&(b + d)))
            .sum();
        if support >= 60 {
            bands.push((b, support));
        }
    }
    bands.sort_by_key(|&(b, _)| b);
    let mut layers: Vec<FloorLayer> = Vec::new();
    for (b, support) in bands {
        let centre = b as f64 * BIN;
        let lo = centre - SLICE;
        let hi = centre + SLICE;
        let mut slice: Vec<&[f64; 3]> = pts.iter().filter(|p| p[1] >= lo && p[1] <= hi).collect();
        if slice.len() < 40 {
            continue;
        }
        slice.sort_by(|a, b| a[1].partial_cmp(&b[1]).unwrap_or(std::cmp::Ordering::Equal));
        let y = slice[slice.len() / 2][1];
        // A floor is under the head by roughly a person's height, not by a shelf's.
        if !(0.7..=2.2).contains(&(head_y - y)) {
            continue;
        }
        let mut xs: Vec<f64> = slice.iter().map(|p| p[0]).collect();
        let mut zs: Vec<f64> = slice.iter().map(|p| p[2]).collect();
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let p10 = |v: &[f64]| v[(v.len() as f64 * 0.1) as usize];
        let p90 = |v: &[f64]| v[((v.len() - 1) as f64 * 0.9) as usize];
        let width = (p90(&xs) - p10(&xs)).max(0.0);
        let depth = (p90(&zs) - p10(&zs)).max(0.0);
        let layer = FloorLayer {
            y,
            support,
            width,
            depth,
        };
        if layer.area() < 0.7 {
            continue;
        }
        // Neighbouring bins describe the same surface: keep the one with the most support.
        if let Some(prev) = layers.last_mut() {
            if (y - prev.y).abs() < 0.06 {
                if support > prev.support {
                    *prev = layer;
                }
                continue;
            }
        }
        layers.push(layer);
    }
    layers
}

/// The floor: the lowest horizontal layer that is a plausible distance below the head and covers a
/// real area. Returns every candidate in `floor_layers` order, so a caller can show the alternatives.
pub fn detect_floor(map: &RoomMap, head_y: f64) -> Option<FloorLayer> {
    floor_layers(map, head_y).into_iter().next()
}

/// Infer a play area when persistent geometry bounds all four sides.
///
/// The initial centre requires twelve keyframes of support in a 7.5 cm voxel; each expansion side
/// accepts six. Repeated points in one keyframe do not increase support. A few unconfirmed voxels
/// still fail closed throughout the area, while a large scattered set is treated as inconsistent
/// stereo clutter. Empty or one-sided persistent coverage requires explicit dimensions.
pub fn free_area(
    map: &RoomMap,
    centre: [f64; 2],
    yaw: f64,
    floor_y: f64,
) -> Result<[f64; 2], String> {
    if !centre.iter().all(|v| v.is_finite()) || !yaw.is_finite() || !floor_y.is_finite() {
        return Err("cannot infer a play area from a non-finite setup".into());
    }
    const VOXEL_M: f64 = 0.075;
    const MIN_CENTRE_KEYFRAMES: usize = 12;
    const MIN_BOUNDARY_KEYFRAMES: usize = 6;
    const MAX_UNCONFIRMED_VOXELS: usize = 4;
    type Voxel = [i64; 3];

    let (s, c) = yaw.sin_cos();
    let to_setup = |p: [f64; 3]| -> [f64; 2] {
        let (dx, dz) = (p[0] - centre[0], p[2] - centre[1]);
        [c * dx - s * dz, s * dx + c * dz]
    };
    let contains =
        |h: &[f64; 4], p: &[f64; 2]| p[0] >= -h[0] && p[0] <= h[1] && p[1] >= -h[2] && p[1] <= h[3];
    let minimum = [0.4f64; 4];
    let mut candidates = Vec::<([f64; 2], Voxel)>::new();
    let mut support = std::collections::HashMap::<Voxel, std::collections::HashSet<usize>>::new();
    for (keyframe_index, keyframe) in map.keyframes.iter().enumerate() {
        for point in &keyframe.points {
            let p = point.p;
            if !p.iter().all(|v| v.is_finite()) || p[1] < floor_y + 0.15 || p[1] > floor_y + 2.0 {
                continue;
            }
            let q = to_setup(p);
            if q[0].hypot(q[1]) > 4.0 {
                continue;
            }
            let voxel = p.map(|v| (v / VOXEL_M).floor() as i64);
            support.entry(voxel).or_default().insert(keyframe_index);
            candidates.push((q, voxel));
        }
    }
    let observations = |min_keyframes: usize| {
        let unconfirmed: std::collections::HashSet<Voxel> = candidates
            .iter()
            .filter(|(_, voxel)| support[voxel].len() < min_keyframes)
            .map(|(_, voxel)| *voxel)
            .collect();
        let keep_unconfirmed =
            !unconfirmed.is_empty() && unconfirmed.len() <= MAX_UNCONFIRMED_VOXELS;
        candidates
            .iter()
            .filter(|(_, voxel)| {
                support[voxel].len() >= min_keyframes
                    || (keep_unconfirmed && unconfirmed.contains(voxel))
            })
            .map(|(q, _)| *q)
            .collect::<Vec<_>>()
    };
    let centre_obs = observations(MIN_CENTRE_KEYFRAMES);
    if centre_obs.is_empty() {
        return Err(
            "map has no persistent obstacle coverage; pass --width and --depth explicitly".into(),
        );
    }
    let boundary_obs = observations(MIN_BOUNDARY_KEYFRAMES);
    if boundary_obs.is_empty() {
        return Err(
            "map has no persistent obstacle coverage; pass --width and --depth explicitly".into(),
        );
    }
    let mut h = minimum;
    // The centre check uses the stricter support threshold, but any obstacle confirmed at the
    // boundary threshold also makes the minimum area unsafe. Otherwise an obstacle seen by 6-11
    // keyframes can disappear from the centre check when scattered unconfirmed points exist and
    // still stop every expansion below, returning a 0.8 x 0.8 m area containing it.
    if centre_obs.iter().any(|p| contains(&h, p)) || boundary_obs.iter().any(|p| contains(&h, p)) {
        return Err(
            "known obstacle lies inside the minimum 0.8 x 0.8 m play area; move the centre or pass an explicit safe size"
                .into(),
        );
    }
    let mut open = [true; 4];
    let mut bounded = [false; 4];
    while open.iter().any(|o| *o) {
        for side in 0..4 {
            if !open[side] {
                continue;
            }
            let nh = h[side] + 0.05;
            let mut candidate = h;
            candidate[side] = nh;
            if boundary_obs.iter().any(|p| contains(&candidate, p)) {
                open[side] = false;
                bounded[side] = true;
            } else if nh > 2.5 + 1e-9 {
                open[side] = false;
            } else {
                h[side] = nh;
            }
        }
    }
    if !bounded.iter().all(|v| *v) {
        return Err(
            "map does not show obstacles on all four sides; pass --width and --depth explicitly"
                .into(),
        );
    }
    Ok([h[0] + h[1], h[2] + h[3]])
}

/// A setup in a map directory: loaded values, or the plain room offset when the file is absent.
pub fn load_or_plain(dir: &Path) -> Result<Option<RoomSetup>, String> {
    RoomSetup::load(dir)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quat::qrot;

    fn close(a: f64, b: f64, eps: f64) -> bool {
        (a - b).abs() < eps
    }

    fn pose_close(a: &Pose, b: &Pose, eps: f64) -> bool {
        (0..3).all(|i| close(a.t[i], b.t[i], eps))
            && (0..3).all(|i| (0..3).all(|j| close(a.r[i][j], b.r[i][j], eps)))
    }

    #[test]
    fn setup_maps_centre_floor_and_forward() {
        let s = RoomSetup {
            label: "test".into(),
            mode: "fast".into(),
            centre: [2.0, 3.0],
            yaw: std::f64::consts::FRAC_PI_2,
            floor_y: -1.6,
            play_area: [2.0, 2.0],
            head_m: 1.6,
            when: 0,
        };
        let offset = final_offset(&Pose::IDENTITY, Some(-1.6), Some(&s));
        // The centre on the floor is the setup origin.
        let o = offset.apply([2.0, -1.6, 3.0]);
        assert!(o.iter().all(|v| close(*v, 0.0, 1e-12)));
        // Forward (yaw = 90 deg) maps to -Z in the setup frame.
        let f = offset.apply([1.0, -1.6, 3.0]);
        assert!(close(f[0], 0.0, 1e-12) && close(f[1], 0.0, 1e-12) && close(f[2], -1.0, 1e-12));
        // A room point up the y axis stays up.
        let u = offset.apply([2.0, 0.0, 3.0]);
        assert!(close(u[1], 1.6, 1e-12));
    }

    #[test]
    fn floor_beats_a_denser_table() {
        // Head 1.7 m above a floor at y = 0. The floor is sparse and noisy (it spreads over 10 cm,
        // which the old 4 cm band split below the support threshold); a desk at 0.75 m is denser.
        let mut m = RoomMap::default();
        let mut points = Vec::new();
        let mut n = 0u32;
        for i in 0..40 {
            for j in 0..25 {
                let x = -1.5 + 3.0 * (i as f64 / 39.0);
                let z = -1.5 + 3.0 * (j as f64 / 24.0);
                // Deterministic pseudo-noise across 12 cm, centred on the floor.
                let y = -0.06 + 0.12 * (((i * 7 + j * 13) % 17) as f64 / 16.0);
                points.push(crate::map::MapPoint {
                    p: [x, y, z],
                    desc: [0u8; 32],
                    landmark: n + 1,
                });
                n += 1;
            }
        }
        for i in 0..20 {
            for j in 0..10 {
                let x = 0.2 + 1.6 * (i as f64 / 19.0);
                let z = -0.5 + 1.0 * (j as f64 / 9.0);
                points.push(crate::map::MapPoint {
                    p: [x, 0.75, z],
                    desc: [0u8; 32],
                    landmark: n + 1,
                });
                n += 1;
            }
        }
        assert_eq!(n as usize, points.len());
        m.keyframes.push(crate::map::Keyframe {
            id: 0,
            ts_ns: 0,
            session: 0,
            pose: Pose::IDENTITY,
            points,
        });
        let layers = floor_layers(&m, 1.7);
        assert!(!layers.is_empty(), "no layers found");
        assert!(
            close(layers[0].y, 0.0, 0.05),
            "floor picked {:.3}",
            layers[0].y
        );
        // The desk is still reported, as an alternative.
        assert!(layers.iter().any(|l| close(l.y, 0.75, 0.03)));
    }

    #[test]
    fn toml_roundtrip() {
        let s = RoomSetup {
            label: "Living room".into(),
            mode: "full".into(),
            centre: [0.8421, -1.2033],
            yaw: 0.4791,
            floor_y: -1.612,
            play_area: [2.6, 2.0],
            head_m: 1.61,
            when: 1234,
        };
        let t = s.to_toml();
        let r = RoomSetup::parse(&t).unwrap();
        assert_eq!(r.label, "Living room");
        assert!(close(r.centre[0], s.centre[0], 1e-9));
        assert!(close(r.yaw, s.yaw, 1e-6));
        assert!(close(r.floor_y, s.floor_y, 1e-9));
        assert!(close(r.play_area[0], s.play_area[0], 1e-6));
    }

    #[test]
    fn missing_keys_fail() {
        assert!(RoomSetup::parse("label = \"x\"\n").is_err());
    }

    #[test]
    fn toml_rejects_bad_tokens_missing_area_and_duplicates() {
        let valid = RoomSetup {
            label: "room".into(),
            mode: "fast".into(),
            centre: [0.0, 0.0],
            yaw: 0.0,
            floor_y: -1.6,
            play_area: [2.0, 2.0],
            head_m: 1.6,
            when: 1,
        }
        .to_toml();
        assert!(RoomSetup::parse(&valid.replace("0.0000, 0.0000", "1, not-a-number, 2")).is_err());
        let without_area: String = valid
            .lines()
            .filter(|l| !l.starts_with("play_area"))
            .map(|l| format!("{l}\n"))
            .collect();
        assert!(RoomSetup::parse(&without_area).is_err());
        assert!(RoomSetup::parse(&format!("{valid}when = 2\n")).is_err());
        assert!(RoomSetup::parse(
            &valid.replace("play_area = [2.000, 2.000]", "play_area = [NaN, 2.000]")
        )
        .is_err());
    }

    fn map_point(p: [f64; 3]) -> crate::map::MapPoint {
        crate::map::MapPoint {
            p,
            desc: [0; 32],
            landmark: 1,
        }
    }

    fn keyframe(id: u32, points: Vec<crate::map::MapPoint>) -> crate::map::Keyframe {
        crate::map::Keyframe {
            id,
            ts_ns: id as i64,
            session: 0,
            pose: Pose::IDENTITY,
            points,
        }
    }

    fn map_with_persistent_walls() -> RoomMap {
        let mut m = RoomMap::default();
        for id in 0..12 {
            let mut points = Vec::new();
            for i in 0..50 {
                let t = -1.0 + (i % 10) as f64 * 0.2;
                let y = -1.6 + 0.15 + (i % 8) as f64 * 0.15;
                points.push(map_point([-1.0, y, t]));
                points.push(map_point([1.0, y, t]));
                points.push(map_point([t, y, -1.0]));
                points.push(map_point([t, y, 1.0]));
            }
            m.keyframes.push(keyframe(id, points));
        }
        m
    }

    #[test]
    fn free_area_shrinks_around_obstacles() {
        let m = map_with_persistent_walls();
        let a = free_area(&m, [0.0, 0.0], 0.0, -1.6).unwrap();
        assert!(
            a[0] < 2.2 && a[0] > 1.8,
            "width {a:?} should stop at the walls"
        );
        assert!(
            a[1] < 2.2 && a[1] > 1.8,
            "depth {a:?} should stop at the walls"
        );
    }

    #[test]
    fn free_area_filters_only_scattered_unconfirmed_stereo_points() {
        let mut scattered = map_with_persistent_walls();
        for id in 12..75u32 {
            let points = (0..8)
                .map(|j| {
                    let n = ((id - 12) * 8 + j) as f64;
                    let x = -0.38 + 0.76 * (n * 0.618_033_988_749_894_9).fract();
                    let z = -0.38 + 0.76 * ((n + 37.0) * 0.414_213_562_373_095_1).fract();
                    let y = -0.75 + 0.4 * ((n + 11.0) * 0.732_050_807_568_877_2).fract();
                    map_point([x, y, z])
                })
                .collect();
            scattered.keyframes.push(keyframe(id, points));
        }
        let area = free_area(&scattered, [0.0, 0.0], 0.0, -1.6)
            .expect("scattered, mutually inconsistent stereo points must not occupy the centre");
        assert!(area[0] > 1.8 && area[1] > 1.8, "area {area:?}");

        let mut persistent = scattered.clone();
        for id in 75..87u32 {
            persistent.keyframes.push(keyframe(
                id,
                (0..8)
                    .map(|j| map_point([0.1, -1.0 + j as f64 * 0.02, 0.1]))
                    .collect(),
            ));
        }
        assert!(free_area(&persistent, [0.0, 0.0], 0.0, -1.6).is_err());

        let mut isolated = map_with_persistent_walls();
        isolated.keyframes.push(keyframe(
            100,
            (0..3)
                .map(|i| map_point([0.1, -1.0 + i as f64 * 0.02, 0.1]))
                .collect(),
        ));
        assert!(free_area(&isolated, [0.0, 0.0], 0.0, -1.6).is_err());

        let mut isolated_side = map_with_persistent_walls();
        isolated_side.keyframes.push(keyframe(
            100,
            (0..3)
                .map(|i| map_point([0.65, -1.0 + i as f64 * 0.02, 0.0]))
                .collect(),
        ));
        let area = free_area(&isolated_side, [0.0, 0.0], 0.0, -1.6)
            .expect("persistent outer walls provide coverage");
        assert!(
            area[0] < 1.7,
            "isolated side obstacle was ignored: {area:?}"
        );
    }

    #[test]
    fn free_area_accepts_six_keyframes_of_boundary_coverage() {
        let mut m = RoomMap::default();
        for side in 0..4 {
            let views = if side < 2 { 6 } else { 12 };
            for _ in 0..views {
                let id = m.keyframes.len() as u32;
                let mut points = Vec::new();
                for i in 0..50 {
                    let t = -1.0 + (i % 10) as f64 * 0.2;
                    let y = -1.6 + 0.15 + (i % 8) as f64 * 0.15;
                    let p = match side {
                        0 => [-1.0, y, t],
                        1 => [1.0, y, t],
                        2 => [t, y, -1.0],
                        _ => [t, y, 1.0],
                    };
                    points.push(map_point(p));
                }
                m.keyframes.push(keyframe(id, points));
            }
        }
        let area = free_area(&m, [0.0, 0.0], 0.0, -1.6)
            .expect("six independent boundary observations must bound each side");
        assert!(area[0] > 1.8 && area[1] > 1.8, "area {area:?}");
    }

    #[test]
    fn free_area_requires_enough_independent_keyframe_support() {
        let mut m = map_with_persistent_walls();
        m.keyframes.truncate(11);
        assert!(free_area(&m, [0.0, 0.0], 0.0, -1.6).is_err());
    }

    #[test]
    fn free_area_rejects_centre_obstacle_below_centre_threshold() {
        let mut m = map_with_persistent_walls();
        // Six keyframes observe an obstacle inside the minimum play area: confirmed for the
        // boundary threshold, but below the centre threshold.
        for keyframe in &mut m.keyframes[..6] {
            keyframe.points.push(map_point([0.1, -1.0, 0.1]));
        }
        // More than four otherwise-unconfirmed voxels make observations(12) discard all of them,
        // including the real centre obstacle. observations(6) still keeps that obstacle.
        for (index, keyframe) in m.keyframes[..5].iter_mut().enumerate() {
            keyframe
                .points
                .push(map_point([1.5 + index as f64 * 0.1, -1.2, 1.5]));
        }
        let error = free_area(&m, [0.0, 0.0], 0.0, -1.6).unwrap_err();
        assert!(error.contains("known obstacle lies inside"), "{error}");
    }

    #[test]
    fn free_area_fails_closed_for_unknown_or_occupied_space() {
        let empty = RoomMap::default();
        assert!(free_area(&empty, [0.0, 0.0], 0.0, -1.6).is_err());

        let mut occupied = RoomMap::default();
        occupied.keyframes.push(crate::map::Keyframe {
            id: 0,
            ts_ns: 0,
            session: 0,
            pose: Pose::IDENTITY,
            points: (0..3)
                .map(|i| crate::map::MapPoint {
                    p: [0.1, -1.0 + i as f64 * 0.1, 0.1],
                    desc: [0; 32],
                    landmark: i as u32 + 1,
                })
                .collect(),
        });
        assert!(free_area(&occupied, [0.0, 0.0], 0.0, -1.6).is_err());
    }

    #[test]
    fn heading_matches_forward() {
        // Looking along -X (yaw 90 deg).
        assert!(close(
            heading(-1.0, 0.0),
            std::f64::consts::FRAC_PI_2,
            1e-12
        ));
        let q = mat_of(qyaw(heading(-1.0, 0.0)));
        let d = qrot(crate::quat::quat_of(&q), [0.0, 0.0, -1.0]);
        assert!(close(d[0], -1.0, 1e-12) && close(d[2], 0.0, 1e-12));
    }

    #[test]
    fn plain_offset_keeps_yaw_and_translation() {
        let p = Pose {
            r: mat_of(qyaw(0.3)),
            t: [1.0, 2.0, 3.0],
        };
        assert!(pose_close(&final_offset(&p, None, None), &p, 1e-12));
    }
}
