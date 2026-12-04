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
        match std::fs::read_to_string(&p) {
            Ok(s) => Ok(Some(RoomSetup::parse(&s)?)),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(format!("{}: {e}", p.display())),
        }
    }

    /// Save atomically.
    pub fn save(&self, dir: &Path) -> Result<(), String> {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let p = Self::path(dir);
        let tmp = dir.join(format!("{FILE}.tmp"));
        std::fs::write(&tmp, self.to_toml()).map_err(|e| format!("{}: {e}", tmp.display()))?;
        std::fs::rename(&tmp, &p).map_err(|e| format!("{}: {e}", p.display()))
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
        let mut have_centre = false;
        let mut have_yaw = false;
        let mut have_floor = false;
        let nums = |v: &str| -> Vec<f64> {
            v.split(['[', ']', ','])
                .filter_map(|x| x.trim().parse::<f64>().ok())
                .collect()
        };
        for line in s.lines() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            let (k, v) = (k.trim(), v.trim());
            match k {
                "label" => r.label = v.trim_matches('"').to_string(),
                "mode" => r.mode = v.trim_matches('"').to_string(),
                "centre" => {
                    let n = nums(v);
                    if n.len() == 2 {
                        r.centre = [n[0], n[1]];
                        have_centre = true;
                    }
                }
                "yaw_deg" => {
                    r.yaw = v
                        .parse::<f64>()
                        .map_err(|e| format!("yaw_deg: {e}"))?
                        .to_radians();
                    have_yaw = true;
                }
                "floor_y" => {
                    r.floor_y = v.parse::<f64>().map_err(|e| format!("floor_y: {e}"))?;
                    have_floor = true;
                }
                "play_area" => {
                    let n = nums(v);
                    if n.len() == 2 {
                        r.play_area = [n[0], n[1]];
                    }
                }
                "head_m" => r.head_m = v.parse().unwrap_or(f64::NAN),
                "when" => r.when = v.parse().unwrap_or(0),
                _ => {}
            }
        }
        if !have_centre || !have_yaw || !have_floor {
            return Err(format!(
                "{}: centre, yaw_deg and floor_y are required",
                FILE
            ));
        }
        if !r.centre.iter().all(|v| v.is_finite())
            || !r.yaw.is_finite()
            || !r.floor_y.is_finite()
        {
            return Err(format!("{}: non-finite value", FILE));
        }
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
pub fn final_offset(room_from_slam: &Pose, floor_y: Option<f64>, setup: Option<&RoomSetup>) -> Pose {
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
    for (&b, _n) in &counts {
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

/// Free play area from the map points (Fast setup): a rectangle along the setup axes, each side
/// grown from 0.4 m in 5 cm steps up to 2.5 m while the strip it adds holds fewer than 3 obstacle
/// points between `floor_y + 0.15` and `floor_y + 2.0` m and within 4 m of the centre.
pub fn free_area(map: &RoomMap, centre: [f64; 2], yaw: f64, floor_y: f64) -> [f64; 2] {
    let (s, c) = yaw.sin_cos();
    let to_setup = |p: [f64; 3]| -> [f64; 2] {
        let (dx, dz) = (p[0] - centre[0], p[2] - centre[1]);
        [c * dx - s * dz, s * dx + c * dz]
    };
    let mut obs: Vec<[f64; 2]> = Vec::new();
    for p in map
        .keyframes
        .iter()
        .flat_map(|k| k.points.iter().map(|p| p.p))
    {
        if p[1] < floor_y + 0.15 || p[1] > floor_y + 2.0 {
            continue;
        }
        let q = to_setup(p);
        if q[0].hypot(q[1]) <= 4.0 {
            obs.push(q);
        }
    }
    if obs.is_empty() {
        return [2.0, 2.0];
    }
    let mut h = [0.4f64; 4];
    let mut open = [true; 4];
    while open.iter().any(|o| *o) {
        for side in 0..4 {
            if !open[side] {
                continue;
            }
            let nh = h[side] + 0.05;
            let (x0, x1, z0, z1) = (-h[0], h[1], -h[2], h[3]);
            let strip = match side {
                0 => (-nh, x0, z0, z1),
                1 => (x1, nh, z0, z1),
                2 => (x0, x1, -nh, z0),
                _ => (x0, x1, z1, nh),
            };
            let n = obs
                .iter()
                .filter(|p| {
                    p[0] >= strip.0 && p[0] <= strip.1 && p[1] >= strip.2 && p[1] <= strip.3
                })
                .count();
            if n >= 3 || nh > 2.5 + 1e-9 {
                open[side] = false;
            } else {
                h[side] = nh;
            }
        }
    }
    [h[0] + h[1], h[2] + h[3]]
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
    fn free_area_shrinks_around_obstacles() {
        let mut m = RoomMap::default();
        // Four walls 1 m from the centre, 1.5 m high.
        let mut kf = crate::map::Keyframe {
            id: 0,
            ts_ns: 0,
            session: 0,
            pose: Pose::IDENTITY,
            points: Vec::new(),
        };
        for i in 0..50 {
            let t = -1.0 + (i % 10) as f64 * 0.2;
            let y = -1.6 + 0.15 + (i % 8) as f64 * 0.15;
            kf.points.push(crate::map::MapPoint {
                p: [-1.0, y, t],
                desc: [0u8; 32],
            });
            kf.points.push(crate::map::MapPoint {
                p: [1.0, y, t],
                desc: [0u8; 32],
            });
            kf.points.push(crate::map::MapPoint {
                p: [t, y, -1.0],
                desc: [0u8; 32],
            });
            kf.points.push(crate::map::MapPoint {
                p: [t, y, 1.0],
                desc: [0u8; 32],
            });
        }
        m.keyframes.push(kf);
        let a = free_area(&m, [0.0, 0.0], 0.0, -1.6);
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
