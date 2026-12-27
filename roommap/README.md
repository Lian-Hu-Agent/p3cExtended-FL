# p3c-roommap

Room map and relocalization for Pimax Crystal on Linux.

Ported from [omarchyvr](https://github.com/laughtt/omarchyvr) (`rust/omarchyvr-room`), MIT/Apache-2.0.

## What is here

- `orb.rs` — FAST-9 + intensity-centroid orientation + steered BRIEF ORB features, pure safe Rust.
- `kb4.rs` — Kannala-Brandt fisheye model.
- `geom.rs`, `quat.rs` — 3D and quaternion helpers.
- `stereo.rs` — camera rig, undistorted pinhole views, stereo triangulation.
- `pnp.rs` — gravity-aware 4-DoF (yaw + translation) absolute pose, RANSAC.
- `map.rs` — room map (stereo keyframes in room coordinates), file format, relocalization.
- `livecmd.rs` — live relocalization/apply, including optional drift-refresh thresholds (`--min-correction-*`, `--max-correction-*`). Drift checks fit one transform jointly over the whole capture window and require a precision gate plus a verified multi-view map before writing.
- `joint.rs` — robust multi-frame fit of one `room_from_slam` with covariance and inlier reporting.
- `refine.rs` / `mapbuild.rs` — shared offline/live map builder: landmark association across frames, multi-view refinement and map precision metadata. Map format version 2 requires a rebuild for automatic drift correction; version 1 maps remain readable but untrusted.
- `calib.rs` — calibration JSON -> `Rig` (native layout and Basalt's `calibration.json`).
- `frames.rs`, `pngread.rs` — PGM/PNG frame sequence reader.
- `tracking.rs` — tracker pose CSV.
- `buildcmd.rs`, `reloccmd.rs`, `applycmd.rs` — CLI commands.
- `main.rs` — `p3c-roommap`.

## Build and test

```sh
cargo test --release
```

The end-to-end test (`tests/pipeline.rs`) synthesizes a room through the KB4 model, builds a map,
then relocalizes a separate trajectory and checks recovery of a known non-identity offset.

## Usage

```sh
# Build a map from a frame sequence + tracker CSV
cargo run --release -- build --frames frames --tracking tracking.csv \
    --calib calib.json --out room/

# Recognize the room in a later sequence
cargo run --release -- relocalize --frames frames2 --tracking tracking2.csv \
    --calib calib.json --map room/ --out offset.toml

# Write the Monado offset file
cargo run --release -- apply --result offset.toml

# Upgrade a pre-fingerprint map without recapturing it.
# Only run this when the headset and calibration have NOT changed.
# Keeps keyframes/points/room-setup.toml and writes map.bin.legacy as backup.
cargo run --release -- migrate --map room/ --calib calib.json

# Inspect
cargo run --release -- info room/
```

Frame layout: `frames/000000/cam0.pgm ... cam3.pgm` (or `.png`). Tracking CSV:
`time_ns,px,py,pz,qx,qy,qz,qw`. Calibration JSON: see `docs/ROOM-MAP.md`.

## Status

The algorithm layer and the offline CLI are done and tested. Still missing for live use:

- camera frame tap from `pimax_p3c` (or V4L2),
- Monado `PIMAX_ANCHOR` / `PIMAX_STAGE_BOUNDS` hooks,
- Envision integration.

See [`../docs/ROOM-MAP.md`](../docs/ROOM-MAP.md) for the full plan.

## License

MIT OR Apache-2.0, same as omarchyvr. The original copyright belongs to the omarchyvr authors; see
the upstream repository for details.
