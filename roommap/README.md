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
- `main.rs` — `p3c-roommap info <map.bin>` / `export <map.bin> [out.json]`.

## Build and test

```sh
cargo test --release
cargo run --release -- info <map.bin>
```

No OpenCV, no external crates.

## Status

The algorithm layer is ported and tested (35 tests). The Crystal-specific pieces are still missing:

- camera frame source (p3c driver or V4L2),
- calibration bridge (p3c `calibration.xml` → `Rig`),
- `build` / `relocalize` / `apply` CLI,
- Monado `PIMAX_ANCHOR` / `PIMAX_STAGE_BOUNDS` hooks.

See [`../docs/ROOM-MAP.md`](../docs/ROOM-MAP.md) for the full plan.

## License

MIT OR Apache-2.0, same as omarchyvr. The original copyright belongs to the omarchyvr authors; see
the upstream repository for details.
