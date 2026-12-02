# Room map and relocalization

Goal: make a later session come back to the same real-world origin, so content and SteamVR's
chaperone do not need to be set up again after every restart.

Basalt (the VIO used by `pimax_p3c`) starts a new world frame every session. This layer runs beside
it: it saves a map of the room, recognizes the room on the next start, and writes a world offset that
Monado applies to the head pose.

The approach is ported from [omarchyvr](https://github.com/laughtt/omarchyvr) (MIT/Apache-2.0),
which implements it for the Pimax Dream Air. This repository adapts it to the Crystal family and the
`pimax_p3c` driver.

## Status

| Piece | Where | State |
|---|---|---|
| ORB features (FAST-9 + steered BRIEF) | `roommap/src/orb.rs` | ported, 35 tests pass |
| Kannala-Brandt fisheye model | `roommap/src/kb4.rs` | ported |
| 3D / quaternion helpers | `roommap/src/geom.rs`, `quat.rs` | ported |
| Camera rig, pinhole views, stereo triangulation | `roommap/src/stereo.rs` | ported |
| Gravity-aware 4-DoF PnP + RANSAC | `roommap/src/pnp.rs` | ported |
| Room map, file format, relocalization | `roommap/src/map.rs` | ported |
| Calibration bridge (JSON -> `Rig`) | `roommap/src/calib.rs` | done (native + Basalt layouts) |
| Frame sequence reader (PGM/PNG) | `roommap/src/frames.rs` | done |
| Tracker CSV reader | `roommap/src/tracking.rs` | done |
| `build` / `relocalize` / `apply` CLI | `roommap/src/main.rs` | done |
| End-to-end synthetic test | `roommap/tests/pipeline.rs` | passes (24/24 frames, yaw < 0.01 deg) |
| Live camera tap for Crystal | — | TODO (the CLI takes a frame directory) |
| Monado `PIMAX_ANCHOR` + `PIMAX_STAGE_BOUNDS` hooks | `patches/` | TODO (reference: laughtt/monado `e1bd376d`, `cbdf93d6`) |
| Envision / SteamVR integration | — | TODO |

## Usage

### Data layout

Frames: one directory per frame, four cameras each (PGM or PNG, 8-bit grey):

```
frames/000000/cam0.pgm frames/000000/cam1.pgm frames/000000/cam2.pgm frames/000000/cam3.pgm
frames/000001/cam0.pgm ...
```

Tracking CSV: one row per frame, the tracker's pose in its own slam frame:

```csv
time_ns,px,py,pz,qx,qy,qz,qw
0,0,0,0,0,0,0,1
33000000,0.01,0.002,0.03,0.001,0.02,0.0,0.999
```

Calibration JSON (metres, quaternion `x y z w`):

```json
{"cams": [
  {"id": 0, "width": 640, "height": 480,
   "fx": 250.0, "fy": 250.0, "cx": 320.0, "cy": 240.0,
   "k": [0.1, -0.05, 0.01, -0.002],
   "body_from_cam": {"t": [-0.055, 0.0, 0.0], "q": [1.0, 0.0, 0.0, 0.0]}}
]}
```

Basalt's `calibration.json` (`intrinsics` + `T_imu_cam`) is also accepted.

### Build

```sh
p3c-roommap build --frames frames --tracking tracking.csv --calib calib.json --out room/
```

Writes `room/map.bin` and `room/room.json`. The first frame becomes the room origin.

### Relocalize

```sh
p3c-roommap relocalize --frames frames2 --tracking tracking2.csv --calib calib.json \
    --map room/ --out offset.toml
```

Writes the yaw + translation that maps the new session's slam frame to the room frame.

### Apply

```sh
p3c-roommap apply --result offset.toml
```

Writes `$XDG_RUNTIME_DIR/pimax-anchor.offset` for Monado's `PIMAX_ANCHOR=1` hook. The Monado pid is
read from `$XDG_RUNTIME_DIR/pimax-anchor.head` unless `--pid` is given.

### Inspect

```sh
p3c-roommap info room/
p3c-roommap export room/ room.json
```

## Layers to port

### L1 — live camera capture (TODO)

The CLI reads a frame directory today. For live use, add a frame tap:

1. In `pimax_p3c` (Rust), publish the four camera frames + timestamps to a small broker (shared
   memory or a Unix socket), or
2. Read the cameras directly with V4L2/UVC.

The room map needs grey 640x480 frames per camera with a timestamp.

### L2 — calibration (DONE)

`calib.rs` accepts a native JSON and Basalt's `calibration.json`, builds `RigCam`s and the shared
virtual pinhole views.

### L3 — tracking input (DONE for offline)

`tracking.rs` reads `time, px, py, pz, qx, qy, qz, qw` from a CSV. For live use, read the raw SLAM
pose ring (same layout as omarchyvr's `pimax-anchor.head`).

### L4 — room map algorithms (DONE)

Ported and tested.

### L5 — Monado hooks (TODO)

Two commits from `laughtt/monado` (branch `omarchyvr`) are the runtime side:

- `e1bd376d` — `PIMAX_ANCHOR=1`: read `$XDG_RUNTIME_DIR/pimax-anchor.offset`, apply the offset to
  the head pose.
- `cbdf93d6` — `PIMAX_STAGE_BOUNDS`: answer `xrGetReferenceSpaceBoundsRect(STAGE)` with the play
  area size.

They need to be cherry-picked onto the Monado fork used by `p3cExtended` (ultradev/monado + the
p3c patches) and adapted to `pimax_p3c`'s pose path. The offset file format is the interface between
the two sides.

### L6 — integration (TODO)

- Envision: a "Room setup" page or a start hook that runs `relocalize --apply`.
- `auto` mode at session start, systemd user service.

## Map format

`roommap/src/map.rs` defines the format (magic `PXRM`, version 1):

- header: device uid, camera ids, session count;
- keyframes: id, timestamp, session, `room_from_body` pose, points (room frame + ORB descriptor);
- anchors: named poses in the room frame.

## Relocalization

`RoomMap::relocalize` ranks keyframes by descriptor hits, matches descriptors, and runs the
gravity-aware 4-DoF PnP with RANSAC over the rig cameras. The result is `room_from_body`;
`room_from_slam` turns it into the yaw + translation offset that Monado applies.

## License

The ported code is from omarchyvr, MIT/Apache-2.0. This crate keeps the same dual license. See
`roommap/README.md`.
