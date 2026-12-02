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
| Camera rig, pinhole views, stereo triangulation | `roommap/src/stereo.rs` | ported (rig is built from caller-supplied intrinsics/extrinsics) |
| Gravity-aware 4-DoF PnP + RANSAC | `roommap/src/pnp.rs` | ported |
| Room map, file format, relocalization | `roommap/src/map.rs` | ported |
| CLI (`info`, `export`) | `roommap/src/main.rs` | works |
| Camera frame source for Crystal | — | TODO |
| Calibration bridge (p3c `calibration.xml` → `Rig`) | — | TODO |
| `build` / `relocalize` / `apply` CLI | — | TODO |
| Monado `PIMAX_ANCHOR` + `PIMAX_STAGE_BOUNDS` hooks | `patches/` | TODO |
| Envision / SteamVR integration | — | TODO |

## Layers to port

The port is split by layer. The algorithm layer is already done; the layers below it are specific to
the headset and the driver.

### L1 — camera capture (TODO)

omarchyvr uses `pimax-cam`, a broker that reads the Dream Air cameras over UVC and publishes frames
plus timestamps. The Crystal has four tracking cameras driven by `pimax_p3c`/Basalt.

Options:

1. Add a frame tap to `pimax_p3c` (Rust) and expose the same broker interface.
2. Read the cameras directly with V4L2/UVC and feed ORB from there.

The room map needs: grey 640x480 frames, one per camera, with a capture timestamp and the camera id.

### L2 — calibration (TODO)

`omarchyvr-room` builds its `Rig` from the Dream Air factory XML (KB4 intrinsics + camera-IMU
extrinsics). For the Crystal, the calibration comes from the `pimax_p3c` calibration file (the same
one Basalt uses).

Needed: a small bridge that reads the p3c calibration and produces `RigCam { id, intr, body_from_cam,
pinhole }` per camera. `Rig::new` already accepts that.

### L3 — tracking input (TODO)

The map builder needs the tracker's pose for each frame:

- Offline: Basalt replay writes `tracking.csv` (time, position, orientation). The existing
  `p3cExtended` replay tooling already produces it.
- Live: a raw SLAM pose ring, like omarchyvr's `pimax-cam` head ring.

Start with the offline path: record a session, replay it, build a map from the replay. Once that
works, add the live ring.

### L4 — room map algorithms (DONE, ported)

`roommap/` contains the ported code. It has no OpenCV dependency: ORB is pure Rust, PnP uses the
ported `geom` helpers.

### L5 — Monado hooks (TODO)

Two commits from `laughtt/monado` (branch `omarchyvr`) are the runtime side:

- `e1bd376d` — `PIMAX_ANCHOR=1`: read `$XDG_RUNTIME_DIR/pimax-anchor.offset`, apply the offset to
  the head pose.
- `cbdf93d6` — `PIMAX_STAGE_BOUNDS`: answer `xrGetReferenceSpaceBoundsRect(STAGE)` with the play
  area size written by the room setup.

These need to be cherry-picked onto the Monado fork used by `p3cExtended` (ultradev/monado + the
p3c patches) and adapted to `pimax_p3c`'s pose path. The offset file format is already the interface
between the two sides.

### L6 — integration (TODO)

- `p3c-roommap build` / `relocalize` / `apply` commands.
- Envision: a "Room setup" page or a start hook that runs `relocalize --apply`.
- Optional: `auto` mode at session start, systemd user service.

## Map format

`roommap/src/map.rs` defines the format (magic `PXRM`, version 1):

- header: device uid, camera ids, session count;
- keyframes: id, timestamp, session, `room_from_body` pose, points (room frame + ORB descriptor);
- anchors: named poses in the room frame.

`RoomMap::save(dir)` writes it; `RoomMap::load(path)` reads it. The CLI can inspect and export it:

```sh
cd roommap
cargo run --release -- info /path/to/map.bin
cargo run --release -- export /path/to/map.bin map.json
```

## Relocalization

`RoomMap::relocalize` (in `map.rs`) ranks keyframes by descriptor hits, matches descriptors, and
runs the gravity-aware 4-DoF PnP with RANSAC over the rig cameras. The result is
`room_from_body`; `room_from_slam` turns it into the yaw + translation offset that Monado applies.

Parameters and thresholds are in `RelocParams` / `PnpParams`.

## License

The ported code is from omarchyvr, MIT/Apache-2.0. This crate keeps the same dual license. See
`roommap/README.md`.
