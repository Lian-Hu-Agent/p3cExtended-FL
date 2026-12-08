# Room map and relocalization

中文教程（从安装到日常使用、故障排查）：[`ROOM-MAP.zh-CN.md`](ROOM-MAP.zh-CN.md)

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
| Room setup (floor, centre, forward, STAGE bounds) | `roommap/src/setup.rs` | done: `setup capture/show/clear`, applied by `live-apply` |
| End-to-end synthetic test | `roommap/tests/pipeline.rs` | passes (24/24 frames, yaw < 0.01 deg) |
| Live camera tap for Crystal | `patches/monado/0105-...` | implemented: `PIMAX_ROOMMAP_FRAMES=1` ring + `shm:` reader |
| Monado `PIMAX_STAGE_BOUNDS` | `patches/monado/0103-...` | patch included, applies cleanly on ultradev/monado |
| Monado `PIMAX_ANCHOR` | `patches/monado/0104-...` | implemented in Rust, compiles against the p3c driver |
| Envision integration | `patches/envision/0037-...` | done: runs `p3c-roommap live-apply` at XR service start |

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

Offline (from a recording):

```sh
p3c-roommap build --frames frames --tracking tracking.csv --calib calib.json --out room/
```

Live (first session, while the headset runs with `PIMAX_ROOMMAP_FRAMES=1` and `PIMAX_ANCHOR=1`):

```sh
p3c-roommap live-build --out room/ --calib calib.json --seconds 60
```

Both write `room/map.bin` and `room/room.json`. The first frame becomes the room origin.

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

### Migrate legacy maps

Maps built before calibration fingerprints use `device_uid = "p3c"`. If the headset and calibration
have **not changed**, upgrade one without recapturing:

```sh
p3c-roommap migrate --map room/ --calib calib.json
```

Running the command is the explicit confirmation of that calibration history. It validates the
ordered camera IDs, writes the original binary to `room/map.bin.legacy`, then atomically updates the
UID and `room.json`. Keyframes, points, anchors and `room-setup.toml` are preserved. Re-running it
is a no-op; a different UID or camera layout is rejected rather than silently accepted.

### Inspect

```sh
p3c-roommap info room/
p3c-roommap export room/ room.json
```

### Room setup: floor, centre, forward, play area

The map alone restores a room origin; it does not know where the play area is, which way games
should face, or where the floor is. `setup capture` measures those and stores them in
`room/room-setup.toml`:

```sh
# Monado running with PIMAX_ANCHOR=1 and PIMAX_ROOMMAP_FRAMES=1.
# Stand in the middle of the play space and look where games should face.
p3c-roommap setup capture --map room/ --calib calib.json --apply
```

- The room is relocalized from the live frame ring, collected continuously for `--seconds`
  (default 20) while you look around; `--min-frames` (default 3) frames must agree.
- After it recognizes the room, stand still at the centre; the head pose is read after
  `--stand-seconds` (default 5) and becomes the play-area centre (x/z) and forward (yaw).
- The floor is the lowest supported horizontal layer in the map points (0.7-2.2 m below the head,
  at least 0.7 m² of extent); `--floor Y` overrides it. `setup capture` prints the layer it picked
  (support, extent), any higher layers it passed over, and the resulting head height — check that
  height against your own, because the error in the floor is exactly that difference. To correct it
  without re-capturing: `--floor <old floor> - (<your height> - <printed head height>)`.
- The play area is the free rectangle around the centre from the map points (0.4 m growing in 5 cm
  steps up to 2.5 m per side, stopping at walls/furniture); `--width`/`--depth` override it.
- `--apply` writes `$XDG_RUNTIME_DIR/pimax-anchor.offset` with
  `setup_from_room * floor_shift * room_from_slam` and `$XDG_RUNTIME_DIR/pimax-stage-bounds`.

Inspect or remove it:

```sh
p3c-roommap setup show --map room/
p3c-roommap setup clear --map room/
```

`live-apply` loads `room-setup.toml` automatically, so every Play/Work start restores the same
floor, centre and forward, and refreshes the STAGE bounds. Without the file it keeps the old
behaviour: map origin and yaw only.

`live-apply` also polls both rings continuously for `--seconds` (default 6) instead of reading one
8-slot snapshot; it stops early once `--min-frames` (default 3) agreeing frames span at least
0.5 s.

## Layers to port

### L1 — live camera capture (DONE)

`patches/monado/0105-...` adds `PIMAX_ROOMMAP_FRAMES=1` to `pimax_p3c`: every visual frame is
copied to a shared-memory ring at `$XDG_RUNTIME_DIR/p3c-cam.frames` (8 slots, 4 cameras,
640x480 grey, host timestamp). It does not touch the SLAM path.

The CLI reads a ring snapshot with `shm:<path>`:

```sh
p3c-roommap build --frames shm:$XDG_RUNTIME_DIR/p3c-cam.frames ...
```

For longer recordings, run the command repeatedly and merge maps, or extend the reader to poll the
ring for N seconds.

### L2 — calibration (DONE)

`calib.rs` accepts a native JSON and Basalt's `calibration.json`, builds `RigCam`s and the shared
virtual pinhole views.

### L3 — tracking input (DONE for offline)

`tracking.rs` reads `time, px, py, pz, qx, qy, qz, qw` from a CSV. For live use, read the raw SLAM
pose ring (same layout as omarchyvr's `pimax-anchor.head`).

### L4 — room map algorithms (DONE)

Ported and tested.

### L5 — Monado hooks

**STAGE bounds (included).** `patches/monado/0103-ipc-STAGE-bounds-from-the-Pimax-room-setup.patch`
answers `xrGetReferenceSpaceBoundsRect(STAGE)` from `$XDG_RUNTIME_DIR/pimax-stage-bounds`. It applies
cleanly on ultradev/monado (`git apply --check`). Write the file with:

```sh
p3c-roommap stage-bounds --width 2.0 --depth 2.5
```

**Anchor offset (implemented).** `patches/monado/0104-...` adds
`src/xrt/drivers/pimax_p3c/src/device/anchor.rs` and calls it from `pimax_get_tracked_pose`:

- `PIMAX_ANCHOR=1` deletes the old offset at start (a fresh SLAM world makes it wrong), then re-reads
  `$XDG_RUNTIME_DIR/pimax-anchor.offset` every 250 ms when it changes and applies
  `app_from_slam = offset * slam` to the head pose (pid must match the driver process).
- It publishes the raw head poses before the offset to `$XDG_RUNTIME_DIR/pimax-anchor.head`
  (16-byte header + 128 x 40-byte slots, layout kept in sync with `omarchyvr-anchor`). Slot flags
  use bit 0 for position validity and bit 1 for orientation validity; room mapping requires both.

It compiles with the p3c driver (`cargo rustc --features=pimax_p3c`). Patch `0106` applies the
same offset to controller poses, so they stay consistent with the head; gaze is head-relative.

### L6 — integration (DONE)

`patches/envision/0037-...` adds a start hook: after the XR service is up, Envision runs
`p3c-roommap live-apply --map ... --calib ... --apply` if these profile environment variables are
set. `patches/envision/0038-...` adds the first-run fallback: if the map does not exist yet, it runs
`p3c-roommap live-build --out ... --seconds 60` first, then applies. So the first session only needs
the user to look around the room for a minute; no separate recording. If the environment variables
are not set, the hook is silent.

- `PIMAX_ROOMMAP_BIN` — path to the `p3c-roommap` binary.
- `PIMAX_ROOMMAP_MAP` — saved map directory.
- `PIMAX_ROOMMAP_CALIB` — calibration JSON.

The hook waits up to 60 s for `pimax-anchor.head`, gives the first frames 2 s, then applies the
offset. When the map directory has `room-setup.toml`, the same call also applies the saved floor,
centre and forward and refreshes the STAGE bounds. It is silent when the variables are unset.

It keeps retrying `live-apply` for up to 5 minutes while `monado-service` runs: at service start
the headset is usually not worn yet, so early attempts see the desk and fail; once you put it on
and look around the room, the next attempt succeeds.

## Diagnosing the hook

Every Play rewrites the hook's own log file (outside Envision's log rotation):

```bash
cat /run/user/1000/p3c-roommap-hook.log
```

Each line carries `+N.NNs` relative time, so the file holds the complete last run. Read it in
order:

1. Missing or empty → the hook was never called (Play did not reach `start_xrservice`, or the
   installed Envision has no hook).
2. `FAIL: disabled; ...` → the three `PIMAX_ROOMMAP_*` paths were not all present.
3. `calib.exists=false` / `bin.exists=false` → wrong path.
4. `FAIL: no live monado-service in the head ring after 120 s (last pid N)` → Monado never
   started, writes its rings elsewhere (different `XDG_RUNTIME_DIR`), or never got
   `PIMAX_ANCHOR=1`.
5. `head ring pid N` followed by a different pid → Monado restarted; the last live pid wins.
6. Only `attempt ...` plus `FAIL: attempt N exit=... stderr=...` → frames, PnP or consistency
   below threshold; read the `reloc:` counters in stderr.
7. `OK: live: ...` but the world is not aligned → the offset was written, the problem is on
   Monado's side (pid/path).

The same lines also go to Envision's tracing log `~/.cache/envision/logs/log.<date>` and stderr.

## When is the ring considered ready?

The ring file outlives the process: right after Play it still carries the previous session's pid,
and Monado only rewrites the header once its driver opens the ring. So the hook no longer starts
as soon as the file exists; it polls the header pid until it belongs to a live `monado-service`
(checked through `/proc/<pid>/cmdline`). It waits up to 120 s by default;
`PIMAX_ROOMMAP_WAIT=<seconds>` overrides that.

The same command can run from a systemd user service or a wrapper script if Envision is not used.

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
