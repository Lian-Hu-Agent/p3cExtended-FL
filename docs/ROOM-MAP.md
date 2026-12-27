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
| ORB features (FAST-9 + steered BRIEF) | `roommap/src/orb.rs` | ported, 34 unit tests |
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
| End-to-end synthetic test | `roommap/tests/pipeline.rs` | passes (24-frame map/query, yaw error < 2 deg, translation error < 8 cm) |
| Live camera tap for Crystal | Monado `pimax_p3c` frame tap (local `monado/0006` fixes ring sequencing) | implemented: `PIMAX_ROOMMAP_FRAMES=1` ring + `shm:` reader |
| Monado `PIMAX_STAGE_BOUNDS` | Monado `ipc_server_handler.c` in the pinned `pimax_p3c` fork | implemented: `pimax-stage-bounds` file answers `xrGetReferenceSpaceBoundsRect(STAGE)` |
| Monado `PIMAX_ANCHOR` | Monado `pimax_p3c` `anchor.rs` (local `monado/0006` adds orientation validity and ring fixes) | implemented; applies the offset to head, controllers and gaze |
| Envision integration | Envision `pimax` fork hook (local `envision/0002` adds configured Capture paths, Relocalize and explicit dimensions) | done: runs the hook automatically at XR service start |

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

`--seconds` is the capture ceiling. After at least 15 s, `live-build` stops early and runs
refinement once it has at least 8 keyframes, 200 landmarks seen from three or more frames, six
30-degree heading bins, 0.4 m of keyframe position span, and the current map can already detect a
floor and infer an obstacle-bounded free play area; otherwise it keeps capturing to the
ceiling. Feature extraction runs across cameras in parallel, multi-view refinement runs across
worker threads, and the final line reports capture and refinement time. Pose quaternions are
normalized in both the Monado tap and roommap frame parser; a frame without a valid rotation is
skipped instead of making the final map save fail.

If automatic floor or play-area detection still fails, the **Floor & room center** row in Envision
shows the exact `setup capture` error. Set measured **Play-area width/depth** values as prompted
and capture again; the room map does not need to be deleted.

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
- The play area is the free rectangle around the centre from persistent map geometry (0.4 m growing
  in 5 cm steps up to 2.5 m per side, stopping at walls/furniture). The initial centre requires 12
  keyframes of support in each 7.5 cm voxel, while each expansion side accepts 6; scattered stereo
  endpoints are filtered. Up to four unconfirmed voxels anywhere in the evaluated area still fail
  closed for isolated obstacles.
  `--width`/`--depth` override inference.
- `--apply` writes `$XDG_RUNTIME_DIR/pimax-anchor.offset` with
  `setup_from_room * floor_shift * room_from_slam` and `$XDG_RUNTIME_DIR/pimax-stage-bounds`.

While VR is running, **Envision → Environment → Room & Tracking** provides the upstream
**Floor & room center** **Capture** action for this setup and a local **Relocalize** action for
`live-apply --apply`. Both use the configured `PIMAX_ROOMMAP_BIN`, `PIMAX_ROOMMAP_MAP` and
`PIMAX_ROOMMAP_CALIB`, run in the background, and show progress and the final result in the GUI.
The same page now has **Correct world drift during use** (`PIMAX_ROOMMAP_DRIFT_FIX`, default on),
**Drift correction interval (s)** (`PIMAX_ROOMMAP_DRIFT_INTERVAL_S`, default 30 s) and a **Last drift
correction** status row fed by the hook log.
**Capture** also has optional **Play-area width/depth** inputs. Leave both at `0` for automatic
detection. If known geometry prevents safe automatic inference, measure the clear area and set both
values (0.3–50 m), equivalent to passing `--width W --depth D` explicitly.

If automatic inference reports `known obstacle lies inside the minimum 0.8 x 0.8 m play area`, the
initial rectangle contains persistently observed geometry, or unconfirmed geometry preserved because
the evaluated area has at most four unconfirmed voxels. A desk or other surface below head height
still counts when it occupies the body's space. Repeating the same capture with the same binary and map checks the same
geometry again. Check the printed head height and either move the physical centre or enter the
measured clear-area dimensions. If the installed Envision does not have the two dimension inputs,
run this while VR is running:

```sh
p3c-roommap setup capture \
  --map ~/.local/share/pimax-roommap/room \
  --calib "$XDG_RUNTIME_DIR/pimax-p3c/calibration.json" \
  --width W --depth D --apply
```

Replace `W` and `D` with the **full** measured width and depth in metres, not the distances from the
centre to an edge. Explicit dimensions bypass map-based free-space inference and confirm that the
area is clear; they do not skip relocalization, floor detection, or the stationary check.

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

### Session drift correction

Basalt/SLAM is relative visual-inertial odometry: over a long session its world frame accumulates
slow translation/yaw drift. The startup `pimax-anchor.offset` is applied once, so that later drift is
not constrained. With `PIMAX_ROOMMAP_DRIFT_FIX` enabled (default), the hook keeps following the
session:

- After the initial relocalization it runs `p3c-roommap live-apply --apply` at the
  `PIMAX_ROOMMAP_DRIFT_INTERVAL_S` interval (default 30 s, clamped to 5–300 s, `nice -n 10`), with
  `--seconds 2 --min-frames 3 --min-correction-cm 3 --min-correction-deg 0.5 --max-correction-cm 300
  --max-correction-deg 45`.
- The candidate offset is compared with the currently applied offset at the latest raw head pose
  (position and yaw). Corrections below 3 cm and 0.5° are skipped; corrections above 300 cm or 45°
  are refused as bad matches; otherwise the new offset is written atomically with an optional
  `smooth 1` line.
- Drift checks now collect the whole capture window and fit every frame's 2D-3D observations to
  one `room_from_slam` (yaw + translation) using the raw SLAM pose captured with each frame at its
  exposure time. They no longer average independent per-frame PnP poses. The log reports inliers,
  frame count, RMS, 95% position/yaw uncertainty and the difference between the two time halves.
- A candidate can be used only when the joint fit's 95% uncertainty is at most 1 cm position and
  0.15° yaw, both halves agree within their uncertainty, and the map is a new-format map with at
  least 100 landmarks refined from three or more views within the residual limit. Otherwise the
  check logs `live: drift skip: recognition precision insufficient` (or that the map is not
  verified) and writes nothing.
- **Automatic writes are still guarded ahead of real-headset acceptance.** Even when every gate
  passes, nothing is written unless `PIMAX_ROOMMAP_DRIFT_PRECISION_ACK=1` is set for a stationary
  repeatability/motion accuracy run. Do not set it before those measurements are accepted.
- **Maps must be rebuilt.** The new format stores a stable landmark id with every map point.
  `build` and `live-build` associate observations across frames and refine each landmark by
  multi-view reprojection, recording the multi-view landmark count and `drift trusted`. Old maps
  still load and work for startup/manual relocalization, but never trigger automatic drift
  correction. Use `p3c-roommap live-build`, or `build` with timestamped frames and a tracking CSV
  (tracker poses are now interpolated at the frame time rather than matched to the nearest row).
- The live frame-ring format is also version 2 (raw SLAM pose at exposure time, Monado local
  `0010`). The new roommap rejects old-format rings, so the Monado driver and roommap must be
  updated together.
- Monado's `Anchor` blends a `smooth 1` update from the old offset at no more than 0.15 m/s and
  6°/s (minimum 0.5 s), applying the same transform to head, controllers and gaze. Legacy three-line
  offset files (startup and manual **Relocalize**) still apply immediately.
- The hook log records `live: drift correction ...`, rate-limited `live: drift skip ...`, and
  throttled failures. A failed or inconsistent relocalization writes nothing and retries next round.

## Layers to port

### L1 — live camera capture (DONE)

The pinned `pimax_p3c` Monado driver includes the frame tap (`camera/tap.rs`; local `monado/0006`
fixes its even-header and slot-rotation protocol): with `PIMAX_ROOMMAP_FRAMES=1` every visual frame
is copied to a shared-memory ring at `$XDG_RUNTIME_DIR/p3c-cam.frames` (8 slots, 4 cameras, 640x480
grey, host timestamp). It does not touch the SLAM path. `PIMAX_ROOMMAP_FRAMES` defaults to the
`PIMAX_ROOMMAP` setting.

The CLI reads a ring snapshot with `shm:<path>`:

```sh
p3c-roommap build --frames shm:$XDG_RUNTIME_DIR/p3c-cam.frames ...
```

For a live map, use `live-build` instead; it polls the ring continuously and adds keyframes until
its `--seconds` window ends.

### L2 — calibration (DONE)

`calib.rs` accepts a native JSON and Basalt's `calibration.json`, builds `RigCam`s and the shared
virtual pinhole views.

### L3 — tracking input (DONE for offline)

`tracking.rs` reads a tracker CSV such as `time_ns, px, py, pz, qx, qy, qz, qw` (several Basalt/EuRoC
heading variants and quaternion orders are accepted). Live commands pair camera frames with the
head poses in `$XDG_RUNTIME_DIR/pimax-anchor.head` through the head-ring reader instead.

### L4 — room map algorithms (DONE)

Ported and tested.

### L5 — Monado hooks

**STAGE bounds (included).** The pinned `pimax_p3c` Monado fork answers
`xrGetReferenceSpaceBoundsRect(STAGE)` from `$XDG_RUNTIME_DIR/pimax-stage-bounds`
(`PIMAX_STAGE_BOUNDS_FILE` overrides the path). Write the file with:

```sh
p3c-roommap stage-bounds --width 2.0 --depth 2.5
```

**Anchor offset (implemented).** `src/xrt/drivers/pimax_p3c/src/device/anchor.rs` in the pinned
Monado fork is called for head, controller and gaze poses (local `monado/0006` adds orientation
validity and ring-sequence fixes):

- `PIMAX_ANCHOR` defaults to the `PIMAX_ROOMMAP` setting. It deletes the old offset and cached
  `calibration.json` at start (a fresh SLAM world makes them stale), then re-reads
  `$XDG_RUNTIME_DIR/pimax-anchor.offset` every 250 ms when it changes and applies
  `app_from_slam = offset * slam` to head, controller and gaze poses (pid must match the driver
  process). `PIMAX_ANCHOR_FILE` and `PIMAX_ANCHOR_HEAD_FILE` override the two paths.
- Local `monado/0009` adds an optional `smooth 1` line to the offset file: changes marked this way
  blend from the visible previous offset to the new target at bounded speed (minimum 0.5 s) instead
  of snapping; the first offset and legacy three-line files still apply immediately. The head ring
  continues to record the raw pre-offset SLAM pose for the next relocalization.
- It publishes the raw head poses before the offset to `$XDG_RUNTIME_DIR/pimax-anchor.head`
  (16-byte header + 128 x 40-byte slots, layout kept in sync with `omarchyvr-anchor`). Slot flags
  use bit 0 for position validity and bit 1 for orientation validity; room mapping requires both.

It compiles with the p3c driver (`cargo rustc --features=pimax_p3c`). The same offset is applied to
controller poses, so they stay consistent with the head; gaze is head-relative.

### L6 — integration (DONE)

Envision's `pimax` fork includes the start hook (local `envision/0002` adds configured
Capture paths, Relocalize and explicit dimensions). It is enabled by default after the XR service starts; `PIMAX_ROOMMAP=0`
disables the room-map hook, `PIMAX_ANCHOR=0` or `PIMAX_ROOMMAP_FRAMES=0` disables an individual
part, and `PIMAX_ROOMMAP_BUILD=0` skips the first-run build. Without overrides, Envision resolves
the binary, map directory and calibration file automatically:

- `PIMAX_ROOMMAP_BIN` — path to the `p3c-roommap` binary; default: `~/.local/bin/p3c-roommap` if
  present, otherwise `p3c-roommap` from `PATH` (the distribution package installs `/usr/bin/p3c-roommap`).
- `PIMAX_ROOMMAP_MAP` — saved map directory; default:
  `${XDG_DATA_HOME:-~/.local/share}/pimax-roommap/room`.
- `PIMAX_ROOMMAP_CALIB` — calibration JSON; default:
  `$XDG_RUNTIME_DIR/pimax-p3c/calibration.json`, which Monado writes atomically when SLAM starts.
- `PIMAX_ROOMMAP_DRIFT_FIX` — enable periodic session drift correction (default `1`; `0` keeps the
  old apply-once-at-startup behavior).
- `PIMAX_ROOMMAP_DRIFT_INTERVAL_S` — seconds between drift checks while VR runs (default `30`,
  clamped to 5–300).

The automatic hook reads the selected profile's effective environment (profile overrides global
preferences); the manual **Environment** buttons and map summary currently read global preferences
only.

The hook waits up to 120 s (`PIMAX_ROOMMAP_WAIT`) for `pimax-anchor.head` to name a live
`monado-service`, then waits up to 5 s for `calibration.json`. If the map is missing or has fewer
than `PIMAX_ROOMMAP_MIN_POINTS` points (default 100), it runs
`p3c-roommap live-build --out MAP --calib CALIB --seconds 60 --min-points N` unless
`PIMAX_ROOMMAP_BUILD=0`. It then keeps retrying
`p3c-roommap live-apply --map MAP --calib CALIB --apply` every 2 s while `monado-service` runs,
with a 300 s budget from hook start. At service start the headset is often not worn yet, so early
attempts see the desk and fail; once you put it on and look around the room, a later attempt
succeeds. When the map directory has `room-setup.toml`, the same call also applies the saved floor,
centre and forward and refreshes the STAGE bounds. With drift correction enabled, after the first
success the hook remains alive and repeats the drift-check command at the configured interval until
`monado-service` exits or its pid changes; log, floor and setup are re-read on every round.

## Diagnosing the hook

Every Play rewrites the hook's own log file (outside Envision's log rotation) at
`$XDG_RUNTIME_DIR/p3c-roommap-hook.log` (normally `/run/user/<uid>/p3c-roommap-hook.log`):

```bash
cat "$XDG_RUNTIME_DIR/p3c-roommap-hook.log"
```

Each line carries `+N.NNs` relative time, so the file holds the complete last run. Read it in
order:

1. Missing or empty → the hook was never called (Play did not reach `start_xrservice`, or the
   installed Envision has no hook).
2. `skipped: no Pimax USB headset detected`, `disabled by configuration`, or `disabled; p3c-roommap binary not found` / `FAIL: configured PIMAX_ROOMMAP_BIN not found: ...` → the headset was not visible at start, `PIMAX_ROOMMAP`/`PIMAX_ANCHOR`/`PIMAX_ROOMMAP_FRAMES` disabled the hook, or the binary path is wrong.
3. The `bin=... map=... calib=... calib.exists=... bin.exists=...` line or
   `FAIL: calibration file missing: ...` → wrong path or calibration was not written before the
   5 s wait expired.
4. `FAIL: no live monado-service in the head ring after 120 s (last pid N)` → Monado never
   started, writes its rings elsewhere (different `XDG_RUNTIME_DIR`), or never got
   `PIMAX_ANCHOR=1`.
5. `head ring pid N` followed by a different pid → Monado restarted; the last live pid wins.
6. Only `attempt ...` plus `FAIL: attempt N exit=... stdout=... stderr=...` → frames, PnP or consistency
   below threshold; read the `reloc:` counters in stderr.
7. `OK: live: ...` but the world is not aligned → the offset was written, the problem is on
   Monado's side (pid/path).
8. Only the startup `OK: ...` and no `following room drift ...` → `PIMAX_ROOMMAP_DRIFT_FIX=0` or an
   old hook. `drift follower stopped: monado-service changed or exited` means the session ended.

The same lines also go to Envision's tracing log `~/.cache/envision/logs/log.<date>` and stderr.

## When is the ring considered ready?

The ring file outlives the process: right after Play it still carries the previous session's pid,
and Monado only rewrites the header once its driver opens the ring. So the hook no longer starts
as soon as the file exists; it polls the header pid until it belongs to a live `monado-service`
(checked through `/proc/<pid>/cmdline`). It waits up to 120 s by default;
`PIMAX_ROOMMAP_WAIT=<seconds>` overrides that.

The same command can run from a systemd user service or a wrapper script if Envision is not used.

To try drift refresh manually (without `--apply` it only prints the candidate offset):

```sh
p3c-roommap live-apply \
  --map ~/.local/share/pimax-roommap/room \
  --calib "$XDG_RUNTIME_DIR/pimax-p3c/calibration.json" \
  --seconds 2 --min-frames 3 \
  --min-correction-cm 3 --min-correction-deg 0.5 \
  --max-correction-cm 300 --max-correction-deg 45
```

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
