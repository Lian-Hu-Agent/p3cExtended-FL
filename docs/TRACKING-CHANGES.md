# Tracking Changes vs. Stock Monado & Basalt

This page documents the specific changes in this repository that **actually improved head SLAM and controller tracking** compared to stock Monado (`pimax-p3c-monado-rust`) and Basalt (`pose-covariance`), what each change does in the code, and why it was needed.

> **Clean standalone patches:** [`patches/upstream-tracking/`](../patches/upstream-tracking/) contains minimal, single-purpose `git format-patch` files split out from our working series with **all troubleshooting logs, diagnostic counters, and debug env switches stripped out**. Every patch in `patches/upstream-tracking/` is verified to apply cleanly with `git am` directly onto stock Basalt (`456836260ab0`) and stock Monado (`ae0895d415e3`), without needing any of our other patches.
>
> *(Envision does not perform SLAM or controller tracking — it only launches `monado-service` with environment variables.)*

---

## Clean standalone patch index (`patches/upstream-tracking/`)

### Generic fixes (benefit any multi-camera headset)

| Clean patch | Component | What it fixes |
|---|---|---|
| [`basalt/0001`](../patches/upstream-tracking/basalt/0001-optical-flow-take-a-new-keypoint-s-patch-from-its-ow.patch) | Basalt optical flow | Side cameras sampled tracking patches from `cam0` instead of their own image (3-line fix) |
| [`basalt/0002`](../patches/upstream-tracking/basalt/0002-vio-raise-near-depth-triangulation-cap-from-0.33-m-t.patch) | Basalt VIO/VO | Raises near-depth triangulation cap from 0.33 m (`inv_dist < 3.0`) to 0.125 m (`< 8.0`) |
| [`basalt/0003`](../patches/upstream-tracking/basalt/0003-optical-flow-fix-multi-camera-essential-matrices-mat.patch) | Basalt optical flow | Fixes hardcoded `cam1` essential matrix bug for cams 2+, matches non-`cam0` stereo pairs while still, prunes dead patches |
| [`basalt/0004`](../patches/upstream-tracking/basalt/0004-vio-add-IMU-bias-and-velocity-divergence-guard-befor.patch) | Basalt VIO | Guards against diverged IMU biases / velocity before marginalization (`BASALT_MAX_GYRO_BIAS`, `_ACCEL_BIAS`, `_SPEED_MPS`), triggering clean reset recovery |
| [`monado-constellation/0001`](../patches/upstream-tracking/monado-constellation/0001-t-constellation-hold-position-after-0.5-s-without-an.patch) | Monado `t_constellation` | Caps IMU position dead-reckoning at 0.5 s so occluded controllers stop flying away |
| [`monado-constellation/0002`](../patches/upstream-tracking/monado-constellation/0002-t-constellation-reject-optical-solves-far-from-the-d.patch) | Monado `t_constellation` | Gates optical solves against the fused prior to stop cross-controller jumps |
| [`monado-constellation/0003`](../patches/upstream-tracking/monado-constellation/0003-t-constellation-keep-a-device-s-known-model-to-IMU-r.patch) | Monado `t_constellation` | Adds `imu_extrinsics_known` to keep known model→IMU rotation constant in Ceres fusion |
| [`monado-constellation/0012`](../patches/upstream-tracking/monado-constellation/0012-t-constellation-cross-camera-same-exposure-pose-seed.patch) | Monado `t_constellation` | Cross-camera same-exposure pose seeding & stereo 2-LED rescue into shared `SensorFusion` keyframes |

### `pimax_p3c` driver fixes (no diagnostic counters/logs)

| Clean patch | Scope | What it fixes |
|---|---|---|
| [`monado-pimax-p3c/0002`](../patches/upstream-tracking/monado-pimax-p3c/0002-d-pimax_p3c-filter-stale-HMD-reports-and-future-IMU-.patch) | HMD + Controllers | Discards 300 ms stale USB-buffer HMD reports, gates clock jumps, drops future IMU samples |
| [`monado-pimax-p3c/0003`](../patches/upstream-tracking/monado-pimax-p3c/0003-d-pimax_p3c-drop-non-monotonic-visual-frames-before-.patch) | HMD SLAM | Drops repeated/non-monotonic visual frames before Basalt |
| [`monado-pimax-p3c/0005`](../patches/upstream-tracking/monado-pimax-p3c/0005-d-pimax_p3c-mark-controller-IMU-extrinsics-as-known.patch) | Controllers | Sets `imu_extrinsics_known: true` on Pimax controllers *(requires `monado-constellation/0003`)* |
| [`monado-pimax-p3c/0006`](../patches/upstream-tracking/monado-pimax-p3c/0006-d-pimax_p3c-drop-placeholder-and-empty-controller-IM.patch) | Controllers | Drops post-connect `-4000 deg/s` placeholder and all-zero controller IMU samples |

---

## Part 1: Head SLAM (Basalt + `pimax_p3c`)

### 1. Side cameras were sampling keypoint patches from `cam0`
* **Clean patch:** [`patches/upstream-tracking/basalt/0001`](../patches/upstream-tracking/basalt/0001-optical-flow-take-a-new-keypoint-s-patch-from-its-ow.patch)
* **Files:** `include/basalt/optical_flow/frame_to_frame_optical_flow.h` (lines 560, 593), `include/basalt/optical_flow/patch_optical_flow.h` (line 428)
* **What stock Basalt did:** When creating or recalling a tracking patch for a newly detected keypoint in camera `cam_id`, Basalt hardcoded `pyramid->at(0).lvl(l)` instead of `pyramid->at(cam_id).lvl(l)`. Any keypoint detected outside `cam0`'s overlap stored a patch cropped from `cam0` at the same pixel coordinates, so optical flow immediately lost it.
* **What we changed:** Replaced `pyramid->at(0)` with `pyramid->at(cam_id)` in all three places.
* **Measured effect:** On a 4-camera headset, the two side cameras had **0 landmarks** before; after the fix they keep **40–70** and **10–60** landmarks while moving, with unchanged runtime and trajectory within 3 cm on replay.

### 2. HMD IMU per-sample timestamp was off by 10×
* **Status:** Merged upstream in `ultradev/monado` (`62e4ea6d1`) — patch dropped.
* **File:** `src/xrt/drivers/pimax_p3c/src/device/session/status.rs` (`OnReport for HmdStatus`)
* **What stock did:** Computed `host_ns + (sample.timestamp_us as i64 * 100) - device_ns` (multiplying microseconds by `100` instead of `1000`).
* **What we changed:** Changed `* 100` to `* 1000`.
* **Measured effect:** Stock put every HMD IMU sample ~0.9× the device clock in the past and advanced it at 0.1× real time, leaving Basalt with **no position tracking at all**.

### 3. Stale USB-buffer HMD reports poisoned the shared clock
* **Clean patch:** [`patches/upstream-tracking/monado-pimax-p3c/0002`](../patches/upstream-tracking/monado-pimax-p3c/0002-d-pimax_p3c-filter-stale-HMD-reports-and-future-IMU-.patch) *(split from `patches/monado/0017` without diagnostic switches or logging)*
* **File:** `src/xrt/drivers/pimax_p3c/src/device/session/status.rs` (`hmd_timestamp_plausible`, `HmdStatus::on_status`, `ControllerStatus::on_status`)
* **What stock did:** Fed every HMD report straight into `tracking.clock.observe(device_ns, now_ns())`. The first reports after startup sit in the USB buffer (seen up to **6 s old**, arriving back-to-back) and seeded the 2048-sample skew tracker that timestamps **IMU samples, camera frames, and controllers**.
* **What we changed:**
  * Discard HMD reports during the first **300 ms** of the stream.
  * Accept a report only when `device_ns` advanced within **100 ms** of the host clock since the last accepted report (outliers become a one-step candidate before rebasing).
  * Drop any HMD or controller IMU sample more than **20 ms in the future**.
* **Measured effect:** Eliminated startup head-SLAM runaways (~50 % of starts), controller depth jumps, and Basalt aborts caused by future-dated IMU samples.

### 4. Drop non-monotonic camera frames before Basalt
* **Clean patch:** [`patches/upstream-tracking/monado-pimax-p3c/0003`](../patches/upstream-tracking/monado-pimax-p3c/0003-d-pimax_p3c-drop-non-monotonic-visual-frames-before-.patch)
* **File:** `src/xrt/drivers/pimax_p3c/src/device/camera/mod.rs` (`CameraSource::on_visual_frame`)
* **What stock did:** Forwarded every visual frame unconditionally; a repeated frame or a tiny clock-estimate shift yielding a timestamp even 16 ns older than the previous frame caused Basalt to `abort()`.
* **What we changed:** Track `last_visual = (device_us, timestamp_ns)` and drop any frame where `device_us <= last_us || timestamp_ns <= last_ns`.

---

## Part 2: Controller Tracking (`pimax_p3c` + Monado `t_constellation`)

### 1. Inverted controller `imu_to_device` transform *(root cause #1 of rubberbanding)*
* **Status:** Merged upstream in `ultradev/monado` (`3d2ca59ce`) — patch dropped.
* **Files:** `src/xrt/drivers/pimax_p3c/src/device/constellation/led_model.rs`, `slot/mod.rs`
* **What stock did:** Applied the calibration file's `imu_to_device` (which maps IMU → LED-model) directly to transform LEDs into the IMU frame (`model_to_imu_frame`). As a result, IMU samples reached the tracker rotated by **~176°** relative to the LED model.
* **What we changed:** Invert the transform with `pose_invert(...)` (`device_to_imu`) before transforming LED positions and normals.
* **Measured effect:** Gyro-vs-optical rotation agreement improved from **176°** off to **0.9° median** between consecutive solves.

### 2. Keep known model→IMU rotation fixed in Ceres fusion *(root cause #2 of rubberbanding)*
* **Clean patches:** [`patches/upstream-tracking/monado-constellation/0003`](../patches/upstream-tracking/monado-constellation/0003-t-constellation-keep-a-device-s-known-model-to-IMU-r.patch) (generic Monado) + [`patches/upstream-tracking/monado-pimax-p3c/0005`](../patches/upstream-tracking/monado-pimax-p3c/0005-d-pimax_p3c-mark-controller-IMU-extrinsics-as-known.patch) (`pimax_p3c` opt-in)
* **Files:** `src/xrt/tracking/constellation/optimizer/sensor_fusion.cpp`, `sensor_fusion.hpp`, `t_constellation_tracker.h`, `t_constellation_tracker.cpp`, `pimax_p3c/.../slot/mod.rs`
* **What stock Monado did:** Solved for `ImuExtrinsics` (model→IMU rotation) online in every 3-keyframe Ceres window. Three keyframes barely observe it, so it drifted from the true 1–2° out to **77°** and then **178°** within a minute — applying every gyro sample about the wrong axes, diverging in fast motion, and causing rubberbanding and stuck-upright orientation.
* **What we changed:** Added `bool imu_extrinsics_known` to `t_constellation_tracker_device_params`. When set, `SensorFusionProblem` calls `SetParameterBlockConstant(imu_extrinsics_block.data())` and `run_room_calibration_func` keeps `Qcv_model_imu` at identity. Existing drivers leave it `false`; `pimax_p3c` sets it `true`.
* **Measured effect:** Prior-gate rejections during fast motion dropped from **up to 100 %** to **0–2 %** once settled.

### 3. Cap IMU position dead-reckoning at 0.5 s
* **Clean patch:** [`patches/upstream-tracking/monado-constellation/0001`](../patches/upstream-tracking/monado-constellation/0001-t-constellation-hold-position-after-0.5-s-without-an.patch)
* **File:** `src/xrt/tracking/constellation/optimizer/sensor_fusion.cpp` (`integrateToTimestampHistory`, `SensorFusion::reckonToLatestImu`)
* **What stock Monado did:** Dead-reckoned position from double-integrated accelerometer noise indefinitely after leaving camera view while keeping `POSITION_TRACKED` set. Occluded controllers flew away by metres per second (kilometres within minutes) and dragged the blob-search prior with them.
* **What we changed:** Past `CONSTELLATION_MAX_DEAD_RECKON_S` (default `0.5 s`) since `device.latest_solve->time_ns`, hold `T_world_device`, zero `world_velocity`, and clear `POSITION_TRACKED` + `LINEAR_VELOCITY_VALID` while continuing to integrate gyro orientation.
* **Measured effect:** Verified in a 30 s occlusion test — no runaway, 97 % / 94 % tracked.

### 4. Reject optical solves far from the device's fused prior
* **Clean patch:** [`patches/upstream-tracking/monado-constellation/0002`](../patches/upstream-tracking/monado-constellation/0002-t-constellation-reject-optical-solves-far-from-the-d.patch)
* **Files:** `src/xrt/tracking/constellation/t_constellation_tracker.cpp`, `t_constellation_tracker_internal.hpp`
* **What stock Monado did:** Every accept path ended in `Camera::pushPose()` without comparing the solve to the device's own fused prior, allowing overlapping mirror-image LED rings to steal each other's blobs and stick there.
* **What we changed:** Gate `pushPose()` against `device_state.Txr_world_device_prior` (`CONSTELLATION_PRIOR_GATE_DEG=25`, `CONSTELLATION_PRIOR_GATE_CM=25`), bypassed when unseen for longer than `CONSTELLATION_PRIOR_GATE_GAP_MS=500` so occluded controllers can always re-acquire. On rejection, release the claimed blobs and return `false` so callers try fallback paths.

### 5. Drop bogus controller IMU packets
* **Clean patch:** [`patches/upstream-tracking/monado-pimax-p3c/0006`](../patches/upstream-tracking/monado-pimax-p3c/0006-d-pimax_p3c-drop-placeholder-and-empty-controller-IM.patch) *(combined & stripped from `patches/monado/0036` + `0043`, with no diagnostic counters or stall watchers)*
* **File:** `src/xrt/drivers/pimax_p3c/src/device/session/status.rs` (`is_placeholder_imu`)
* **What stock did:** Pushed the first ~30 post-connect samples where all 3 gyro axes carry `~-4000 deg/s` and ~1/s all-zero accel+gyro packets into sensor fusion as huge rotation kicks / sudden zero-gravity stops.
* **What we changed:** Filter out both before calling `constellation.push_controller_imu(...)`.

---

## Additional tracking, upstream constellation & Head SLAM changes (archival IDs)

The fork baseline and current consolidated local series carry the changes below.
From this section through **Tracked bit follows the actual pose**, identifiers such
as `monado/0046`, `envision/0031`, and bare numeric IDs are **archival
pre-consolidation IDs**, not current `patches/local/` numbers. The old individual
files are not present, so these IDs are intentionally plain code rather than broken
links. Use the [current local index](../patches/local/README.md) for reconstruction;
the separately maintained clean upstream series is not a renumbering of either one.

* **Separate grip & aim offsets + grip origin lever (archival `monado/0046`):** Grip uses Pimax's `+34°` X offset + `(0, +20.2, −30.0) mm` lever (fixes VRChat hand angle), while aim keeps `−48.4°` X for the WayVR laser.
* **3D re-acquisition anti-merge & diverged-prior recovery (archival `monado/0047`–`0049`):** Refuses re-acquisition onto another tracked controller within `6 cm` (`8 cm` when the prior is untrusted) unless gyro orientation agrees, and resets a diverged fusion when consecutive rejected solves agree with each other.
* **2D cross-projection blob ownership check (archival `monado/0050`):** Generic `t_constellation` fix (`CONSTELLATION_REACQUIRE_2D_BLOB_CHECK=1`). Projects each other actively tracked device's LED model into the current camera via `pose_metrics_match_pose_to_blobs` and refuses re-acquisition if ≥ 3 claimed blobs match its LEDs or ≥ half fall inside its 2D LED bounds (+15 px margin). Eliminated `cam 3` mirror-image false solves that landed ~10–17 cm off the other controller (`11–14` per session → `0`).
* **Fast startup prior escape (archival `monado/0051`):** During the first `5 s` of a device's lifetime (`CONSTELLATION_PRIOR_GATE_STARTUP_S`), triggers prior escape after 2 agreeing exposures (≥ 30 ms) while keeping 3D + 2D anti-merge guards active — eliminating the 2–3 s startup lock-in delay.
* **Adaptive 1-Euro still smoothing for controllers & HMD *(superseded / removed)*:** Originally added in archival `monado/0052` + `envision/0027`, then completely removed in archival `envision/0031`, `envision/0033`, and `monado/0095` because concurrent compositor/app timestamp queries caused stutter and raw 500 Hz IMU fusion is cleaner without artificial lag.
* **Upstream Monado constellation improvements (archival `monado/0053`–`0063`):** Ported upstream MRs `!3099`, `!3104`, `!3117`, and `!3122` (`int64_t` time constants, C++ `RelationHistory` + keyframe history, priors without required LED IDs, immediate shallow search when seen last frame, 3-LED tight prior matches, closer-device blob priority, and disabling the oversized-blob rejection for close-up LEDs).
* **Head SLAM overhaul (clean [`basalt/0002`](../patches/upstream-tracking/basalt/0002-vio-raise-near-depth-triangulation-cap-from-0.33-m-t.patch), [`basalt/0003`](../patches/upstream-tracking/basalt/0003-optical-flow-fix-multi-camera-essential-matrices-mat.patch); archival `monado/0064`–`0065`):**
  * Raises Basalt's near-depth cap from `0.33 m` to `0.125 m` so close desks/walls keep visual anchors.
  * Fixes an upstream Basalt bug where `E[i]` was hardcoded to `cam1` for all cameras (causing side-camera stereo matches to fail epipolar checks), adds pairwise stereo matching across all earlier cameras `k < i` while stationary, and prunes dead patches in `PatchOpticalFlow`.
  * Passes `num-threads = 4` (configurable via `PIMAX_BASALT_THREADS`) to Basalt instead of defaulting to 1 single TBB thread.
  * Adds an anchor-preserving SLAM runaway divergence watchdog (`SLAM_RUNAWAY_WATCHDOG=1`) in `t_tracker_slam.cpp` that resets Basalt on jumps/runaway/still-IMU drift while preserving world position and Z-yaw.
* **In-gate anti-steal, blob-label restoration, fast-shake limits & metrics (archival `monado/0066`, [`tools/tracking-metrics.py`](../tools/tracking-metrics.py)):**
  * Blocks in-gate mirror-ring steals when hands are within 25 cm, restores other-device blob labels on rejected poses (including RANSAC drops), and raises fast-path blob-recovery limits (`CONSTELLATION_FAST_SHAKE_M_S=12`, `CONSTELLATION_FAST_SHAKE_RAD_S=18`) for fast wrist swings.

---

## Advanced controller tuning, camera AE, optics & battery (archival IDs)

Unless noted as merged upstream, these archival changes also have clean,
single-purpose, troubleshooting-free counterparts under
[`patches/upstream-tracking/`](../patches/upstream-tracking/)
(`monado-constellation/0004–0011`, `monado-pimax-p3c/0007–0009`, `0012–0014`,
`monado-core/0001–0002`). The archival IDs below are not current local numbers.

* **72 Hz direct-mode refresh matching (archival `monado/0067`, clean `monado-core/0001`):** Matches `nominal_frame_interval_ns` within ±1.5 Hz in `comp_window_direct.c` instead of always selecting the highest mode (90 Hz).
* **Live motorized IPD (`SetIpd` `opt 0x05`) (archival `monado/0068`, clean `monado-pimax-p3c/0009`):** Targets `PimaxSubDevice::Vision (0x05)` on Crystal Super (`cmd 0x5C`, centi-mm) and applies live `PIMAX_IPD_MM` updates.
* **Dream Air / Micro-OLED distortion fix *(now upstream in `ultradev/monado`: `87bb5d9d0`, `93674e994`, `2a85f2fff`)*:** Accounts for `displays[0].gap` in `lens_center_separation()` and fixes per-view distortion sampling (`u_distortion_mesh_rift.c`) so small Micro-OLED panels place their optical center at the physical nasal offset instead of off-screen.
* **Upstream covariance stack (`!3105` + `!3113`; archival `monado/0070`–`0075`):** Ported Hessian solve covariance, `xrt_imu_noise_calibration`, `CovarianceRelationHistory`, and dead-reckoning covariance propagation (already upstream; omitted from `patches/upstream-tracking/`).
* **Pimax controller IMU noise model + covariance-scaled prior gate + gravity-aligned tilt gate (archival `monado/0076`, `0077`, `0080`, clean `monado-constellation/0009`; controller IMU calibration/saturation now upstream in `79ca058ad` + `4ba5a4bcb`):** Populates Pimax controller IMU noise (`±4000 deg/s`, `±32 g`, 500 Hz, scaled dynamically from `ImuFormat`), widens the prior gate smoothly from `25° / 25 cm` up to `50° / 45 cm` as IMU uncertainty grows (`CONSTELLATION_PRIOR_GATE_COV_SIGMA=4`), and adds a separate gravity-aligned tilt gate. The archival default was 20°; the current consolidated default is `CONSTELLATION_PRIOR_GATE_TILT_DEG=30°`.
* **Saturated 2-LED blob splitting (archival `monado/0078`, clean `monado-constellation/0010`):** Splits elongated/non-circular saturated single-peak blobs along their principal axis (`CONSTELLATION_BLOB_FILL_SPLIT=1`, `l1/l2 >= 2.6`, bright core `>= 245` in both halves) when adjacent LEDs merge at grazing angles.
* **High-nibble Crystal Super optical engine decode (archival `monado/0079`, `0084`, clean `monado-pimax-p3c/0012`):** Decodes the optical engine type from the high nibble `(raw >> 4) & 0x0f` when low-nibble health flags differ (e.g. `0x45` → Ultrawide instead of falling back to 50PPD), plus `PIMAX_OPTICAL_ENGINE` override.
* **Visual SLAM auto-exposure curve & cap (archival `monado/0081`, clean `monado-pimax-p3c/0013`):** Tuned to Pimax Play's indoor operating range and capped at `8000 µs` / gain `110` (`PIMAX_VISUAL_MAX_EXPOSURE_US`, `PIMAX_VISUAL_MAX_GAIN`), eliminating indoor motion-blur/noise Basalt Jacobian failures (`3,359 → 0`).
* **Fixed IR exposure & gain matching Pimax Play (archival `monado/0082`, clean `monado-pimax-p3c/0014`):** Uses Pimax Play's fixed `40 µs` (`0x28`) / gain `62` (`0x3e`) so grazing-angle LEDs stay visible at arm's length during fast Beat Saber swings (`PIMAX_IR_AUTO_EXPOSURE=1` re-enables dynamic IR dimming).
* **Controller battery percentage *(now upstream in `ultradev/monado`: `022d71f81`, `e73ed3630`)*:** Reads HID report byte 46 (`0..=100`) and reports it via both `status.json` (Envision) and `xrt_device::get_battery_status` (WayVR / OpenXR / libmonado).
* **Faster post-occlusion deep-search recovery (archival `monado/0085`, clean `monado-constellation/0011`):** This historical patch lowered the gate from `1000 ms / 10 fails` to `200 ms / 2 fails`, with immediate deep search on the first frame after `>= 500 ms` out of sight. **Current consolidated local `0005` goes further: `CONSTELLATION_DEEP_SEARCH_DELAY_MS=0` and `CONSTELLATION_DEEP_SEARCH_MIN_FAILS=1`; Envision Lab uses the same defaults.**
* **Removed HMD still smoothing UI (archival `envision/0031`):** Removed `PIMAX_HMD_SMOOTHING` from Envision's Headset page after testing showed HMD 1-Euro smoothing adds noticeable head-turn judder (followed by full removal in archival `monado/0095` + `envision/0033`).

---

## Multi-camera controller seeding, Basalt divergence guard & cleanup (archival IDs)

* **Upstream constellation f64 manifold stack (`!3126` + `!3129`; archival `monado/0086`–`0092`):** Cherry-picked `xrt_quat_f64`, full double-precision Ceres optimization until output, shortest-arc quaternion manifold, 2-DoF SO(3) anchor camera manifold, and manifold unit tests (archival `0092` updates the `imu_extrinsics_known` identity field for `xrt_quat_f64`).
* **Cross-camera same-exposure pose seeding & stereo 2-LED rescue (archival `monado/0093`, clean [`monado-constellation/0012`](../patches/upstream-tracking/monado-constellation/0012-t-constellation-cross-camera-same-exposure-pose-seed.patch)):** Caches each accepted full-pose solve (`>= 3` LEDs) on `CameraMosaic` (`ExposureDeviceSolve`) and projects it into sibling cameras within `< 1 ms` (matching `kKeyframeGroupingToleranceNs`) to match `>= 2` unique LEDs (`<= 6 px` RMS) and feed those stereo observations into the **exact same `SensorFusion` keyframe** (`CONSTELLATION_MULTICAM_SEED`, `_MIN_BLOBS`, `_MAX_REPROJ_PX`).
* **Basalt `patch` optical flow default restored (archival `monado/0094` reverted by `monado/0099`):** `0094` briefly switched `basalt_vio_config.json` from `patch` to `frame_to_frame`, which caused continuous stationary position drift and 85 SLAM runaway watchdog resets in ~2 minutes on Crystal Super OV7251 cameras (vs 0 resets with `patch`). `0099` restores `patch` as the default while keeping `PIMAX_BASALT_OPTICAL_FLOW=frame_to_frame` available for opt-in testing.
* **Basalt IMU bias & velocity divergence guard (clean [`basalt/0004`](../patches/upstream-tracking/basalt/0004-vio-add-IMU-bias-and-velocity-divergence-guard-befor.patch)):** Checks pose/bias/velocity finiteness and bounds residual gyro bias (`<= 0.5 rad/s`), accel bias (`<= 3.0 m/s^2`), and velocity (`<= 20.0 m/s`) before marginalization (`BASALT_MAX_GYRO_BIAS`, `_ACCEL_BIAS`, `_SPEED_MPS`), triggering `resetState()` before marginalization can poison the window.
* **Full 1-Euro smoothing filter removal & probe cleanup (archival `monado/0095`–`0096`, `envision/0032`–`0034`):** Removes `smoothing.rs` and `PIMAX_CTRL_SMOOTHING`/`PIMAX_HMD_SMOOTHING` end-to-end, removes settled bring-up env vars (`PIMAX_BLANK_EYE`, `PIMAX_CANT_SCALE`, `PIMAX_IMU_TS_SCALE`, `PIMAX_CTRL_IMU_AXES`, `PIMAX_EYE_BRINGUP`), modernizes Envision Home tiles with quick-change popovers & synced detail pages.

---

## Jump confirmation and output guard (archival `monado/0108`)

* **The hole:** the prior gate is bypassed when a device re-acquires after `CONSTELLATION_PRIOR_GATE_GAP_MS` (500 ms). A single wrong correspondence — the other controller's mirror-image ring, a depth-ambiguous 3-LED solve — was accepted outright, teleported the controller metres away, and became a fusion keyframe that dragged the window with it.
* **Tracker side (archival `monado/0108`):** a solve farther than `CONSTELLATION_JUMP_CONFIRM_CM` (25 cm) / `_DEG` (25°) from the device's last known pose is held and accepted only when a second, independent exposure agrees within `CONSTELLATION_JUMP_AGREE_CM` / `_DEG` (5 cm / 5°). A solve beyond `CONSTELLATION_HEAD_MAX_CM` (130 cm from the tracking origin) while re-acquiring or jumping needs three exposures, so a controller set down across the room still re-acquires one frame later. `0` disables either check.
* **Driver side (`PimaxController::get_tracked_pose`):** a step faster than `PIMAX_CTRL_JUMP_SPEED` (15 m/s) is held for up to two frames; if the candidate keeps agreeing with itself it is accepted, otherwise it is dropped and the app never sees it. Every accepted step is clamped to `PIMAX_CTRL_MAX_SPEED` (10 m/s), so even a jump that slips through moves the controller by centimetres per frame instead of metres. Both per input (grip and aim carry different offsets). `0` disables either.
* **Cost:** re-acquisition is one to two frames (20–40 ms) slower in the worst case; normal in-gate tracking is unchanged. Verified in the build and by unit-level inspection; needs a headset session with `CONSTELLATION_POSE_LOG` to count single-frame jumps before/after.

---

## Damped dead reckon (archival `monado/0109`)

* **Before:** at `CONSTELLATION_MAX_DEAD_RECKON_S` (0.5 s) without an optical fix, `integrateToTimestampHistory` snapped the position back to where it was and zeroed the velocity. A hand that was still moving stopped dead, and the re-acquisition had to correct from that point.
* **Now (archival `monado/0109`, adjusted by archival `0028`):** the position keeps integrating while the velocity decays as `exp(-t / CONSTELLATION_DEAD_RECKON_DAMP_S)` (current default `0.20 s`), so a short occlusion ends with the hand gliding to a stop instead of hitting a wall. Damping bounds the velocity but not the distance (`v * tau`), so each stale interval captures a speed-adaptive radius: `clamp(speed * tau * 0.5, CONSTELLATION_DEAD_RECKON_MIN_CM, CONSTELLATION_DEAD_RECKON_MAX_CM)`. The defaults are 5–15 cm: at τ=0.20 s, 0.5 m/s may coast 5 cm, 1 m/s 10 cm, and ≥1.5 m/s retains 15 cm. Hitting the bound zeroes the velocity.
* **Adaptive update (local `0014`):** each stale interval now captures its damping once from its initial speed: below `0.1 m/s` it uses `0.05 s`; otherwise it keeps the configured `0.20 s`. The optical-fix hold remains `0.20 s`, and the distance limit uses the same captured tau. `CONSTELLATION_ADAPTIVE_COAST=0` restores fixed damping. Static-window position RMS improves while the tested dynamic windows retain the fixed-coast trajectory; see the 2026-12-12 results for exact values and limits.
* **Unchanged:** the tracked bit still clears at the same time, the orientation still integrates the gyro, and the fusion state is not written to by the coasting pose.
* **Tuning:** `CONSTELLATION_DEAD_RECKON_DAMP_S=0` restores the hard freeze; `CONSTELLATION_DEAD_RECKON_MAX_CM=0` disables the distance bound (not recommended), and `CONSTELLATION_DEAD_RECKON_MIN_CM` changes its lower floor (default 5 cm). All are read once at service start.

---

## Tracked bit follows the actual pose (archival `monado/0110`)

* **Before:** `POSITION_TRACKED` was cleared with the position hold, exactly `CONSTELLATION_MAX_DEAD_RECKON_S` (0.5 s) after the last optical solve. That is shorter than the pose stays usable, and apps that treat "not tracked" as "no pose" snapped the controller to the space origin at that moment.
* **Now (archival `monado/0110`):** the bit is kept for `CONSTELLATION_TRACKED_GRACE_S` (default `1.5 s`) past the hold — `2 s` after the last optical solve in total — and is dropped early the moment the damped coast hits its `CONSTELLATION_DEAD_RECKON_MAX_CM` bound, because a pose clamped at the bound is a guess rather than an extrapolation of a believed pose. Before the first optical solve of a session the bit is never set.
* **Rationale:** the bit is an honesty signal, so it should track the pose's credibility rather than a fixed timer: a still hand stays credible for the grace window, a hand that kept moving loses it as soon as the coast runs out of room. `CONSTELLATION_TRACKED_GRACE_S=0` restores the old 0.5 s behaviour; the pose stays `POSITION_VALID` either way.
* **Cost:** apps keep accepting the (frozen or slowly coasting) pose for up to two seconds after the LEDs leave the cameras. That is the same trade real runtimes make; it can be shortened with the knob.

---

## Measured controller inertial calibration (local `monado/0009`, 2026-12-10)

* **Implementation:** Per-hand robust gyro bias + affine calibration is applied before constellation fusion; Ceres still estimates the power-on residual bias. Crystal Light starts its existing per-hand clock estimator at the measured `-8.65 ms`. Measured sample intervals are `2.520 ms` left / `2.503 ms` right and do not revert with the tracker profile. Fixed calibration defaults on for Pimax Extended and off for `upstream`/`stock`/`beyley` when unset; explicit `PIMAX_CTRL_IMU_CALIBRATED=1` enables it in either profile and `0` selects raw gyro.
* **Data separation:** Fits used only `session-20261208-132734` and `142102`. `session-rawpeak-20261208-170449` was validation; `142921` and the five `live-ab-20261209` captures were not fit inputs. However, `142921` subsequently participated in multiple accept/reject comparisons, so it is holdout evidence rather than a fresh final independent acceptance set. Optical poses are the reference, not an independent motion-capture ground truth.
* **Short-interval validation:** On 3,441 mutually consistent two-camera pairs, calibrated average integration reduced rotation RMS from `0.982°` to `0.595°`; on 377 fast-motion pairs from `2.528°` to `1.166°`. The frozen model reduced the holdout session's fast-pair RMS from `0.780°` to `0.599°`.
* **End-to-end deterministic replay:** With the production noise model and 12 targeted visual-occlusion windows, 384 masked predictions changed from `4.963 mm / 0.791°` RMS to `4.525 mm / 0.751°`; 11,062 normal quality-matched predictions changed from `0.869°` to `0.852°` rotation RMS. Both runs accepted exactly 58,387 optical rows. Masked rotation p95 was not uniformly better (`1.463°` → `1.512°` aggregate), so a live A/B remains necessary.
* **Not enabled:** Higher-order integrators were negligible after calibration; AHRS, local/startup bias fitting, ZUPT and learned residual models did not show robust cross-session gains. Final corrected ESKF/UKF validation still did not win; holdout had some long-horizon RMS improvements but slightly worse 1 s p95. Neither filter entered the runtime. Causal median, moving-average and exponential gyro low-pass filters also lost the validation fast-motion and open-loop RMS comparisons, with no stable holdout/short-capture win for the median variant. Increasing the Ceres sliding window from three to four or five keyframes kept optical acceptance byte-identical but worsened normal and masked fusion RMS and increased replay wall time, so three remains the default. Accelerometer affine calibration improved pure INS but not enough to replace the bounded damped coast. See [`追踪测试结果.md`](../追踪测试结果.md) for every final validation/holdout value and the `--max-windows 600/500` reproduction commands.
* **Tooling verification:** Final IMU Python tests are 19/19 with `py_compile` passing. These are implementation handoff results, not tests rerun by the documentation audit.

---

## Long-occlusion gate-sigma timeout and confirmed recovery (local `monado/0010`–`0011`, 2026-12-11)

* **The hole:** Ceres covariance does not grow merely because optical fixes are absent. Only the initial all-solve gyro veto honored gate uncertainty; after independent exposures agreed on a large correction, the confirmed-jump residual veto still applied its 30° limit unconditionally and could reject the correct visual pose indefinitely. A reset-marked (`prior_untrusted`) fusion had the same problem.
* **Timeout (`0010`):** `Camera::processSampleFast` adds `+30°/s` and `+50 cm/s` to the per-frame gate sigmas only for time strictly beyond `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` (default 1000 ms). The vetoes stand down after rotation sigma exceeds the 10° confidence bound. This neither modifies Ceres covariance nor immediately discards the prior at the timeout boundary; `0` disables inflation.
* **Confirmed recovery (`0011`):** Both IMU vetoes now require a confident, trusted prior. Multi-exposure agreement, cross-controller anti-steal, head-distance and reprojection checks remain in force; a confident prior retains the 30° residual protection. If acceptance relies on timeout inflation, fusion is reset before handoff so a late divergence reset cannot erase the confirmed exposure; the next exposure completes the fresh fusion handoff.
* **Full-chain validation:** The new real-timeout/handoff scenario had 15/16 assertions on the unfixed runtime and 18/18 after the fix. Recovery passed 6 cases/66 assertions, clock passed 4 cases/26,539 assertions, and `constellation|clock` passed 7/7. Complete local `0001–0011` was actually applied in order on `827b103c24f82f45528493396d9b4b3606c4de14`, and the build source tree matched the exported patches.
* **Source-tree distinction:** The shared `src/monado` checkout was separately found to lack all three files' `0006` changes. M3 did not edit that checkout; the full patch series is complete, but the shared tree and its old binaries must not be described as full-chain validation.
* **Still pending:** Real-headset recovery latency and subsequent fused output, fast swings, close hands, large pose divergence, and host-stall/USB catch-up A/B have not been verified.

---

## Cross-model tie arbitration experiment (rejected, no local patch)

* A temporary, default-off 1/2 px tie refusal was added to `cross_model_refuses`, initially requiring equal locked-LED counts and finite RMS. On high-motion replay every trigger was a 50.00 px visibility penalty on both models; accepted rows fell from 4,281 to 4,279 without changing final ticks, gaps or IMU-inconsistent candidates.
* Requiring both models to satisfy the existing 7 px reprojection limit removed all tie events on both high-motion and raw-peak captures. Their 0/2 px accepted CSVs were byte-identical; raw-peak retained 21,477 accepted rows and the same four right-hand IMU-inconsistent candidates in both runs.
* With no real quality-qualified tie to improve, a synthetic tie would not establish a production benefit. The experiment and its environment variable were fully removed, without creating a patch or Lab item, and the restored build passed `constellation|clock` 7/7. The later local `0013` is an independent rescue minimum-blob numeric adjustment, not this rejected experiment. A continuous close/same-orientation raw-IR + dual-IMU capture is still required before joint blob-swap arbitration can be evaluated.

---

## Fusion-reset controller output hold (local `monado/0012`, 2026-12-11)

* **The hole:** `Device::resetLocked()` clears both relation histories and the latest solve/dead-reckon state. Until fresh optical input reaches fusion, `Slot::get_pose()` returns `None` and `PimaxController::get_tracked_pose` emits a zero relation, so applications lose the controller pose during the recovery handoff.
* **Output-only hold:** Each controller caches its latest relation with both position and orientation valid, before grip/aim offsets and anchor application. Only an otherwise-empty output uses that cache, for at most 250 ms. Tracker priors and Ceres never read it.
* **Honesty and recovery:** The held relation keeps only position/orientation valid bits; tracked and velocity-valid flags are cleared and linear/angular velocities are zeroed. Any live non-empty relation is returned unchanged and a fully valid live relation refreshes the cache. Startup, backwards-time and expired queries remain invalid.
* **Verification:** Two Rust regressions cover reset hold, live recovery, flag/velocity clearing, disabled/expired hold and timestamp ordering. The shared tree passed 43/43 Rust tests and `constellation|clock` 7/7; the clean pinned tree with all `0001–0012` applied passed 47/47 Rust tests. Real-headset application visibility and recovery feel during the 250 ms handoff remain to be checked.
* **Configuration:** Fixed internal handoff behavior; no environment variable or Lab item was added.

---

## Independent-rescue minimum matched blobs (local `monado/0013`, 2026-12-11)

* **Numeric change:** `CONSTELLATION_RESCUE_MIN_FINAL_BLOBS` now defaults to **5** matched blobs after independent-rescue reassociation, raised from 4. Ordinary optical and few-point paths retain their existing thresholds; explicit `4` restores the former default. No new environment variable or Lab item was added.
* **Long-session replay:** Right-hand >=200 ms total gap time fell from `69.877704` to `64.361039 s`, final ticks rose from `15,160` to `15,307`, and left/right IMU-inconsistent candidates fell from `0/8` to `0/2`. Quality-matched rotation RMS improved slightly from `0.848371` to `0.847603°`; p95 increased slightly from `1.519782` to `1.521452°`.
* **Maximum-gap explanation:** The right-hand maximum increased from `4.837069` to `8.274990 s` because a 4-blob erroneous intermediate rescue was removed. Both variants later accepted the same pose at the same timestamp. The removed excursion rotated `173.991600°` while the gyro measured `61.716903°`, then rotated back `161.147066°` versus `38.536704°` of gyro motion.
* **Validation and tradeoff:** Raw-peak validation kept left/right gap counts `44/111`, total gap times `31.620968/61.682922 s`, maximum gaps and `0/4` IMU candidates unchanged; rotation RMS improved slightly. High-motion final ticks, gaps and IMU candidates also stayed unchanged, while all-sample left-hand RMS had a small degradation. Full tables and sample counts are in [`追踪测试结果.md`](../追踪测试结果.md#rescue-min-blobs-20261211).
* **Verification and limits:** Complete `0001–0013` applied in order, the full-chain service built, and `constellation|clock` passed 7/7. A final replay with rescue/timeout environment overrides removed was byte-identical to the explicit 5-blob candidate for both accepted and prediction CSVs. Real-headset 4/5 rescue A/B, fused output, long-occlusion recovery and jitter/p95 remain pending.

---

## Rescue, gyro-noise and adaptive-coast tuning (local `monado/0014`, 2026-12-12)

* **Implementation:** independent rescue now requires 6 final matched blobs; Pimax gyro noise densities are 75% of their former values in production and replay. Each stale interval captures damping once: below 0.1 m/s use 0.05 s, otherwise retain 0.20 s; the 0.20 s optical-fix hold is unchanged and `CONSTELLATION_ADAPTIVE_COAST=0` restores fixed damping.
* **Recovery:** rescue 5→6 adds 65 right-hand final ticks and reduces total >=200 ms gap time from 64.361039 to 61.962493 s, with IMU candidates unchanged. Raw-peak right-hand coverage is unchanged and the left hand pays 0.039976 s; high motion is unchanged.
* **Final replay:** natural normal position/rotation RMS become 4.471372 mm / 0.832481°. Static 320 ms, 1.2 s and 1.5 s masked position RMS become 4.199697, 6.244845 and 6.479509 mm. Dynamic target masked rows are identical between adaptive and fixed coast; the final dynamic 142102 position/rotation RMS improves to 24.406329 mm / 0.727391°. Validation normal position and several masked rotation p95 values have small regressions, all tabulated in the results.
* **Rejected alternatives:** fixed strong damping improves static captures but more than doubles the tested moving-hand error; accelerometer anchors improve static replay but worsen high motion; temporal, robust-PnP and raw-IR split changes have no robust net win. Full finite-grid ranges and negative controls are in [`追踪测试结果.md`](../追踪测试结果.md#web-numeric-20261212).
* **Verification:** complete 0001–0014 applies in order to the pinned base, the full service and replay build, and `constellation|clock` passes 7/7. Final replay uses unset rescue/noise/adaptive environment variables. Real-headset recovery, noise, static/dynamic occlusion and p95/jitter A/B remain pending.

---

## Envision tracking-setting consistency (local `envision/0001`–`0007`)

* Driver and Lab defaults now agree: temporal hypotheses `1`, few-point prior `1`, deep-search delay/min-fails `0 ms / 1`. Explicit 200/2 is saved rather than unset. The IMU calibration switch displays the profile-aware default and writes explicit 0/1. Timeout remains 1000 ms by default, with UI range 0–5000 ms and gradual-inflation wording.
* Effective environment precedence is selected profile > global preferences/Lab > inherited session. Existing managed profile overrides stay visible and deletable; adding/editing them generically is blocked. Remove a profile override before managing the value globally. Every Lab key is automatically managed/audited.
* The final `0001–0007` series was checked and actually applied on `11a288c429d7086350f93014cb15e5f4deb523f7`; tree `4ba48d81a957625dd9aee29e0923fd152a5e37ac` matched the source tested by direct `cargo test --offline` 37/37. The later IMU-only R2 change did not rerun Envision. No new runtime feature or Lab item was added.

---

## Offline controller major-scheme exhaustion (2026-12-11)

The final audit covered optical acquisition/recovery, multi-view fusion, two-hand ownership, gyro calibration/integration, AHRS/ESKF/UKF and causal filtering, three/four/five-keyframe Ceres windows, position dead reckoning, learned residuals, clock recovery and reset-output handoff. The later 2026-12-12 pass added explicit finite grids, robust-PnP and raw-IR split experiments and speed-adaptive coast; local `monado/0014` records the adopted rescue/noise/damping values and all cross-session tradeoffs. Remaining work includes real-headset A/B and genuinely new failure captures. See the [2026-12-12 full results](../追踪测试结果.md#web-numeric-20261212) and earlier [exhaustion matrix](../追踪测试结果.md#major-exhaustion-20261211). Real hardware validation remains pending.

---

## Excluded from `patches/upstream-tracking/`

* **Diagnostics & troubleshooting logs (archival pre-consolidation IDs):** `0015` (EuRoC SLAM recorder), `0016` / `0019` / `0030` / `0037` (pose/prior-gate diagnostic logging), `0044` (per-device IMU range sanity check). The old standalone `patches/monado/` paths are gone; applicable behavior is carried by the fork baseline or consolidated local series, not by those archival filenames.
* **Already upstream in Monado:** `!3099`, `!3104`, `!3117`, `!3122` (archival `0053–0063`), `!3105` / `!3113` (`0070–0075`), `!3126` / `!3129` (`0086–0091`), and `ultradev/monado` `pimax-p3c-monado-rust` (`62e4ea6d1` IMU timestamp scaling, `3d2ca59ce` controller `imu_to_device` inversion, `87bb5d9d0`/`93674e994`/`2a85f2fff` lens separation & Rift distortion, `79ca058ad`/`4ba5a4bcb` controller IMU calibration/saturation, `022d71f81`/`e73ed3630` controller battery status — clean `monado-pimax-p3c/{0001,0004,0010,0011,0015}` patches dropped).
* **Still open (see [ROADMAP.md](ROADMAP.md)):**
  * **Display / Optics:** Local dimming; lens-center separation following live IPD; in-game Quad Views verification.
