# Tracking Changes vs. Stock Monado & Basalt

This page documents the specific changes in this repository that **actually improved head SLAM and controller tracking** compared to stock Monado (`pimax-p3c-monado-rust`) and Basalt (`pose-covariance`), what each change does in the code, and why it was needed.

> **Clean upstream-tracking patches:** [`patches/upstream-tracking/`](../patches/upstream-tracking/) contains minimal, single-purpose `git format-patch` files split out from our working series with **all troubleshooting logs, diagnostic counters, and debug env switches stripped out**. Each patch is checked against the stock Basalt (`456836260ab0`) and stock Monado (`ae0895d415e3`) baselines, but they are not all independent: prerequisites are noted in the index below. In particular, `monado-pimax-p3c/0005` needs `monado-constellation/0003` (it sets `imu_extrinsics_known`, introduced by that patch) to compile.
>
> *(Envision does not perform SLAM or controller tracking — it only launches `monado-service` with environment variables.)*

---

## Clean upstream-tracking patch index (`patches/upstream-tracking/`)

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

### 5. Keep shared IMU samples immutable in optical flow
* **Local patch:** [`basalt/0001`](../patches/local/basalt/0001-optical-flow-preserve-shared-imu-samples.patch)
* **Files:** `include/basalt/optical_flow/patch_optical_flow.h`, `include/basalt/optical_flow/multiscale_frame_to_frame_optical_flow.h`, `test/src/test_optical_flow_imu.cpp`
* **What Basalt did:** The patch and multiscale frontends calibrated IMU objects in place and temporarily overwrote the next sample's timestamp for camera-time interpolation. VIO could read the same object from its own queue, receiving duplicate bias correction or a stale timestamp and aborting when preintegration time stopped increasing.
* **What we changed:** Each frontend now creates its own sample before calibration and timestamp interpolation, matching the existing frame-to-frame implementation. The VIO queue's original timestamp, acceleration and angular rate remain untouched.
* **Verification:** The regression calls the production `processImu`; before the fix both changed frontends rewrote a 2.5 ms future sample to 2.0 ms and modified its measurements. After the fix all three optical-flow implementations preserve the shared inputs.

### 6. Calibrate dead-reckoning prediction and Pimax Basalt bias sign
* **Local patch:** [`monado/0021`](../patches/local/monado/0021-slam-calibrate-dead-reckoning-and-basalt-bias.patch)
* **Files:** `src/xrt/auxiliary/tracking/t_tracker_slam.cpp`, `src/xrt/auxiliary/tracking/t_tracking.h`, `src/xrt/drivers/pimax_p3c/src/device/slam/basalt.rs`, `tests/CMakeLists.txt`, `tests/tests_inertial_calibration.cpp`
* **What went wrong:** Monado's dead-reckoning prediction FIFOs received the raw HMD gyro/accel even though the driver supplied `t_slam_calibration`; the SLAM backend applied calibrated poses. Between 25 Hz Basalt updates the predicted pose therefore drifted at the raw bias and snapped back at each visual update (measured on the 2026-12-15 head ring: ~0.06–0.075° and 0.2–0.45 mm sawtooth at `PIMAX_CAMERA_HZ=50`). The Pimax Basalt JSON also wrote `t_inertial_calibration.offset` (additive) directly as Basalt's subtracted `calib_*_bias`, inverting the static bias correction.
* **What we changed:** Prediction-only copies are calibrated as `transform * raw + offset` via `t_inertial_calibration_apply`; raw samples still go to the SLAM backend and records. The Basalt JSON writer negates the offsets. Added C++ helper/regression and Rust calibration-JSON tests.
* **Verification:** Clean chain `0001–0021` applied sequentially; five changed files matched the shared tree; incremental `monado-service` build passed; shared Rust 47/47 and CTest `constellation|clock|inertial` 8/8 passed. On 2026-12-17, package 148 also passed a real-headset 15-second capture at `PIMAX_CAMERA_HZ=50`: all 919 head-pose queries were valid, the generated Basalt biases had the corrected signs, and CTest passed 8/8 again. Replaying the same real IMU/vision data with and without prediction calibration over 251 stationary 40 ms visual intervals reduced the median orientation correction from **0.046185° to 0.011199° (75.75%)** and the median position correction from **0.314474 to 0.196567 mm (37.49%)**. This was a short low-motion/headless validation; see `追踪测试结果.md` for the old-package version attribution and capture limits.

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
* **What we changed:** Gate `pushPose()` against `device_state.Txr_world_device_prior` (originally `CONSTELLATION_PRIOR_GATE_DEG=25`, `CONSTELLATION_PRIOR_GATE_CM=25`; local `0016` raises both base values to 40), bypassed when unseen for longer than `CONSTELLATION_PRIOR_GATE_GAP_MS=500` so occluded controllers can always re-acquire. On rejection, release the claimed blobs and return `false` so callers try fallback paths.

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
* **Now (archival `monado/0109`, adjusted by archival `0028` and local `0029`):** the position keeps integrating while the velocity decays as `exp(-t / CONSTELLATION_DEAD_RECKON_DAMP_S)` (current default `0.75 s`; before `0029` it was `0.20 s`), so a visual dropout leaves the hand moving instead of stopping after a few centimetres. Damping bounds the velocity but not the distance (`v * tau`), so each stale interval captures a speed-adaptive radius: `clamp(speed * tau * CONSTELLATION_DEAD_RECKON_LIMIT_SCALE, CONSTELLATION_DEAD_RECKON_MIN_CM, CONSTELLATION_DEAD_RECKON_MAX_CM)`. Current defaults are scale `1.0`, floor `5 cm` and ceiling `100 cm` (formerly half the distance and `5–15 cm`), so the bound does not cut off a normal moving hand before its velocity decays while an extreme throw is still clamped. Hitting the bound zeroes the velocity.
* **Adaptive update (local `0014`, knobs extended by `0029`):** each stale interval captures its damping once from its initial speed: below `0.1 m/s` (`CONSTELLATION_DEAD_RECKON_SLOW_SPEED_M_S`) it uses `0.05 s` (`CONSTELLATION_DEAD_RECKON_SLOW_DAMP_S`); otherwise it uses the configured `0.75 s`. The optical-fix hold remains `0.20 s`, and the distance limit uses the same captured tau. `CONSTELLATION_ADAPTIVE_COAST=0` restores fixed damping. Static-window position RMS improves while the tested dynamic windows retain the fixed-coast trajectory; see the 2026-12-12 results for exact values and limits.
* **Unchanged:** the tracked bit still clears at the same time, the orientation still integrates the gyro, and the fusion state is not written to by the coasting pose.
* **Tuning:** `CONSTELLATION_DEAD_RECKON_DAMP_S=0` restores the hard freeze; `CONSTELLATION_DEAD_RECKON_MAX_CM=0` disables the distance bound (not recommended), and `CONSTELLATION_DEAD_RECKON_MIN_CM` changes its lower floor (default 5 cm). `CONSTELLATION_DEAD_RECKON_LIMIT_SCALE=0.5` restores the former half-distance bound, and `CONSTELLATION_TRACKED_GRACE_S` changes the tracked-bit window. All are read once at service start.

---

## Tracked bit follows the actual pose (archival `monado/0110`)

* **Before:** `POSITION_TRACKED` was cleared with the position hold, exactly `CONSTELLATION_MAX_DEAD_RECKON_S` (0.5 s) after the last optical solve. That is shorter than the pose stays usable, and apps that treat "not tracked" as "no pose" snapped the controller to the space origin at that moment.
* **Now (archival `monado/0110`, grace extended by local `0029`):** the bit is kept for `CONSTELLATION_TRACKED_GRACE_S` (current default `5.0 s`; before `0029` it was `1.5 s`) past the hold — `5.2 s` after the last optical solve in total — and is dropped early the moment the damped coast hits its `CONSTELLATION_DEAD_RECKON_MAX_CM` bound, because a pose clamped at the bound is a guess rather than an extrapolation of a believed pose. Before the first optical solve of a session the bit is never set.
* **Rationale:** the bit is an honesty signal, so it should track the pose's credibility rather than a fixed timer: a still hand stays credible for the grace window, a hand that kept moving loses it as soon as the coast runs out of room. `CONSTELLATION_TRACKED_GRACE_S=0` restores the old 0.5 s behaviour; the pose stays `POSITION_VALID` either way.
* **Cost:** apps keep accepting the (frozen or slowly coasting) pose for up to 5.2 seconds after the LEDs leave the cameras (previously 2 s). That is the same trade real runtimes make; it can be shortened with the knob.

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

## Cross-scene numeric tuning (local `monado/0015`–`0017`, 2026-12-12)

* **Multiview `0015`:** seed RMS 6→9 px, joint RMS 3→6 px and sparse candidates 3→4 improve accepted coverage and ticks without adding IMU candidates. Small rotation RMS/p95 costs are retained. The full 243-cell grid and 18-candidate three-scene validation are in the tracking results.
* **Prior gate `0016`:** base degree/cm thresholds rise from 25/25 to 40/40 while covariance-scaled bounds remain 50°/45 cm. Joint 0015 replay improves high/natural/raw coverage and gap time without adding IMU candidates; small position/rotation costs are recorded.
* **Gap ambiguity `0017`:** tolerance rises from 2 to 5 percentage points after a 729-cell search. High/natural/raw accepted rows increase by 3/266/85 and IMU candidates do not increase. Natural rotation and raw jump-candidate tradeoffs are explicit; higher-coverage tol15 candidates were rejected because raw right IMU candidates rose from 4 to 6.
* **Rejected coast alternatives:** a six-axis 729-cell search and 189 seven-scene candidate replays found no value passing every dynamic, health and static-position gate. The best static candidate improved the holdout composite by about 3.68% but degraded dynamic masked position RMS/p95, so `0014` coast defaults remain `.20/.20/5/15/.10/.05`.
* **Verification and limits:** each adopted patch has independent clean review, full-chain necessary builds and CTest 7/7, and unset-default accepted/prediction CSVs byte-identical to its candidate. No new environment variable or Lab item was added. Optical references are not independent motion capture and real-headset A/B remains pending. Full values, negative controls and artifact hashes are in [`追踪测试结果.md`](../追踪测试结果.md#numeric-exhaustion-20261212).

---

## Controller status-session recovery (local `monado/0018`, 2026-12-13)

* **Permanent-loss path:** `StatusSession::run` previously propagated any HID read error and ended the status thread. A transient error therefore removed the input and IMU path with no in-session way back. The loop now waits 10 ms and retries, rate-limits repeated error logs, and logs when reads recover.
* **Input decoupling:** `ControllerStatus::on_status` previously returned before publishing the report when IMU clock conversion was unavailable. Buttons, touch, stick, trigger and battery state now still publish; only IMU delivery is gated on clock availability, with host receive time used as the fallback input timestamp.
* **Verification:** A real `StatusSession::run` regression covers a transient HID error followed by a valid report, and a controller-report regression covers input publication without an IMU clock. Shared-tree Rust passed 45/45, the clean pinned `0001–0018` chain passed 49/49 including all four existing clock-recovery tests, the service rebuilt, and `constellation|clock` passed 7/7. The full series applied in order and the patched status source matched the tested clean tree.
* **Configuration and limits:** Fixed internal recovery behavior; no environment variable or Lab item was added. No live headset session was available, so the close-to-headset dropout still needs an actual A/B run to confirm the trigger and end-to-end recovery.

---

## Gyro orientation fallback across fusion resets (local `monado/0022`, 2026-12-15)

* **Failure in the new dogfight capture:** the 2026-12-15 manual session lost the left controller for **43.8 s** at the end (final accepted pose 70856.996 s, next 70900.809 s). The log shows the fused prior gone from 70846.7 s (`prior 0`) after a divergence reset, then repeated `Refused confirmed jump ... N deg from its last pose with no prior to corroborate it (limit 90 deg)` entries at 93–178°; the eventual recovery was accepted at **89.998°** over three exposures. A wrong ≤90° candidate accepted while no fused prior existed could also re-anchor the last pose and extend the lockout.
* **Change:** `SensorFusion` keeps an orientation-only IMU fallback across `resetLocked`, anchored to accepted optical poses (`finalizePose`), propagated through the raw IMU ring with the latest solved gyro bias, and re-anchored on later accepted solves. The tracker queries it only when the fused prior is absent and the prior-less gap is at least `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` (default 1 s): the fallback then becomes the gyro-veto reference and can corroborate confirmed jumps beyond `CONSTELLATION_JUMP_NO_PRIOR_MAX_DEG=90°`. Brief resets keep the previous path; `CONSTELLATION_ORIENTATION_FALLBACK=0` disables it. No Envision Lab item was added.
* **Verification:** `0022` applies cleanly to the `0001–0021` chain and the five changed files match the compiled chain source. Chain recovery tests pass **8 cases / 81 assertions** (two new fallback regressions cover reset persistence/integration and corroborated versus uncorroborated large re-acquisitions); shared-tree CTest `constellation|clock|inertial` passes **8/8**. Production-chain replay with the toggle off reproduces the old accepted CSV exactly (`d92fe729…`); with it on, eight existing captures and all four masked scenarios are byte-identical, `session-20261208-132734` right hand changes by 4 fewer ticks (`12080→12076`, gap total `219.387073→219.626928 s`, `imu_bad` unchanged at 5), and the manual capture drops three suspect right-hand rows around 70.547 s (left hand byte-identical; right-hand raw-exposure gaps `14→12`). Real-headset recovery latency remains pending.

---

## Uncertain and untrusted prior flip guards (local `monado/0023`, 2026-12-15)

* **Failure in the 13:53 session:** the service log (`2026-12-15_13-53-11.log`, no replay capture data) still shows long losses: `device 0` 14.03 s (75700.53→75714.57 s) and **70.6 s** (76271.23→76341.83 s), `device 1` **28.02 s** (76042.81→76070.83 s). Timeout-inflated priors still skipped the gyro veto: e.g. `Accepted confirmed jump #3 of device 1: 13 cm / 173 deg over 2 exposures (IMU residual -1 deg, sigma 25 deg)` at 76042.887 s, `Accepted confirmed jump #2 of device 0: 29 cm / 108 deg ... sigma 16 deg` at 75700.733 s, and device 1 170 cm / 104 deg sigma 14 at 75607.789 s. These were followed by rejected/refused solves around 165–179° from the poisoned last pose and 28–70 s lockouts.
* **Failure in the 15:38 session:** the service log (`2026-12-15_15-38-09.log`, 264,712 bytes, 2,402 lines, no replay capture data) has device 0's `Prior drift` stream gap **46.45 s** (412.33→458.78 s) and device 1's **17.95 s** (413.41→431.36 s). At 413.050832845 s `Prior of device 0 lost (#1)` reset the fusion after 25 solves rejected over 1159 ms; 40 ms later `Accepted confirmed jump #3 of device 0: 27 cm / 178 deg over 2 exposures (IMU residual -1 deg, sigma 7 deg)` was accepted. Then `Refused solve ... 121 deg from the IMU prediction (limit 60 deg); ... optical 40 deg, gyro 98 deg`, `No optical solve ... prior present 0`, and no accepted device 0 pose until `Accepted rescue solve #1 of device 0: 0.3 px over 6 blobs at 0 deg from the IMU prediction` at 458.702183621 s. A same-form 176° accepted jump followed at 488.164 s (sigma 9°).
* **Root cause:** in `jump_confirmation_accepts`, the trusted-prior reference required `prior_confident && !prior_untrusted`; the first guard iteration only covered an existing prior with `!prior_confident`. A prior that was confident (sigma 7°) but untrusted (set by the prior-lost escape, or by the 10-reject streak/veto stand-down) therefore selected no all-solve reference; `confirmed_reference_orientation` was also empty (hence `IMU residual -1`), and the no-prior 90° ceiling only checked `!Txr_world_device_prior.has_value()`. The 178° flip became `last_known_pose` and poisoned the fallback anchor, locking out honest solves.
* **Change:** merge both guards into one: when a fused prior exists but is timeout-inflated or untrusted (`!prior_confident || prior_untrusted`), immediately use the `0022` orientation fallback as the all-solve veto reference with a `max(JUMP_IMU_DEG, JUMP_NO_PRIOR_MAX_DEG)` = 90° flip ceiling, dropping the redundant always-true inner condition. Legacy ≤90° timeout recovery, the prior-less fallback gate at `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS`, and the stricter confirmed-jump residual trust rules stay unchanged. No new environment variable or Lab item was added.
* **Verification:** the merged `0023` replaces the former `0023`+`0024`, applies cleanly after `0001–0022`, and its two changed files match the compiled chain source. Chain recovery passes **9 cases / 93 assertions** (timeout-inflated and untrusted-confident regressions combined; the rejecting untrusted-confident case fails against the pre-merge tracker). The timeout-inflated guard stayed byte-identical to `0022` across all 14 deterministic replays, while the untrusted-confident guard changes 12 of 14 outputs by rejecting old fallback-disagreeing accepted flips such as `session-20261208-132734` device 1 10 cm / 113° at 87820.686 s right after `Refused solve ... 118 deg from the IMU prediction ... gyro 3 deg`. Per-scene accepted-row and ≥200 ms gap changes are in `追踪测试结果.md`. Both new logs have no `samples.ctdat`/`imu.csv`/`blobs.csv`; real-headset A/B remains pending. The 70.6 s gap in the 13:53 log also shows the fallback actively rejecting 92–106° candidates while the gyro fallback saw only 15–43° and rescue found only the other controller's blobs, so remaining physical-occlusion/few-LED visibility cannot be ruled out without a new `p3c-capture-ab` recording.

---

## Long-loss re-acquisition rescue and untrusted confirmed flips (local `monado/0024`, 2026-12-15)

* **Failure in the 16:46 session:** the service log (`2026-12-15_16-46-00.log`, 2,056 lines, no replay capture data) shows device 0 losing tracking from its last accepted pose near ts 4637.46 through session end at 4726.65 (~89 s), and device 1 from its last accepted pose near ts 4553.27 until a rescue solve at ts 4638.50 (~85 s). All ten accepted confirmed jumps logged `IMU residual -1`; device 0 accepted five consecutive 63/66/62/81/77° re-anchors at ts 4625–4632 while its untrusted/timeout prior path skipped the confirmed-jump residual veto. At ts 4638.50 device 1's stuck rescue accepted an orientation-blind candidate (`0 deg from the IMU prediction`), after which device 0's solves at 2–5 cm from it were refused as stealing and device 0 never recovered.
* **Change:** in `jump_confirmation_accepts`, an untrusted fused prior with the `0022` orientation fallback now also uses that fallback as the confirmed-jump residual reference (`JUMP_GYRO_AGREE_DEG`, default 30°); timeout-inflated priors keep the legacy `0010`/`0011` optical recovery path, and the prior-less fallback still requires `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS`. `rescueSearchBest` now gates candidates with the fallback when the fused prior is missing or `ignore_imu` is stuck, and `solve_steals_other_device` allows fast, rescue and escape re-acquisitions within the other-controller exclusion radius when the fallback corroborates their orientation. No new environment variable or Lab item was added.
* **Verification:** `0024` applies cleanly after `0001–0023` and its two changed files match the compiled chain source. Chain recovery passes **11 cases / 102 assertions**, adding regressions for untrusted confirmed flips the fallback disagrees with, the preserved timeout-inflated path, fallback-gated rescue without a fused prior, and a fallback-corroborated strict rescue next to another tracked controller. Replay A/B against the `0023` chain: 3 of 14 deterministic outputs stay byte-identical (`101613-off`, `103459-off`, `103628-on`) and 11 change; per-scene accepted-row/gap deltas are in `追踪测试结果.md`. Real-headset A/B and a matching 16:46 capture with samples/IMU/blobs remain pending.

---

## Stale-fallback and nearby-jump re-acquisition priority (local `monado/0025`, 2026-12-16)

* **Failure in the 12-16 sessions:** the service logs `2026-12-16_09-01-39.log` (6,189 lines) and `2026-12-16_09-32-26.log` (4,298 lines, both package 136, no replay capture data) still show long controller losses after controllers had sat idle. In 09:01 both controllers stay tracked with small drift for ~20 min, then lose tracking for up to **59.1 s** (device 0) and **81.6 s** (device 1) from ts ~63970-64475; logs repeatedly report `Refused jump ... 2-6 cm from tracked device`, `Refused re-acquisition ... 3-6 cm` and `Refused 2D re-acquisition ... 1-2 LED matches`, with `No rescue candidate #8192` and no accepted rescue. The 09:32 session starts with a **27.1 s** device 0 loss.
* **Priority analysis:** the re-acquisition guards introduced by `0022`-`0024` outranked recovery even when the evidence behind them was stale. `updateOrientationFallbackLocked` stretched the first sample after a timestamp hole over the whole gap, and `getOrientationFallback` extrapolated at most 25 ms from an arbitrarily old stamped time, so a controller that slept or whose IMU stream stalled left a valid-looking stale attitude that vetoed every optical path. Separately, `0024` gave `solve_steals_other_device` a fallback/prior exemption for nearby re-acquisitions but left `jump_confirmation_accepts`'s 6 cm proximity guard unconditional, so a corroborated confirmed jump near the tracked other controller was still refused.
* **Change:** discard the orientation fallback when the next IMU sample or the query is more than `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS` (default 250 ms; `0` disables) beyond its stamped time, logging the invalidation, so the prior-independent optical path decides after an unmeasured silence. Move the gyro-reference selection ahead of the jump proximity guard and exempt a confirmed jump whose orientation agrees with that reference within `CONSTELLATION_REACQUIRE_AGREE_DEG` (default 45°), matching `solve_steals_other_device`. No new Envision Lab item was added.
* **Verification:** `0025` applies cleanly after `0001–0024` and its three changed files match the compiled chain source. Chain recovery passes **13 cases / 111 assertions**; the three new assertions fail when rebuilt against the `0024` tracker/fusion. Replay A/B against the `0024` chain: 13 of 14 deterministic outputs stay byte-identical and only `live-ab-20261209-101406-off` changes (device 0 ticks 65→64, ≥200 ms gaps 33→32, total gap 17.509→17.989 s, max 1.079→1.319 s; device 1 unchanged; no IMU-inconsistent candidates in either). The 09:01/09:32 sessions have only service logs, so real-headset A/B and a matching capture remain pending.

---

## Anchored orientation-fallback expiry (local `monado/0026`, 2026-12-16)

* **Failure in the 12:56 session:** the service log `2026-12-16_12-56-31.log` (4,348 lines, 509,266 bytes, package 137 including `0025`, no replay capture data) shows device 0's `Prior drift` stream silent for **112.253 s** (77840.414→77952.667 s) while device 1 stays tracked. At 77840.414 the last fix was 0.88 s old and optical/IMU drift was 149°/13°; by 77841.893 confirmed jumps had no prior to corroborate them, and at 77852.487 `No optical solve ... prior present 0`. The interval has refusals counting to `Refused solve #8192` (at 77940.714: 139° from the IMU prediction, limit 60°, optical 127°, gyro 18°), `No rescue candidate` up to #4096, and no accepted rescue or confirmed jump. The 0025 warning `Orientation fallback invalidated by a ... IMU gap` never appears, so IMU samples kept arriving while the fallback's last optical anchor was over 100 s old.
* **Root cause:** `0025` bounded only the fallback's sample-to-sample/query age; it did not bound the age of the optical anchor itself. With the fused prior absent and the fallback still "fresh", the prior-less all-solve veto kept using the old attitude (60° limit) as the orientation gate for the fast path and stuck rescue, so no candidate could re-anchor.
* **Change:** add `CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS` (default 15000 ms; 0 disables). `getOrientationFallback` now also returns false once more than that has elapsed since `anchor_timestamp_ns`, logging once per anchor; continuous IMU propagation leaves the anchor unchanged until an accepted optical pose refreshes it. After expiry the existing prior-less optical and stuck-rescue paths can proceed. No Envision Lab item was added.
* **Verification:** `0026` applies cleanly after `0001–0025`; its two files match the compiled chain source. Chain recovery passes **14 cases / 114 assertions**; the new assertion fails against the `0025` fusion. The exploratory 5 s bound changed 10 of 14 replays (and 10 s still changed `session-20261208-142921`); both added one IMU-inconsistent acceptance in that recording's device 1 (ticks 14939→15201, total ≥200 ms gap 83.949→72.956 s, IMU-inconsistent candidates 0→1). At the adopted 15 s default all 14 deterministic outputs are byte-identical to `0025`. The 12:56 log has no capture data, so real-headset A/B and a matching replay remain pending.

---

## Controller visible-jump guard (local `monado/0027`, 2026-12-17)

* **Evidence:** the 2026-12-17 10:28:52 service log (698,873 bytes, 5,917 lines, only a service log) contains six `Position drift recovery` acceptances of 39–111 cm from the fused prior, with orientation agreement of only 2–6°. The clearest tracked episode at 2141.07 s accepted 111 cm / 6° with 6 LEDs at 0.30 px, followed by 52 cm and 39 cm at the next two exposures. It also accepted confirmed jumps of 34 cm / 94° and 33 cm / 93° 40 ms apart. A single wrong correspondence could therefore teleport the controller through both the tracker gate and the output filter's snap path.
* **Tracker-side change:** an orientation-verified in-gate translation recovery from a plausible fused prior (within twice `CONSTELLATION_HEAD_MAX_CM` of the head) now requires independent-exposure agreement through `jump_confirmation_accepts` whenever its prior distance exceeds twice `CONSTELLATION_PRIOR_GATE_MAX_CM` (90 cm at defaults). While continuously tracked, it no longer bypasses jump confirmation on the first exposure. Re-acquisition after a real gap keeps its shortcut, and a prior that has already flown beyond twice arm's reach still allows immediate position recovery so returning solves are not refused. The threshold is derived from existing options; no new environment variable or Lab item.
* **Output-side change:** in the Pimax controller One-Euro `PoseFilter`, raw steps beyond 20 cm or 1 rad no longer reseed immediately. The filter holds the last stable pose and seeds the far candidate only after it persists for 20 ms within 5 cm / 0.15 rad; inconsistent far steps restart the confirmation and remain hidden. Normal small-step smoothing, fast motion below the jump threshold, reset-pose hold, and same-timestamp grip/aim queries are unchanged.
* **Verification:** `0027` applies cleanly after `0001–0026`; its three files match the chain source, and its SHA-256 is `640ea5c8dbcc639582e09bb29f4f2c11dd88c80513e9f70d05cb5c7ed22f204b`. Chain recovery passes **15 cases / 120 assertions**; the new in-gate jump test fails two assertions on the pre-`0027` tracker. The Rust pose-filter tests pass **5/5** (linked with test-only stubs for unrelated Monado FFI) and `cargo check --offline -p drv-pimax-p3c --tests` passes. Against `0026`, 9 of 14 deterministic replay outputs stay byte-identical; `session-20261208-132734`, `session-20261208-142102` (+ dynamic mask), and `session-rawpeak-20261208-170449` (+ 1.2 s masked validation) change slightly, as tabulated in `追踪测试结果.md`. Replay CSV covers tracker decisions, not the Rust output filter, so real-headset A/B and a matching capture remain pending.

---

## Default-on experimental optimization master switch (local `monado/0028`, `envision/0003`, 2026-12-17)

* **Independent control:** `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS` defaults to `1`. Setting it to `0` disables only independent default-on temporal hypotheses, few-point matching, independent rescue, orientation fallback, raw-peak recovery, P3P caching, prior-lost timeout and reset-pose hold. It overrides legacy per-option `1` values; re-enabling restores normal individual `0`/`1` overrides after restart.
* **Pimax Extended boundary:** options already managed by `CONSTELLATION_TRACKER_PROFILE` remain exclusively under that choice, including calibrated IMU, multiview, anti-steal, coast/dead-reckoning and output-filter paths. The experimental master never selects the upstream profile.
* **Default-off boundary:** options including `CONSTELLATION_ASSOC_RADIUS_PX`, `CONSTELLATION_FAST_ICP_REFINE`, `CONSTELLATION_JUMP_IMU_COMPENSATE`, `CONSTELLATION_GAP_CLUSTER_PX`, `CONSTELLATION_GAP_IMU_SELECT`, `CONSTELLATION_RESCUE_UNCLAIMED` and `CONSTELLATION_DROPOUT_TRACE` do not pass through the master gate and remain independently opt-in.
* **Envision:** “实验性追踪优化” is immediately below **Controllers → Settings → Controller tracker**. The switch defaults on, writes explicit `0` when disabled and removes the override when re-enabled. The GTK regression checks both transitions and confirms that individual, default-off and `CONSTELLATION_TRACKER_PROFILE=pimax` values are not rewritten. The new key is managed and audited, with Simplified Chinese catalog entries.
* **Verification:** the full `0001–0028` Monado and `0001–0003` consolidated Envision chains apply to their pinned bases and match the tested files byte-for-byte. The replay-tree recovery suite passes **16 cases / 125 assertions** by default and **5/5 assertions** with the master disabled, conflicting per-option values present and the Pimax profile explicitly checked to remain active. Rust driver cargo check, Envision **35/35**, `msgfmt --check` and `git diff --check` pass. No real-headset A/B was performed for the master-switch control path.

---

## Reduced stale dead-reckon translation damping (local `monado/0029`, 2026-12-17)

* **Problem:** after vision loss the stale velocity decayed with a `0.20 s` time constant and the distance bound was `clamp(speed * tau * 0.5, 5 cm, 15 cm)`. A moving hand coasted only 5–15 cm, and hitting the bound zeroed the velocity and cleared `POSITION_TRACKED` about `0.3–0.4 s` after the last optical solve, so translation tracking after vision loss looked heavily damped and incomplete.
* **Change:** base stale damping is now `0.75 s` (`CONSTELLATION_DEAD_RECKON_DAMP_S`), the distance bound uses the full `speed * tau` scale (`CONSTELLATION_DEAD_RECKON_LIMIT_SCALE=1.0`), its ceiling is `100 cm` (`CONSTELLATION_DEAD_RECKON_MAX_CM`) with the `5 cm` floor, and `POSITION_TRACKED` grace is `5.0 s` (`CONSTELLATION_TRACKED_GRACE_S`, 5.2 s after the last optical solve). The adaptive low-speed policy is retained: below `0.1 m/s` the captured damping is `0.05 s`; both values are now overridable with `CONSTELLATION_DEAD_RECKON_SLOW_SPEED_M_S` / `_SLOW_DAMP_S`. `CONSTELLATION_DEAD_RECKON_LIMIT_SCALE=0.5` restores the former half-distance bound. The optical-fix hold remains `CONSTELLATION_MAX_DEAD_RECKON_S=0.20 s`, orientation still integrates the gyro, and the fusion state is still not written by the coasting pose.
* **Dataset tuning:** on 9 recorded sessions plus the 2026-12-15 manual capture, moving mask windows (0.5/1.0/1.5 s) were generated where the reference is multi-camera consensus and hands move 0.12–0.34 m (0.35–0.90 m/s). With the final default on the clean `0001–0029` replay binary, 0.5 s dynamic masked weighted position RMS fell `33.42→24.46 mm` (p95 `64.44→43.55 mm`, tracked `94.92→100%`); 1.0 s dynamic weighted RMS `73.84→57.47 mm`; 1.5 s dynamic weighted RMS `84.92→67.11 mm` with tracked rising from `65.82%` on the bursty manual session to `100%` (that session's position RMS worsens `30.35→62.49 mm` when the hand stops mid-loss, recorded as the tradeoff). Static 2.5 s position error is unchanged while tracked rises `66.7–67.0→100%`; 5 s static windows stay 100% tracked at 5.0 s grace (3 s grace was only `66.5–67.0%`). These 5/2.5 s static masks keep the low-speed `0.05 s` policy; lowering its threshold to `0.05 m/s` improved slow masks but regressed manual static RMS `8.43→22.71 mm`, so it was rejected. Natural 10-session replays keep accepted CSVs byte-identical on 9/10 (one accepted timestamp shifted 239.85 ms with identical poses) and change tracked only `false→true` (134 rows); normal position p95 and rotation RMS are unchanged in all 10, while a few natural dropout rows shift position and raise full-session RMS in 7/10.
* **Verification:** `0029` applies cleanly after `0001–0028`; its two changed files match the clean-chain build, and the new `Stale dead reckon keeps a moving hand tracked through a visual dropout` test brings chain recovery to **17 cases / 131 assertions**. Replay artifacts and per-scenario tables are in `追踪测试结果.md`. No full build, complete CTest, system-package replacement or real-headset A/B was performed.

---

## Expired-fallback corroboration for long-gap recovery (local `monado/0030`, 2026-12-17)

* **Failure in the 23:09 session:** the service log `2026-12-17_23-09-44.log` (18,615 lines, 2,412,421 bytes, package `p3c-extended 2026.12.03-153` including `0029`, no replay capture data) spans ~7,872 s. Counting the `Prior drift` report stream, there are 122 gaps over 2 s totalling ~637.4 s; the longest are device 1 **61.763 s** (52005.490→52067.253 s) and **45.453 s** (49963.274→50008.727 s), followed by device 1 16.910 s and device 0 16.750/16.070 s. Seven `Orientation fallback expired ... 15031 ms after its last optical anchor` warnings appear (device 0 at 46966.799, 46998.260, 47810.447 and 49179.501 s; device 1 at 49984.062, 50461.935 and 52034.872 s) and none of the `0025` IMU-gap invalidation warnings appear, so the IMU stream stayed continuous. In the 61.763 s interval the fallback expired at 52034.872 s, then `Held solve ... 20 cm / 149 deg` at 52053.141 s was followed by `Refused confirmed jump #512 ... 150 deg from its last pose with no prior to corroborate it (limit 90 deg)` at 52055.939 s; the hand only recovered once it returned to `Accepted confirmed jump ... 17 cm / 89 deg` at 52067.173 s. In the 45.453 s interval expiry at 49984.062 s was followed by confirmed-jump refusals of 158°/143°/154°/152° until the next fix at 50008.727 s.
* **Root cause:** the `0026` age bound was added so an old optical anchor could not keep *vetoing* optical re-acquisition. That bound also removed the fallback from *positive* checks: after expiry the prior-less `CONSTELLATION_JUMP_NO_PRIOR_MAX_DEG=90°` ceiling had no gyro attitude left to corroborate a confirmed >90° recovery, and the close-hands/steal exemptions lost their fallback exemption too.
* **Change:** add `SensorFusion::getOrientationFallbackForCorroboration`, sharing the implementation with `getOrientationFallback` but skipping only the optical-anchor age check while still enforcing `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS`. The bounded query remains the only veto reference; the continuous query is passed separately to `jump_confirmation_accepts` and used only for positive checks — the no-prior confirmed-jump corroboration within `JUMP_GYRO_AGREE_DEG` (still requiring independent-exposure confirmation), the jump proximity exemption, and the positive steal exemptions in `prior_gate_accepts`/rescue. The prior-lost timeout gate for a prior-less recovery is unchanged, a disagreeing expired fallback still refuses, an IMU gap still invalidates it, an accepted solve re-anchors it, and `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS=0` still disables the fallback. No new environment variable, Envision control or Lab item was added.
* **Verification:** `0030` applies cleanly after `0001–0029`; its five changed files match the compiled test tree byte-for-byte and `git diff --check` passes; its SHA-256 is `7c12ba3b0aca0a6df96916ab485faf8448475270988815373ab476e51fe9f870`. The new `Expired orientation fallback still corroborates a long-gap no-prior re-acquisition` regression adds acceptance, disagreement and proximity sections, bringing chain recovery to **18 cases / 152 assertions** (21 new assertions). The patched replay binary reproduces all 10 natural replays and all 27 mask scenarios from clean `0001–0029` byte-for-byte (both accepted and predictions CSVs; 37 scenarios). No full build, complete CTest, package replacement or real-headset A/B was performed; the 23:09 session has no capture data, so per-frame replay of the two long losses remains pending.

---

## Camera worker wakeups and stale-solve guard (local `monado/0031`, 2026-12-18)

* **Failure in the 10:38 session:** the service log `2026-12-18_10-38-50.log` (3,224 lines, 395,459 bytes, package `p3c-extended 2026.12.03-154` including `0030`, no replay capture data) spans 1,204.9 s. It contains 39 `Dropping slow sample` warnings (38 distinct timestamps; 13 in the last 80 s), four `Position drift recovery` events at 26/72/91/96 cm that all immediately follow slow-sample drops, and a 4.48 s device 0 optical gap (`88539.198→88543.755 s`) during which three slow-queue drops occur. No SLAM/runaway reset, HMD fault, or long reacquisition lockout warning appears; the four recoveries were high-quality 5–7 LED solves at 0.29–0.58 px. The service log alone cannot prove whether the 4.48 s optical outage was physical occlusion or a dropped slow-path sample.
* **Root cause:** both camera worker loops call `os_thread_helper_wait_locked()` unconditionally before checking their single-slot `std::optional<CameraSample>`. `os_thread_helper_signal_locked()` is an unlatched `pthread_cond_signal`. A sample queued while the worker is processing the previous one loses its signal; after finishing, the worker sleeps despite queued work, and only the next enqueue wakes it — after logging and replacing (`Dropping slow sample`) that queued frame. Under slow-path load the one-slot queue therefore cannot preserve a waiting sample. Separately, a slow solve completing after a newer exposure has been accepted could reach `pushPose` or `rescueAcceptBest` and overwrite `last_known_pose` with older data.
* **Change:** wait only while the worker is running and its queue is empty, then drain the queued sample (both fast and slow workers). Add `device_sample_is_stale()` and refuse samples older than the device's last accepted optical pose at the `pushPose` and `rescueAcceptBest` entry points, with a rate-limited `Refused stale solve` warning. No new environment variable, Envision option, or Lab item was added.
* **Verification:** `0031` applies cleanly after `0001–0030`; its two changed files match the compiled test tree byte-for-byte and `git diff --check` passes; its SHA-256 is `2c230bed76ae0ef80e11e0a55d9228bcdba94ca5bad02dcd0b4711f1f674e398`. The new `Camera workers drain a sample queued while they are busy` regression covers both fast and slow workers (two assertions fail against the pre-0031 loops), and `A stale solve cannot overwrite a newer accepted pose` covers stale rejection, bringing chain recovery to **20 cases / 160 assertions** (8 new assertions). CTest `constellation|clock|inertial` passes **8/8**. All 10 natural replays and all 27 mask scenarios from clean `0001–0030` stay byte-identical (37 scenarios, both accepted and predictions CSVs). No full build, system-package replacement, or real-headset A/B was performed; the 10:38 session has no capture data.

---

## Default-on raw-peak fallback and P3P cache (local `monado/0019`; former Envision Lab control retired)

* **Raw-peak fallback:** ordinary-search failures now use secondary raw IR observations by default, retaining the replay-selected threshold 75 and the existing acceptance guards. Explicit `CONSTELLATION_RAW_PEAK_FALLBACK=0` restores the previous opt-out behavior. The earlier raw-peak event comparison added 375 final accepts at threshold 75 with zero removals; real-headset coverage and jitter A/B remains pending.
* **P3P cache:** exact double-precision P3P reuse is enabled by default, with explicit `CONSTELLATION_P3P_CACHE=0` available as a fallback. On the 5,213-sample high-motion replay, unset and explicit-on runs both accepted 4,281 rows and produced byte-identical CSV with SHA-256 `bde6f3bd250e21794860a716d3473f0ba69b78f02342f792f82459394a9a404c`; both runs reported non-zero cache hits.
* **Former Lab consistency (removed):** the retired Lab switches and one-click reset defaulted to enabled while preserving explicit user `0` overrides; the Lab UI is no longer part of the Envision series. The raw-peak reset regression belonged to that removed UI.
* **Verification:** the complete Monado `0001–0019` chain and the then-current Envision `0001–0009` series applied in order to their pinned bases. Shared Pimax Rust passed 45/45 using the real native libraries, Envision passed 38/38, the service/replay targets rebuilt, and `constellation|clock` passed 7/7. Room-map capture/Relocalize/dimensions and the experimental-optimizations switch are now in the consolidated Envision `0001–0003` series, which reproduces the previous final tree and passes 35/35, as recorded in `patches/local/README.md`.

---

## Envision tracking-setting consistency (historical `envision/0001`–`0009`; retired Lab UI)

* Driver and Lab defaults now agree: temporal hypotheses `1`, few-point prior `1`, deep-search delay/min-fails `0 ms / 1`. Explicit 200/2 is saved rather than unset. The IMU calibration switch displays the profile-aware default and writes explicit 0/1. Timeout remains 1000 ms by default, with UI range 0–5000 ms and gradual-inflation wording.
* Effective environment precedence is selected profile > global preferences/Lab > inherited session. Existing managed profile overrides stay visible and deletable; adding/editing them generically is blocked. Remove a profile override before managing the value globally. Every Lab key is automatically managed/audited.
* `0008` adds a reset button to the Lab header. All 21 switches and numeric rows restore their individual defaults through the existing save callbacks, including the profile-aware IMU calibration default. This changes UI/config management only and adds no environment variable.
* `0009` makes raw-peak fallback and P3P caching default-on in both the driver and Lab. Reset restores those switches to enabled, while existing explicit `0` overrides remain effective.
* `0013` later removes the Lab menu and its UI-specific tests. The driver defaults, saved values, managed-key handling and room-map GTK regression remain.
* The final `0001–0009` series was checked and actually applied on `11a288c429d7086350f93014cb15e5f4deb523f7`. Direct `cargo test --offline` passed 38/38, including a GTK clicked-signal regression that checks restored rows and saved environment updates. Applying `0009` to the clean preceding series produced the tested `pimax_pages.rs` byte-for-byte.
* The Lab UI and its numbers above are historical. The consolidated Envision `0001–0003` series keeps effective-environment precedence, managed-key handling/auditing, Simplified Chinese coverage, room-map controls and the experimental-optimizations switch, at the same final tree.

---

## Offline controller major-scheme exhaustion (2026-12-11)

The final audit covered optical acquisition/recovery, multi-view fusion, two-hand ownership, gyro calibration/integration, AHRS/ESKF/UKF and causal filtering, three/four/five-keyframe Ceres windows, position dead reckoning, learned residuals, clock recovery and reset-output handoff. The later 2026-12-12 pass added explicit finite grids, robust-PnP and raw-IR split experiments and speed-adaptive coast; local `monado/0014` records the adopted rescue/noise/damping values and all cross-session tradeoffs. Remaining work includes real-headset A/B and genuinely new failure captures. See the [2026-12-12 full results](../追踪测试结果.md#web-numeric-20261212) and earlier [exhaustion matrix](../追踪测试结果.md#major-exhaustion-20261211). Real hardware validation remains pending.

---

## Excluded from `patches/upstream-tracking/`

* **Diagnostics & troubleshooting logs (archival pre-consolidation IDs):** `0015` (EuRoC SLAM recorder), `0016` / `0019` / `0030` / `0037` (pose/prior-gate diagnostic logging), `0044` (per-device IMU range sanity check). The old standalone `patches/monado/` paths are gone; applicable behavior is carried by the fork baseline or consolidated local series, not by those archival filenames.
* **Already upstream in Monado:** `!3099`, `!3104`, `!3117`, `!3122` (archival `0053–0063`), `!3105` / `!3113` (`0070–0075`), `!3126` / `!3129` (`0086–0091`), and `ultradev/monado` `pimax-p3c-monado-rust` (`62e4ea6d1` IMU timestamp scaling, `3d2ca59ce` controller `imu_to_device` inversion, `87bb5d9d0`/`93674e994`/`2a85f2fff` lens separation & Rift distortion, `79ca058ad`/`4ba5a4bcb` controller IMU calibration/saturation, `022d71f81`/`e73ed3630` controller battery status — clean `monado-pimax-p3c/{0001,0004,0010,0011,0015}` patches dropped).
* **Still open (see [ROADMAP.md](ROADMAP.md)):**
  * **Display / Optics:** Local dimming; lens-center separation following live IPD; in-game Quad Views verification.
