# Roadmap

Open work, roughly in priority order. Status of every feature: [FEATURES.md](FEATURES.md).

## 1. Tracking
- **Controller offline scheme and finite-grid audit:** the 2026-12-12 pass rechecked upstream proposals and completed explicit temporal, fusion-noise, bias-anchor, coast, raw-IR split and robust-PnP grids. Local `monado/0014` adopts rescue 6, 75% gyro noise densities and speed-selected coast damping; fixed strong damping and the other candidates were rejected. See the [full measurements and negative controls](../追踪测试结果.md#web-numeric-20261212).
- **Real-headset controller A/B:** verify rescue 5/6, the revised gyro noise, adaptive coast in static and moving occlusions, calibrated p95/jitter, fast swings, long-occlusion recovery and subsequent fusion, `0012` application visibility, close hands, and host-stall/USB catch-up. Offline replay does not replace these checks.
- **Verify `patch` optical flow + C4 multi-camera seeding on long play sessions** (`monado/0093`, `basalt/0004`).
- **Controllers held close together with identical orientation:** "nearest device first" blob priority still breaks most ties. A guarded 1/2 px cross-model tie-rejection experiment was rejected: ungated hits were all 50 px visibility penalties, while quality-gated replay had zero ties and byte-identical acceptance. The current nine captures contain no sustained target sequence (only one isolated exposure), so collect a continuous raw-IR + dual-IMU repro before evaluating joint blob-swap arbitration again.

## 2. Eye tracking and foveation
How it works: the eye tracker is a separate USB device (Tobii EyeChip, `2104:0220`). It only appears on
USB after the driver sends a HID bring-up sequence to the headset's display sub-device. The chip then speaks
a framed request/response protocol over USB bulk; the driver subscribes to a gaze stream (combined gaze) and
a per-eye stream (eye origin, per-eye gaze, pupil size, validity) at ~120 Hz. Raw gaze needs a per-user
calibration (`PIMAX_EYE_CALIB`, see FEATURES).

Open:
- Test foveated rendering / Quad Views in more games (`XR_VARJO_foveated_rendering`, verified in Pavlov VR).
- Foveated rendering in games that do not use quad views (per-game or layer approach).
- Auto IPD from the measured eye origins (validate against a ruler first).
- VRChat OSC gaze output (`xrosc`): test with real gaze and VRChat.
- SteamVR eye tracking path: binding works (`/user/head/eyetracking`), data not yet verified while worn.

## 3. Display and headset
- Validate hidden-area mask (`XR_KHR_visibility_mask`, `monado/0115`) and reduced `PIMAX_FOV_PERCENT` profiles in the headset.
- Verify controller trigger analog curve.
- **Smart Smoothing Stage 2 (`XRT_SMART_SMOOTHING_FLOW`, currently heavily experimental / off by default):** Fix wavy/stretched UI and half-rate pulsing via UI `XrCompositionLayerQuad`/overlay exclusion and depth/motion-vector reprojection (`XR_KHR_composition_layer_depth`, `XR_EXT_frame_synthesis`, `XR_FB_space_warp`), plus shader-side forward–backward consistency checking with ATW fallback, structure-tensor/residual confidence gating, edge-preserving filtering, tighter UV clamp + low-motion deadband, and temporal flow damping.

## 4. Release
- Settle the licence questions in [LICENSING.md](LICENSING.md); send driver fixes upstream.
- Test the installer on a clean machine and on non-Fedora distributions.
