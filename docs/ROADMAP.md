# Roadmap

Open work, roughly in priority order. Status of every feature: [FEATURES.md](FEATURES.md).

## 1. Tracking
- **Verify `patch` optical flow + C4 multi-camera seeding on long play sessions** (`monado/0093`, `basalt/0004`).
- **Controllers held close together with identical orientation:** "nearest device first" blob priority still breaks most ties; full fit-quality arbitration can be added if needed.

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
