# Features & Planned Additions

Overview of **recently landed features** alongside **planned features not yet implemented**.

---

## 1. Recently Landed
- **Measured controller IMU calibration (local `monado/0009`)**:
  - Per-hand robust gyro calibration with online residual-bias estimation, measured left/right sample intervals, and Crystal Light IMU/camera offset seeding.
  - Deterministic replay supports calibrated IMU A/B, targeted visual masking, and pre-fusion prediction metrics. Fixed calibration defaults on for Pimax Extended and off for `upstream`/`stock`/`beyley`; explicit `PIMAX_CTRL_IMU_CALIBRATED=1` enables it in either profile and `0` selects raw gyro.
- **Long-occlusion optical recovery (local `monado/0010`–`0011`)**:
  - After the configured optical-fix timeout, per-frame gate sigmas grow gradually until an untrusted IMU prior can no longer veto consistent optical recovery. Confirmed recovery resets a stale fusion before handoff while retaining multi-exposure and physical safety guards.
  - Existing Envision Lab controls now match driver defaults and profile precedence. No new runtime feature or Lab item was added by the audit fixes.
- **Fusion-reset output hold (local `monado/0012`)**:
  - The controller application-output boundary caches the latest position-and-orientation-valid device relation and bridges an empty reset interval for at most 250 ms. The held relation retains valid bits only, clears tracked/velocity flags and zeroes velocity; live fusion output takes precedence.
  - The cache never feeds tracker priors or Ceres. Startup, backwards and expired queries stay invalid. Fixed internal behavior, with no environment variable or Lab item.
- **Adaptive rescue, gyro noise and coast (local `monado/0014`)**:
  - Independent rescue defaults to six final blobs. Pimax gyro noise densities are 75% of the former values, with replay constants aligned.
  - Stale intervals capture 0.05 s damping below 0.1 m/s and retain 0.20 s otherwise; `CONSTELLATION_ADAPTIVE_COAST=0` restores fixed damping. Static and dynamic replay, full-chain build and 7/7 CTest evidence is recorded in the tracking results.
- **Pinned GitLab fork baselines plus local patch series**:
  - `scripts/install.sh` clones the fork commits recorded in `sources.lock`, then applies `patches/local/monado/0001–0014` and `patches/local/envision/0001–0007` in filename order. The local patch queues were **not** replaced by the forks; both layers are required to reconstruct the tested trees.
- **Smart Smoothing Stage 1 (`XRT_SMART_SMOOTHING`)**:
  - Generic half-rate ATW reprojection pacer (`Off`, `Auto` with 6-frame engage / 45-frame disengage hysteresis, and `Always On (Half-Rate)` e.g. 45→90 Hz, 36→72 Hz, 60→120 Hz). Controls live in Envision's **Debug** tab.
  - Phase-locked `predict_display_time` stepping so intermediate ATW vsyncs never slip cadence.
- **Smart Smoothing Stage 2 — Optical-Flow Reprojection (`XRT_SMART_SMOOTHING_FLOW`) — *heavily experimental / currently buggy, off by default***:
  - Clean-room BSL-1.0 two-level (`64×64` → `256×256`) rotation-compensated Vulkan compute optical flow (`optical_flow_luma.comp`, `optical_flow_estimate.comp`, `optical_flow_smooth.comp`) + edge-aware `3×3` smoothing across all headsets and GPU vendors.
  - Known issues in current state: wavy/stretched UI (2D motion-boundary bleeding & aperture problem on thin UI strokes) and half-rate pulsing on repeated frames. Zero optical-flow cost when hitting full refresh rate; lives in Envision's **Debug** tab and toggles **live**.
  - **Future fix paths:**
    - *UI/HUD isolation & depth/motion-vector reprojection (highest impact):* Keep HUD/UI elements in separate `XrCompositionLayerQuad` / overlay layers excluded from optical-flow warping, and adopt app-supplied depth/motion vectors via `XR_KHR_composition_layer_depth`, `XR_EXT_frame_synthesis`, or `XR_FB_space_warp` (ASW 2.0–style positional timewarp).
    - *Image-only shader mitigations (for fallback 2D optical flow):* Bidirectional forward–backward consistency check (falling back to pure ATW on mismatch instead of smearing), structure-tensor eigenvalue & photometric-residual confidence gating, edge-preserving cross-bilateral or median flow filtering, tighter UV displacement clamp with a low-motion deadband, and temporal flow damping across frames.
- **Head-Tracked & Feathered 4-Camera Passthrough (`tools/xrgaze/xrpassthrough.c`)**:
  - Fixed projection space (`XR_REFERENCE_SPACE_TYPE_LOCAL` + live eye poses instead of world-pinned `VIEW` space) so passthrough follows 360° head rotation cleanly.
  - Upgraded stitching from single-camera cuts to 2-camera feathered border blending with per-camera exposure-matched tone curves.
- **Room Map Enabled by Default (`scripts/install.sh`, `roommap/`)**:
  - `Anchor`, `FrameTap`, and Envision's room-map hook run automatically out of the box (`PIMAX_ROOMMAP=1`), exporting `calibration.json` atomically to `$XDG_RUNTIME_DIR/pimax-p3c/` and building `p3c-roommap` during `install.sh`.
- **Envision UI Reorganization & Tooltips**:
  - Added dedicated **Environment** sidebar page (Passthrough, Double-tap, Room Map, Inside-out tracking, Lighthouse faceplate).
  - Unified On/Off dropdowns into switches, collapsed expert optical overrides, and added plain-English hover tooltips across settings.
- **Hidden-Area Mask (`XR_KHR_visibility_mask`)**:
  - Serves per-headset `render.hidden_area` triangles (`triangles` and reduced-FOV `triangles-custom-fov`) via `get_visibility_mask` so OpenXR / xrizer games skip shading corners cut off by the lenses (`PIMAX_HIDDEN_AREA=0` to disable).
- **Optical Tuning & Custom Display Profiles**:
  - Added `PIMAX_DISPLAY_CONFIG` (load custom JSON profiles), `PIMAX_DISTORTION_ZOOM` (`0.85–1.15`), `PIMAX_CA_SCALE` (`0.0–2.0`), and `PIMAX_SUBPIXEL_OFFSETS` (`rx,ry,gx,gy,bx,by` pixel shifts), exposed under Envision's **Headset → Advanced → Optical tuning**.
- **Compositor Post-Processing & Per-Axis FOV**:
  - Added clean-room contrast-adaptive luma sharpening (`XRT_COMPOSITOR_SHARPNESS`), midpoint contrast (`XRT_COMPOSITOR_CONTRAST`), saturation (`XRT_COMPOSITOR_SATURATION`), and linear RGB white-balance gains (`XRT_COMPOSITOR_COLOR_R`/`_G`/`_B`) inside `distortion.comp`, with live reload via `$XDG_RUNTIME_DIR/pimax-p3c/settings.json` (all headsets).
  - Added independent horizontal and vertical FOV overrides (`PIMAX_FOV_H_PERCENT`, `PIMAX_FOV_V_PERCENT`) in `views.rs`, exposed alongside live Colour & sharpness sliders in Envision.
- **Eye-Tracker Initialization Safety**:
  - Removed extra raw Vision bring-up commands from eye-tracker activation (`extras.rs`), sending only `CmdEyeTrackEnable`.
- **Live Setup Guide (`setup/README.md`) & Reworked `README.md`**.

---

## 2. Not Yet Implemented (Planned)
Features we intend to build next that do not exist yet:

- **Dynamic Foveated Rendering for Non-Quad-View Games**:
  - Vulkan layer using `VK_KHR_fragment_shading_rate` (VRS) steered by 120 Hz Tobii gaze, bringing OpenXR-Toolkit-style foveated rendering performance gains to standard stereo OpenXR and xrizer/OpenVR titles.
- **Additional Validation & Polish**:
  - Test hidden-area mask (`XR_KHR_visibility_mask`) & `PIMAX_FOV_PERCENT` in-headset.
  - Run real-headset A/B for fixed gyro calibration, `0010`/`0011` recovery, the `0012` reset-output hold and `0014` rescue/noise/adaptive coast, including p95/jitter, static and moving occlusion, fast swings, close hands, fusion handoff, application visibility and host-stall recovery. The shared `src/monado` checkout still needs its missing `0006` drift resolved by the code owner; the complete patch chain is not missing it.
  - Add a capture that has not participated in any model/policy selection: `session-20261208-142921` remains useful holdout evidence but has already influenced multiple accept/reject decisions.
  - VRChat OSC gaze streaming (`xrosc`) live testing.
  - Crystal Light hardware validation (`34a4:0016` shares `pimax_p3c`).
  - Analog trigger curve verification and SteamVR Monado plugin polish (`scripts/steamvr-monado.sh`).
