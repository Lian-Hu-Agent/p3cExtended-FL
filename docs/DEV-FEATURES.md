# Features & Planned Additions

Overview of **recently landed features** alongside **planned features not yet implemented**.

---

## 1. Recently Landed
- **Reduced stale dead-reckon damping (local `monado/0029`)**:
  - Moving hands keep translating through a visual dropout: the base coast damping is now `0.75 s` (from `0.20 s`), the stale distance bound uses the full `speed * tau` scale (from `0.5`) with a `100 cm` ceiling (from `15 cm`), and `POSITION_TRACKED` grace grows from `1.5 s` to `5.0 s`. The adaptive low-speed policy remains `0.05 s` below `0.1 m/s`, now overridable with `CONSTELLATION_DEAD_RECKON_SLOW_SPEED_M_S` / `_SLOW_DAMP_S`; `CONSTELLATION_DEAD_RECKON_LIMIT_SCALE=0.5` restores the former half-distance bound.
  - Adds a stale dead-reckon tracking regression (chain recovery **17 cases / 131 assertions**); replay results and dataset tradeoffs are recorded in `追踪测试结果.md`.
- **Independent default-on experimental optimization master switch (local `monado/0028`, `envision/0003`)**:
  - `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS=0` disables independent default-on temporal hypotheses, few-point matching, independent rescue, orientation fallback, raw-peak recovery, P3P caching, prior-lost timeout and reset-pose hold. The master wins over legacy per-option `1` values; when enabled, individual options retain their existing overrides.
  - Options already managed by `CONSTELLATION_TRACKER_PROFILE` remain exclusively under that Pimax Extended/upstream choice, including calibrated IMU, multiview, anti-steal, coast/dead-reckoning and output-filter paths. Disabling the experimental master does not select the upstream profile.
  - Default-off experiments such as `CONSTELLATION_ASSOC_RADIUS_PX`, `CONSTELLATION_FAST_ICP_REFINE`, `CONSTELLATION_JUMP_IMU_COMPENSATE`, `CONSTELLATION_GAP_CLUSTER_PX` and `CONSTELLATION_DROPOUT_TRACE` are independent and can still be enabled with their own environment variables.
  - Envision adds “实验性追踪优化” immediately below **Controllers → Settings → Controller tracker**. It defaults on, writes `0` when disabled and removes the override when re-enabled without rewriting individual, default-off or tracker-profile values. The final `0001–0003` Envision chain passes **35/35**; Monado recovery passes **16 cases / 125 assertions**, and the disabled-master/profile-separation case **5/5 assertions**; Rust driver cargo check passes.
- **Envision series consolidation (local `envision/0001`–`0003`)**:
  - Fold the retired Lab menu's add/remove patches out of the series: `0001` keeps effective-environment handling, managed experimental-key registration/audit and the application-wide Simplified Chinese catalog without the Lab UI; `0002` carries the configured floor/room-center Capture paths, Relocalize and explicit play-area dimensions; `0003` adds the experimental tracking optimizations toggle.
  - The final `0001–0003` series passes 35/35 tests and reproduces the previous final tree; the former `0001–0014` numbering is historical.
- **Controller output jump guard (local `monado/0027`)**:
  - While continuously tracked, a high-quality solve whose orientation agrees with a plausible fused prior but whose translation is more than twice the prior-gate maximum (90 cm at the default `CONSTELLATION_PRIOR_GATE_MAX_CM=45`) no longer bypasses jump confirmation through the orientation-verified in-gate recovery. It must first agree with another exposure; re-acquisition after a real gap and a prior that has already flown beyond twice arm's reach retain their immediate recovery paths. This addresses the 2026-12-17 10:28 log's 111 cm / 6 deg in-gate position recovery.
  - The One-Euro output filter no longer snaps immediately when a raw pose step exceeds 20 cm or 1 rad. It holds the last stable pose and only seeds the far pose after the same pose persists for 20 ms (5 cm / 0.15 rad agreement), so inconsistent far solves cannot teleport the rendered controller. Adds one C++ regression (chain recovery **15 cases / 120 assertions**) and updates the Rust pose filter to **5 passing tests**; 9 of 14 deterministic replays stay byte-identical, with small deltas in the other 5. No new environment variable or Lab item.
- **Anchored orientation-fallback expiry (local `monado/0026`)**:
  - The `SensorFusion` orientation fallback is now also discarded when its last accepted optical anchor is older than `CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS` (default 15000 ms; `0` disables the bound). Continuous IMU samples keep propagating its timestamp but no longer keep an ancient optical anchor authoritative; an accepted optical solve refreshes the anchor immediately.
  - Targets the 2026-12-16 12:56 session (package 137) where device 0 lost tracking for 112.25 s while IMU samples kept arriving, the fused prior was absent, and the fallback still vetoed candidates with the 60° limit without any 0025 IMU-gap warning. Adds a continuous-sample anchor-expiry regression (chain recovery **14 cases / 114 assertions**). All 14 deterministic replays stay byte-identical to `0025` at the adopted 15 s default; shorter exploratory bounds changed existing replays and added an IMU-inconsistent acceptance. Real-headset A/B and a matching capture remain pending.
- **Stale-fallback re-acquisition priority (local `monado/0025`)**:
  - The `SensorFusion` orientation fallback is now discarded when the next IMU sample or the query is more than `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS` (default 250 ms; `0` disables the bound) beyond its stamped time. It no longer stretches the first sample's gyro over an unmeasured hole or keeps extrapolating an arbitrarily old attitude for 25 ms. Confirmed jumps inside the 6 cm other-controller exclusion radius now receive the same `REACQUIRE_AGREE_DEG` fallback/trusted-prior exemption as `solve_steals_other_device`'s re-acquisition checks.
  - Targets the 2026-12-16 09:01 session (up to 59.1 s device 0 / 81.6 s device 1 losses and repeated nearby jump/re-acquisition refusals) and 09:32 session (27.1 s device 0 loss); both have only service logs. Adds IMU-gap invalidation and corroborated/disagreeing confirmed-jump proximity regressions (chain recovery **13 cases / 111 assertions**). Against `0024`, 13 of 14 deterministic replays stay byte-identical; only `live-ab-20261209-101406-off` changes with a small device 0 tradeoff (65→64 ticks, total ≥200 ms gap 17.509→17.989 s). Real-headset A/B remains pending.
- **Long-loss re-acquisition rescue and untrusted confirmed flips (local `monado/0024`)**:
  - Untrusted fused priors now also use the `0022` orientation fallback as the `JUMP_GYRO_AGREE_DEG` confirmed-jump residual reference, so repeated ≤90° fallback-disagreeing re-anchors cannot poison `last_known_pose`; timeout-inflated legacy recovery and the prior-less timeout gate remain unchanged. The prior-independent rescue search/accept path now consumes the fallback when the fused prior is missing or `ignore_imu` is set, and fast, rescue and escape anti-steal checks allow a nearby recovery when the fallback corroborates its orientation.
  - Targets the 2026-12-15 16:46 session log (device 0 lost ~89 s and device 1 ~85 s; all 10 accepted confirmed jumps logged `IMU residual -1`, and device 1's stuck rescue was followed by device 0 proximity refusals). Adds fallback corroboration, rescue fallback and strict near-controller regressions (chain recovery **11 cases / 102 assertions**). Against `0023`, 3 of 14 deterministic replays stay byte-identical and 11 change; real-headset A/B and a matching capture remain pending. No new environment variable or Lab item.
- **Uncertain and untrusted prior flip guard (local `monado/0023`)**:
  - When a fused prior exists but is either timeout-inflated (rotation sigma above `CONSTELLATION_JUMP_IMU_MAX_SIGMA_DEG`) or untrusted (fusion reset/escape or rejection-streak stand-down) while still reporting a confident sigma, `jump_confirmation_accepts` now uses the `0022` orientation fallback as the 90° all-solve flip guard instead of disabling the gyro veto, without the redundant always-true inner condition left by the former split. This covers both the 2026-12-15 13:53 timeout-inflated log (108–173° confirmed flips, 14 s/28 s/70 s lockouts) and the 15:38 untrusted-confident log (178° flip at sigma 7° / `IMU residual -1` immediately after a prior-lost reset, followed by a 45.6 s left-controller lockout). Legacy ≤90° timeout recovery, prior-less timeout behavior and the stricter confirmed-jump residual trust rules remain unchanged; no new environment variable or Lab item was added.
  - Adds regressions for timeout-inflated and untrusted confident priors rejecting fallback-disagreeing 120° flips and accepting a fallback-consistent 80° turn (chain recovery 9 cases / 93 assertions). The timeout-inflated path stays byte-identical to `0022`; the untrusted-confident guard changes 12 of 14 deterministic replay outputs by removing fallback-disagreeing accepted flips, with documented gaps/coverage tradeoffs; real-headset A/B remains pending.
- **Orientation fallback across fusion resets (local `monado/0022`)**:
  - `SensorFusion` now preserves an orientation-only IMU attitude across reset, re-anchored on accepted optical poses and propagated through the raw IMU ring. After a prior-less gap of at least `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS`, the tracker uses that attitude as the gyro veto reference and lets confirmed gyro-matching jumps beyond the 90° no-prior ceiling through; brief resets keep the old path. `CONSTELLATION_ORIENTATION_FALLBACK=0` disables the fallback. `0025` bounds its age across IMU gaps with `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS`.
  - Targets the 2026-12-15 manual dogfight capture's 43.8 s final left-controller loss (refused confirmed jumps of 93–178° while no fused prior existed). Adds orientation-fallback unit/integration regressions and chain replay A/B evidence; fixed internal recovery default, not added to Envision Lab.
- **Calibrated SLAM dead-reckoning prediction (local `monado/0021`)**
  - The high-rate prediction path now applies the driver IMU static calibration (`transform * raw + offset`) only to the copies in its gyro/accel FIFOs; the SLAM backend still receives raw samples and applies its own calibration.
  - The Pimax Basalt JSON now negates additive calibration offsets into Basalt's subtractive bias parameter, so prediction and visual VIO no longer disagree at every camera update. C++ calibration-helper and Rust JSON regressions pass. A 2026-12-17 package-148 real-headset capture verified the corrected generated bias signs and 919/919 valid poses; same-data replay over 251 stationary visual intervals reduced median orientation/position corrections by 75.75%/37.49% respectively.
- **Default-on raw-peak fallback and P3P cache (local `monado/0019`; former Envision Lab control retired)**:
  - Secondary raw IR peaks now supplement ordinary-search failures by default at threshold 75; explicit `CONSTELLATION_RAW_PEAK_FALLBACK=0` disables the fallback.
  - Exact P3P result reuse is enabled by default, with explicit `CONSTELLATION_P3P_CACHE=0` fallback. Unset and explicit-on replay produce byte-identical accepted output; the former Lab controls were retired with the rest of the Lab UI.
- **Measured controller IMU calibration (local `monado/0009`)**:
  - Per-hand robust gyro calibration with online residual-bias estimation, measured left/right sample intervals, and Crystal Light IMU/camera offset seeding.
  - Deterministic replay supports calibrated IMU A/B, targeted visual masking, and pre-fusion prediction metrics. Fixed calibration defaults on for Pimax Extended and off for `upstream`/`stock`/`beyley`; explicit `PIMAX_CTRL_IMU_CALIBRATED=1` enables it in either profile and `0` selects raw gyro.
- **Long-occlusion optical recovery (local `monado/0010`–`0011`)**:
  - After the configured optical-fix timeout, per-frame gate sigmas grow gradually until an untrusted IMU prior can no longer veto consistent optical recovery. Confirmed recovery resets a stale fusion before handoff while retaining multi-exposure and physical safety guards.
  - The former Envision Lab controls matched driver defaults and profile precedence before the Lab UI was retired. No new runtime feature was added by the audit fixes.
- **Fusion-reset output hold (local `monado/0012`)**:
  - The controller application-output boundary caches the latest position-and-orientation-valid device relation and bridges an empty reset interval for at most 250 ms. The held relation retains valid bits only, clears tracked/velocity flags and zeroes velocity; live fusion output takes precedence.
  - The cache never feeds tracker priors or Ceres. Startup, backwards and expired queries stay invalid. Fixed internal behavior, with no environment variable or Lab item.
- **Adaptive rescue, gyro noise and coast (local `monado/0014`)**:
  - Independent rescue defaults to six final blobs. Pimax-profile gyro noise densities are 75% of the former values, with replay constants aligned; the upstream profile keeps upstream's densities.
  - Stale intervals capture 0.05 s damping below 0.1 m/s; otherwise they use the configured base damping (currently 0.75 s after `0029`; `0014` originally set 0.20 s). `CONSTELLATION_ADAPTIVE_COAST=0` restores fixed damping. Static and dynamic replay, full-chain build and 7/7 CTest evidence is recorded in the tracking results.
- **Cross-scene numeric tuning (local `monado/0015`–`0017`)**:
  - Multiview seed/joint/sparse defaults are 9 px/6 px/4 blobs, prior-gate base thresholds are 40°/40 cm, and gap-lock ambiguity is 5 percentage points. Each patch has independent clean review, full-chain CTest 7/7 and unset-default byte-identical replay against its evaluated candidate.
  - A further six-axis coast search completed 729 cells and 189 seven-scene candidate replays. No candidate passed every dynamic, health and static-position gate, so the `0014` coast defaults remain unchanged.
- **Controller status-session recovery (local `monado/0018`)**:
  - Transient HID read errors no longer terminate the HMD/controller status threads. Retry waits 10 ms, logs at a bounded rate and reports recovery when reads succeed.
  - Controller buttons, stick, trigger and battery state are published even when IMU timestamp conversion is unavailable. Clean full-chain Rust 49/49 and shared-tree Rust 45/45 pass; fixed internal behavior, with no environment variable or Lab item.
- **Pinned GitLab fork baselines plus local patch series**:
  - `scripts/install.sh` checks out the fork commits recorded in `sources.lock`, then applies `patches/local/basalt/0001`, `patches/local/monado/0001–0029`, and `patches/local/envision/0001–0003` in filename order on managed `local-patches` branches. The local patch queues were **not** replaced by the forks; both layers are required to reconstruct the tested trees.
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
  - **Environment → Room & Tracking** uses the upstream **Floor & room center** **Capture** (`setup capture --apply`) with configured path overrides and optional width/depth inputs (Envision `0002`), plus a local **Relocalize** (`live-apply --apply`) action with progress/result feedback; automatic inference remains the default and explicit width/depth provide a safe fallback (Envision `0002`).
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
  - Run real-headset A/B for fixed gyro calibration, `0010`/`0011` recovery, the `0012` reset-output hold, `0014`–`0017` tracking values, `0018` status recovery and `0019` default raw-peak/P3P behavior, including p95/jitter, static and moving occlusion, fast swings, close hands, fusion handoff, application visibility, CPU/latency and host-stall recovery. The shared `src/monado` checkout still needs its missing `0006` drift resolved by the code owner; the complete patch chain is not missing it.
  - Add a capture that has not participated in any model/policy selection: `session-20261208-142921` remains useful holdout evidence but has already influenced multiple accept/reject decisions.
  - VRChat OSC gaze streaming (`xrosc`) live testing.
  - Crystal Light hardware validation (`34a4:0016` shares `pimax_p3c`).
  - Analog trigger curve verification and SteamVR Monado plugin polish (`scripts/steamvr-monado.sh`).
