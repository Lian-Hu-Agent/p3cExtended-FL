# Features: list and to-dos

Goal: the useful headset features in our own stack (Envision + the pimax_p3c Monado driver), without depending
on proprietary software. RGB/LED colour features are out of scope.
Sources: our driver, the `pimax-protocol` crate (rev `72c13fa23d50aa5b28e06a0b1122a82bdc79e7e3`, see `sources.lock`), our own USB measurements
on the headset, public user documentation (IPD).

Status: **done** = works and verified in the headset; **built** = code exists, not tested on hardware;
**todo** = not started. Effort S/M/L.

> **Patch-number note:** references such as `monado/0067`, `envision/0032`, or a bare
> historical patch number are archival pre-consolidation IDs, not current
> `patches/local/` filenames. Entries explicitly marked local `monado/0001`–`0032`,
> local `envision/0001`–`0003`, or `basalt/0001` use the current series. See the
> [current local patch index](../patches/local/README.md).

## Envision UI (branch `pimax` of `src/envision`, patches in `patches/local/envision/`)
**Redesigned 2026-11-23:** sidebar app. Pages: Home (Start/Stop, status, summary tiles, warnings), Headset (device
info + self-test, display, IPD, tracking, advanced), Eye Tracking (status, Recalibrate / Gaze / Foveation test,
settings, foveation detail), Controllers (status, dead zone, tracking), Devices & Apps, Logs; Settings opens the
preferences dialog.
**Updated 2026-11-24:** Headset → Display gets the FOV level; Headset → Advanced (lens centre distance, view cant,
lighthouse faceplate, capture headset view); Eye Tracking → Foveation detail (sharp area size and resolution,
periphery resolution); Home gets a Rendering tile (foveated or standard, FOV level from the driver's status file).
Not yet seen on screen: the Home tiles only show with the headset plugged in. Settings are
edited on the pages and saved immediately; a banner offers "Restart" when the XR service is running. Narrow windows
collapse to one pane. Verified: builds without warnings, Home screenshot; other pages verified per component.
Audited 2026-11-24 (shell, Pimax pages, eye page) and fixed; see patches 0011 (Envision) and 0023 (Monado).
To do: try every page and the restart banner with a running session.
Run it with `envision-pimax` (installed to `~/.local/opt/envision-pimax`; a distribution Envision is untouched).
Envision's system profile starts `/usr/bin/monado-service`: after a driver build, refresh `/usr` with
`scripts/install.sh --system` (copies the `~/.local` build).
Pimax pages store global env vars in `~/.config/envision/envision.json` for the next service start.
Envision patch `0001` does not carry the retired Lab menu; its managed experimental keys, precedence handling and start-up auditing remain. Patch `0003` adds **Controllers → Settings → Controller tracker → Experimental tracking optimizations** (“实验性追踪优化”). It defaults on and controls independent default-on experiments through `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS`. Options already managed by Pimax Extended remain under **Controller tracker**, and default-off experiments remain independent environment-variable options.
A selected custom profile can override them, and its values override the inherited session; see
[Configuration Reference](CONFIGURATION.md) for precedence and managed-profile behavior.

| Item | Status |
|---|---|
| Pimax settings on the Headset, Eye Tracking and Controllers pages (moved out of the Preferences dialog, Envision patch 0007) | built |
| Eye Tracking page: Recalibrate / Gaze Test / Foveation Test buttons | built |
| Recalibrate saves `PIMAX_EYE_CALIB` and offers "Restart" | built |
| Pimax pages shown only when a Pimax (USB 34a4) is plugged in; headset info from the driver's status file | built, verified with a screenshot |
| Advanced page env-var list refreshes when shown | built |
| Live options without a restart: lens IPD, render IPD offset, eye calibration and flip, stick dead zone, brightness, display upscaling, volume keys. Envision writes the changed ones to `$XDG_RUNTIME_DIR/pimax-p3c/settings.json`; the driver re-reads it (files older than the service process are ignored) and reports `live_settings` in its status file, and only then does Envision skip the Restart banner | **done** (clickable Home tiles + detail pages synced, Envision 0032–0034) |
| Pimax pages refresh when Preferences closes; edits are saved 0.5 s after the last change | built |
| Environment → Room & Tracking: upstream Floor & room center Capture with configured paths and optional explicit play-area dimensions, plus local Relocalize with progress/result | built (local Envision `0002`; command/GTK regressions) |
| Controllers → Settings → Controller tracker → Experimental tracking optimizations (“实验性追踪优化”) | built (local Envision `0003`, Monado `0028`): one default-on switch for independent default-on experiments; Pimax Extended-managed options stay under Controller tracker, default-off experiments remain independent, GTK and profile-separation regressions pass |
| Render resolution slider (1.00× = native, 0.30×–1.50×, shows the share of native pixels) | built (patch 0015) |
| Audio: switch sound output and microphone on Start (headset automatic or any device), restore on Stop; via `pactl` (PulseAudio or PipeWire); waits up to 20 s for the headset's audio to appear. Note: the headset's true sound options (`Pimax Crystal Super DMAS Speakers` / mic) only appear and play once the XR service is running and the headset is awake | built & tested (patches 0017, 0018, `config/51-pimax-crystal-audio.conf`) |
| Per-second controller diagnostics in the log | debug level only: `PIMAX_LOG=debug` (patch 0030) |

## Display
| Feature | How | Status |
|---|---|---|
| Refresh rate 72 / 90 / 120 Hz | `PIMAX_REFRESH_HZ` → vision cmd 0x1A SetRate + direct-mode Vulkan refresh matching (`monado/0067`) | **done (72 & 90 Hz tested on Crystal Super)**. Only rates listed in the headset display's EDID are sent (EDID checksums verified); anything else falls back to the model default or a listed rate (patches 0029, 0031). The driver stores the EDID per headset (`~/.config/monado/pimax_p3c/display/`) and Monado's direct-mode picker (`comp_window_direct.c`, patch 0067) matches the requested nominal refresh rate instead of always choosing 90 Hz. Envision greys out unlisted rates. |
| Render resolution | `XRT_COMPOSITOR_SCALE_PERCENTAGE` (Monado) | done (variable existed) |
| Brightness 1–100 | command 0x2A, live setting `PIMAX_BRIGHTNESS`, Envision spin row | **done** (patches 0032/0033, envision 0019) |
| Display upscaling | command 0x5A to the display unit, live setting `PIMAX_UPSCALE` (bring-up leaves it off) | showed no visible effect on a Crystal Super in testing: the driver ignores the setting on that series (monado patch 0034) and Envision greys it out while one is connected, re-checked live (USB product 0040, envision patches 0021–0022) |
| Headset volume keys → system volume | `pactl` on a worker thread, 5 % steps, repeat while held, never above 100 %; `PIMAX_VOLUME_KEYS=0` turns it off | built; **todo: test** |
| Local dimming (mini-LED models) | Vision KV `ld_level` (`0x26`, `opt = 0x05`, `0–100%`), live setting `PIMAX_LOCAL_DIMMING`, Envision Headset spin row (`monado/0102`, `envision/0036`) | **done** (hardware local dimming active in panel firmware + live `ld_level` `0–100%` write/readback verified on Crystal Super) |
| FOV levels (smaller field of view for less GPU load) | `PIMAX_FOV_PERCENT` 50–100: the driver narrows the view tangents; the compositor scales the recommended render size by the same tangent ratio (same sharpness, fewer pixels) and keeps its own scratch images at full size; the cropped edge is black. `PIMAX_HIDDEN_AREA` also serves standard and reduced-FOV `XR_KHR_visibility_mask` triangles. Envision: Headset → Display → Field of view | built (archival patch 0021 plus later hidden-area support), **untested in the headset** |
| Panel on/off command | `04 29 00 01` | todo S (only if panels fail to wake) |
| Smart Smoothing / Brainwarp | runtime reprojection | Stage 1 half-rate ATW and experimental Stage 2 optical flow are implemented but off by default; see [DEV-FEATURES.md](DEV-FEATURES.md) for current limitations |

## IPD
The Crystal Super moves its lenses with motors (58–72 mm); the headset reports the current lens IPD (HMD status,
byte 45, /100 mm), and our views already use it, so the rendered eye distance follows the lenses.
Why it matters: lens IPD wrong → blur, a small sweet spot, eye strain; render IPD wrong → world scale and depth off.

| Feature | How | Status |
|---|---|---|
| Set IPD (move lens motors) | `PIMAX_IPD_MM` 58–72 → cmd `0x5C`, opt `0x05` (Vision), `[0x01, u16 LE mm*100]` at bring-up and live (`monado/0068`, `envision/0028`) | **done**: moves the motorized lenses live from Envision's **IPD & Eye Tracking** page and updates the live readout |
| Render IPD offset | `PIMAX_IPD_OFFSET_MM` −5…5, render only | built |
| Don't fail before the first status report | 63 mm fallback | built |
| Lens-centre separation follows the lenses | distortion uses a fixed 68.81 mm (tuned at one lens position) | todo M: measure fusion at 2 IPDs, then use `ipd_mm − ipd_at_tuning` |
| Auto IPD from the eye tracker | Tobii stream 1285 eye origins (mm) → mean distance → 0x5C; Envision one-click Auto-IPD writes `PIMAX_AUTO_IPD_AT` | **built**: Monado samples eye origins and adjusts the lenses; validate the result against a ruler measurement |

## Eye tracking / foveation
| Feature | Status |
|---|---|
| Eye tracking on/off (`PIMAX_EYE_TRACKING`) | **done on Tobii VR4** (Crystal Super QLED/Ultrawide, `~0.3–0.4°` calibrated); **works with limitations on Tobii XR5** (Dream Air series & Crystal Super Micro-OLED — 120 Hz 2D pupil tracking with live lens IPD, vergence-compensated single-eye fallback, spike rejection, 12-term quadratic calibration, and built-in `0.20 / 0.006` filter defaults, `~1.4–1.5°` calibrated; usable for foveation/DFR, though still slightly more jittery than VR4 because XR5's Windows runtime uploads a proprietary signed per-model camera/LED geometry blob at boot) |
| Calibration: in-headset dots (`xrcalib`), fit (`fit_calib.py`), driver correction (`PIMAX_EYE_CALIB`) | done, 0.44° mean error |
| Calibration from Envision (`pimax-et-calibrate`) | built; a recalibration is combined with the active correction (the driver reports it in the status file), Stop ends `xrcalib` too, and a run cut short is not saved (`xrcalib` exits 3/4) |
| Gaze test app (`pimax-gaze` = `xrcalib --live`) | done |
| Quad views / gaze-steered foveation (`PIMAX_FOVEATION`) | **working**: verified in Pavlov VR with `XR_VARJO_quad_views` + `XR_VARJO_foveated_rendering` (`monado/0100` places `PRIMARY_QUAD_VARJO` first in `xrEnumerateViewConfigurations` when requested) |
| Foveation detail (`monado/0021`, `0101`, `envision/0035`): `XRT_FOVEATION_INSET_DEG` (sharp area size, default `25°`), `XRT_FOVEATION_INSET_DENSITY_PERCENT` (sharp area resolution, `100` = native density), `XRT_FOVEATION_CONTEXT_PERCENT` (periphery resolution, default `40%`). Read by the service (driver/compositor), so they apply to every quad-views app started while the service runs. Envision: IPD & Eye Tracking → Foveation detail | **working**: verified with `25° / 40%` defaults across all headsets; check rendered view sizes with `xrsizes` |
| Foveated rendering in games (OpenXR-Toolkit-style for Linux / per-game) | todo L |
| VRChat OSC gaze output (`xrosc`, `/tracking/eye/CenterPitchYaw`) | built; OSC verified with a local listener; real gaze + VRChat untested |

## Controllers
| Feature | Status |
|---|---|
| Tracking + buttons | buttons done; tracking partly (see Tracking below); **todo: confirm the trigger value** |
| Haptics | done (driver) |
| Joystick dead zone | `PIMAX_STICK_DEADZONE` + Envision row; 5 unit tests pass; not tried in the headset |
| Controller connected state in Envision | done (status file) |
| Controller battery | **done** (`monado/0083`, HID byte 46 → `status.json` + OpenXR `get_battery_status`, live battery % on Home tile) |
| Per-hand controller IMU calibration | **built; offline/replay verified** (current local `monado/0009`): robust multi-camera gyro bias + affine matrix, measured per-hand sample intervals and Crystal Light time-offset seed; profile-aware default and raw-gyro fallback through `PIMAX_CTRL_IMU_CALIBRATED`. Current implementation regressions are Python 19/19 and Envision 35/35 for the final `0001–0003` series; live headset A/B is still required |
| Default-on raw-peak fallback and P3P cache | **built; replay and regression verified** (current local `monado/0019`): ordinary-search failures use secondary raw IR peaks at threshold 75 by default, and exact P3P result reuse is enabled by default. Explicit `CONSTELLATION_RAW_PEAK_FALLBACK=0` and `CONSTELLATION_P3P_CACHE=0` disable either option; the `monado/0028` experimental master gates default-on behavior. Unset and explicit-on P3P replay both accept 4,281 rows with byte-identical CSV; shared Rust 45/45, Envision 35/35 for the final `0001–0003` series and CTest 7/7 pass |
| Long-occlusion confirmed optical recovery | **built; offline regression verified** (current local `monado/0010`–`0011`): gradual per-frame gate-sigma inflation, untrusted-prior veto stand-down, and pre-handoff fusion reset. Full-chain CTest 7/7; real recovery latency, fusion output and safety A/B remain pending |
| Fusion-reset controller output hold | **built; state-machine and full-chain regression verified** (current local `monado/0012`): last valid device pose is held for at most 250 ms only when reset output is empty, with tracked/velocity flags cleared and velocities zeroed. Clean full-chain Rust 47/47; real application visibility and handoff feel remain pending |
| Independent-rescue minimum matched blobs | **built; replay and full-chain regression verified** (current local `monado/0013`–`0014`): the default is now 6, with explicit `CONSTELLATION_RESCUE_MIN_FINAL_BLOBS=5` or `4` selecting earlier defaults. The 5→6 comparison reduced long-session right-hand total >=200 ms gap time by 2.398546 s to 61.962493 s, added 65 final ticks and kept IMU candidates at 2; raw-peak right-hand coverage and IMU candidates were unchanged, while left-hand gap time increased by 0.039976 s. High-motion coverage was unchanged. Full-chain `constellation\|clock` 7/7; real rescue and p95/jitter A/B remains pending |
| Adaptive low-speed coast and gyro process noise | **built; replay and full-chain regression verified** (current local `monado/0014`, `0029`): Pimax gyro noise densities are 75% of their previous values. Stale intervals below 0.1 m/s capture 0.05 s damping; moving intervals use the configured base damping (now 0.75 s after `0029`; originally 0.20 s), with `CONSTELLATION_ADAPTIVE_COAST=0` fallback. Static occlusion improves and tested dynamic windows retain their improved tracking; see the tracking results for the dataset tradeoffs. Real-headset validation remains pending |
| Reduced stale dead-reckon damping | **built; replay and regression verified** (current local `monado/0029`): moving-hand coast damping is 0.75 s (from 0.20 s), the stale distance bound uses full `speed * tau` (scale 1.0, ceiling 100 cm) instead of half-distance and 15 cm, and `POSITION_TRACKED` grace is 5.0 s (from 1.5 s). `_SLOW_SPEED_M_S`, `_SLOW_DAMP_S` and `_LIMIT_SCALE` expose the adaptive/law knobs; chain recovery passes **17 cases / 131 assertions** and replay evidence is in `追踪测试结果.md`. Real-headset validation remains pending |
| Multiview coverage tuning | **built; independent clean review and full-chain regression verified** (current local `monado/0015`): seed/joint RMS defaults are 9/6 px and sparse candidates 4 blobs. Cross-scene accepted coverage and ticks increase without adding IMU candidates; small rotation RMS/p95 tradeoffs and the 243-cell evidence are in the tracking results |
| Prior-gate base thresholds | **built; independent clean review and full-chain regression verified** (current local `monado/0016`): base gate defaults are 40°/40 cm, with covariance-scaled 50°/45 cm bounds unchanged. Joint replay improves accepted coverage and gap time without adding IMU candidates; small quality costs and the 243-cell evidence are in the tracking results |
| Gap-lock ambiguity tolerance | **built; independent clean review and full-chain regression verified** (current local `monado/0017`): default ambiguity tolerance is 5 percentage points. The 729-cell search improves coverage and gaps without adding IMU candidates; rotation and jump-candidate tradeoffs are recorded, while higher-coverage alternatives with IMU regressions were rejected |
| Coast exhaustive retuning | **historical 2026-12-12 scan**: after 729 cells and 189 seven-scene candidate replays no candidate passed every dynamic, health and static-position gate, so the values were retained at that time (start/base damp 0.20/0.20 s, bounds 5–15 cm, slow threshold 0.1 m/s, slow damping 0.05 s). Current `monado/0029` lowers the moving-hand damping/ceiling and extends tracked grace based on later moving-loss mask replay; see `追踪测试结果.md` |
| Controller status-stream recovery | **built; status-session and full-chain regression verified** (current local `monado/0018`): transient HID read errors retry after 10 ms instead of permanently ending input/IMU delivery, and controller input still publishes when the IMU clock is unavailable. Shared Rust 45/45, clean full-chain Rust 49/49 and CTest 7/7 pass; close-to-headset hardware A/B remains pending |
| Optical flow corrupting shared IMU samples | **fixed; regression and shared-library build verified** (local `basalt/0001`): patch/multiscale frontends now calibrate and interpolate private copies, preserving VIO timestamps and measurements. Prevents stale-time preintegration aborts and duplicate sensor bias correction. The 2026-12-14 runaway/SIGABRT case is diagnosed; a new on-headset session remains the acceptance check |
| HMD prediction jitter between SLAM updates | **fixed; regression, build and real-headset data verified** (current local `monado/0021`): dead-reckoning FIFOs now apply the driver IMU calibration while the SLAM backend keeps raw samples, and the Pimax Basalt JSON converts additive offsets to Basalt's subtractive bias parameter. Shared Rust 47/47 and CTest `constellation\|clock\|inertial` 8/8 pass. A 2026-12-17 package-148 capture returned 919/919 valid head poses; controlled replay of the same real IMU/vision data over 251 stationary intervals reduced the median orientation correction by 75.75% (0.046185→0.011199°) and position correction by 37.49% (0.314474→0.196567 mm) |
| Long prior-less controller re-acquisition | **built; regression and replay A/B verified** (current local `monado/0022`): `SensorFusion` keeps an orientation-only IMU fallback across fusion resets, anchored to accepted optical poses. Once the prior-less gap reaches `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS`, the tracker uses it to reject uncorroborated jumps and to allow gyro-matching confirmed jumps beyond the 90° no-prior ceiling. This targets the 2026-12-15 dogfight capture's 43.8 s final left-controller lockout. Explicit `CONSTELLATION_ORIENTATION_FALLBACK=0` restores the old path; real-headset A/B remains pending |
| Uncertain and untrusted prior flip guard | **built; regression and replay A/B verified** (current local `monado/0023`): when a fused prior exists but is timeout-inflated (rotation sigma above `CONSTELLATION_JUMP_IMU_MAX_SIGMA_DEG`) or untrusted (reset/escape or rejection-streak stand-down) even with a confident sigma, the `0022` orientation fallback supplies an all-solve flip guard with a 90° hard ceiling (`CONSTELLATION_JUMP_NO_PRIOR_MAX_DEG`) instead of disabling the gyro veto. This blocks the 13:53 log's 108–173° timeout-inflated flips and the 15:38 log's 178° / sigma 7° / `IMU residual -1` flip immediately after a prior-lost reset (45.6 s left-controller lockout). Legacy ≤90° timeout recovery, prior-less timeout behavior and confirmed-jump residual trust rules stay unchanged; the timeout path is replay-identical to `0022`, while 12 of 14 deterministic replay outputs change by rejecting existing fallback-disagreeing accepted flips. Chain recovery is 9 cases / 93 assertions; real-headset A/B remains pending |
| Long-loss re-acquisition rescue and untrusted confirmed flips | **built; regression and replay A/B verified** (current local `monado/0024`): untrusted fused priors also require confirmed jumps to agree with the `0022` orientation fallback within `CONSTELLATION_JUMP_GYRO_AGREE_DEG` (timeout-inflated legacy recovery unchanged), and the prior-independent rescue search/accept path now uses the fallback when the fused prior is missing or the rescue is stuck. Fast, rescue and escape re-acquisitions near the other controller may proceed when the fallback corroborates their orientation. Targets the 2026-12-15 16:46 session's device 0 ~89 s / device 1 ~85 s losses and `IMU residual -1` accepted flips. Chain recovery **11 cases / 102 assertions**; 3 of 14 deterministic replays are byte-identical to `0023` and 11 change with documented gap tradeoffs. Real-headset A/B and a matching capture remain pending |
| Stale-fallback and nearby-jump re-acquisition priority | **built; regression and replay A/B verified** (current local `monado/0025`): the `0022` orientation fallback is discarded when an IMU silence or query gap exceeds `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS` (default 250 ms; `0` disables) instead of stretching a gyro sample across the hole, and confirmed jumps near the tracked other controller now use the same fallback/trusted-prior exemption as `solve_steals_other_device`. Targets the 2026-12-16 09:01/09:32 sessions' long idle recovery losses. Chain recovery **13 cases / 111 assertions**; 13 of 14 deterministic replays stay byte-identical to `0024`, with only `live-ab-20261209-101406-off` showing a small device 0 gap tradeoff. Real-headset A/B remains pending |
| Anchored orientation-fallback expiry | **built; regression and replay-isolation verified** (current local `monado/0026`): the `0022` orientation fallback is discarded when its last accepted optical anchor is older than `CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS` (default 15 s; `0` disables), even though continuous IMU samples keep its timestamp fresh. Targets the 2026-12-16 12:56 session's 112.25 s device 0 loss with no fused prior; the `0025` IMU-gap warning never fired. Chain recovery **14 cases / 114 assertions**; all 14 deterministic replays stay byte-identical to `0025` at the adopted 15 s default (5 s and 10 s were rejected for adding an IMU-inconsistent acceptance). Real-headset A/B and a matching capture remain pending |
| Controller visible-jump guard | **built; tracker regression, output-filter tests and replay A/B verified** (current local `monado/0027`): a continuously tracked orientation-verified translation recovery beyond twice the prior-gate maximum (90 cm at defaults) from a plausible prior now waits for independent-exposure jump confirmation; the 2026-12-17 10:28 log showed 111 cm / 6 deg in-gate recoveries. At the output boundary, raw pose steps over 20 cm or 1 rad hold the last stable pose until the same far pose persists for 20 ms instead of immediately reseeding the One-Euro filter, so inconsistent far solves cannot teleport the controller. Chain recovery **15 cases / 120 assertions**, Rust pose-filter tests **5/5**, cargo check passes; 9 of 14 deterministic replays stay byte-identical and 5 change slightly. Re-acquisition and already-flown-prior recovery remain immediate; real-headset A/B is pending |
| Expired-fallback corroboration after long gaps | **built; regression and replay-isolation verified** (current local `monado/0030`): the 0026 optical-anchor age bound still removes the fallback's veto after 15 s, but a corroboration query keeps the continuous IMU attitude available for positive evidence only. A confirmed prior-less jump beyond 90° is accepted when the expired fallback agrees, and close-hands/steal exemptions can use it; a disagreeing expired fallback still refuses, IMU gaps still invalidate it, and the prior-lost timeout gate is unchanged. Targets the 2026-12-17 23:09 log's 61.763 s and 45.453 s device 1 losses where the bound expired before the first post-loss solves. Chain recovery **18 cases / 152 assertions**; all 10 natural replays and 27 mask scenarios stay byte-identical to `0029`. Real-headset A/B remains pending |
| Camera worker wakeups and stale-solve guard | **built; regression, CTest and replay-isolation verified** (current local `monado/0031`): the fast and slow camera workers wait only while their single-slot queue is empty and the worker is running, so a sample queued while processing is drained instead of sleeping until the next enqueue logs and replaces it; solves older than the device's last accepted optical pose are refused before `pushPose` and `rescueAcceptBest` can overwrite tracker state. Motivated by the 2026-12-18 10:38 log's 39 `Dropping slow sample` warnings, four slow-queue-adjacent 26–96 cm position drift recoveries, and a 4.48 s device 0 optical outage. Chain recovery **20 cases / 160 assertions**, CTest `constellation|clock|inertial` **8/8**; all 10 natural replays and 27 mask scenarios stay byte-identical to `0030`. Real-headset A/B remains pending |
| Confirmed-reanchor fusion reseed and far-reacquisition guard | **built; regression, CTest and replay A/B verified** (current local `monado/0032`): a confirmed jump accepted while the fused prior is untrusted, or after a prior-less re-acquisition more than `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` past the last optical fix, now resets fusion before the accepted exposure is handed off; the previous timeout-inflated reset and short-startup accepts stay unchanged. A far prior-less re-acquisition of a device that already had a pose now keeps the beyond-arm's-reach head confirmation instead of using the start-up seed exemption. Motivated by the 2026-12-18 12:18 capture: 12 cm / 85° and 31 cm / 124° confirmed jumps with `IMU residual -1` were followed by surviving-prior 76° holds, and a 2.3 m solve was accepted without confirmation after a 21.3 s gap. Chain recovery **22 cases / 171 assertions**, CTest `constellation|clock|inertial` **8/8**; 21 of 37 deterministic replays stay byte-identical to `0031`, the other 16 are variants of 132734/142102/142921 with device 1 accepted ≥200 ms gap time falling by up to 16.99 s and a 0.36 s device 0 tradeoff on 142102. The motivating session's offline replay is byte-identical; the 21.3 s gap itself is a controller-visibility limitation. Real-headset A/B remains pending |

## Tracking (2026-12-02)
| Item | Status |
|---|---|
| HMD IMU per-sample timestamp ×1000 (µs → ns) | **done** (`monado/0016`, hardcoded `1000` in `0096`) |
| Stale/corrupted HMD reports poisoning the shared clock | **fixed** (patch 0017): the first HMD reports after start-up are up to 6 s old (USB buffer) and seeded the skew tracker that times IMU, cameras and controllers. Now flushed for 300 ms and gated on device-vs-host clock consistency; future IMU samples dropped. Explains the head runaways on about half the starts, controller depth jumps and a Basalt abort (IMU sample 380 s in the future). Confirm over more starts |
| Head SLAM runs away in a dark room | expected: not enough visual features |
| Controller dead reckoning without limit (ran away by km after leaving the cameras' view) | fixed (patch 0014 + local damped coast): position integration stops after `CONSTELLATION_MAX_DEAD_RECKON_S` (current default 0.2 s), orientation keeps following the gyro; local `0014` selects damping once per stale interval from initial speed |
| Controller depth errors per camera | ruled out with `CONSTELLATION_POSE_LOG`: all 4 cameras agree with the prior (ratio 1.00) |
| Controller orientation jumping while held still | not seen after the clock fix (2° spread over 8 s) |
| Controllers merge when held close together | **fixed** (`monado/0053`–`0063`, `0066`): merged upstream Monado constellation MRs (`!3099`, `!3104`, `!3117`, `!3122`), added `in_gate_steals_other_device` and `restore_rejected_blobs()` on rejected solves, and tightened 2D orientation checks |
| Left controller lost on fast shakes | **fixed** (`monado/0066`): raised fast-shake thresholds (`CONSTELLATION_FAST_SHAKE_M_S=12`, `CONSTELLATION_FAST_SHAKE_RAD_S=18`); verified on fast swings |
| Grip/aim orientation offset | **done**: separate grip (+34° + lever) and aim (−48.4°) offsets (`PIMAX_AIM_OFFSET_L/R` still override). |
| Basalt abort on a repeated camera frame | **fixed** (patch 0026): a frame 16 ns older than the previous one aborted the service; such frames are now dropped before SLAM and logged |
| Head SLAM runs away mid-session / visual dropout | **fixed** (`basalt/0001`–`0004`, `monado/0064`–`0065`, `0081`): side cameras keep keypoints (`0001`), near-depth triangulation lowered to 12.5 cm (`0002`), pairwise epipolar matrices & stationary non-cam0 stereo fixed (`0003`), IMU bias/velocity divergence guard (`0004`), 4 TBB threads (`monado/0064`), `SLAM_RUNAWAY_WATCHDOG=1` (`0065`), visual AE capped at `8000 µs` / gain `110` (`0081`). |
| Beam jumps to the other controller / overlapping rings | **fixed** (archival `monado/0028`, `0047`–`0051`, `0066`, `0076`–`0080`): prior gate (currently `40° / 40 cm` after local `0016`, covariance-scaled up to `50° / 45 cm`) + gravity-aligned tilt gate + 3D/2D anti-merge + startup fast escape + blob-label restoration + closer-device arbitration. The archival tilt default was `20°`; the current consolidated default is `30°` |
| Controllers drift / rubberband / fast occlusion recovery | **fixed** (archival `monado/0035`–`0038`, `0076`, `0082`, `0085`–`0093`): inverted `imu_to_device`, `imu_extrinsics_known` locked in Ceres (`f64` precision + shortest-arc quaternion manifold), Pimax ±4000 dps / ±32 g noise model, fixed IR `40 µs` / gain `62`, deep-search recovery, and C4 same-exposure cross-camera stereo 2-LED seeding. Archival `0085` used `200 ms / 2 fails`; current consolidated local `0005` defaults to `0 ms / 1 fail`, matching the driver defaults formerly exposed in Envision Lab |
| Controller teleports across the room after a bad solve | **fixed** (`monado/0108`): a re-acquisition farther than `25 cm / 25°` from the last pose now needs a second agreeing exposure (5 cm / 5°), a solve beyond arm's reach (130 cm from the head) needs three, and the driver holds a >15 m/s step for up to two frames and clamps the rest to 10 m/s |
| Controller stopped dead when the LEDs left the cameras | **improved** (`monado/0109` + local `0001`/`0014`/`0029`): past `CONSTELLATION_MAX_DEAD_RECKON_S` the position coasts with speed-selected damping (0.05 s below 0.1 m/s, otherwise 0.75 s) and a speed-adaptive 5–100 cm full-distance bound (`CONSTELLATION_ADAPTIVE_COAST`, `CONSTELLATION_DEAD_RECKON_DAMP_S`, `_MIN_CM`, `_MAX_CM`, `_LIMIT_SCALE`) |
| Controller snaps to the origin as soon as it is occluded | **improved** (`monado/0110` + local `0029`): `POSITION_TRACKED` now lasts `CONSTELLATION_TRACKED_GRACE_S` (5.0 s) past the hold (5.2 s after the last optical fix) instead of 0.5 s, and is dropped early when the damped coast hits its bound; apps that fall back to identity on "untracked" keep drawing the controller where it was |
| Controller orientation stuck for a whole session | **done (resolved)**: never reproduced after IMU clock/transform fixes; `0043–0044` range & stall watchers remain active as runtime guards. |
| Crystal Super / Dream Air / Dream Air SE speakers | **fixed (config)**: on Crystal Super (`34a4:0040`), Dream Air (`34a4:0044`), and Dream Air SE (`34a4:0042`), speakers live on ALSA device 1 (`hw:X,1`, while device 0 is capture-only), so PipeWire's default profile hides the output until unlocked with `pro-audio`; on Crystal / Crystal Light, `3654:5678` can get a motherboard UCM profile. `config/51-pimax-crystal-audio.conf` (installed to `~/.config/wireplumber/wireplumber.conf.d/`) selects `pro-audio` for `0x0040`, `0x0044`, and `0x0042` and sets `api.alsa.use-ucm = false` on `3654:5678`. Manual unlock: `pactl list cards short` → `pactl set-card-profile <card-id> pro-audio` (or Sound Settings / `pavucontrol` → Configuration → **Pro Audio**). Audio endpoints only appear while the XR service is running and the headset is awake |

### Diagnostics
- `xrsizes`: prints the recommended stereo and quad view sizes and the quad view angles (needs the service running).
- `PIMAX_CTRL_LOG=1` (service env): logs the controller's raw input bytes 40..56 whenever they change, plus every haptic request with its amplitude and duration. Use it to tell a left/right firmware layout difference from a dead trigger-touch sensor, and to see whether an app sends one long haptic or many short ones.
- Envision → **Logs & Debugging** → Capture headset view sets `XRT_MIRROR_DUMP` to `~/.cache/pimax-linux/view`. It turns off the compositor's fast path and does a blocking readback, so use it for checks, not for play.
- `XRT_MIRROR_DUMP=<dir>`: the user's left-eye view as JPGs, about 5 per second (patch 0020; costs compositor time).
- `CONSTELLATION_POSE_LOG=<file>`: one CSV line per optical controller solve (patch 0019).
- The 1 s `controllers` log line includes the mean raw controller accelerometer.

### Record and replay a session (no headset needed for the replay)
```sh
# record: everything SLAM receives, plus the generated Basalt config
SLAM_EUROC_RECORD=/path/rec PIMAX_BASALT_SAVE=/path/cfg scripts/run-vr.sh 600
# replay (the folder gets a timestamp suffix); keep stdin open, slambatch quits on EOF
sleep 900 | VIT_SYSTEM_LIBRARY_PATH=<prefix>/lib64/libbasalt.so SLAM_CAM_COUNT=4 \
  monado-cli slambatch /path/rec_<timestamp> /path/cfg/basalt.toml /path/out
# trajectory: /path/out/tracking.csv
```
`xrctrl` with `XRCTRL_CSV=file` logs head and both controllers (validity, position, orientation) every frame.
Recordings contain camera images of the room: keep them local.

## Device info / maintenance
| Feature | How | Status |
|---|---|---|
| Firmware version, serial, self-test | CmdSoftVer (HMD), SN, DeviceCheck → log + `$XDG_RUNTIME_DIR/pimax-p3c/status.json` → Envision | done (tested on firmware 00 01 1D 01, all subsystems ok); no hw-version command in the crate |
| GPU work mode (AMD) | `PIMAX_GPU=amd` + Envision row | built, untested on AMD (NVIDIA default path verified) |
| Firmware update (DFU) | vendor tools | out of scope (risky) |
| Restart headset | command 0x28, live setting `PIMAX_RESTART_AT` (live file only, once per session), Envision button | **done** |

## How to test the untested items
**Start here:** `scripts/pimax-headset-test` (headset on, controllers on, follow the voice; ~45 s). Runs `xrsizes`, then captures one hold with both controllers pointed straight ahead and measures the controller aim frame (`tools/xrgaze/ctrl_frame.py`, prints the measured device→aim quaternion and how far it is from the raw frame and from the current default). Results stay local in `~/.cache/pimax-linux/headset-test/`.

0. Headset plugged in: start the service with defaults and run `xrsizes`; restart the service with `PIMAX_FOV_PERCENT=80 XRT_FOVEATION_CONTEXT_PERCENT=50` (service env, e.g. in Envision) and run `xrsizes` again. Then `xrfovea` with view capture on: inset size and FOV crop in the images (capture takes the compositor's slow path).
1. Start `envision-pimax`: Pimax pages visible, settings saved.
2. Recalibrate from the Eye Tracking page → new value saved → Restart Session → gaze test.
3. Foveation test (`xrfovea`): the green fine-checker inset follows the gaze.
4. Controller trigger value.
