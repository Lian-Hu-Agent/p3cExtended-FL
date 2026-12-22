# Local patches

`main` carries the downstream fixes directly (single-branch model): it is upstream
`DByte308/p3cExtended` plus these patch files. Syncing upstream is a normal merge
into `main`, and `patches/local/` must survive it. Do **not** adopt upstream's
tree with `git read-tree --reset upstream/main` — it deletes this directory.

The packaging PKGBUILD applies these on top of the pinned fork checkouts, in name
order, and aborts if one does not apply:

- `patches/local/monado/*.patch` applies to the Monado fork checkout.
- `patches/local/envision/*.patch` applies to the Envision fork checkout the same way.
- `patches/local/basalt/*.patch` applies to Basalt commit `8876831ff7fd76ada3cf0b167e722899f5943444`.

## Basalt fixes

| Patch | Contents |
|---|---|
| `0001-optical-flow-preserve-shared-imu-samples.patch` | Patch and multiscale optical-flow frontends calibrate and interpolate private IMU copies instead of modifying samples also queued for VIO. Prevents duplicate calibration and stale camera timestamps from corrupting preintegration; includes three optical-flow regressions. |

## Consolidated Monado series

The former 57-file Monado series is consolidated into eight patches, followed by
subsequent numbered fixes, applied in filename order on top of Monado commit
`61fda93d0408b34dc9f756e9c280c582858d9ba8`:

| Patch | Contents |
|---|---|
| `0001-constellation-core-recovery.patch` | Constellation tracking, jump/escape guards, blob ownership, rescue and recovery, dead reckoning, diagnostics, profiling and P3P caching. |
| `0002-pimax-p3c-capture-and-runtime.patch` | Pimax P3C haptics and calibrated grip, visual/IR capture and runtime diagnostics, and head-anchor publication. The head ring and even-sequence frame tap keep upstream's pinned implementation; the local additions are the IR frame tap, path overrides, frame-tap write-failure disabling, and non-finite controller grip/aim/lever rejection. |
| `0003-clock-reset-holdoff.patch` | Current-timeline clock conversion during skew-reset holdoff, with regression tests. |
| `0004-constellation-tests-and-replay.patch` | Constellation recovery tests and the deterministic offline replay executable. |
| `0005-constellation-fast-motion-recovery.patch` | Enables the replay-validated fast-motion combination by default: immediate deep search, bounded temporal retries, covariance-gated few-point matches and guarded rescue after slow-search failure. Three recorded A/B comparisons reduce gap count/time without adding IMU-inconsistent rotation. |
| `0006-hmd-clock-stall-recovery.patch` | Recover HMD tracking after host stalls without accumulating clock offset; includes clock-gate and camera-timestamp regression tests. |
| `0007-constellation-multiview-recovery.patch` | After a cross-camera seed is refused, jointly optimize both same-exposure views using their native LED correspondences. Supports guarded single-ray recovery without replacing the complete pose history; includes synthetic multi-view tests and raw-IR blobwatch replay. |
| `0008-constellation-sparse-multiview.patch` | Cache unaccepted 2–3 LED views separately and jointly recover 2+2/2+3 same-exposure candidates when neither camera has an accepted full pose. Extends multi-view recovery without changing the accepted-pose cache or normal single-camera path. |
| `0009-constellation-calibrated-controller-imu.patch` | Robust per-hand gyro calibration, measured sample intervals, Crystal Light IMU time-offset seed, and deterministic replay prediction/masking instrumentation. Fixed calibration defaults on for Pimax Extended and off when `upstream`/`stock`/`beyley` is selected; explicit `PIMAX_CTRL_IMU_CALIBRATED=1` enables it in either profile and `0` selects raw gyro. Measured sample intervals do not revert with the profile. |
| `0010-constellation-prior-lost-timeout.patch` | In `Camera::processSampleFast`, inflate only the per-frame gate sigmas after the optical-fix gap exceeds the configured timeout (`+30°/s`, `+50cm/s`). The IMU vetoes stand down only after rotation sigma exceeds the 10° confidence bound; Ceres covariance is unchanged and timeout does not immediately discard the prior. |
| `0011-constellation-untrusted-prior-confirmed-recovery.patch` | Apply the same prior-confidence/reset condition to both gyro vetoes, allowing consistent optical recovery after large IMU divergence while retaining all non-IMU safety checks. When acceptance relies on timeout inflation, request fusion reset before handoff so a late divergence reset cannot erase the confirmed exposure; the next exposure completes the fresh fusion handoff. |
| `0012-pimax-controller-reset-pose-hold.patch` | Cache the latest position-and-orientation-valid controller relation at the application-output boundary. When a fusion reset temporarily produces no relation, hold the last device pose for at most 250 ms with only position/orientation valid bits, zero velocities and no tracked/velocity-valid flags. Live fusion output takes precedence; startup, backwards and expired queries remain invalid. Includes two Rust state-machine regressions. |
| `0013-constellation-rescue-min-final-blobs.patch` | Raise the independent-rescue post-association minimum from four to five matched blobs. Ordinary optical paths retain their thresholds. Full-chain replay reduced the long-session right-hand total >=200 ms gap time by 5.516665 s and IMU-inconsistent candidates from 8 to 2, with unchanged validation gap counts/times and IMU candidate counts. Explicit `CONSTELLATION_RESCUE_MIN_FINAL_BLOBS=4` restores the former default. |
| `0014-constellation-adaptive-tracking-tuning.patch` | Raise independent rescue to six final blobs, scale the Pimax profile's gyro noise densities by 0.75 in production/replay (the upstream profile keeps its own values), and capture speed-adaptive coast damping once per stale interval: 0.05 s below 0.1 m/s, otherwise the configured 0.20 s default. `CONSTELLATION_ADAPTIVE_COAST=0` restores fixed damping. Static and dynamic occlusion replay plus the full-chain build/tests are recorded in `追踪测试结果.md`. |
| `0015-constellation-multiview-coverage-tuning.patch` | Widen multiview coverage defaults: seed reprojection 6→9 px, joint reprojection 3→6 px, sparse candidate limit 3→4 blobs. Cross-scene replay adds accepted poses and ticks without increasing IMU candidates; small rotation-quality tradeoffs and full 243-cell evidence are recorded in `追踪测试结果.md`. |
| `0016-constellation-prior-gate-tuning.patch` | Raise the base prior gate from 25°/25 cm to 40°/40 cm while keeping covariance-scaled bounds unchanged. Joint 0015 replay improves coverage and gap time without adding IMU candidates; small position/rotation costs and the 243-cell search are recorded in `追踪测试结果.md`. |
| `0017-constellation-gap-ambiguity-tuning.patch` | Raise gap-lock ambiguity tolerance from 2 to 5 percentage points. The 729-cell search and three-scene validation improve accepted coverage and gaps without increasing IMU candidates; rotation and jump-candidate tradeoffs are recorded in `追踪测试结果.md`. |
| `0018-pimax-controller-status-recovery.patch` | Keep HMD/controller status sessions alive across transient HID read errors with bounded-rate retry logging, and publish controller buttons, stick, trigger and battery state even when the IMU clock is unavailable. Adds end-to-end status-session recovery and input-without-clock regressions. |
| `0019-constellation-enable-validated-recovery-and-cache-by-default.patch` | Enable raw-peak fallback (threshold 75) and exact P3P result caching by default, with explicit environment `0` fallbacks. Unset and explicit-on P3P replay accept 4,281 rows with byte-identical output; the shared Rust default regression, service/replay build and CTest 7/7 pass. |
| `0020-constellation-rescue-thread-safety-and-reset-handoff.patch` | Serialize the per-camera rescue rate-limit window and legacy last-sample marker with a mutex: fast and slow processing run concurrently under a shared `device_lock`. Apply the timeout-inflated jump fusion reset on the rescue-competitor acceptance path too, after its validation, instead of returning before `pushPose`'s reset block. |
| `0021-slam-calibrate-dead-reckoning-and-basalt-bias.patch` | Apply the driver's static IMU calibration (`transform * raw + offset`) only to the samples pushed into the SLAM dead-reckoning prediction FIFOs; raw samples still reach the SLAM backend. Negate the Pimax Basalt JSON bias parameters because `t_inertial_calibration.offset` is additive while Basalt's `calib_*_bias` parameter is subtracted. Adds a C++ calibration-helper regression and a Rust calibration-JSON regression. |
| `0022-constellation-imu-orientation-fallback.patch` | Keep an orientation-only IMU fallback in `SensorFusion` across fusion resets, anchored to accepted optical poses and propagated through the raw IMU ring. After a prior-less gap of at least `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS`, use it as the gyro veto reference and to corroborate confirmed jumps beyond the 90° no-prior ceiling; explicit `CONSTELLATION_ORIENTATION_FALLBACK=0` restores the old path. Adds reset-persistence/integration and corroborated/uncorroborated no-prior re-acquisition regressions. |
| `0023-constellation-guard-uncertain-and-untrusted-prior-flips.patch` | When a fused prior exists but is either timeout-inflated (rotation sigma above `CONSTELLATION_JUMP_IMU_MAX_SIGMA_DEG`) or untrusted (reset/escape or rejection-streak stand-down) while still reporting a confident sigma, keep the orientation-only fallback armed as an all-solve flip guard with a 90° (`CONSTELLATION_JUMP_NO_PRIOR_MAX_DEG`) ceiling instead of disabling the gyro veto. This merges the former `0023` and `0024` and drops their redundant always-true inner condition. Legacy ≤90° timeout recovery, the prior-less timeout gate and untrusted/escaped-prior settlement paths remain unchanged. Adds regressions for timeout-inflated and untrusted confident priors rejecting a fallback-disagreeing 120° turn and accepting a fallback-consistent 80° turn; chain recovery passes 9 cases / 93 assertions and the untrusted-confident fix changes 12 of 14 deterministic replays. |
| `0024-constellation-use-gyro-fallback-for-reacquisition.patch` | Use the orientation-only fallback as the confirmed-jump residual reference for an untrusted fused prior too (timeout-inflated legacy recovery stays unchanged), and feed the fallback into the prior-independent rescue search when the fused prior is missing or the rescue is stuck. Fast, rescue and escape re-acquisitions near the other controller may proceed when the fallback corroborates their orientation. Adds regressions for untrusted confirmed flips the fallback disagrees with, preserved timeout-inflated recovery, fallback-gated rescue without a fused prior, and a fallback-corroborated strict rescue next to another tracked controller. |
| `0025-constellation-prioritize-reacquisition-over-stale-fallback.patch` | Discard the `0022` orientation-only fallback when the next IMU sample or the query is more than `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS` (default 250 ms; `0` disables) beyond its stamped time, so a controller that slept or an IMU stream that stalled cannot keep vetoing recovery with an unmeasured attitude. Give confirmed jumps inside the 6 cm other-controller exclusion radius the same `REACQUIRE_AGREE_DEG` fallback/trusted-prior exemption already used by `solve_steals_other_device`. Adds IMU-gap invalidation and corroborated/disagreeing confirmed-jump proximity regressions. |
| `0026-constellation-bound-orientation-fallback-age.patch` | Bound the `0022` orientation fallback by the age of its last accepted optical anchor (`CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS`, default 15 s; `0` disables). Continuous IMU samples still propagate the attitude but no longer keep an older optical anchor authoritative, so a long idle or occluded controller cannot veto optical re-acquisition forever. Adds a continuous-sample anchor-expiry regression; chain recovery passes 14 cases / 114 assertions and all 14 deterministic replays match `0025` byte-for-byte at the adopted 15 s default. |
| `0027-controller-guard-unconfirmed-pose-jumps.patch` | Guard visible controller flights in two layers. While continuously tracked, an orientation-verified translation recovery more than twice the prior-gate maximum (90 cm at defaults) from a plausible fused prior must now pass the normal independent-exposure jump confirmation instead of bypassing it; re-acquisition after a real gap and a prior that has already flown beyond twice arm's reach keep their immediate position recovery. At the output boundary, raw pose steps over 20 cm or 1 rad no longer reseed the One-Euro filter immediately: the last stable pose is held until the same far pose persists for 20 ms, so inconsistent single-frame optical outliers cannot teleport the controller. Adds C++ regression coverage and updates the Rust pose-filter tests. |
| `0028-constellation-experimental-optimizations-master-switch.patch` | Add `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS` (default `1`) to control independent default-on temporal hypotheses, few-point matching, independent rescue, orientation fallback, raw-peak recovery, P3P caching, prior-lost timeout and reset-pose hold, overriding legacy per-option `1` values. Options already managed by `CONSTELLATION_TRACKER_PROFILE` remain exclusively under that Pimax Extended/upstream choice; disabling the master does not select upstream. Default-off experiments keep independent environment controls. Adds default-on, explicitly disabled and profile-separation recovery coverage. |
| `0029-constellation-reduce-dead-reckon-damping.patch` | Reduce stale translation damping for vision loss: base coast time constant `0.20 -> 0.75 s`, full-distance coast bound scale `0.5 -> 1.0` (ceiling `15 -> 100 cm`), and `POSITION_TRACKED` grace `1.5 -> 5.0 s`, keeping the low-speed adaptive damping (`0.05 s` below `0.1 m/s`). Exposes slow-speed/damping and limit-scale environment overrides. Adds a stale dead-reckon tracking regression; replay evidence is recorded in `追踪测试结果.md`. |
| `0030-constellation-keep-expired-fallback-for-corroboration.patch` | Keep the continuous orientation-only fallback usable as positive evidence after its optical anchor exceeds `CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS`: the bounded query still stops vetoing, while a corroboration query may accept a confirmed >90° prior-less re-acquisition or exempt a close-hands recovery from the other-controller and steal guards when the gyro agrees. A disagreeing expired fallback still refuses, IMU gaps still invalidate it, and an accepted solve re-anchors it. Targets the 2026-12-17 23:09 log's 61.8 s / 45.5 s device 1 losses after the 15 s bound expired; adds a regression for acceptance, disagreement and proximity after expiry. |
| `0031-constellation-wake-camera-workers-and-reject-stale-solves.patch` | Wait in the camera fast/slow workers only while the queue is empty and the worker is running, so a sample queued during processing is drained instead of sleeping until the next enqueue logs and replaces it (the condition-variable signal is unlatched). Reject solves older than the device's last accepted optical pose at the `pushPose` and `rescueAcceptBest` entry points so a slow backlog cannot roll `last_known_pose` backward or feed stale observations into fusion. Targets the 2026-12-18 10:38 log's 39 `Dropping slow sample` warnings and four slow-queue-adjacent position drift recoveries; adds worker-wakeup and stale-solve regressions. |
| `0032-constellation-reseed-fusion-and-confirm-far-reacquire.patch` | Request a pre-finalize fusion reset when a confirmed jump was accepted after an untrusted prior, or after a prior-less re-acquisition more than `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` past the last optical fix, while preserving the old timeout-inflated reset and short-startup behavior. Require the beyond-arm's-reach head confirmation for far prior-less re-acquisitions of a device that already had a pose (`!self_last`, not merely a missing fused prior). Targets the 2026-12-18 12:18 capture's 85°/124° confirmed jumps followed by surviving-prior holds and its 2.3 m post-gap solve; adds two regressions. |
| `0033-constellation-close-reacquisition-and-output-jump-gaps.patch` | Apply the existing 90 cm independent-exposure position guard to distant orientation-verified re-acquisitions too, without losing the catastrophic (>2 m) fusion reset after confirmation. Prevent a fresh jump hold from being bypassed by same-exposure rescue while preserving established stuck recovery. Serialize final optical commits and reject stale poses again at commit. Preserve the output filter's last stable pose over invalid flags, confirm large steps after >250 ms query gaps, and expire stale pending output jumps. Adds re-acquisition/rescue/reset/commit and long-gap/invalid/stale-output regressions. |
| `0034-pimax-controller-diagnose-output-validity.patch` | Add transition-only diagnostics at the application-output boundary: hand, query timestamp, tracker/live/no-relation source, raw/final relation flag masks, and 250 ms cache state/age. Log explicit fusion resets with latest IMU/solve timestamps and queue size. Repeated unchanged queries do not log. Tracking acceptance, pose filtering, output relations and device lifetime are unchanged; a real-headset reproduction is still required. |
| `0035-constellation-order-fusion-resets-with-pose-commits.patch` | Serialize every sample-triggered fusion reset with the per-device `pose_commit_mutex`; refuse a reset when a newer optical pose has already committed, and hold the lock through `requestReset`. Route all five tracker reset calls through the helper and abort stale fast/rescue paths when their reset is refused. Adds a deterministic newer-commit-versus-older-reset regression. |
| `0036-constellation-clear-coast-before-fresh-recovery.patch` | Clear stale anchor, coast limit, damping and `coast_bounded` before `trusted` is evaluated in the fresh optical window, so the first recovered IMU relation no longer keeps `POSITION_TRACKED=0`. Adds a single-IMU-sample regression. |
| `0037-constellation-bound-fusion-reset-to-triggering-sample.patch` | Derive a `triggering timestamp - 2 ms` processing barrier inside `ordered_fusion_reset` so older samples already pulled into the fusion worker's local pending vector cannot recreate keyframes after a reset, while the triggering exposure is admitted. Removes zero-barrier call sites and adds a pending-sample regression. |
| `0038-constellation-harden-ordered-reset-barriers-and-commit-state.patch` | Reject resets whose sample predates the active SensorFusion reset barrier; return failure from `accept_pos_drift_recovery` and abort all callers when reset is refused; commit reset/escape state only after reset succeeds; track the latest accepted pose commit for multi-camera seeds that keep the full last-known pose unchanged. Adds higher-barrier and multi-camera commit regressions. |
| `0039-constellation-reject-stale-finalizes-behind-reset-barrier.patch` | Include the active SensorFusion reset barrier in `device_sample_is_stale` so older samples cannot finalize and publish a last-known pose whose fusion sample the barrier will reject. Restore escape rejection-streak state when reset is refused. Adds the symmetric barrier-versus-finalize regression. |
| `0040-pimax-trace-controller-pose-and-flag-jumps.patch` | Remove cache Backwards/Fresh churn from output-transition equality so a steady Live/0x3f output stops flooding logs. Add a ~20 Hz raw device-pose trace with timestamps, position, orientation and deltas, plus warnings for short-interval position/orientation jumps or non-finite poses. Only monotonic timestamps update pose state. Purely diagnostic; adds pose-diag unit coverage. |
| `0041-pimax-trace-raw-pose-and-jump-filter-decisions.patch` | Log pre-PoseFilter raw pose jump warnings and explicit large-jump filter hold, pending-update, release and cancel decisions with hand, timing, deltas and raw pose. Non-increasing timestamps do not advance raw comparison state. No filtering or tracking decision changes. |
| `0042-pimax-bound-controller-jump-confirmation-during-motion.patch` | Keep the first far-pose timestamp in PoseFilter so a continuously moving raw pose releases after the 20 ms confirmation window instead of resetting the timer and freezing output for 200–333 ms. Returning near the old pose still cancels; pending state older than 250 ms still expires. Adds moving-jump and returning-pose regressions; tracker/fusion acceptance unchanged. |
| `0043-pimax-rate-limit-confirmed-controller-pose-corrections.patch` | After a confirmed large jump, move the output toward the live raw pose at ≤10 m/s and ≤1200°/s (quaternion slerp) instead of copying it in one frame. Resume normal smoothing once within snap thresholds; confirmation/return-cancel/stale-expiry and tracker/fusion unchanged. Updates convergence regressions and adds a 1 m bounded-step test; package 167. |
| `0045-constellation-rescue-uncorroborated-fallback.patch` | Treat a first accepted optical pose as only a provisional seed until the fusion has supplied a prior: the orientation fallback is only exposed once a fused prior has been seen, so a wrong initial correspondence can no longer veto every honest solve and the stuck rescue. The stuck rescue (`ignore_imu`) accepts five finally reassociated LEDs when the configured minimum is higher; ordinary rescue keeps its configured threshold. Adds regressions for untrusted first-seed fallback, five-LED stuck rescue and fused-prior fallback veto. Recovery 34 cases / 244 assertions; all eight `constellation|clock|inertial` suites pass; clean `0001–0045` applies and matches the tested files. |
| `0044-constellation-fusion-reanchor-accepted-corrections.patch` | Disabled-by-default experiment: an accepted continuous-tracking in-gate correction or drift recovery beyond `CONSTELLATION_FUSION_REANCHOR_CM` / `_DEG` requests the existing ordered fusion reset once per exposure instead of folding the step into the window, with throttled `Pose correction reanchor` logs. The 200 cm / 0° defaults preserve pre-0044 behavior. Replay of 10/20/30/40 cm candidates on 12 scenarios each was rejected: raw fused-pose steps over 20 cm/45° fell only 0–1.7%, tracked prediction rows dropped 66–742, RMS did not improve consistently, and fusion resets rose from 34 to 496–2729 through reset cascades; no default changed. Adds three recovery regressions; recovery 33 cases / 237 assertions, CTest `constellation|clock|inertial` 8/8; clean full chain applies and matches the tested files. |
| `0046-pimax-robust-hmd-clock-and-slam-reset-anchor.patch` | Keep delayed HMD reports (host stalls and USB backlogs) as valid samples mapped with the low-latency clock estimate instead of dropping them, raising/rebasing the shared clock or mapping samples into the future; only a confirmed two-report device-clock discontinuity explicitly rebases the offset. The clock window no longer raises a just-published estimate on its first sample. On the SLAM side, preserve the pre-reset world position across a reset episode and check wall-clock drift after a re-anchor during the 300 ms grace period, so a smooth post-reset flight cannot become the next anchor. Adds Rust gate tests and two clock-tracker regressions; Rust status **6/6**, clock tracker **6 cases / 30,555 assertions**, clean `0001–0046` applies and matches the tested files. |
| `0047-constellation-adaptive-fast-dead-reckon.patch` | Keep the base 0.2 s full-IMU window for slow hands, but extend it to 0.5 s once per stale interval when the calibrated gyro rate at the end of the base window exceeds 0.1 rad/s. `CONSTELLATION_DEAD_RECKON_FAST_S` and `CONSTELLATION_DEAD_RECKON_FAST_GYRO_RAD_S` override both; a fast setting not above the base window disables the extension. The 2026-12-19 fast-swing capture improves position prediction RMS 26.84→25.43 mm and >10 cm errors 45→26 with accepted rows unchanged; old stationary captures stay unchanged or neutral. Adds a fast-extension regression and state-clearing check; recovery **35 cases / 250 assertions**, CTest `constellation|clock|inertial` **8/8**, clean `0001–0046` chain accepts the patch and matches the tested files. |
| `0048-constellation-slow-backlog-throttle.patch` | Mark a camera backlogged when `deferSampleToSlowThread` has to supersede a queued sample, and use reduced deep-search limits (5 LEDs / 5 blobs) on the next slow pass so the worker can catch up instead of cascading drops. Normal slow passes keep the full 8/5 limits and are byte-identical; the backlog limits and a forced verification switch are env-overridable. On the 2026-12-19 capture, normal mode reproduces 0047 exactly; forced-throttle mode cuts slow time 38.6→14.27 s and max 160→26 ms at 15,080 accepted rows, 4,232/4,818 ticks and position RMS 25.99 mm. CTest `constellation|clock|inertial` **8/8**; the clean `0001–0047` chain accepts the patch and matches the tested files. Candidate package 170 contains it. |
| `0049-pimax-slam-watchdog-linear-acceleration.patch` | Make the SLAM runaway watchdog's "IMU stationary" test compare the gravity-removed acceleration vector (rotated with the current anchored pose orientation) with zero over a 150 ms mean, instead of only comparing `|a|` with gravity, which is nearly blind to horizontal acceleration (1 m/s² changes the norm by about 0.05 m/s²). The 2026-12-19 13:13 session moved ~0.20 m in ~1 s (peak 0.323 m/s) before its only reset (`position drift while IMU stationary`) at 70.8 min; the false reset and Basalt re-initialization produced the visible small headset jump. Stationary 2026-12-17 HMD capture residuals stay ≤0.119 m/s² (p99 0.089) at the 0.30 m/s² limit. Adds an inline helper and rotated-gravity regression; CTest `constellation|clock|inertial` **8/8**, tests_inertial_calibration **3 cases / 15 assertions**; the clean `0001–0048` chain accepts the patch and matches the tested files. Candidate package 171 contains it. |
| `0050-pimax-slam-bound-prediction-and-reset-anchor.patch` | Bound SLAM pose prediction to 100 ms past the latest pose in every prediction mode, and clamp linear velocity to 4 m/s for dead-reckoning/gyro/accel-gyro predictions, so a stale or briefly corrupt pose cannot extrapolate the view metres away while host/VIO backlogs delay the next pose. Extend the reset-episode world-anchor hold from 5 s to 30 s so multi-second gaps inside a reset burst (observed 22 s bursts with gaps up to 21 s, anchor walked 1.4–25 m in recent logs) keep the pre-burst position. Adds inline age/velocity-cap regressions; tests_inertial_calibration **4 cases / 27 assertions**, CTest `constellation|clock|inertial` **8/8**; the clean `0001–0049` chain accepts the patch and matches the compiled files. Candidate package 172 contains it. |
| `0051-solarxr-load-driver.patch` | Port the `solarxr-integration` branch's final builder wiring for the already-present SolarXR IPC driver: legacy, Lighthouse, Rift S, SteamVR and WMR builders, plus a simulated-builder path for headless testing and the Rust Pimax builder (bindgen declaration, `tbo.head.tracking_origin`, `static_roles.body`, feeder registration of prior static devices and `drv_solarxr` linkage). Clear feeder devices before `b_system_devices_close` destroys devices and add the feeder destroyed assertion. The SteamVR reference wiring dereferenced the helper-filled `static_roles.head` too early; the port uses the validated `tbo->head`. SlimeVR v0.14+ started first exposes synthetic (or `SOLARXR_RAW_TRACKERS=1` physical) trackers as generic devices plus `XR_FB_body_tracking` / `XR_META_body_tracking_full_body`, and feeds HMD/controllers back to SlimeVR; no hot-plug. Mock-SlimeVR + simulated-builder smoke test passes 3/3, CTest `constellation|clock|inertial` **8/8**, incremental `monado-service` builds with SolarXR symbols; the clean `0001–0050` chain accepts the patch and matches the 12 changed files. Candidate package 173 contains it. |
| `0052-constellation-bound-controller-prediction-and-coast.patch` | Bound controller pose queries to 100 ms / 10 m/s / 40 rad/s of relation-history extrapolation and clear the tracked bits when clamped; anchor the optical-loss coast at the last fused optical pose so the 0.2/0.5 s full-IMU window counts against the 1 m hard limit and the stale speed-adaptive limit starts from that anchor. In the 2026-12-20 22:02 session, one hand alone flew to 2.8/5.4 m while the other stayed tracked and no SLAM reset occurred; 0050 only bounds the HMD path. session-20261208-132734 replay accepts 155 more optical rows (25993→26148), advances tracked predictions 15303→15391, lowers position RMS 79.419→62.741 mm and rotation 5.5166→5.1896°, with 101 guard triggers. tests_constellation_recovery **37 cases / 263 assertions**, CTest `constellation|clock|inertial` **8/8**, clean `0001–0051` chain accepts the three changed files. Candidate package 174 contains it. |
| `0053-constellation-raw-peak-local-contrast.patch` | Require raw-peak secondary observations to exceed the median of their 9×9 neighbourhood by at least 40 intensity counts. The 2026-12-22 16:37 capture's FOV-exit right-controller episode accepted a raw-peak fallback pose from 64 secondary blobs (5/7 LEDs, 0.355 px RMS, 142 cm / 79° confirmed jump) while the real controller had only three edge LEDs; the next camera-1 IR frame contained 187 ambient-lit peaks with local contrast ≤35 counts versus about 225 for the real LEDs. Ambient texture no longer reaches the correspondence search; acceptance, priors, jump confirmation, fusion and the raw-peak threshold default are unchanged. Adds the bright-texture/dim-point-source regression: tests_constellation_raw_peak_recovery **5 cases / 41 assertions**, CTest `constellation|clock|inertial` **8/8**; clean `0001–0052` chain accepts the patch. Candidate package 176 contains it. No real-headset A/B yet. |
| `0054-constellation-relax-optical-loss-continuation.patch` | Raise the dead-reckon floor/ceiling from 5/100 to 25/250 cm after the 2026-12-22 21:06 package-176 session hit the 1.00 m full-IMU limit 17 times at 65–199 ms and 1.00 m stale stops ten times; the 18:59 session showed 0.05–0.42 m slow bounds and 0.00–40 ms velocity-only query clamps clearing tracked. Velocity-only `getBounded` clamps now keep the tracked bits; only the 100 ms age horizon clears them. Windows, damping, grace, HMD caps, reacquisition gates and environment variables are unchanged. Adds fast-translation, raised full-IMU limit and velocity-only clamp regressions; recovery **39 cases / 271 assertions**, CTest `constellation|clock|inertial` **8/8**. Candidate package 177 contains it; no real-headset A/B yet. |
The complete `0001–0054` series applies in order to clean exports of
the pin above. Each of `0015`, `0016` and `0017` was independently reviewed,
built with the required service/replay/test targets, passed `constellation|clock`
7/7, and reproduced its evaluated candidate byte-for-byte with the tuning
variables unset. The independently applied and built tracker sources match.
The `0044` experiment is disabled by default and no replay threshold was adopted;
the applied chain still matches the tested tracker and recovery-test files.
The earlier complete `0001–0012` tree passed the Pimax Rust suite **47/47**,
including the four `0006` clock tests and the two `0012` reset-hold tests.
`0013` changes only an existing C++ numeric default, not the Rust sources.
The `0012` controller source also matched the shared-tree source used to rebuild
`monado-service` and pass `constellation|clock` 7/7. The final `0013` C++
service/build/test and replay evidence is recorded in `追踪测试结果.md`.
For `0018`, the clean full chain passed Pimax Rust **49/49**, the shared tree
passed **45/45**, `monado-service` rebuilt successfully and `constellation|clock`
passed 7/7. The clean full-chain status source matched the tested source exactly.

The earlier full-chain `0001–0011` C++ build passed recovery 6 cases/66 assertions,
clock 4 cases/26,539 assertions, and `constellation|clock` 7/7. The timeout/handoff
scenario went from 15/16 assertions on the unfixed runtime to 18/18 after the fix.

This full-chain verification is separate from the shared `src/monado` development
checkout: the 2026-12-11 audit found three files there still missing `0006`. M3 did
not edit that shared checkout, so neither its old binaries nor its old 7/7 result
prove that the complete patch series was built. The patch series itself includes
`0006` and applies completely.
The `0020` tracker translation unit was compile-checked in the cached
full-chain build after the series applied cleanly; no full CTest run was made
for this audit change. `0021` applied cleanly after `0001–0020`; its five
files matched the shared tree, `monado-service` rebuilt incrementally, the
shared Pimax Rust suite passed **47/47**, and CTest `constellation|clock|inertial`
passed **8/8** on the shared tree. A 2026-12-17 package-148 real-headset
capture at `PIMAX_CAMERA_HZ=50` returned 919/919 valid head poses and produced
Basalt bias parameters with the corrected signs. Controlled replay of the same
real IMU/vision data over 251 stationary 40 ms visual intervals reduced the
median orientation correction from 0.046185° to 0.011199° (75.75%) and the
median position correction from 0.314474 to 0.196567 mm (37.49%). CTest
`constellation|clock|inertial` passed **8/8** again after this capture.

`0022` applied cleanly to the `0001–0021` chain base, and its five changed files
matched the independently compiled chain source exactly. That chain build's
recovery suite passed **8 cases / 81 assertions** (including the two new fallback
regressions) and the shared-tree recovery/CTest suites passed **7/7 cases, 63
assertions** and **8/8** respectively. On the 2026-12-15 manual dogfight capture,
production-chain replay with `CONSTELLATION_ORIENTATION_FALLBACK=0` reproduced the
pre-change accepted CSV exactly (SHA-256 `d92fe729e8abc6a8b5b20b9dbaf98e5bc8beae96b6d0f2b657d793b505d2f8c2`).
With the default on, the same replay removed three suspect right-hand rows around
70.547 s while leaving the left hand byte-identical (rows `41,169→41,166`, right-hand
raw-exposure gaps `14→12`, total gap `17.149690→17.269618 s`); real-headset A/B
for the 43.8 s lockout case remains pending.

`0023` merges the former `0023` and `0024` and applies cleanly after `0001–0022`; its two changed files match the compiled chain source, and the redundant always-true inner condition is removed. The chain recovery suite passes **9 cases / 93 assertions** (the timeout-inflated and untrusted-confident regressions combined; the rejecting untrusted-confident case fails against the pre-merge tracker). The timeout-inflated guard was replay-identical to `0022`; the untrusted-confident guard changes 12 of the 14 deterministic replay outputs by rejecting previously accepted confirmed jumps that disagreed with the gyro fallback (for example `session-20261208-132734` device 1 first diverges at 87820.686 s by rejecting the old 10 cm / 113° jump logged as 118° from the IMU prediction with only 3° of gyro rotation). The per-scene line/gap deltas and the manual capture's two removed right-hand rows are recorded in `追踪测试结果.md`; the 13:53 and 15:38 logs have no replay capture data, so real-headset A/B remains pending.

`0024` applies cleanly after `0001–0023` and its two changed files match the compiled chain source. The chain recovery suite passes **11 cases / 102 assertions**. Against the `0023` chain, 3 of 14 deterministic replay outputs stay byte-identical and 11 change: the extra confirmed-jump fallback check rejects fallback-disagreeing untrusted re-anchors, and fallback-gated rescue changes recovery candidates. Two segments (`101259-off` device 1, `101406-off` device 0) have slightly longer maximum gaps, while `132734` and `142921` reduce total ≥200 ms gap time; the full per-scene table is recorded in `追踪测试结果.md`. A new 16:46 session log motivated the patch but has no `samples.ctdat`/`imu.csv`/`blobs.csv`, so real-headset A/B and capture replay remain pending.

`0025` applies cleanly after `0001–0024` and its three changed files match the compiled chain source. The chain recovery suite passes **13 cases / 111 assertions** (the three new assertions fail on the pre-`0025` tracker/fusion). Against the `0024` chain, 13 of 14 deterministic replay outputs stay byte-identical; only `live-ab-20261209-101406-off` changes, with device 0 ticks `65→64`, ≥200 ms gap count `33→32`, total gap `17.509243→17.988948 s` and max gap `1.079338→1.319191 s` while device 1 stays identical. A new 12-16 session pair motivated the patch but has no `samples.ctdat`/`imu.csv`/`blobs.csv`, so real-headset A/B and capture replay remain pending.

`0026` applies cleanly after `0001–0025` and its two changed files match the compiled chain source. The chain recovery suite passes **14 cases / 114 assertions** (the new anchor-expiry assertion fails on the `0025` fusion). At the adopted 15 s bound, all 14 deterministic replay outputs stay byte-identical to `0025`; exploratory 5 s and 10 s bounds changed existing replays and introduced an additional IMU-inconsistent acceptance (`session-20261208-142921` device 1), so they were not adopted. The 2026-12-16 12:56 session log that motivated the patch has no `samples.ctdat`/`imu.csv`/`blobs.csv`, so real-headset A/B and capture replay remain pending.

`0027` applies cleanly after `0001–0026` and its three changed files match the compiled chain source (SHA-256 `640ea5c8dbcc639582e09bb29f4f2c11dd88c80513e9f70d05cb5c7ed22f204b`). The chain recovery suite passes **15 cases / 120 assertions**; the new in-gate jump regression fails two assertions against the pre-`0027` tracker. Against `0026`, 9 of 14 deterministic replay outputs stay byte-identical and 5 change slightly (`session-20261208-132734`, `session-20261208-142102` and its dynamic-mask variant, and `session-rawpeak-20261208-170449` and its 1.2 s masked variant), with per-hand line/tick/gap deltas recorded in `追踪测试结果.md`. The Rust pose-filter tests pass **5/5** with unrelated FFI stubs, and `cargo check --offline -p drv-pimax-p3c --tests` passes. Driver/output scores are not part of the tracker replay CSV, so the visible-jump guard still needs real-headset A/B; the 2026-12-17 10:28 session has only a service log.

`0028` applies cleanly in the complete `0001–0028` chain, whose eight changed files match the independently tested tree byte-for-byte. The replay-tree recovery suite passes **16 cases / 125 assertions** with defaults and **5/5 assertions** in a separate process with `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS=0`, a legacy default-on option explicitly `1` and a default-off option explicitly `1`. The disabled case also verifies that the Pimax Extended profile remains selected. `cargo check --offline -p drv-pimax-p3c --tests` passes on the replay tree. This verifies the master-control and profile-separation paths, not a tracking-quality A/B; no real-headset comparison was run.

`0029` applies cleanly after `0001–0028`, and its two changed files (`sensor_fusion.cpp` and `tests_constellation_recovery.cpp`) match the clean-chain build byte-for-byte; its SHA-256 is `5a6ab1b345c211f4ecb2167a395d842b9eb996a93af63b6821af1c2b18411fe9`. The chain recovery suite passes **17 cases / 131 assertions**, including the new dead-reckon stale-tracking test (**6 assertions**). The clean `0001–0029` replay binary ran 27 mask scenarios (moving 0.5/1.0/1.5 s, slow/very-slow 0.5 s, static 1.2/2.5/5.0 s) and 10 natural sessions with no dead-reckon environment overrides: 0.5 s dynamic masked weighted position RMS fell `33.42→24.46 mm`, p95 `64.44→43.55 mm` and tracked `94.92→100%`; static 2.5 s error stayed unchanged while tracked rose to `100%`; natural accepted CSVs stayed byte-identical on 9/10 sessions (one accepted timestamp moved 239.85 ms with identical poses) and tracked flags only changed `false→true` (134 rows). The 1.5 s manual bursty-motion window worsened, and normal position RMS rose on 7/10 natural sessions from a few existing large-error dropout rows while p95 stayed unchanged; full tables are in `追踪测试结果.md`. No full build, complete CTest or real-headset A/B was performed.

`0030` applies cleanly after `0001–0029`, and its five changed files (`sensor_fusion.cpp/hpp`, `t_constellation_tracker.cpp`, `t_constellation_tracker_internal.hpp` and `tests_constellation_recovery.cpp`) match the compiled test tree byte-for-byte; its SHA-256 is `7c12ba3b0aca0a6df96916ab485faf8448475270988815373ab476e51fe9f870`. The chain recovery suite passes **18 cases / 152 assertions**, adding the expired-fallback acceptance/disagreement/proximity regression (**21 assertions**). The patched replay binary reproduces all 10 natural replays and all 27 mask scenarios from clean `0001–0029` with byte-identical accepted and predictions CSVs (37 scenarios). The 2026-12-17 23:09 session log that motivated the patch has no `samples.ctdat`/`imu.csv`/`blobs.csv`, so real-headset A/B and capture replay remain pending.

`0031` applies cleanly after `0001–0030`, and its two changed files (`t_constellation_tracker.cpp` and `tests_constellation_recovery.cpp`) match the compiled test tree byte-for-byte; its SHA-256 is `2c230bed76ae0ef80e11e0a55d9228bcdba94ca5bad02dcd0b4711f1f674e398`. The chain recovery suite passes **20 cases / 160 assertions**, adding the worker-wakeup regression (**4 assertions**; two fail against the pre-0031 loops) and the stale-solve regression (**4 assertions**). CTest `constellation|clock|inertial` passes **8/8**. All 10 natural replays and all 27 mask scenarios from clean `0001–0030` stay byte-identical (37 scenarios, both accepted and predictions CSVs). The 2026-12-18 10:38 session log that motivated the patch has no `samples.ctdat`/`imu.csv`/`blobs.csv`, so real-headset A/B and capture replay remain pending.

`0032` applies cleanly after `0001–0031`, and its three changed files (`t_constellation_tracker.cpp`, `t_constellation_tracker_internal.hpp` and `tests_constellation_recovery.cpp`) match the compiled test tree byte-for-byte; its SHA-256 is `e90a62fbff03ed47712831921341d0c312c121c1572162c65bdd88274101f200`. The chain recovery suite passes **22 cases / 171 assertions**, adding two regressions (**11 assertions**; both fail against the 0031 tracker): a confirmed far jump on an untrusted prior must reset and re-seed fusion, and a 1.5 m prior-less re-acquisition 21 s after the last pose must take three exposures. CTest `constellation|clock|inertial` passes **8/8**. Against `0031`, 21 of 37 deterministic replay scenarios stay byte-identical; 16 change (all variants of 132734, 142102 and 142921). Device 1 accepted ≥200 ms gap time falls by up to 16.99 s and prediction-tracked rows rise by 4 on natural 132734 device 1 and by 7 on natural 142921 device 1, while each 142102 variant loses one device 0 solve and adds 0.36 s of accepted gap. The deterministic replay of the motivating 12:18 session itself is byte-identical; its live-only failures are covered by the regressions and service-log evidence. The 21.307 s optical gap is left-controller-blob visibility, not a software lockout; real-headset A/B remains pending.

`0033` applies cleanly after `0001–0032`; its four changed files (`pose.rs`, `t_constellation_tracker.cpp`, `t_constellation_tracker_internal.hpp` and `tests_constellation_recovery.cpp`) match the compiled test tree byte-for-byte. SHA-256: `854391ea4957847b7c56cb06f2ca01d3ba264a85657ef4ef617e565753905380`. Recovery passes **25 cases / 184 assertions**, CTest `constellation|clock|inertial` **8/8**, Rust pose-filter **8/8**, and `cargo check --offline -p drv-pimax-p3c --tests` passes. The re-acquisition, same-exposure rescue and final-commit regressions fail against the unfixed paths. Of the established 37 replay scenarios, 29 still have inputs: **26 stay byte-identical to `0032`**, and only the natural/dynamic/dynamic-1.0 variants of 132734 change. Dynamic-1.0 device 1 gains 2.159 s of accepted ≥200 ms gap while rejecting an old IMU-inconsistent re-anchor (the next old report is optical 2° / IMU 162°, versus the new optical 167° / IMU 1°); the eight missing manual scenarios were not rerun. No full build or real-headset A/B was performed.

## Feature notes

Patch identifiers in the historical notes below refer to the pre-consolidation
series; use the table above for the current filenames. The feature behaviour,
calibration evidence and tunables remain applicable.

### Driver — `pimax_p3c`

| Patch | What it does |
|---|---|
| `0001` | Haptic queue: send up to **8** frames per command poll instead of one, so a continuous effect is not ~160 ms late behind a full 16-frame queue. |
| `0004` | Second frame tap on the **IR** band the LEDs are visible in (`PIMAX_ROOMMAP_IR_FRAMES=1`, off). The old tap only mirrored the visual bands that feed SLAM. Writes `$XDG_RUNTIME_DIR/p3c-ir.frames`; ~74 MB/s at 60 Hz, hence off by default. |
| `0006` | `DEFAULT_GRIP_LEVER` becomes `[0, 0.035248, 0.035019]` (was `[0, 0.020248, -0.030019]`). Calibrated against the rendered hand: 6.7 cm correction and a z sign flip, i.e. the old default was on the wrong side of the ring. |
| `0051` | Publish the head ring's orientation-valid relation flag in bit 1 (position stays bit 0), so room-map relocalization rejects samples whose gravity orientation is invalid instead of accepting any finite quaternion. |
| `0052` | Always publish an even head-ring sequence after a completed write; the old alternating idle parity made roommap reject roughly half of all live-apply attempts as `head ring is being written`. |
| `0053` | Keep clock conversion on the latest observation during skew-reset holdoff instead of publishing the stale pre-reset estimate for 30 ms. Prevents future timestamps during host stalls and USB catch-up; includes regression tests for stalls, outliers, and roundtrip conversion. |
| `0057` | Make the raw-peak fallback pixel threshold configurable via `CONSTELLATION_RAW_PEAK_THRESHOLD` (default 75). 75 is the best zero-removal point in the 2026-12-09 same-frame 40–120 threshold sweep; `0` restores the default, `1`–`255` overrides. |
| `0060` | Keep the last good HMD clock base while delayed reports drain after a host stall instead of rebasing onto them. During clock-reset holdoff, publish a lower skew immediately but do not raise it for a transient delayed observation. Prevents repeated stalls from starving SLAM with future-dated camera frames; adds host-stall/USB-catchup and camera-future-timestamp regression tests. |

### Constellation — jump / escape guards

| Patch | What it does |
|---|---|
| `0002` | The main guard set on the tracked jump path (see below). |
| `0013` | Cap the **time-scaled** jump limit: `JUMP_SCALE_MAX_DEG` (60). The scaled limit exists so a fast flick is not called a jump, but it multiplies rate by the gap since the last accepted pose — 2 s of dropout allowed 4000°. |
| `0014` | Restore the gyro veto by default: `JUMP_IMU_DEG=60`. |
| `0015` | A confirmed jump must also agree with the gyro propagation over the confirm window within `JUMP_GYRO_AGREE_DEG` (30°). Exposure agreement alone proves stability, not truth: a mirrored labelling repeats itself exactly ("18 cm / 137° over 3 exposures", four times in the 10:15 log). |
| `0016` | Bound a jump that has **no fused prior** to corroborate it. Without it the start-up window accepted "25 cm / 129° over 3 exposures" as its first jump and then refused every honest solve for 11.5 s. |
| `0019` | Give the no-prior bound its own option: `JUMP_NO_PRIOR_MAX_DEG` (0 = unbounded). Before, it reused the classification cap, so relaxing one relaxed both. |
| `0020` | Turn the classification cap back on (`JUMP_SCALE_MAX_DEG=60`) after the split. |
| `0022` | Compare a confirmed jump against the IMU **pose**, not the two turn magnitudes. `0015` tested `abs(optical_deg - gyro_deg)`, which passes a mirrored solve that turns almost as far as the hand about a different axis: the 2026-12-07 04:24 log accepts "20 cm / 158° over 3 exposures" and then refuses every solve at "163° from the IMU prediction". The residual `angle(prior, solve)` is the part the gyro does not explain; the accepted-jump log now prints it and the prior sigma. |
| `0023` | Bound a confirmed jump that has **no fused prior** to `JUMP_NO_PRIOR_MAX_DEG` (90°). The 04:50 log accepts 11 such jumps at 92–177° with "IMU residual -1"; every one leaves the fusion 92–166° away from the pose it just accepted. A refusal is recoverable through the stuck rescue (which resets the fusion and seeds it from an independent solve after `ESCAPE_STUCK_S`); accepting an unverifiable leap is not. Set 0 to restore the old unbounded behaviour. |
| `0058` | Default-off `JUMP_IMU_COMPENSATE`: carry only a pending jump's gyro rotation into the next independent exposure, leaving its position and every acceptance guard unchanged. On the 2026-12-09 high-gyro replay, the right hand's longest gap fell 679.6→599.6 ms; dropout count stayed 23. Also fixes replay's double LED-frame conversion and adds explicit full fast→slow/timing modes. |
| `0059` | Unstick startup recovery from a bad IMU prior: count no-prior and confirmed-gyro-residual refusals, include the current exposure, and use the last accepted pose to offer a strict prior-independent rescue after 2 s even when ordinary/deep search has no candidate. The opt-in early rescue is unchanged; adds state-machine tests and a six-LED end-to-end rescue/fusion reseed test. |

`0002` covers, in one patch:

- **Gyro veto** — a solve whose orientation disagrees with the fused IMU prior by
  more than `JUMP_IMU_DEG` (60°) is refused. Skipped while the fusion's own
  orientation sigma is above `JUMP_IMU_MAX_SIGMA_DEG` (10°): a prior that admits
  30° must not veto an optical solve.
- **Jump confirmation** — a solve more than `JUMP_CONFIRM_CM` / `_DEG` (25 cm /
  25°) from the last pose is held until a second exposure agrees within
  `JUMP_AGREE_CM` / `_DEG` (5 / 5°). Beyond `HEAD_MAX_CM` (130 cm) with fewer
  than `JUMP_FAR_MIN_LEDS` (6) LEDs it needs a third exposure.
- **Hard refusals** — a jump landing within `JUMP_EXCLUDE_CM` (6 cm) of the other
  controller (the LED models are exact mirrors), or a solve with RMS above
  `MAX_REPROJ_PX` (6 px).
- **Escape quality gates** — `ESCAPE_MIN_BLOBS` (4) and `ESCAPE_MAX_REPROJ_PX`
  (3 px); `ESCAPE_MAX_CM` (60 cm) per re-anchor; `ESCAPE_COOLDOWN_S` (3 s);
  `ESCAPE_HOLD_S` (5 s) relaxes the quality gates, never the angle bound.
  The escape streak counts solves, and also fires at 3 solves once 2 s passed,
  so a starved tracker cannot stretch it to ~20 s.
- **First pose** — seeded without the arm's-reach gate (3 agreeing exposures at
  50 cm / 30° instead of 5 cm / 5°); the head origin is wherever SLAM started,
  usually a desk.
- **Prior-gate tilt** raised from 20° to `PRIOR_GATE_TILT_DEG` (30°).
- **Start-up audit** — `log_option_overrides()` prints the tunables below when
  they differ from their default.

### Constellation — blob ownership (two hands)

| Patch | What it does |
|---|---|
| `0005` | **Gap lock**: the ring's angular gap sequence is slid over the observed blob gaps (both directions, every offset) and a run matching within `MATCH_GAP_TOL_PERCENT` (25) becomes a hard blob→LED lock. With a lock, `cross_model_refuses()` fits the *other* hand's mirrored model to the same blobs and refuses the solve when it wins by `CROSS_MODEL_MARGIN_PX` (2 px). Basis: 3 consecutive gaps identify a ring position in 14/15 cases; the two models are exact mirrors, and the best proper rotation between them still leaves 15.4 mm (~8 px at 0.6 m). Also carries `rescue_search.{hpp,cpp}`: prior-independent candidate enumeration, PnP from a neutral seed, `RESCUE_MAX_CANDIDATES` (3). |
| `0017` | The rescue must pass the same ownership checks. It rebuilds the correspondence from the observation and never reads `matched_device_id`, so a camera pointed at the other hand produced a perfect four-blob fit for the wrong device; the 11:40 log shows the fast path refusing 13 times while the rescue accepted the same blobs 60+ times. |
| `0018` | Test ownership **per candidate** before it can become `best`. The caller resets the fusion before finalising, so a candidate that will be refused must not cost the device its prior. |
| `0024` | Score a locked correspondence with the LEDs' **3D visibility**, not just their projections. `pose_metrics_rms_with_lock` used to skip LEDs behind the camera and never checked normals, so a flipped pose could discard its contradictory LEDs and lower its RMS. Back-facing or unprojectable locked LEDs now add a 50 px error (with 10° of normal-angle slack). This affects the own/other-hand comparison and every rescue candidate. |
| `0025` | Do not lock an **ambiguous gap pattern**. `pose_gap_lock_propose` used to return the best run even when another offset or the reverse direction fit almost as well. If the second-best run is within `MATCH_GAP_AMBIGUITY_PERCENT` (5 percentage points), return no lock and fall back to the unconstrained matcher instead of anchoring an arbitrary correspondence. Logs `Refused gap lock`; 0 restores best-run-wins. |
| `0026` | **Same-exposure cross-camera consistency.** A solve from one camera is compared with the pose another camera accepted for the same exposure. Beyond `CROSS_CAMERA_MAX_CM` (15 cm) / `_DEG` (30°), the other pose is projected into this camera; if it also fits this view, the pair is ambiguous — refuse the current solve and drop the cached seed. If it cannot fit, replace it with the current solve. Runs for both fast and rescue paths; `CROSS_CAMERA_GATE=0` disables. |
| `0027` | Adjust two defaults from the 2026-12-07 06:13 log: `MAX_REPROJ_PX` 6 → 7 (12 legitimate solves were rejected at 6.1–8.1 px after the 0024 visibility penalty) and `MATCH_GAP_AMBIGUITY_PERCENT` 5 → 2 (23 `Refused gap lock` on 4–5 blob views; the lock was falling back to RANSAC too often). Both remain runtime-overridable. |

### Constellation — rescue / stuck recovery

| Patch | What it does |
|---|---|
| `0007` | Run the rescue as a competitor when a solve is weak or is a jump candidate (`RESCUE_WEAK_BLOBS` 6, `RESCUE_MARGIN_PX` 2, `RESCUE_MAX_PER_S` 20). |
| `0011` | A device refused for `ESCAPE_STUCK_S` (2 s) may use the rescue without the IMU gate: the fast-path correspondence is seeded by the prior, so a wrong prior can only legitimise itself. |
| `0012` | Refuse physically impossible poses: `HEAD_HARD_MAX_CM` (300 cm from the tracking origin, unconditional; a 4-blob solve landing 42 m away had become the anchor), and re-anchor on a stuck rescue. |

### Constellation — dead reckoning

| Patch | What it does |
|---|---|
| `0028` | Scale the damped-coast distance bound with the velocity captured when tracking goes stale: `clamp(speed * DEAD_RECKON_DAMP_S * 0.5, DEAD_RECKON_MIN_CM, DEAD_RECKON_MAX_CM)`, defaults 5–15 cm. The 06:40 log reached the 0.2 s stale threshold in about 15% of sampled seconds. At the default τ=0.20 s, 0.5 m/s is limited to 5 cm, 1 m/s to 10 cm, and ≥1.5 m/s keeps the old 15 cm ceiling. The limit is captured once, not recomputed from the decaying velocity. Local `0014` additionally captures a speed-selected damping constant once per stale interval: 0.05 s below 0.1 m/s, otherwise the configured base value. |

### Diagnostics

| Patch | What it does |
|---|---|
| `0008` | Count the gyro veto into the reject streak. The veto runs before the prior-gate bookkeeping, so refusals never advanced it and the documented stand-down was unreachable — the 08:48 log vetoed 117–120° forever and the device disappeared. |
| `0009` | Log the two angles the veto compares. |
| `0010` | Once a second, log how far the optical solve and the IMU propagation each moved from the last accepted fix; any disagreement is the fusion's own error, readable even with the veto off. |
| `0054` | Add default-off `CONSTELLATION_SLOW_PROFILE` counters for ordinary/raw search, cross-camera, rescue and `pushPose`: calls, candidates/accepts, total/max time and P3P work counters. |
| `0056` | Add a non-installed deterministic replay executable using recorded blobs, real controller IMU and calibration; restores optional raw-peak sidecars by exposure and camera. |

### Envision

The standalone series applies on top of upstream commit `2f0150443064be9938b2c3454b2ebb6ebe3c7e41`
from `DByte308/envision-p-3-c-extended`. It was consolidated from the former
`0001–0014` series to three net-change patches: the retired Lab menu's
add-then-remove UI churn is folded out, and historical sections below keep the
old numbers.

| Patch | What it does |
|---|---|
| `0001` | Consolidated UI, environment and localization base: effective-environment precedence (selected profile > global preferences > inherited session) with profile-shadowing warnings, managed experimental-key registration/audit, and the application-wide Simplified Chinese catalog including the remaining Pimax, optical-flow, VRS and room-setup strings (814 translated messages). The Lab menu is not present; driver defaults, saved values and start-up audits remain. |
| `0002` | Adapt upstream's `Floor & room center` Capture to the configured binary/map/calibration paths, keep a local Relocalize action (`live-apply --apply`) in Environment → Room & Tracking through JobWorker with progress/results and duplicate-run protection, and add optional play-area width/depth inputs beside the Capture passed as `--width`/`--depth`. Both zero preserves automatic detection; positive 0.3–50 m values must be supplied together. Includes command/GTK regressions and Chinese translations. |
| `0003` | Add “实验性追踪优化” below Controllers → Settings → Controller tracker. The default-on switch writes `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS=0` when disabled and removes the override when re-enabled. It controls only independent default-on experiments through Monado `0028`; Pimax Extended-managed options remain under Controller tracker. Default-off experiments, individual values and the tracker profile stay independent. The same-thread GTK regression covers both switch transitions, value/profile preservation and the existing room-map action; managed-key registration and Simplified Chinese translations are included. |

The final `0001–0003` series applies patch by patch on the pin above. Direct
`cargo test --offline` passes 35/35 on the final tree, and the changed files match
the independently applied chain byte-for-byte. `msgfmt --check` passes with the
translations. The consolidation reproduces the previous `0001–0014` final tree
byte-for-byte; the Meson release build was not rerun for it.

### Slow path

| Patch | What it does |
|---|---|
| `0021` | Do not queue a sample to the slow thread when fewer than 3 blobs are unclaimed. `correspondence_search.c` ignores blobs labelled for another device (nothing sets `CS_FLAG_MATCH_ALL_BLOBS`), so when the fast path gave every blob to the other controller the slow search cannot succeed; queueing it only makes the slow thread drop the next sample, which may be the one with a usable ring. The 01:44 log has 494 `Dropping slow sample` over 1522 s (peak 38/s, one 4.3 s run) and accepted-fix gaps of 0.2-2.2 s in the same windows. |
| `0055` | Add default-off `CONSTELLATION_P3P_CACHE`: reuse exact double-precision P3P results when consecutive quadruples share the first three LED/blob pointers. Invalidate on new blobs and each public search; fourth-point checks and all acceptance guards still run. Ordinary and raw replay CSVs stayed byte-identical while processing time fell about 20%. |

## Tunables

Only the options the series adds or tunes are audited at start-up (`0002`); the
rest are upstream. `0` usually means "off/unbounded", per the comment above the
option.

| Option | Default | Area |
|---|---|---|
| `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS` | 1 | master switch for independent default-on experiments; `0` overrides legacy per-option `1` values but never selects the upstream profile or overrides Pimax Extended-managed options; default-off experiments remain independently opt-in (0028; restart Monado) |
| `CONSTELLATION_JUMP_IMU_DEG` | 60 | gyro veto angle |
| `CONSTELLATION_JUMP_IMU_MAX_SIGMA_DEG` | 10 | both gyro vetoes skipped above this prior sigma |
| `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` | 1000 | optical-fix gap before per-frame gate-sigma inflation starts (0010; 0 = off; +30°/s and +50cm/s after the boundary, veto ends only above the 10° rotation-sigma confidence bound) |
| `CONSTELLATION_ORIENTATION_FALLBACK` | 1 | keep the orientation-only gyro fallback across fusion resets for long-gap recovery (0022; explicit 0 restores the old path) |
| `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS` | 250 | maximum IMU silence/query age before the orientation fallback is discarded as stale (0025; 0 disables the bound) |
| `CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS` | 15000 | maximum time since the fallback's last accepted optical anchor before it stops vetoing; an expired fallback still corroborates positive recovery checks while its IMU stream is continuous (0026, 0030; 0 disables the bound) |
| `CONSTELLATION_JUMP_IMU_WINDOW_S` | 0 | veto window, 0 = always |
| `CONSTELLATION_JUMP_CONFIRM_CM` / `_DEG` | 25 / 25 | hold a step this large |
| `CONSTELLATION_JUMP_AGREE_CM` / `_DEG` | 5 / 5 | second-exposure agreement |
| `CONSTELLATION_JUMP_GYRO_AGREE_DEG` | 30 | confirmed jump must match the gyro |
| `CONSTELLATION_JUMP_IMU_COMPENSATE` | 0 | propagate only pending-jump gyro rotation between exposures (0058) |
| `CONSTELLATION_JUMP_SCALE_MAX_DEG` | 60 | cap on the time-scaled limit |
| `CONSTELLATION_JUMP_SCALE_SPEED_CM_S` | 800 | scaling rate |
| `CONSTELLATION_JUMP_SCALE_RATE_DEG_S` | 2000 | scaling rate |
| `CONSTELLATION_JUMP_NO_PRIOR_MAX_DEG` | 90 | bound a jump with no prior (0 = unbounded) |
| `CONSTELLATION_JUMP_EXCLUDE_CM` | 6 | refuse a landing this close to the other hand |
| `CONSTELLATION_JUMP_FAR_MIN_LEDS` | 6 | far solves below this need a third exposure |
| `CONSTELLATION_HEAD_MAX_CM` | 130 | "far" from the origin |
| `CONSTELLATION_HEAD_HARD_MAX_CM` | 300 | unconditional arm's reach |
| `CONSTELLATION_MAX_REPROJ_PX` | 7 | solve RMS limit |
| `CONSTELLATION_PRIOR_GATE_DEG` / `_CM` | 40 / 40 | base prior gate; covariance-scaled bounds remain 50° / 45 cm (0016) |
| `CONSTELLATION_PRIOR_GATE_TILT_DEG` | 30 | gravity-aligned tilt gate |
| `CONSTELLATION_ESCAPE_STUCK_S` | 2 | rescue without the IMU after this |
| `CONSTELLATION_ESCAPE_MAX_CM` | 60 | re-anchor distance |
| `CONSTELLATION_ESCAPE_MAX_DEG` | 0 | 0 = follow `JUMP_IMU_DEG` |
| `CONSTELLATION_ESCAPE_MIN_BLOBS` / `_MAX_REPROJ_PX` | 4 / 3 | escape quality |
| `CONSTELLATION_ESCAPE_HOLD_S` | 5 | relax quality after this |
| `CONSTELLATION_ESCAPE_COOLDOWN_S` | 3 | between re-anchors |
| `CONSTELLATION_MATCH_GAP_TOL_PERCENT` | 25 | gap-lock tolerance |
| `CONSTELLATION_MATCH_GAP_AMBIGUITY_PERCENT` | 5 | reject a lock when the second-best gap run is this close (0 = best wins; 2 restores the pre-0017 default) |
| `CONSTELLATION_CROSS_CAMERA_GATE` | 1 | same-exposure cross-camera consistency (0 = off) |
| `CONSTELLATION_CROSS_CAMERA_MAX_CM` / `_DEG` | 15 / 30 | pose disagreement that triggers cross-camera validation |
| `CONSTELLATION_CROSS_CAMERA_MARGIN_PX` | 2 | RMS margin when deciding whether the other camera's pose also fits |
| `CONSTELLATION_CROSS_MODEL_MARGIN_PX` | 2 | mirror model must win by this |
| `CONSTELLATION_RESCUE_SEARCH` | 1 | prior-independent rescue |
| `CONSTELLATION_RESCUE_MAX_CANDIDATES` | 3 | PnP calls per refusal |
| `CONSTELLATION_RESCUE_WEAK_BLOBS` | 6 | run the rescue below this |
| `CONSTELLATION_RESCUE_MARGIN_PX` | 2 | |
| `CONSTELLATION_RESCUE_MAX_PER_S` | 20 | |
| `CONSTELLATION_RESCUE_MIN_FINAL_BLOBS` | 6 | minimum finally reassociated blobs for an independent rescue; 5 restores the `0013`/`0014` default, 4 the pre-0013 default |
| `CONSTELLATION_ADAPTIVE_COAST` | 1 | capture damping once per stale interval: slow damping below the slow-speed threshold, otherwise `DEAD_RECKON_DAMP_S` (0.75 s); 0 restores fixed damping (0014, 0029) |
| `CONSTELLATION_DEAD_RECKON_DAMP_S` | 0.75 | base/moving-hand coast time constant; optical-fix hold remains `MAX_DEAD_RECKON_S` 0.20 s (0029) |
| `CONSTELLATION_DEAD_RECKON_FAST_S` | 0.5 | full-IMU window granted to a fast-rotating stale interval; a value not greater than `MAX_DEAD_RECKON_S` disables the extension (0047) |
| `CONSTELLATION_DEAD_RECKON_FAST_GYRO_RAD_S` | 0.1 | calibrated gyro rate at the end of the base window that grants the fast extension (0047) |
| `CONSTELLATION_DEAD_RECKON_SLOW_SPEED_M_S` / `_SLOW_DAMP_S` | 0.1 / 0.05 | slow stale hand speed threshold and captured damping (0029) |
| `CONSTELLATION_DEAD_RECKON_MIN_CM` / `_MAX_CM` | 25 / 250 | speed-adaptive coast radius and full-IMU optical-loss hard limit; `_MAX_CM=0` disables the clamp (0029, 0054) |
| `CONSTELLATION_DEAD_RECKON_LIMIT_SCALE` | 1.0 | fraction of `speed * tau` allowed by the coast bound; 0.5 restores the previous half-distance bound (0029) |
| `CONSTELLATION_TRACKED_GRACE_S` | 5.0 | tracked-bit grace past the stale hold while the coast remains credible; 0 clears it with the hold (0029) |
| `CONSTELLATION_RAW_PEAK_FALLBACK` | 1 | secondary raw IR observations after ordinary-search failure; explicit 0 disables (0019) |
| `CONSTELLATION_RAW_PEAK_THRESHOLD` | 75 | raw-peak fallback pixel threshold (0057); `0` = default |
| `PIMAX_ROOMMAP_IR_FRAMES` | 0 | IR frame tap (0004) |
| `CONSTELLATION_SLOW_PROFILE` | 0 | per-stage slow-path profiling (0054) |
| `CONSTELLATION_P3P_CACHE` | 1 | reuse P3P results when only the fourth pair changes (0055; enabled by default in 0019, explicit 0 disables) |
| `CONSTELLATION_DEEP_SEARCH_DELAY_MS` / `_MIN_FAILS` | 0 / 1 | deep search starts after the first shallow failure (0005) |
| `CONSTELLATION_DEEP_SEARCH_BACKLOG_MAX_LED_DEPTH` / `_BLOB_DEPTH` | 5 / 5 | reduced deep-search limits for the first slow pass after a queued sample was superseded (0048) |
| `CONSTELLATION_SLOW_BACKLOG_FORCE` | 0 | force that reduced pass for deterministic verification of the backlog throttle (0048) |
| `CONSTELLATION_TEMPORAL_HYPOTHESES` | 1 | bounded IMU-carried optical candidate retries (0005) |
| `CONSTELLATION_FEW_POINT_PRIOR` | 1 | well-spread 3–4 LED matches still require the covariance gate (0005; 0 = legacy) |
| `CONSTELLATION_RESCUE_AFTER_SLOW_FAILURE` | 1 | strict independent rescue after slow-search failure (0005) |
| `CONSTELLATION_RESCUE_CANDIDATE_GUARDS` | 1 | per-candidate ownership and freshness checks (0005) |
| `CONSTELLATION_MULTICAM_JOINT` | 1 | joint same-exposure refinement after the ordinary cross-camera seed is refused (0007) |
| `CONSTELLATION_MULTICAM_MIN_BLOBS` / `_MAX_REPROJ_PX` | 2 / 9 | ordinary cross-camera seed minimum blobs and RMS (0015; seed RMS was 6) |
| `CONSTELLATION_MULTICAM_JOINT_MIN_BLOBS` | 1 | current-view minimum; a single ray requires a full sibling view and >=5 total points (0007; 2 = stricter) |
| `CONSTELLATION_MULTICAM_JOINT_MAX_REPROJ_PX` | 6 | maximum per-view RMS after joint refinement (0015; 3 restores the former default) |
| `CONSTELLATION_MULTICAM_JOINT_SPARSE` | 1 | joint recovery when neither camera has an accepted full pose (0008) |
| `CONSTELLATION_MULTICAM_JOINT_SPARSE_MAX_BLOBS` | 4 | per-view sparse candidate limit (0015; 3 restores the former default) |
| `PIMAX_CTRL_IMU_CALIBRATED` | Pimax 1; upstream/stock/beyley 0 when unset | measured per-hand gyro bias/affine calibration (0009); explicit 1 enables either profile, 0 selects raw gyro; measured sample intervals remain in use |

## Adding a patch

1. Take the next free number; never renumber existing files (the history and this
   index refer to them) unless performing an explicit series consolidation, which
   must update this index and the current documentation. Order matters: the PKGBUILD
   applies them by name.
2. Verify on a clean worktree of the pinned Monado
   (`61fda93d0408b34dc9f756e9c280c582858d9ba8`):
   `git apply --check <patch>`, then apply the whole series in order.
3. Update this file: one line in the index, plus any option in the table.

## Known open issues

- Two hands close together: the same blob set can still be read as the other
  hand's pose rotated ~180° (1–13 cm while tracking, up to 9–144 cm on
  re-acquisition). The current nine captures have no sustained close/same-orientation
  sequence (only one isolated exposure), so joint blob-swap arbitration needs a
  targeted raw-IR + dual-IMU capture before it can be enabled safely.
- Large motion: `Held solve` historically stalled for tens of seconds (measured
  30–72 s) because `agrees` compared in world space at 5 cm / 5°. The current code
  adds elapsed-time motion allowance and optional IMU-rotation compensation; the
  compensation remains off by default after replay showed no stable coverage win.
  Long real-headset stalls still need verification against this current state.
- Fusion reset without a pose is covered by current `0012`: the application-output
  boundary holds the last valid device pose for at most 250 ms without tracked or
  velocity flags. Real-headset application visibility during the handoff remains
  a validation item.
- Right-hand gyro occasionally reported ~275 °/s while still in an older log.
  None of the nine current captures reproduces an isolated >100 °/s sample between
  two <15 °/s samples; causal median/mean/EMA filtering was tested and not adopted.
