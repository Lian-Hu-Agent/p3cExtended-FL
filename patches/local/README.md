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

The Monado series is consolidated into seven net-change patches (`0001`–`0007`),
applied in filename order on top of Monado commit
`47273a9d8e0c5a76e569695943db7a0ba404eff6`. This replaces the former 54-patch
`0001`–`0054` series without changing the final source tree, tests or defaults.
The later `0008`–`0011` patches apply in order on top of `0001`–`0007`.
The feature notes and tunables below retain their former feature-era patch
numbers; use this table for the current files.

| Patch | Contents |
|---|---|
| `0001-constellation-core-recovery.patch` | Constellation tracking, jump/escape guards, blob ownership, rescue and recovery, dead reckoning, diagnostics, profiling and P3P caching. |
| `0002-constellation-recovery-and-tuning.patch` | Post-core Constellation tracking changes: fast-motion recovery (deep search, temporal hypotheses, few-point matching and staged rescue); joint and sparse same-exposure multiview recovery; prior-lost timeout inflation and untrusted-prior recovery handoff; orientation-only gyro fallback across fusion resets with IMU-gap and optical-anchor expiry, positive corroboration, uncertain/untrusted-prior flip guards, fallback-gated rescue/re-acquisition and uncorroborated-seed handling; rescue thresholds and slow-queue throttle; multiview, prior-gate and gap-ambiguity tuning; rescue thread safety; raw-peak default/local-contrast gate; adaptive fast dead reckoning, reduced damping and optical-loss continuation bounds; ordered fusion resets/barriers with stale-solve and stale-finalize rejection and fresh-recovery coast clearing; re-acquisition/jump-confirmation gaps and far-re-acquisition fusion reseed; tracker-side experimental master switch, reset diagnostics and the disabled fusion-reanchor experiment. |
| `0003-clock-tracking-and-holdoff.patch` | Current-timeline clock conversion during skew-reset holdoff, delayed HMD report mapping without raising the shared estimate, confirmed device-clock discontinuity rebasing, skew-window publication and `skew_tracker.rs` updates. |
| `0004-slam-calibration-and-prediction-bounds.patch` | Calibrated SLAM dead-reckoning prediction FIFOs, corrected Pimax Basalt bias sign, reset-episode world-anchor hold and grace drift check, gravity-referenced runaway-watchdog acceleration, bounded pose prediction and linear-velocity caps. |
| `0005-solarxr-load-driver.patch` | SolarXR IPC driver builder wiring for the legacy, Lighthouse, Rift S, SteamVR, WMR, simulated and Rust Pimax builders, plus feeder registration/cleanup and driver linkage. |
| `0006-pimax-p3c-driver-and-output.patch` | Pimax P3C driver capture and runtime, including haptics and calibrated grip, camera/exposure/IR frame tap, blob/raw-peak threshold, calibrated controller IMU, controller status-session recovery, delayed-HMD clock report handling, reset pose hold, output pose/jump guards and diagnostics/tracing, rate-limited corrections, master-switch Rust controls and bounded relation-history queries/tracked-bit handling. |
| `0007-constellation-tests-and-replay.patch` | Constellation recovery, few-point, multiview, raw-peak, temporal-hypothesis and deterministic replay coverage, clock and inertial-calibration test suites, and `tests/CMakeLists.txt` wiring. |
| `0008-constellation-reacquisition-latency.patch` | Re-acquisition latency: unresolved pending jump confirmation becomes eligible for the existing stuck rescue after `ESCAPE_STUCK_S`; re-acquiring pending comparisons use the configured fast-hand speed/rate limits with a 50 ms/capped allowance; and a high-quality (≥6 matched blobs, RMS ≤1.5 px, within arm's reach) full pose confirmed over independent exposures after a prior-less gap of at least `ESCAPE_STUCK_S` can bypass the stale orientation-fallback residual and no-prior 90° ceiling. Fused-prior rules (including untrusted/timeout-inflated priors) and all anti-steal, cross-model, cross-camera and head-hard-limit guards remain in force; no new environment variable. |
| `0009-anchor-smooth-drift-rebase.patch` | Room-anchor smooth rebase: parse an optional `smooth 1` line in `pimax-anchor.offset`; blend a marked update from the visible previous offset to the new target at ≤0.15 m/s and ≤6°/s (minimum 0.5 s) with shortest-path slerp and mid-blend retargeting for head, controllers and gaze; keep startup/manual/legacy files immediate and keep recording raw pre-offset head poses for the next room relocalization. Add Rust parsing/blend/retarget tests. |
| `0010-roommap-exposure-time-frame-pose.patch` | Frame tap version 2 carries the raw SLAM head pose queried at the image's exposure timestamp in each slot (flags bit 0 marks it valid). Roommap live drift checks use this pose directly instead of a nearest head-ring sample, removing motion-dependent millisecond pairing error. |
| `0011-constellation-fast-swing-reacquire.patch` | Fast-swing re-acquisition evidence: the orientation fallback records cumulative calibrated gyro rotation since the last accepted optical anchor (time-bounded query, invalidated on IMU gaps). A high-quality re-acquiring solve (≥6 blobs, RMS ≤1.5 px, within arm's reach) after at least `JUMP_GYRO_AGREE_DEG` of rotation and with stale-prior residual ≤ `JUMP_NO_PRIOR_MAX_DEG` can enter independent-exposure confirmation even with a fused prior; two (or the existing three) exposures must agree on position and on optical relative rotation within `JUMP_GYRO_AGREE_DEG`. Only after that confirmation may it bypass the stale absolute residual and reset fusion before seeding. Single exposures, >90° residuals, relative-rotation mismatches, low-quality/ownership/head-limit failures and the legacy 2 s rescue path are unchanged; no new environment variable. |

The complete `0001`–`0007` series applies in order to clean exports of the pin above;
its final tree is `5c1dd442788035a7e49b715daa4200fe8fb5d3e4`. On the previous baseline
(`61fda93d0408b34dc9f756e9c280c582858d9ba8`) the consolidated series' final tree
`852fe54a30759d3826c7b0957284a7b68d2c2892` was byte-identical to the former
`0001`–`0054` chain. This consolidation changed only patch packaging and
documentation, not source code, tests, defaults or environment variables. Per-feature
verification history, hashes and replay evidence remain in `记录.md`,
`追踪测试结果.md` and the historical notes below. The Envision `0001`–`0004` and
Basalt `0001` series are unchanged.

## Feature notes

Patch identifiers in the historical feature notes and tunables below use the
pre-consolidation series numbering (including the former Monado `0001`–`0054`
files consolidated into `0001`–`0007` above); the feature behaviour,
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

The standalone series applies on top of upstream commit `6f2610737e92c0d54ead2a1eac0cbd39b8a63733`
from `DByte308/envision-p-3-c-extended`. It was consolidated from the former
`0001–0014` series to four net-change patches: the retired Lab menu's
add-then-remove UI churn is folded out, and historical sections below keep the
old numbers.

| Patch | What it does |
|---|---|
| `0001` | Consolidated UI, environment and localization base: effective-environment precedence (selected profile > global preferences > inherited session) with profile-shadowing warnings, managed experimental-key registration/audit, and the application-wide Simplified Chinese catalog including the remaining Pimax, optical-flow, VRS and room-setup strings (814 translated messages). The Lab menu is not present; driver defaults, saved values and start-up audits remain. |
| `0002` | Adapt upstream's `Floor & room center` Capture to the configured binary/map/calibration paths, keep a local Relocalize action (`live-apply --apply`) in Environment → Room & Tracking through JobWorker with progress/results and duplicate-run protection, and add optional play-area width/depth inputs beside the Capture passed as `--width`/`--depth`. Both zero preserves automatic detection; positive 0.3–50 m values must be supplied together. Includes command/GTK regressions and Chinese translations. |
| `0003` | Add “实验性追踪优化” below Controllers → Settings → Controller tracker. The default-on switch writes `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS=0` when disabled and removes the override when re-enabled. It controls only independent default-on experiments through Monado `0028`; Pimax Extended-managed options remain under Controller tracker. Default-off experiments, individual values and the tracker profile stay independent. The same-thread GTK regression covers both switch transitions, value/profile preservation and the existing room-map action; managed-key registration and Simplified Chinese translations are included. |
| `0004` | Session drift follower and GUI: after the startup room-map `live-apply` succeeds, keep checking the saved map every `PIMAX_ROOMMAP_DRIFT_INTERVAL_S` (default 30 s, 5–300) with `--seconds 2 --min-frames 3 --min-correction-cm 3 --min-correction-deg 0.5 --max-correction-cm 300 --max-correction-deg 45` until Monado exits; `PIMAX_ROOMMAP_DRIFT_FIX=0` disables it. Environment → Room & Tracking gains **Correct world drift during use**, **Drift correction interval (s)** and a **Last drift correction** status row, with managed-key registration, hook-log summary parsing, throttled failure logs and Simplified Chinese translations. |

The final `0001–0004` series applies patch by patch on the pin above. Direct
`cargo test --offline` passes 37/37 on the final tree, and the changed files match
the independently applied chain byte-for-byte. `msgfmt --check` passes with the
translations. `0001–0003` reproduce the previous consolidated tree byte-for-byte;
`0004` adds the live drift follower and GUI.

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
| `CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS` | 15000 | maximum time since the fallback's last accepted optical anchor before it stops vetoing; an expired fallback still corroborates positive recovery checks while its IMU stream is continuous (0026, 0030; 0 disables the bound). A prior-less, full-quality solve confirmed over independent exposures after `ESCAPE_STUCK_S` can bypass this fallback and the no-prior ceiling (0008) |
| `CONSTELLATION_JUMP_IMU_WINDOW_S` | 0 | veto window, 0 = always |
| `CONSTELLATION_JUMP_CONFIRM_CM` / `_DEG` | 25 / 25 | hold a step this large |
| `CONSTELLATION_JUMP_AGREE_CM` / `_DEG` | 5 / 5 | second-exposure agreement; while re-acquiring, the dynamic hand-motion allowance uses `JUMP_SCALE_SPEED_CM_S` / `JUMP_SCALE_RATE_DEG_S` with `dt <= 50 ms`, capped at `JUMP_CONFIRM_CM` / `JUMP_SCALE_MAX_DEG` (0008) |
| `CONSTELLATION_JUMP_GYRO_AGREE_DEG` | 30 | confirmed jump must match the gyro |
| `CONSTELLATION_JUMP_IMU_COMPENSATE` | 0 | propagate only pending-jump gyro rotation between exposures (0058) |
| `CONSTELLATION_JUMP_SCALE_MAX_DEG` | 60 | cap on the time-scaled limit |
| `CONSTELLATION_JUMP_SCALE_SPEED_CM_S` | 800 | jump-limit translation rate; also the re-acquisition agreement speed (0008) |
| `CONSTELLATION_JUMP_SCALE_RATE_DEG_S` | 2000 | jump-limit rotation rate; also the re-acquisition agreement rate (0008) |
| `CONSTELLATION_JUMP_NO_PRIOR_MAX_DEG` | 90 | bound a jump with no prior (0 = unbounded); a confirmed high-quality prior-less re-acquisition after `ESCAPE_STUCK_S` can bypass it (0008) |
| `CONSTELLATION_JUMP_EXCLUDE_CM` | 6 | refuse a landing this close to the other hand |
| `CONSTELLATION_JUMP_FAR_MIN_LEDS` | 6 | far solves below this need a third exposure |
| `CONSTELLATION_HEAD_MAX_CM` | 130 | "far" from the origin |
| `CONSTELLATION_HEAD_HARD_MAX_CM` | 300 | unconditional arm's reach |
| `CONSTELLATION_MAX_REPROJ_PX` | 7 | solve RMS limit |
| `CONSTELLATION_PRIOR_GATE_DEG` / `_CM` | 40 / 40 | base prior gate; covariance-scaled bounds remain 50° / 45 cm (0016) |
| `CONSTELLATION_PRIOR_GATE_TILT_DEG` | 30 | gravity-aligned tilt gate |
| `CONSTELLATION_ESCAPE_STUCK_S` | 2 | rescue without the IMU after this; also the age after which an unresolved pending confirmation may run the stuck rescue and a prior-less confirmed re-acquisition may bypass the fallback/no-prior ceiling (0008; 0 disables both) |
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
   (`47273a9d8e0c5a76e569695943db7a0ba404eff6`):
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
