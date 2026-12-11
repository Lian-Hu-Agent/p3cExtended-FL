# Local patches

`main` carries the downstream fixes directly (single-branch model): it is upstream
`DByte308/p3cExtended` plus these patch files. Syncing upstream is a normal merge
into `main`, and `patches/local/` must survive it. Do **not** adopt upstream's
tree with `git read-tree --reset upstream/main` — it deletes this directory.

The packaging PKGBUILD applies these on top of the pinned fork checkouts, in name
order, and aborts if one does not apply:

- `patches/local/monado/*.patch` applies to the Monado fork checkout.
- `patches/local/envision/*.patch` applies to the Envision fork checkout the same way.

## Consolidated Monado series

The former 57-file Monado series is consolidated into eight patches, followed by
subsequent numbered fixes, applied in filename order on top of Monado commit
`827b103c24f82f45528493396d9b4b3606c4de14`:

| Patch | Contents |
|---|---|
| `0001-constellation-core-recovery.patch` | Constellation tracking, jump/escape guards, blob ownership, rescue and recovery, dead reckoning, diagnostics, profiling and P3P caching. |
| `0002-pimax-p3c-capture-and-runtime.patch` | Pimax P3C haptics and calibrated grip, visual/IR capture and runtime diagnostics, and head-anchor publication. |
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
| `0014-constellation-adaptive-tracking-tuning.patch` | Raise independent rescue to six final blobs, scale Pimax gyro noise densities by 0.75 in production/replay, and capture speed-adaptive coast damping once per stale interval: 0.05 s below 0.1 m/s, otherwise the configured 0.20 s default. `CONSTELLATION_ADAPTIVE_COAST=0` restores fixed damping. Static and dynamic occlusion replay plus the full-chain build/tests are recorded in `追踪测试结果.md`. |

The complete `0001–0014` series has been applied in order to a clean export of
the pin above; the independently applied and built tracker sources match.
The earlier complete `0001–0012` tree passed the Pimax Rust suite **47/47**,
including the four `0006` clock tests and the two `0012` reset-hold tests.
`0013` changes only an existing C++ numeric default, not the Rust sources.
The `0012` controller source also matched the shared-tree source used to rebuild
`monado-service` and pass `constellation|clock` 7/7. The final `0013` C++
service/build/test and replay evidence is recorded in `追踪测试结果.md`.

The earlier full-chain `0001–0011` C++ build passed recovery 6 cases/66 assertions,
clock 4 cases/26,539 assertions, and `constellation|clock` 7/7. The timeout/handoff
scenario went from 15/16 assertions on the unfixed runtime to 18/18 after the fix.

This full-chain verification is separate from the shared `src/monado` development
checkout: the 2026-12-11 audit found three files there still missing `0006`. M3 did
not edit that shared checkout, so neither its old binaries nor its old 7/7 result
prove that the complete patch series was built. The patch series itself includes
`0006` and applies completely.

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

The standalone series applies on top of upstream commit `11a288c429d7086350f93014cb15e5f4deb523f7`
from `DByte308/envision-p-3-c-extended`. The first five patches replay every additional
code change needed to reconstruct the UI state previously identified by local
commit `1783c7c`; the upstream base already includes the Min SLAM landmark-distance
setting, so that change is not duplicated. `0006` and `0007` are subsequent tracking
controls, with the final audit fixes rebuilt into the series below.

| Patch | What it does |
|---|---|
| `0001` | Replay `3018631`: add the controller tracking lab with a Chinese toggle. Final defaults match the driver: temporal hypotheses/few-point prior `1`, deep-search delay/min-fails `0/1`; explicit 200/2 is saved rather than treated as unset. |
| `0002` | Replay `ef2b244` and fix effective-environment handling: selected profile > global preferences/Lab > inherited session. Existing managed profile overrides stay visible and deletable; new/edit attempts are blocked with a warning to remove the override before using the global Pimax page. |
| `0003` | Replay `469cce0`: add application-wide Simplified Chinese translation, message catalog and translation maintenance updates. |
| `0004` | Replay `cf7d80c`: add the raw-peak threshold editor to the tracking lab, including its option-list regression test. |
| `0005` | Replay `17f6b7d`: add the P3P result-cache toggle, register it as a managed environment variable, and cover it with an option-list regression test. |
| `0006` | Add the `PIMAX_CTRL_IMU_CALIBRATED` controller-IMU calibration switch to Lab. It displays the profile-aware default (Pimax Extended 1; upstream/stock/beyley 0), always writes explicit 0/1, and has option-list/default regressions. |
| `0007` | Add the existing `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` control (default 1000 ms, UI 0–5000, 0 off) with gradual-inflation wording. A shared Lab-key list automatically manages/audits every Lab option, including this one. |

The final series was checked and actually applied patch by patch on the pin above.
The resulting Git tree was `4ba48d81a957625dd9aee29e0923fd152a5e37ac`, identical
to the source tree where direct `cargo test --offline` passed 37/37. `0003` was
unchanged; `0004`/`0005` were only re-exported with preceding context. The later
IMU-tool R2 change did not alter Envision and did not rerun this Cargo validation.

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
| `CONSTELLATION_JUMP_IMU_DEG` | 60 | gyro veto angle |
| `CONSTELLATION_JUMP_IMU_MAX_SIGMA_DEG` | 10 | both gyro vetoes skipped above this prior sigma |
| `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` | 1000 | optical-fix gap before per-frame gate-sigma inflation starts (0010; 0 = off; +30°/s and +50cm/s after the boundary, veto ends only above the 10° rotation-sigma confidence bound) |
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
| `CONSTELLATION_PRIOR_GATE_DEG` / `_CM` | 25 / 25 | prior gate |
| `CONSTELLATION_PRIOR_GATE_TILT_DEG` | 30 | gravity-aligned tilt gate |
| `CONSTELLATION_ESCAPE_STUCK_S` | 2 | rescue without the IMU after this |
| `CONSTELLATION_ESCAPE_MAX_CM` | 60 | re-anchor distance |
| `CONSTELLATION_ESCAPE_MAX_DEG` | 0 | 0 = follow `JUMP_IMU_DEG` |
| `CONSTELLATION_ESCAPE_MIN_BLOBS` / `_MAX_REPROJ_PX` | 4 / 3 | escape quality |
| `CONSTELLATION_ESCAPE_HOLD_S` | 5 | relax quality after this |
| `CONSTELLATION_ESCAPE_COOLDOWN_S` | 3 | between re-anchors |
| `CONSTELLATION_MATCH_GAP_TOL_PERCENT` | 25 | gap-lock tolerance |
| `CONSTELLATION_MATCH_GAP_AMBIGUITY_PERCENT` | 2 | reject a lock when the second-best gap run is this close (0 = best wins) |
| `CONSTELLATION_CROSS_CAMERA_GATE` | 1 | same-exposure cross-camera consistency (0 = off) |
| `CONSTELLATION_CROSS_CAMERA_MAX_CM` / `_DEG` | 15 / 30 | pose disagreement that triggers cross-camera validation |
| `CONSTELLATION_CROSS_CAMERA_MARGIN_PX` | 2 | RMS margin when deciding whether the other camera's pose also fits |
| `CONSTELLATION_CROSS_MODEL_MARGIN_PX` | 2 | mirror model must win by this |
| `CONSTELLATION_RESCUE_SEARCH` | 1 | prior-independent rescue |
| `CONSTELLATION_RESCUE_MAX_CANDIDATES` | 3 | PnP calls per refusal |
| `CONSTELLATION_RESCUE_WEAK_BLOBS` | 6 | run the rescue below this |
| `CONSTELLATION_RESCUE_MARGIN_PX` | 2 | |
| `CONSTELLATION_RESCUE_MAX_PER_S` | 20 | |
| `CONSTELLATION_RESCUE_MIN_FINAL_BLOBS` | 6 | minimum finally reassociated blobs for an independent rescue; 5 restores the previous default (0014), 4 the pre-0013 default |
| `CONSTELLATION_ADAPTIVE_COAST` | 1 | capture damping once per stale interval: 0.05 s below 0.1 m/s, otherwise `DEAD_RECKON_DAMP_S` (0.20 s); 0 restores fixed damping (0014) |
| `CONSTELLATION_DEAD_RECKON_MIN_CM` / `_MAX_CM` | 5 / 15 | speed-adaptive coast radius; `_MAX_CM=0` disables the clamp |
| `CONSTELLATION_RAW_PEAK_THRESHOLD` | 75 | raw-peak fallback pixel threshold (0057); `0` = default |
| `PIMAX_ROOMMAP_IR_FRAMES` | 0 | IR frame tap (0004) |
| `CONSTELLATION_SLOW_PROFILE` | 0 | per-stage slow-path profiling (0054) |
| `CONSTELLATION_P3P_CACHE` | 0 | reuse P3P results when only the fourth pair changes (0055) |
| `CONSTELLATION_DEEP_SEARCH_DELAY_MS` / `_MIN_FAILS` | 0 / 1 | deep search starts after the first shallow failure (0005) |
| `CONSTELLATION_TEMPORAL_HYPOTHESES` | 1 | bounded IMU-carried optical candidate retries (0005) |
| `CONSTELLATION_FEW_POINT_PRIOR` | 1 | well-spread 3–4 LED matches still require the covariance gate (0005; 0 = legacy) |
| `CONSTELLATION_RESCUE_AFTER_SLOW_FAILURE` | 1 | strict independent rescue after slow-search failure (0005) |
| `CONSTELLATION_RESCUE_CANDIDATE_GUARDS` | 1 | per-candidate ownership and freshness checks (0005) |
| `CONSTELLATION_MULTICAM_JOINT` | 1 | joint same-exposure refinement after the ordinary cross-camera seed is refused (0007) |
| `CONSTELLATION_MULTICAM_JOINT_MIN_BLOBS` | 1 | current-view minimum; a single ray requires a full sibling view and >=5 total points (0007; 2 = stricter) |
| `CONSTELLATION_MULTICAM_JOINT_MAX_REPROJ_PX` | 3 | maximum per-view RMS after joint refinement (0007) |
| `CONSTELLATION_MULTICAM_JOINT_SPARSE` | 1 | joint recovery when neither camera has an accepted full pose (0008) |
| `CONSTELLATION_MULTICAM_JOINT_SPARSE_MAX_BLOBS` | 3 | per-view sparse candidate limit (0008; 4 was also replay-tested) |
| `PIMAX_CTRL_IMU_CALIBRATED` | Pimax 1; upstream/stock/beyley 0 when unset | measured per-hand gyro bias/affine calibration (0009); explicit 1 enables either profile, 0 selects raw gyro; measured sample intervals remain in use |

## Adding a patch

1. Take the next free number; never renumber existing files (the history and this
   index refer to them). Order matters: the PKGBUILD applies them by name.
2. Verify on a clean worktree of the pinned Monado
   (`827b103c24f82f45528493396d9b4b3606c4de14`):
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
