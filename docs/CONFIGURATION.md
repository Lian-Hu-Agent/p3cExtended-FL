# Configuration Reference

Most settings live in **Envision** (saved to `~/.config/envision/envision.json`). Options marked **Applies live** take effect immediately while VR is running; others require restarting Monado in Envision.

> **Patch-number note:** local Monado feature numbers in this reference use the
> former pre-2026-12-22 `0001`–`0054` series; the current consolidated series is
> `monado/0001`–`0007` (see the [local patch index](../patches/local/README.md)).
> The Envision series remains `0001`–`0003`.

---

## Display & Performance
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_REFRESH_HZ` | Refresh rate (`72`, `90`, or `120` Hz where listed in headset EDID) | Headset default (`90`) |
| `XRT_COMPOSITOR_SCALE_PERCENTAGE` | Render scale (`100` = panel native resolution; `140` is very heavy) | `140` (Envision upstream) |
| `XRT_SMART_SMOOTHING` | Half-rate ATW reprojection pacer (`off`, `auto` with hysteresis, `force`) | `off` |
| `XRT_SMART_SMOOTHING_FLOW` | *(Heavily experimental)* Stage 2 optical-flow motion extrapolation on repeated frames (`1`/`0` or `0.0`–`1.0`) — **Applies live** | `0` (off) |
| `XRT_SMART_SMOOTHING_FLOW_BACKEND` | Optical-flow backend for Stage 2: `auto` (NVIDIA hardware OFA when supported, then compute), `compute`, or `nv_ofa` — **Applies live** | `auto` |
| `XRT_SMART_SMOOTHING_FLOW_FB_CHECK` | Enable forward-backward consistency and edge gating for Stage 2 optical flow, falling back to ATW on cockpits/HUDs; explicit `0`/`false`/`no`/`off` disables — **Applies live** | `1` (on) |
| `PIMAX_AUTO_COMPACT_HEADS` | Experimental: before starting VR, run `p3c-fix-heads` to compact active NVIDIA DRM heads onto adjacent heads for `2Heads1OR`; off by default | `0` |
| `PIMAX_FOV_PERCENT` | Rendered field of view (`50`–`100`, uses `triangles-custom-fov` hidden-area mask when `< 100`) | `100` |
| `PIMAX_FOV_H_PERCENT`, `PIMAX_FOV_V_PERCENT` | Override horizontal / vertical FOV independently (`50`–`100`, falls back to `PIMAX_FOV_PERCENT`) | Unset |
| `XRT_COMPOSITOR_SHARPNESS` | Contrast-adaptive luma sharpening in compositor (`0.00`–`1.00`) — **Applies live** | `0.00` |
| `XRT_COMPOSITOR_DYNAMIC_LENS` | Enable live eye-tracked Dynamic Lens Correction (`1` / `0`) — **Applies live** | `0` |
| `XRT_COMPOSITOR_GAZE_CA` | Gaze-coupled red/blue CA correction (`-1.00`–`1.00`) — **Applies live** | `0.00` |
| `XRT_COMPOSITOR_RADIAL_MTF` | Radial periphery CAS sharpening boost (`0.00`–`1.00`) — **Applies live** | `0.00` |
| `XRT_COMPOSITOR_CONTRAST` | Compositor midpoint tonal contrast (`0.50`–`1.50`) — **Applies live** | `1.00` |
| `XRT_COMPOSITOR_SATURATION` | Compositor colour saturation (`0.00`–`2.00`) — **Applies live** | `1.00` |
| `XRT_COMPOSITOR_COLOR_R`, `_G`, `_B` | Linear RGB white-balance channel gains (`0.50`–`1.50`) — **Applies live** | `1.00` |
| `PIMAX_HIDDEN_AREA` | `XR_KHR_visibility_mask` corner cutouts from `render.hidden_area` (`1` = on, `0` = off) | `1` |
| `PIMAX_HIDDEN_AREA_SCALE` | Scale factor for hidden-area corner cutouts (`0.0`–`1.5`); restart Monado | `1.0` |
| `PIMAX_DISPLAY_CONFIG` | Custom display/distortion JSON filename under `displays/` or full file path | Model default |
| `PIMAX_DISTORTION_ZOOM` | Lens magnification scale factor (`0.85`–`1.15`) | `1.00` |
| `PIMAX_CA_SCALE` | Chromatic aberration correction strength (`0.0`–`2.0`) | `1.00` |
| `PIMAX_SUBPIXEL_OFFSETS` | 6 comma-separated pixel offsets `rx,ry,gx,gy,bx,by` (`-4.0`..`4.0` px) | Unset |
| `PIMAX_GPU` | GPU vendor (`amd` for AMD; unset = NVIDIA) | NVIDIA |
| `PIMAX_BRIGHTNESS` | Panel brightness (`1`–`100`%) — **Applies live** | `100` |
| `PIMAX_LOCAL_DIMMING` | Hardware local dimming strength (`0`–`100`%, mini-LED models) — **Applies live** | `50` |
| `PIMAX_UPSCALE` | Headset-side upscaling (`1` = on, `0` = off; ignored on Crystal Super) — **Applies live** | `0` |

Do **not** set `XRT_COMPOSITOR_DESIRED_MODE`.

---

## IPD & Eye Tracking
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_IPD_MM` | Motorized lens spacing (`58.0`–`72.0` mm, or **Auto-IPD** in Envision) — **Applies live** | Unset (hardware stays put) |
| `PIMAX_IPD_OFFSET_MM` | Render-only IPD offset (`-5.0` to `+5.0` mm, adjusts world scale) — **Applies live** | `0` |
| `PIMAX_EYE_TRACKING` | Enable Tobii VR4 / XR5 eye tracking (`1` / `0`) | `1` |
| `PIMAX_EYE_SOURCE` | Tobii gaze source: `auto` uses fresh combined gaze with per-eye fallback, `combined` uses only the combined stream, `eyes` uses only the binocular per-eye mean (can reduce stream-switch jumps on XR5) | `auto` |
| `PIMAX_EYE_CALIB` | Gaze calibration coefficients written by `pimax-et-calibrate` / `fit_calib.py`: 6-parameter affine (`ay,by,cy,ap,bp,cp`) or 12-term quadratic — **Applies live** | Unset |
| `PIMAX_EYE_FLIP` | Mirror raw gaze axes (`x`, `y`, `xy`, or unset) — **Applies live** | None |
| `PIMAX_FOVEATION` | Enable gaze-steered quad views / `XR_VARJO_foveated_rendering` (`1` / `0`) | `1` |
| `P3C_VRS` | Experimental gaze-steered Vulkan VRS implicit layer for non-quad-view games (`1` enables `VK_LAYER_P3C_vrs` before starting VR) | `0` (off) |
| `P3C_VRS_INNER`, `P3C_VRS_MID` | Full-rate sharp zone and 2x2 mid-ring radii around gaze in NDC units (`0.15`–`0.60` / `0.35`–`0.90`) — **Applies live** | `0.30` / `0.55` |
| `P3C_VRS_3D_ONLY`, `P3C_VRS_MAX_2X2` | Skip VRS on passes without depth (keep 2D UI sharp); cap the outer ring at 2x2 instead of 4x4 — **Applies live** | `1` / `0` |
| `XRT_FOVEATION_INSET_DEG` | High-detail gaze inset width in degrees (`20`–`80`) | `25` |
| `XRT_FOVEATION_INSET_DENSITY_PERCENT` | Resolution inside the sharp gaze area (`50`–`200`%) | `100` |
| `XRT_FOVEATION_CONTEXT_PERCENT` | Resolution outside the sharp gaze area (`25`–`100`%) | `40` |

---

## Environment (Passthrough, Room Map & Tracking)
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_DOUBLE_TAP_PASSTHROUGH` | Toggle monochrome passthrough by double-tapping the headset (`1` / `0`) — **Applies live** | `1` |
| `PIMAX_PASSTHROUGH` | Keep tracking cameras active for passthrough even when SLAM is off (`1` / `0`) | Auto |
| `PIMAX_ROOMMAP` | Master toggle for room map anchor, frame tap, and Envision relocalization (`1` / `0`) | `1` |
| `PIMAX_ANCHOR` | Override room anchor head/controller/gaze pose offset (`1` / `0`) | Follows `PIMAX_ROOMMAP` (`1`) |
| `PIMAX_ROOMMAP_FRAMES` | Override shared-memory camera frame ring (`1` / `0`) | Follows `PIMAX_ROOMMAP` (`1`) |
| `PIMAX_ROOMMAP_BUILD` | Set `0` to skip automatic 60 s room-map build when no valid map exists | `1` |
| `PIMAX_ROOMMAP_MIN_POINTS` | Minimum triangulated 3D points required to save/keep a room map | `100` |
| `PIMAX_ROOMMAP_WAIT` | Seconds the Envision hook waits for a live `monado-service` pid in the head ring | `120` |
| `PIMAX_ROOMMAP_DRIFT_FIX` | Periodically re-recognize the saved room during VR and smoothly correct slow world translation/yaw drift (`1` / `0`). Exposed in Envision → Environment → Room & Tracking. | `1` |
| `PIMAX_ROOMMAP_DRIFT_INTERVAL_S` | Seconds between session drift checks while Monado runs (clamped 5–300). Exposed in Envision → Environment → Room & Tracking. | `30` |
| `PIMAX_ROOMMAP_BIN`, `_MAP`, `_CALIB` | Override `p3c-roommap` binary, map directory, or `calibration.json` path | Auto-resolved: `~/.local/bin/p3c-roommap` or `PATH`; `${XDG_DATA_HOME:-~/.local/share}/pimax-roommap/room`; `$XDG_RUNTIME_DIR/pimax-p3c/calibration.json` |
| `PIMAX_ROOMMAP_WIDTH`, `_DEPTH` | Envision Floor & room center Capture explicit play-area size; both must be set together, or both `0` for automatic detection. Passed as `--width` / `--depth` | `0` (automatic) |
| `PIMAX_SLAM` | Inside-out Basalt SLAM (`1` / `0`; auto-disabled with Lighthouse faceplate) | `1` |
| `PIMAX_CAMERA_HZ` | Tracking camera sensor rate (`60` = 30 Hz SLAM + 30 Hz controller IR, `50` = 25 Hz each for 50 Hz mains anti-flicker) | `60` |
| `PIMAX_LIGHTHOUSE` | Enable SteamVR Watchman tracking when a Lighthouse faceplate is attached (`1` / `0`) | `1` |

---

## Controllers & Headset Hardware
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_CONSTELLATION` | Inside-out LED controller tracking (`1` / `0`) | `1` |
| `CONSTELLATION_RAW_PEAK_FALLBACK` | Retry ordinary-search failures with secondary raw IR peaks (`1` / `0`; explicit `0` disables) | `1` |
| `CONSTELLATION_RAW_PEAK_THRESHOLD` | Secondary raw-peak grey level when fallback is enabled; ordinary blobs remain at threshold 80. Since local `0053`, a secondary peak must also exceed its 9×9 local median by 40 counts, so ambient-lit texture is not emitted as a peak | `75` |
| `CONSTELLATION_P3P_CACHE` | Reuse exact P3P results when consecutive quadruples share their first three LED/blob pairs; about 20% faster with unchanged output (`0` disables) | `1` |
| `PIMAX_CTRL_IMU_CALIBRATED` | Measured per-hand gyro bias/affine calibration; explicit `1` enables it in either tracker profile, `0` selects raw gyro; clock auto-calibration stays on | `1` for Pimax Extended; `0` for `upstream`/`stock`/`beyley` when unset |
| `PIMAX_CTRL_IMU_OFFSET_MS` | Optional fixed controller IMU-to-camera offset override (`-50`–`50` ms); unset uses the model seed and per-hand online auto-lock | Unset / automatic |
| `PIMAX_BTN_LEFT_PI`, `PIMAX_BTN_RIGHT_PI`, `PIMAX_BTN_LEFT_MENU`, `PIMAX_BTN_RIGHT_MENU` | Custom controller button actions: `none`, `screenshot`, `screenshot_double_tap`, `passthrough`, `passthrough_double_tap`, `panel_sleep`, `auto_ipd`, `mute_mic`, `mute_mic_double_tap` — **Applies live**. Right Pi defaults to `screenshot_double_tap`; the others default to `none`. Remapping Menu may break games that use it for pause | `none` except right Pi |
| `PIMAX_MIC_SOURCE` | PulseAudio/PipeWire source toggled by the `mute_mic` controller action | `@DEFAULT_SOURCE@` |
| `CONSTELLATION_TRACKER_PROFILE` | Controller tracker mode (`pimax` = Pimax Extended tuning, `upstream` / `stock` / `beyley` = upstream Beyley constellation defaults; case and surrounding whitespace are ignored) | `pimax` |
| `CONSTELLATION_EXPERIMENTAL_OPTIMIZATIONS` | Master switch for independent default-on experiments: temporal hypotheses, few-point matching, independent rescue, orientation fallback, raw-peak recovery, P3P caching, prior-lost timeout and reset-pose hold. Options already managed by `CONSTELLATION_TRACKER_PROFILE` remain exclusively under that Pimax Extended/upstream choice. `0` wins over legacy per-option `1` values; re-enabling restores normal individual overrides. Default-off experiments remain independent; restart Monado | `1` |
| `CONSTELLATION_TEMPORAL_HYPOTHESES` | Bounded IMU-carried optical candidate retries (`1` / `0`) | `1` |
| `CONSTELLATION_FEW_POINT_PRIOR` | Covariance-gated 3–4 LED prior matches (`1` / `0`; `0` = legacy ratio-only behavior) | `1` |
| `CONSTELLATION_DEEP_SEARCH_DELAY_MS` | Delay before deep search after shallow failures | `0 ms` |
| `CONSTELLATION_DEEP_SEARCH_MIN_FAILS` | Shallow failures before deep search | `1` |
| `CONSTELLATION_DEEP_SEARCH_BACKLOG_MAX_LED_DEPTH` / `_BLOB_DEPTH` | Reduced deep-search LED/blob limits used for the slow pass after a queued slowly processed sample was superseded (`0048`) | `5 / 5` |
| `CONSTELLATION_SLOW_BACKLOG_FORCE` | Deterministic verification switch that forces the reduced-depth backlog pass without waiting for a queue drop (`0048`) | `0` |
| `CONSTELLATION_PRIOR_LOST_TIMEOUT_MS` | Optical-fix gap after which per-frame gate-sigma inflation starts; `0` disables inflation | `1000 ms` |
| `CONSTELLATION_ORIENTATION_FALLBACK` | Internal long-gap recovery: keep a gyro-only orientation fallback across fusion resets and use it to corroborate prior-less re-acquisition after the prior-lost timeout; explicit `0` disables it and restores the old path. Since `0045` the fallback is not exposed until the device has had a fused prior, so an uncorroborated first pose cannot veto honest solves. Since `0008`, a full-quality solve confirmed over independent exposures after `CONSTELLATION_ESCAPE_STUCK_S` can bypass the stale fallback and no-prior ceiling. Since `0011`, its cumulative gyro travel since the last accepted pose also lets a high-quality fast-swing re-acquisition enter independent-exposure confirmation before the stuck timer | `1` |
| `CONSTELLATION_ORIENTATION_FALLBACK_GAP_MS` | Maximum IMU silence or query age before the orientation fallback is discarded as stale (`0` disables the bound); longer gaps leave recovery to the optical path | `250 ms` |
| `CONSTELLATION_ORIENTATION_FALLBACK_MAX_AGE_MS` | Maximum time since the orientation fallback's last accepted optical anchor before it stops vetoing (`0` disables the bound); an expired fallback still corroborates positive recovery checks while its IMU stream is continuous, and an accepted solve refreshes the anchor | `15000 ms` |
| `CONSTELLATION_RESCUE_MIN_FINAL_BLOBS` | Minimum finally reassociated LEDs for independent rescue; ordinary optical paths are unchanged. The stuck rescue after a prior lockout (`ESCAPE_STUCK_S`, ignore-IMU) accepts at least five when this is set higher (`0045`); since `0008` the same stuck rescue also becomes eligible after that long an unresolved pending confirmation | `6` |
| `CONSTELLATION_ESCAPE_STUCK_S` | Time without an accepted pose, or with unresolved pending jump confirmation, before prior-independent rescue may ignore the IMU and, for a prior-less high-quality confirmed solve, bypass the stale fallback/no-prior ceiling (`0` disables both; `0008`). Since `0011`, a separately confirmed fast-swing high-quality solve can bypass the stale absolute residual before this timer; the timer remains the general fallback | `2 s` |
| `CONSTELLATION_JUMP_SCALE_SPEED_CM_S` / `_RATE_DEG_S` | Plausible hand speed/rate for time-scaled jump limits; since `0008` also the dynamic agreement allowance while re-acquiring, with the pair timestamp difference capped at 50 ms and the extra allowance capped at `CONSTELLATION_JUMP_CONFIRM_CM` / `CONSTELLATION_JUMP_SCALE_MAX_DEG` (`0` restores the old 300 cm/s / 360°/s agreement) | `800 cm/s` / `2000°/s` |
| `CONSTELLATION_MULTICAM_MAX_REPROJ_PX` | Ordinary same-exposure cross-camera seed RMS limit | `9 px` |
| `CONSTELLATION_MULTICAM_JOINT_MAX_REPROJ_PX` | Per-view RMS limit after joint same-exposure refinement | `6 px` |
| `CONSTELLATION_MULTICAM_JOINT_SPARSE_MAX_BLOBS` | Per-view sparse candidate limit for joint recovery without an accepted full pose | `4` |
| `CONSTELLATION_PRIOR_GATE_DEG` / `_CM` | Base prior-gate angle/distance; covariance-scaled bounds remain `50° / 45 cm` | `40° / 40 cm` |
| `CONSTELLATION_FUSION_REANCHOR_CM` / `_DEG` | Internal disabled-by-default experiment: request the existing ordered fusion reset once per exposure when an accepted continuous-tracking in-gate correction or drift recovery exceeds the fused prior by more than this distance/angle (`0` disables either axis). Replay rejected 10–40 cm thresholds for reset cascades; the 200 cm / 0° defaults preserve pre-0044 behavior | `200 cm / 0°` |
| `CONSTELLATION_MATCH_GAP_AMBIGUITY_PERCENT` | Reject a gap lock when the second-best run is within this margin; `0` = best run wins, `2` = pre-0017 default | `5` |
| `CONSTELLATION_ADAPTIVE_COAST` | Capture coast damping once per stale interval: the slow damping below the slow-speed threshold, otherwise the configured `CONSTELLATION_DEAD_RECKON_DAMP_S`; `0` restores fixed damping | `1` |
| `CONSTELLATION_DEAD_RECKON_DAMP_S` | Base/moving-hand coast time constant; the full-IMU hold starts at `CONSTELLATION_MAX_DEAD_RECKON_S=0.20 s` and a fast-rotating stale interval can extend it to `CONSTELLATION_DEAD_RECKON_FAST_S` | `0.75 s` |
| `CONSTELLATION_DEAD_RECKON_FAST_S` | Full-IMU integration window granted once per stale interval when the calibrated gyro rate at the end of the base window exceeds `CONSTELLATION_DEAD_RECKON_FAST_GYRO_RAD_S`; a value not greater than the base window disables the extension (`0047`) | `0.5 s` |
| `CONSTELLATION_DEAD_RECKON_FAST_GYRO_RAD_S` | Calibrated gyro angular-rate threshold that grants the fast dead-reckon extension (`0047`) | `0.1 rad/s` |
| `CONSTELLATION_DEAD_RECKON_SLOW_SPEED_M_S` / `_SLOW_DAMP_S` | Initial stale speed below which the slow damping is captured, and that damping | `0.1 m/s` / `0.05 s` |
| `CONSTELLATION_DEAD_RECKON_MIN_CM` / `_MAX_CM` | Speed-adaptive coast distance bounds, also used as the full-IMU optical-loss hard limit (`0054` raised the defaults from 5/100); `_MAX_CM=0` disables the clamp | `25 / 250 cm` |
| `CONSTELLATION_DEAD_RECKON_LIMIT_SCALE` | Fraction of `speed * tau` allowed by the stale coast bound; `0.5` restores the previous half-distance bound | `1.0` |
| `CONSTELLATION_TRACKED_GRACE_S` | Time past `CONSTELLATION_MAX_DEAD_RECKON_S` that `POSITION_TRACKED` is kept while the coast stays credible; `0` clears it with the hold | `5.0 s` |
| `PIMAX_STICK_DEADZONE` | Thumbstick center dead zone (`0`–`50`%) — **Applies live** | `0` |
| `PIMAX_CTRL_SMOOTHING` | Velocity-adaptive One-Euro smoothing of controller output poses; raw steps over 20 cm or 1 rad are held until the same pose persists for 20 ms instead of snapping immediately. Invalid tracking outputs and query gaps over 250 ms no longer bypass this confirmation, and pending candidates expire after 250 ms (`0` disables the filter) | `1` |
| `PIMAX_HAPTIC_INTENSITY` | Controller vibration gain (`0.0` = muted, `1.0` = stock, up to `1.5` = 150%) — **Applies live** | `1.0` |
| `PIMAX_VOLUME_KEYS` | Use headset volume buttons for system audio volume (`1` / `0`) — **Applies live** | `1` |
| `PIMAX_AUDIO_OUTPUT`, `PIMAX_AUDIO_INPUT` | Auto-switch default audio sink/source while VR is running (`headset` or device name) | Unset |
| `PIMAX_LENS_SEP_MM` | Override optical distortion lens-centre spacing (`60.0`–`76.0` mm; Crystal Super measured `68.81`) | Headset default |

The tracking variables above are read by the service, so restart Monado after
changing them. `CONSTELLATION_DEEP_SEARCH_DELAY_MS=200` and
`CONSTELLATION_DEEP_SEARCH_MIN_FAILS=2` remain valid explicit values. The measured
left/right sample intervals remain in use even when the stock/upstream profile
disables fixed gyro calibration by default.

Envision patch `0001` does not carry the retired Lab menu. Existing
experimental values remain in the configuration and retain their driver defaults.
Patch `0003` adds **Experimental tracking optimizations** under **Controllers →
Settings → Controller tracker**. It defaults on, writes `0` when disabled and
removes the master override when re-enabled. It controls only independent
default-on experiments; options already managed by Pimax Extended remain under
**Controller tracker**. Default-off options such as
`CONSTELLATION_ASSOC_RADIUS_PX`, `CONSTELLATION_FAST_ICP_REFINE`, `CONSTELLATION_JUMP_IMU_COMPENSATE`,
`CONSTELLATION_GAP_CLUSTER_PX` and `CONSTELLATION_DROPOUT_TRACE` remain
independent opt-in environment variables.

Timeout inflation is gradual: only after the gap is strictly greater than the
configured timeout does the driver add `+30°/s` rotation and `+50 cm/s` position
to the per-frame gate sigmas. The IMU vetoes stand down when rotation sigma
exceeds `CONSTELLATION_JUMP_IMU_MAX_SIGMA_DEG` (default `10°`). This does not
modify Ceres covariance or immediately discard the prior at the timeout boundary.

Effective environment precedence is **selected profile > global preferences >
inherited session**. Existing managed values in a custom profile remain visible
and can be kept or deleted; Envision does not silently remove them. Adding or
editing managed keys in the generic profile editor is blocked. For settings
exposed on the global Pimax pages, first delete the profile override, then change
the global value. Experimental keys formerly in Lab remain included in managed-key
handling and start-up auditing; set them through `global_preferences.env_vars` in
`~/.config/envision/envision.json` when needed.

Continuously tracked orientation-verified translation recoveries more than
twice `CONSTELLATION_PRIOR_GATE_MAX_CM` (90 cm at defaults) away from a plausible
fused prior must agree across independent exposures before moving the device;
re-acquisition after a real gap and recovery from a prior that has already
flown beyond twice arm's reach remain immediate. This guard uses existing
options and adds no new environment variable.

---

## Full-body tracking (SolarXR / SlimeVR)
Start SlimeVR Server v0.14.0+ **before** Monado so its `SlimeVRRpc` and `SlimeVRInput` sockets exist; restart Monado after SlimeVR starts or stops (hot-plug is not supported). Without SlimeVR, the service logs a socket-path warning and starts normally without SolarXR devices. Monado feeds the headset and controllers to SlimeVR and exposes its synthetic trackers (or physical/raw trackers with `SOLARXR_RAW_TRACKERS=1`) as generic tracker devices plus `XR_FB_body_tracking` / `XR_META_body_tracking_full_body` body joints. Restart Monado after changing these variables.

| Variable | Meaning | Default |
|---|---|---|
| `SOLARXR_LOG` | SolarXR driver log level (`trace`, `debug`, `info`, `warn`, `error`); `debug` logs feeder device registration and removed devices | `info` |
| `SOLARXR_RAW_TRACKERS` | Expose SlimeVR's physical/raw tracker devices instead of its solved synthetic trackers (`1` / `0`) | `0` |
| `SOLARXR_STARTUP_TIMEOUT_MS` | How long Monado waits for SlimeVR's initial data-feed response while creating devices; on timeout or missing socket SolarXR devices are skipped for this service run | `4000` |
| `SOLARXR_SYNC_PERIOD_MS` | Minimum interval requested from SlimeVR between data-feed updates; fixed-rate sync lowers tracking latency | `1` |
