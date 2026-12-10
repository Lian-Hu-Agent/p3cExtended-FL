# Configuration Reference

Most settings live in **Envision** (saved to `~/.config/envision/envision.json`). Options marked **Applies live** take effect immediately while VR is running; others require restarting Monado in Envision.

---

## Display & Performance
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_REFRESH_HZ` | Refresh rate (`72`, `90`, or `120` Hz where listed in headset EDID) | Headset default (`90`) |
| `XRT_COMPOSITOR_SCALE_PERCENTAGE` | Render scale (`100` = panel native resolution; `140` is very heavy) | `140` (Envision upstream) |
| `XRT_SMART_SMOOTHING` | Half-rate ATW reprojection pacer (`off`, `auto` with hysteresis, `force`) | `off` |
| `XRT_SMART_SMOOTHING_FLOW` | *(Heavily experimental / currently buggy)* Optical-flow motion extrapolation on repeated frames (`1`/`0` or `0.0`–`1.0`; can cause wavy/stretched UI and pulsing) — **Applies live** | `0` (off) |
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
| `PIMAX_EYE_CALIB` | 6-parameter affine gaze calibration (`ay,by,cy,ap,bp,cp` written by `pimax-et-calibrate`) — **Applies live** | Unset |
| `PIMAX_EYE_FLIP` | Mirror raw gaze axes (`x`, `y`, `xy`, or unset) — **Applies live** | None |
| `PIMAX_FOVEATION` | Enable gaze-steered quad views / `XR_VARJO_foveated_rendering` (`1` / `0`) | `1` |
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
| `PIMAX_ROOMMAP_BIN`, `_MAP`, `_CALIB` | Override `p3c-roommap` binary, map directory, or `calibration.json` path | Auto-resolved |
| `PIMAX_SLAM` | Inside-out Basalt SLAM (`1` / `0`; auto-disabled with Lighthouse faceplate) | `1` |
| `PIMAX_CAMERA_HZ` | Tracking camera sensor rate (`60` = 30 Hz SLAM + 30 Hz controller IR, `50` = 25 Hz each for 50 Hz mains anti-flicker) | `60` |
| `PIMAX_LIGHTHOUSE` | Enable SteamVR Watchman tracking when a Lighthouse faceplate is attached (`1` / `0`) | `1` |

---

## Controllers & Headset Hardware
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_CONSTELLATION` | Inside-out LED controller tracking (`1` / `0`) | `1` |
| `PIMAX_CTRL_IMU_CALIBRATED` | Measured per-hand gyro bias/affine calibration (`1` = calibrated, `0` = raw gyro); clock auto-calibration stays on; stock/upstream ignores it; in Envision **Environment → Lab** | `1` for the Pimax profile |
| `PIMAX_CTRL_IMU_OFFSET_MS` | Optional fixed controller IMU-to-camera offset override (`-50`–`50` ms); unset uses the model seed and per-hand online auto-lock | Unset / automatic |
| `CONSTELLATION_TRACKER_PROFILE` | Controller tracker mode (`pimax` = Pimax Extended tuning, `upstream` / `stock` / `beyley` = unmodified upstream Beyley constellation) | `pimax` |
| `PIMAX_STICK_DEADZONE` | Thumbstick center dead zone (`0`–`50`%) — **Applies live** | `0` |
| `PIMAX_HAPTIC_INTENSITY` | Controller vibration gain (`0.0` = muted, `1.0` = stock, up to `1.5` = 150%) — **Applies live** | `1.0` |
| `PIMAX_VOLUME_KEYS` | Use headset volume buttons for system audio volume (`1` / `0`) — **Applies live** | `1` |
| `PIMAX_AUDIO_OUTPUT`, `PIMAX_AUDIO_INPUT` | Auto-switch default audio sink/source while VR is running (`headset` or device name) | Unset |
| `PIMAX_LENS_SEP_MM` | Override optical distortion lens-centre spacing (`60.0`–`76.0` mm; Crystal Super measured `68.81`) | Headset default |
