# Configuration Reference

Most settings live in **Envision** (saved to `~/.config/envision/envision.json`). Options marked **Applies live** take effect immediately while VR is running; others require restarting Monado in Envision.

---

## Display & Performance
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_REFRESH_HZ` | Refresh rate (`72`, `90`, or `120` Hz where listed in headset EDID) | Headset default (`90`) |
| `XRT_COMPOSITOR_SCALE_PERCENTAGE` | Render scale (`100` = panel native resolution; `140` is very heavy) | `140` (Envision upstream) |
| `XRT_SMART_SMOOTHING` | Half-rate ATW reprojection pacer (`off`, `auto` with hysteresis, `force`) | `off` |
| `PIMAX_FOV_PERCENT` | Rendered field of view (`50`–`100`, experimental; no hidden-area mask yet) | `100` |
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
| `PIMAX_ROOMMAP_BUILD` | Set `0` to skip automatic 60 s room-map build when no map exists | `1` |
| `PIMAX_ROOMMAP_BIN`, `_MAP`, `_CALIB` | Override `p3c-roommap` binary, map directory, or `calibration.json` path | Auto-resolved |
| `PIMAX_SLAM` | Inside-out Basalt SLAM (`1` / `0`; auto-disabled with Lighthouse faceplate) | `1` |
| `PIMAX_LIGHTHOUSE` | Enable SteamVR Watchman tracking when a Lighthouse faceplate is attached (`1` / `0`) | `1` |

---

## Controllers & Headset Hardware
| Variable | Meaning | Default |
|---|---|---|
| `PIMAX_CONSTELLATION` | Inside-out LED controller tracking (`1` / `0`) | `1` |
| `PIMAX_STICK_DEADZONE` | Thumbstick center dead zone (`0`–`50`%) — **Applies live** | `0` |
| `PIMAX_VOLUME_KEYS` | Use headset volume buttons for system audio volume (`1` / `0`) — **Applies live** | `1` |
| `PIMAX_AUDIO_OUTPUT`, `PIMAX_AUDIO_INPUT` | Auto-switch default audio sink/source while VR is running (`headset` or device name) | Unset |
| `PIMAX_LENS_SEP_MM` | Override optical distortion lens-centre spacing (`60.0`–`76.0` mm; Crystal Super measured `68.81`) | Headset default |
