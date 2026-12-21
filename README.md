**这个仓库是上游补丁，必须有上游才能构建！！！**

**Forword:**

**Hello! Please go and say a big thank you to everyone who is involded in Monado, Ultradevs Basalt and Envision. Without their groundwork slopviber like me couldnt do things like these. The second their Work is at the same feature list as this the "Fork" will be closed.**

# p3cExtended (`v0.3.3`)

Native Linux (Wayland) OpenXR stack for **Pimax Crystal Super** and **Dream Air** headsets — no proprietary runtime required.

Built on [Monado](https://monado.freedesktop.org/) (`pimax_p3c`), [Basalt](https://gitlab.freedesktop.org/ultradev/basalt) (4-camera SLAM), and a customized [Envision](https://gitlab.com/gabmus/envision) UI. The Monado, Basalt, Envision and pimax-configs checkouts are pinned by commit in [`sources.lock`](sources.lock) (the optional kernel, WayVR and xrizer versions listed there are reference-only), and the local fix series is applied on top. **Status: experimental** (verified end-to-end on **Crystal Super** and **Dream Air SE**; Crystal Light and other Dream Air models share the driver).

![Envision with the Pimax pages: home screen](docs/screenshots/envision-home.png)

## Guides & Documentation
| Document | Topic |
|---|---|
| **[setup/README.md](setup/README.md)** | Step-by-step installation, NVIDIA/AMD setup, Envision walkthrough & troubleshooting |
| **[docs/FEATURES.md](docs/FEATURES.md)** | Full hardware & software feature compatibility matrix |
| **[docs/DEV-FEATURES.md](docs/DEV-FEATURES.md)** | Dev-only changes ahead of Live + upcoming features not yet implemented |
| **[docs/CONFIGURATION.md](docs/CONFIGURATION.md)** | Complete environment-variable & Envision setting reference |
| **[docs/ROOM-MAP.md](docs/ROOM-MAP.md)** | Visual room mapping, `STAGE` play-area bounds & relocalization (`p3c-roommap`) |
| **[docs/ROADMAP.md](docs/ROADMAP.md)** | Tracking, eye-tracking, and display priorities |
| **[docs/CPU-OPTIMIZATION.md](docs/CPU-OPTIMIZATION.md)** | Future / maybe CPU optimization ideas (not yet implemented) |
| **[docs/LICENSING.md](docs/LICENSING.md)** | Component licences across the stack |

## Highlights
- **Display & Optics**: Direct-mode stereo on Wayland (**72 / 90 / 120 Hz**), NVIDIA `2Heads1OR` DKMS patch & AMD (`PIMAX_GPU=amd`) support, live **Brightness**, **Local Dimming**, **CAS Sharpening**, **RGB/Contrast/Saturation**, `XR_KHR_visibility_mask` hidden-area mask, and **Smart Smoothing** (Stage 1 ATW pacer + Stage 2 optical-flow reprojection).
- **IPD & Eye Tracking**: Live motorized IPD (`58–72 mm`), one-click **Auto-IPD**, Tobii **VR4** gaze tracking (`XR_EXT_eye_gaze_interaction`, verified on Crystal Super QLED/Ultrawide), in-headset calibration (`pimax-et-calibrate`), and gaze-steered quad views (`XR_VARJO_foveated_rendering`).
  > **Note on Tobii XR5 eye tracking (Dream Air series & Crystal Super Micro-OLED):** Eye tracking on XR5-based headsets **works with limitations**. It runs at 120 Hz using 2D pupil tracking (`col 23/25`), live IPD lens config, vergence-compensated single-eye fallback, glint-spike rejection, 12-term quadratic calibration (`~1.4–1.5°` calibrated accuracy — usable for foveation/DFR and gaze interaction), and tuned smoothing (`alpha=0.20`, `deadzone=0.006` built in). Because XR5 relies on a proprietary signed per-model camera/LED geometry upload in Tobii's Windows runtime at boot (which an open-source driver cannot ship), it has slightly more micro-jitter than VR4 (`~0.3–0.4°`).
- **Environment & Tracking**: Head-tracked feathered 4-camera **Monochrome Passthrough** (toggleable by **double-tapping the headset**), default-on **Room Map** relocalization (`p3c-roommap`), 4-camera Basalt SLAM, and optical controller tracking (with Lighthouse fallback).
- **Full-body tracking (SolarXR / SlimeVR)**: the SolarXR IPC bridge (local `monado/0051`) is wired into the Pimax and other Monado builders. With SlimeVR Server v0.14+ started first, Monado exposes SlimeVR's synthetic (or raw physical with `SOLARXR_RAW_TRACKERS=1`) trackers as generic tracker devices plus `XR_FB_body_tracking` / `XR_META_body_tracking_full_body` body tracking, and feeds the headset and controllers back to SlimeVR. Start SlimeVR before Monado; there is no hot-plug, so restart Monado after SlimeVR restarts (see [Configuration Reference](docs/CONFIGURATION.md)).
- **Envision UI**: Dedicated **Home**, **Headset**, **Environment**, **IPD & Eye Tracking**, **Controllers**, and **Logs** pages with hover tooltips and live-applying controls.

### Tracking CPU Usage
- Measured over an 8-minute VR session on an 8-core **Ryzen 7 7800X3D**: **~11–12% total CPU** for the entire `monado-service` runtime (**~9–10%** for 4-camera 60 Hz headset Basalt SLAM + LED blob scanning, **~1.5%** for optical controller tracking, and **~0.5%** for the VR compositor and USB/HID driver).
- On a mid-range 6-core CPU (e.g. Ryzen 5 3600/5600 or i5-12400), that translates to roughly **~20–25% total CPU**, with no single core maxed out — leaving plenty of headroom for VR games.
- Because PC-side 4-camera inside-out tracking runs computer vision on the host rather than an onboard headset chip, ~8–15% CPU on an 8-core desktop is expected (comparable to Pimax Play on Windows).

## Quick Start
See **[setup/README.md](setup/README.md)** for GPU patches (required on NVIDIA) and full instructions:

```sh
git clone https://github.com/Lian-Hu-Agent/p3cExtended-FL.git && cd p3cExtended-FL
scripts/install.sh --check        # check dependencies, change nothing
scripts/install.sh --udev --system
```

**For Lighthouse / SteamVR Tracking users** (skips Basalt SLAM & its build dependencies, installs Monado + SteamVR Tracking Driver only):

```sh
scripts/install.sh --no-basalt --check
scripts/install.sh --no-basalt --udev --system
```

Log out and back in after installing, then launch `envision-pimax`.

## Our Forks (Full Diffs vs. Upstream)
All Monado, Basalt, and Envision changes live in real forks so anyone (including stock Envision users and upstream maintainers) can inspect full diffs vs. upstream or clone them directly:

| Component | Fork & Branch | Key Changes vs. Upstream |
|---|---|---|
| **Monado (`pimax_p3c` & compositor)** | [DByte308/monado-p-3-c-extended](https://gitlab.freedesktop.org/DByte308/monado-p-3-c-extended) (`pimax-linux`) | Stereo compositor & EDID refresh matching, motorized IPD & Auto-IPD, Tobii VR4/XR5 eye tracking (120 Hz 2D pupil mode, vergence fallback, 6/12-term calibration, saccade & glint-spike filter), gaze-steered quad views, 4-camera monochrome passthrough & double-tap, Room Map anchor/frame tap, Smart Smoothing Stage 1 & Stage 2 optical-flow reprojection, `XR_KHR_visibility_mask` HAM, live CAS sharpening & RGB/contrast/saturation tuning, power-button panel sleep/wake, constellation IR clutter filter, PnP drift seeding & jump/coast tuning |
| **Basalt SLAM** | [DByte308/basalt-p-3-c-extended](https://gitlab.freedesktop.org/DByte308/basalt-p-3-c-extended) (`pimax`) | Keypoint patch fix, live-reloadable near-depth triangulation cap, non-cam0 essential matrix / stereo matching fixes, 4-camera keyframes, IMU bias & velocity divergence guard / reset handoff |
| **Envision UI** | [DByte308/envision-p-3-c-extended](https://gitlab.com/DByte308/envision-p-3-c-extended) (`pimax`) | Dedicated Home, Headset, Environment, IPD & Eye Tracking, Controllers, and Logs pages; live tuning sliders, Auto-IPD & eye calibration buttons, room-map relocalization hook, passthrough launcher |

### Using with Stock Envision (Custom Profile)
If you already run stock Envision and want to test `pimax_p3c` in a separate profile without running `install.sh`, point the profile's repo fields directly at our Freedesktop GitLab forks:
- **XR Service Repo:** `https://gitlab.freedesktop.org/DByte308/monado-p-3-c-extended.git` (branch **`pimax-linux`**)
- **Basalt Repo:** `https://gitlab.freedesktop.org/DByte308/basalt-p-3-c-extended.git` (branch **`pimax`**)

> **Notes:**
> - `XRT_BUILD_DRIVER_PIMAX_P3C` auto-enables in Monado's CMake as long as **Basalt**, **Rust (`cargo`/`rustc`)**, and **`libclang`** are installed on your system.
> - Hardware prerequisites still apply on your system: the Pimax USB udev rule (`34a4:*`), audio/permissions, and (on NVIDIA) the open-kernel stereo EDID patch from [`setup/README.md`](setup/README.md).
> - Stock Envision does not include our Pimax sidebar UI or live sliders; configure options via Envision's **Environment Variables** box instead (see [`docs/CONFIGURATION.md`](docs/CONFIGURATION.md)).

### NVIDIA Multi-Monitor & `2Heads1OR` Display Head Fix (Experimental)
High-resolution headsets such as the Crystal Super (`7680×3744`) use NVIDIA `2Heads1OR`, which requires **two adjacent free display heads** (`Head 0+1` or `Head 2+3` on a 4-head GPU). If you boot with 3+ monitors on your NVIDIA card and later turn one off, the remaining 2 monitors can end up on **non-adjacent heads** (for example `Head 0` and `Head 2`), causing `monado-service` to start normally while `vkQueuePresentKHR` fails with `VK_ERROR_UNKNOWN` and the headset stays black.

We provide an optional **experimental** helper (`tools/p3c-fix-heads`, **off by default**) that checks NVIDIA DRM heads before VR starts and briefly disables/re-enables one monitor if needed to compact active monitors onto `Head 0+1` (freeing `Head 2+3`):
- **How to enable**:
  - In Envision: **Headset → Display → Auto-compact NVIDIA display heads (experimental)** (sets `PIMAX_AUTO_COMPACT_HEADS=1`).
  - For CLI sessions (`scripts/run-vr.sh`): `PIMAX_AUTO_COMPACT_HEADS=1 scripts/run-vr.sh`.
  - Read-only check at any time: `p3c-fix-heads --check`.
- **Prerequisites on your PC**:
  1. **`drm_info`** (to read DRM CRTC head assignments):
     - Fedora / Nobara: `sudo dnf install drm_info`
     - Arch / CachyOS: `sudo pacman -S drm_info`
     - Debian / Ubuntu: `sudo apt install drm-info`
  2. **A CLI display tool matching your desktop** (to bounce the fragmented monitor):
     - **KDE Plasma (Wayland)**: `kscreen-doctor` (preinstalled on Plasma)
     - **Sway / Hyprland / wlroots**: `wlr-randr`
     - **X11**: `xrandr`
     - **GNOME Wayland**: does not expose a built-in CLI toggle; run `p3c-fix-heads --check` to see which monitor is fragmented and toggle it off/on in GNOME Display Settings.

## Repository Layout
| Path | Contents |
|---|---|
| [`setup/`](setup/README.md) | End-user installation and first-launch guide |
| `patches/` | Local patch series applied by the installer (`patches/local/`), NVIDIA stereo DKMS patch (`patches/nvidia/`), Linux kernel EDID quirk (`patches/kernel/`), and upstream tracking reference patches |
| `roommap/` | Pure-Rust ORB/PnP visual room mapping & relocalization CLI (`p3c-roommap`) |
| `scripts/`, `config/`, `tools/` | Installer, session/test scripts, WirePlumber/udev/env configs, OpenXR utilities (`xrpassthrough`, `xrcalib`, `xrfovea`, `xrosc`) |
| `docs/` | Detailed feature, configuration, dev-status, room-map, roadmap, and licence docs |

## Thanks
- Huge thanks to **[Lian-Hu-Agent](https://github.com/Lian-Hu-Agent/p3cExtended-FL)** (building on **[omarchyvr](https://github.com/laughtt/omarchyvr)**) for contributing the room mapping & relocalization pipeline (`roommap/`) and the controller jump-confirmation & damped dead-reckoning improvements.

## Licences
Each component keeps its own licence (see [`docs/LICENSING.md`](docs/LICENSING.md) and [`sources.lock`](sources.lock)): Monado BSL-1.0, Basalt BSD-3-Clause, Envision AGPL-3.0 (including our patches), kernel patch GPL-2.0, NVIDIA patch MIT/GPL-2.0. No vendor firmware, SDK, or proprietary software is included.
