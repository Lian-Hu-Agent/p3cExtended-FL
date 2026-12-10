**这个仓库是上游补丁，必须有上游才能构建！！！**

**Forword:**

**Hello! Please go and say a big thank you to everyone who is involded in Monado, Ultradevs Basalt and Envision. Without their groundwork slopviber like me couldnt do things like these. The second their Work is at the same feature list as this the "Fork" will be closed.**

# p3cExtended

Native Linux (Wayland) OpenXR stack for **Pimax Crystal Super** and **Dream Air** headsets — no proprietary runtime required.

Built on [Monado](https://monado.freedesktop.org/) (`pimax_p3c`), [Basalt](https://gitlab.freedesktop.org/ultradev/basalt) (4-camera SLAM), and a customized [Envision](https://gitlab.com/gabmus/envision) UI. Upstream sources are pinned in [`sources.lock`](sources.lock). **Status: experimental** (verified end-to-end on **Crystal Super** and **Dream Air SE**; Crystal Light and other Dream Air models share the driver).

![Envision with the Pimax pages: home screen](docs/screenshots/envision-home.png)

## Guides & Documentation
| Document | Topic |
|---|---|
| **[setup/README.md](setup/README.md)** | Step-by-step installation, NVIDIA/AMD setup, Envision walkthrough & troubleshooting |
| **[docs/FEATURES.md](docs/FEATURES.md)** | Full hardware & software feature compatibility matrix |
| **[docs/DEV-FEATURES.md](docs/DEV-FEATURES.md)** | Recently landed features & upcoming planned additions |
| **[docs/CONFIGURATION.md](docs/CONFIGURATION.md)** | Complete environment-variable & Envision setting reference |
| **[docs/ROOM-MAP.md](docs/ROOM-MAP.md)** | Visual room mapping, `STAGE` play-area bounds & relocalization (`p3c-roommap`) |
| **[docs/ROADMAP.md](docs/ROADMAP.md)** | Tracking, eye-tracking, and display priorities |
| **[docs/LICENSING.md](docs/LICENSING.md)** | Component licences across the stack |

## Highlights
- **Display & Optics**: Direct-mode stereo on Wayland (**72 / 90 / 120 Hz**), NVIDIA `2Heads1OR` DKMS patch & AMD (`PIMAX_GPU=amd`) support, live **Brightness**, **Local Dimming**, **CAS Sharpening**, **RGB/Contrast/Saturation**, `XR_KHR_visibility_mask` hidden-area mask, and **Smart Smoothing** (Stage 1 ATW pacer + Stage 2 optical-flow reprojection).
- **IPD & Eye Tracking**: Live motorized IPD (`58–72 mm`), one-click **Auto-IPD**, Tobii **VR4 / XR5** gaze tracking (`XR_EXT_eye_gaze_interaction`), in-headset calibration (`pimax-et-calibrate`), and gaze-steered quad views (`XR_VARJO_foveated_rendering`).
- **Environment & Tracking**: Head-tracked feathered 4-camera **Monochrome Passthrough** (toggleable by **double-tapping the headset**), default-on **Room Map** relocalization (`p3c-roommap`), 4-camera Basalt SLAM, and optical controller tracking (with Lighthouse fallback).
- **Envision UI**: Dedicated **Home**, **Headset**, **Environment**, **IPD & Eye Tracking**, **Controllers**, and **Logs** pages with hover tooltips and live-applying controls.

## Quick Start
See **[setup/README.md](setup/README.md)** for GPU patches (required on NVIDIA) and full instructions:

```sh
git clone https://github.com/DByte308/p3cExtended.git && cd p3cExtended
scripts/install.sh --check        # check dependencies, change nothing
scripts/install.sh --udev --system
```

Log out and back in after installing, then launch `envision-pimax`.

## Our Forks (Full Diffs vs. Upstream)
All Monado, Basalt, and Envision changes live in real forks so anyone (including stock Envision users and upstream maintainers) can inspect full diffs vs. upstream or clone them directly:

| Component | Fork & Branch | Key Changes vs. Upstream |
|---|---|---|
| **Monado (`pimax_p3c` & compositor)** | [DByte308/monado-p-3-c-extended](https://gitlab.freedesktop.org/DByte308/monado-p-3-c-extended) (`pimax-linux`) | Stereo compositor & EDID refresh matching, motorized IPD & Auto-IPD, Tobii VR4/XR5 eye tracking + affine calibration & saccade filter, gaze-steered quad views, 4-camera monochrome passthrough & double-tap, Room Map anchor/frame tap, Smart Smoothing Stage 1 & Stage 2 optical-flow reprojection, `XR_KHR_visibility_mask` HAM, live CAS sharpening & RGB/contrast/saturation tuning, constellation tracking jump/coast tuning |
| **Basalt SLAM** | [DByte308/basalt-p-3-c-extended](https://gitlab.freedesktop.org/DByte308/basalt-p-3-c-extended) (`pimax`) | Keypoint patch fix, near-depth triangulation cap raised, non-cam0 essential matrix / stereo matching fixes, IMU bias & velocity divergence guard |
| **Envision UI** | [DByte308/envision-p-3-c-extended](https://gitlab.com/DByte308/envision-p-3-c-extended) (`pimax`) | Dedicated Home, Headset, Environment, IPD & Eye Tracking, Controllers, and Logs pages; live tuning sliders, Auto-IPD & eye calibration buttons, room-map relocalization hook, passthrough launcher |

### Using with Stock Envision (Custom Profile)
If you already run stock Envision and want to test `p3cExtended` (`pimax_p3c`) in a separate profile without running `install.sh`, point the profile's repo fields directly at our Freedesktop GitLab forks:
- **XR Service Repo:** `https://gitlab.freedesktop.org/DByte308/monado-p-3-c-extended.git` (branch **`pimax-linux`**)
- **Basalt Repo:** `https://gitlab.freedesktop.org/DByte308/basalt-p-3-c-extended.git` (branch **`pimax`**)

> **Notes:**
> - `XRT_BUILD_DRIVER_PIMAX_P3C` auto-enables in Monado's CMake as long as **Basalt**, **Rust (`cargo`/`rustc`)**, and **`libclang`** are installed on your system.
> - Hardware prerequisites still apply on your system: the Pimax USB udev rule (`34a4:*`), audio/permissions, and (on NVIDIA) the open-kernel stereo EDID patch from [`setup/README.md`](setup/README.md).
> - Stock Envision does not include our Pimax sidebar UI or live sliders; configure options via Envision's **Environment Variables** box instead (see [`docs/CONFIGURATION.md`](docs/CONFIGURATION.md)).

## Repository Layout
| Path | Contents |
|---|---|
| [`setup/`](setup/README.md) | End-user installation and first-launch guide |
| `patches/` | NVIDIA stereo DKMS patch (`patches/nvidia/`), Linux kernel EDID quirk (`patches/kernel/`), and upstream tracking reference patches |
| `roommap/` | Pure-Rust ORB/PnP visual room mapping & relocalization CLI (`p3c-roommap`) |
| `scripts/`, `config/`, `tools/` | Installer, session/test scripts, WirePlumber/udev/env configs, OpenXR utilities (`xrpassthrough`, `xrcalib`, `xrfovea`, `xrosc`) |
| `docs/` | Detailed feature, configuration, dev-status, room-map, roadmap, and licence docs |

## Thanks
- Huge thanks to **[Lian-Hu-Agent](https://github.com/Lian-Hu-Agent/p3cExtended-FL)** (building on **[omarchyvr](https://github.com/laughtt/omarchyvr)**) for contributing the room mapping & relocalization pipeline (`roommap/`) and the controller jump-confirmation & damped dead-reckoning improvements.

## Licences
Each component keeps its own licence (see [`docs/LICENSING.md`](docs/LICENSING.md) and [`sources.lock`](sources.lock)): Monado BSL-1.0, Basalt BSD-3-Clause, Envision AGPL-3.0, kernel patch GPL-2.0, NVIDIA patch MIT/GPL-2.0. No vendor firmware, SDK, or proprietary software is included.
