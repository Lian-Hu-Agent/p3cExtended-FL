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
| **[docs/DEV-FEATURES.md](docs/DEV-FEATURES.md)** | Recently landed features & planned roadmap items |
| **[docs/CONFIGURATION.md](docs/CONFIGURATION.md)** | Complete environment-variable & Envision setting reference |
| **[docs/ROOM-MAP.md](docs/ROOM-MAP.md)** | Visual room mapping, `STAGE` play-area bounds & relocalization (`p3c-roommap`) |
| **[docs/ROADMAP.md](docs/ROADMAP.md)** | Tracking, eye-tracking, and display priorities |
| **[docs/LICENSING.md](docs/LICENSING.md)** | Component licences across the stack |

## Highlights
- **Display & Optics**: Direct-mode stereo on Wayland (**72 / 90 / 120 Hz**), NVIDIA `2Heads1OR` DKMS patch & AMD (`PIMAX_GPU=amd`) support, live **Brightness** and **Local Dimming**, plus **Smart Smoothing** (Stage 1 half-rate ATW pacer).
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

## Repository Layout
| Path | Contents |
|---|---|
| [`setup/`](setup/README.md) | End-user installation and first-launch guide |
| `patches/` | Monado (`0001–0114`), Envision (`0001–0049`), Basalt (`0001–0004`), NVIDIA stereo, and kernel EDID quirk patches |
| `roommap/` | Pure-Rust ORB/PnP visual room mapping & relocalization CLI (`p3c-roommap`) |
| `scripts/`, `config/`, `tools/` | Installer, session/test scripts, WirePlumber/udev/env configs, OpenXR utilities (`xrpassthrough`, `xrcalib`, `xrfovea`, `xrosc`) |
| `docs/` | Detailed feature, configuration, dev-status, room-map, roadmap, and licence docs |

## Thanks
- Huge thanks to **[Lian-Hu-Agent](https://github.com/Lian-Hu-Agent/p3cExtended-roommap)** (building on **[omarchyvr](https://github.com/laughtt/omarchyvr)**) for contributing the room mapping & relocalization pipeline (`roommap/`, `monado/0103–0107`, `envision/0037–0045`) and the controller jump-confirmation & damped dead-reckoning improvements (`monado/0108–0111`).

## Licences
Each component keeps its own licence (see [`docs/LICENSING.md`](docs/LICENSING.md) and [`sources.lock`](sources.lock)): Monado BSL-1.0, Basalt BSD-3-Clause, Envision AGPL-3.0 (including our patches), kernel patch GPL-2.0, NVIDIA patch MIT/GPL-2.0. No vendor firmware, SDK, or proprietary software is included.
