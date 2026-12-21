# p3cExtended Setup Guide

Complete setup instructions for running **Pimax Crystal Super**, **Dream Air**, **Dream Air SE**, and **Crystal Light** headsets natively on Linux (Wayland) using **p3cExtended**.

---

## 1. Requirements

- **Headset**: Pimax Crystal Super (P3C10), Dream Air, Dream Air SE, or Crystal Light.
- **OS / Desktop**: Linux on **Wayland** (tested on Fedora 44 / KDE Plasma 6).
- **GPU**:
  - **NVIDIA**: RTX 40-series tested using the **open** kernel modules (`nvidia-open` via DKMS) + the stereo patch below.
  - **AMD**: select **AMD** (`PIMAX_GPU=amd`) in Envision; no kernel module patch is needed, but the AMD path has not been verified on AMD hardware in this repository (the NVIDIA default path is the tested one).
- **Dependencies**: Git, Rust/Cargo, Meson, Ninja, CMake, C/C++ toolchain, Vulkan/OpenXR headers, and PipeWire/WirePlumber. Run `scripts/install.sh --check` to list any missing distro packages before building.

---

## 2. GPU & Kernel Preparation

### NVIDIA (Required for Stereo)
At 7680×3744 NVIDIA drives the Crystal Super across two display heads (`2Heads1OR`), which without patching both start at `x=0` and duplicate the left eye into both eyes.

Apply `patches/nvidia/0001-nvkms-2heads1or-viewport-origin-PR1262.patch` to your NVIDIA open-gpu-kernel-modules DKMS source, rebuild, and reboot (re-apply whenever your NVIDIA driver or kernel updates):

```sh
sudo patch -p1 -d /usr/src/nvidia-<version> < patches/nvidia/0001-nvkms-2heads1or-viewport-origin-PR1262.patch
sudo dkms build --force nvidia/<version> -k <kernel>
sudo dkms install --force nvidia/<version> -k <kernel>
# Reboot so the patched kernel module loads
```

> **Note (`2Heads1OR` display heads):** 7680×3744 requires two *adjacent* free display heads (`CRTC 0+1` or `CRTC 2+3`). If desktop monitors occupy non-adjacent heads (e.g. `CRTC 0` and `CRTC 2`), `vkQueuePresentKHR` can fail with `VK_ERROR_UNKNOWN` leaving the headset black. Temporarily disable one desktop monitor before starting Envision, then re-enable it.

### AMD
No kernel module patch is needed. After installing, set **GPU** to **AMD** (`PIMAX_GPU=amd`) in Envision (**Headset → Display → GPU**). This path is built but not yet hardware-validated; the NVIDIA default path is the one verified here.

### Kernel `non-desktop` EDID Quirk (Optional)
If your desktop compositor treats the headset as a normal monitor instead of a VR display, `patches/kernel/0001-drm-edid-add-non-desktop-quirk-pimax.patch` adds Pimax EDIDs (`PVR` `0x1019`–`0x101c`) to the kernel DRM `non-desktop` quirk table.

The patched kernel tree is **not** included in a fresh clone (`build/` is ignored). Build a vanilla Linux **7.3.1** tree (the version recorded in [`sources.lock`](../sources.lock)) and install it with the script:

```sh
mkdir -p build/kernel && cd build/kernel
# Fetch and extract vanilla Linux 7.3.1 into build/kernel/linux-7.3.1, then:
cd linux-7.3.1
patch -p1 < ../../../patches/kernel/0001-drm-edid-add-non-desktop-quirk-pimax.patch
cp /boot/config-$(uname -r) .config
make olddefconfig
make -j"$(nproc)" EXTRAVERSION=-pimaxq
cd ../../..
sudo scripts/install-kernel.sh build/kernel/linux-7.3.1
```

`scripts/install-kernel.sh` requires root and the already-built tree; it runs `modules_install`, `make install` (creating the boot/GRUB entry and initramfs), and `dkms autoinstall`. It uses `EXTRAVERSION=-pimaxq`, so build with the same flag to keep module and boot-file release names consistent. Reboot into the new kernel after it finishes and check `dkms status` for the NVIDIA module.

---

## 3. Build & Install p3cExtended

Clone the repository, check dependencies, and run the installer:

```sh
git clone https://github.com/Lian-Hu-Agent/p3cExtended-FL.git
cd p3cExtended-FL

scripts/install.sh --check        # reports missing packages without changing anything
scripts/install.sh --udev --system
```

What the flags do:
- **`--udev`**: installs `config/99-pimax-evo.rules` and `config/99-tobii-eyechip.rules` into `/etc/udev/rules.d/` (`sudo`) and reloads udev so USB/HID headset & Tobii eye-chip access works without root.
- **`--system`**: installs Monado (`monado-service`, `monado-cli`, OpenXR runtime) and Basalt into `/usr` (`sudo`; required because Envision runs `/usr/bin/monado-service`), in addition to `~/.local`. With `--no-basalt`, only Monado is installed.
- **`--no-basalt`** *(optional)*: for Lighthouse / SteamVR Tracking users, skips Basalt SLAM, its build dependencies and `p3c-roommap`, and writes `PIMAX_ROOMMAP=0` to the installed environment file. Also honoured through `PIMAX_NO_BASALT=1`.
- **`--no-envision`** *(optional)*: skips building the patched Envision GUI.

The installer automatically clones our pinned Monado, Basalt, and Envision forks (plus headset configs) from `sources.lock`, applies the local patch series (`patches/local/*`) on managed `local-patches` branches, builds `p3c-roommap` (`roommap/`) and OpenXR utilities (`tools/xrgaze/`, including `xrpassthrough`, `xrcalib`, `xrfovea`, `xrosc`) into `~/.local/bin/`, and installs:
- Display & controller configs to `~/.config/monado/pimax_p3c/`
- WirePlumber headset audio rule (`config/51-pimax-crystal-audio.conf`) to `~/.config/wireplumber/wireplumber.conf.d/`
- Environment variables (`config/90-vr-pimax.conf`, including `OXR_PARALLEL_VIEWS=1` and `VIT_SYSTEM_LIBRARY_PATH`) to `~/.config/environment.d/`
- Wrapper `envision-pimax` in `~/.local/bin/` and menu entry `~/.local/share/applications/envision-pimax.desktop`

See [docs/ROOM-MAP.md](../docs/ROOM-MAP.md) for optional manual room-setup commands (`floor`, `STAGE` play-area bounds).

### Required Post-Install Step
**Log out and log back in** (or reboot) after installation so `~/.config/environment.d/90-vr-pimax.conf` takes effect for graphical sessions, and re-plug the headset USB cable if udev rules were just added.

---

## 4. First Launch & Envision Setup

1. Power on the headset and controllers.
2. Launch **`envision-pimax`** (or open **Envision (Pimax)** from your application menu).
3. *(Optional)* Put `WayVR-x86_64.AppImage` in `~/.local/opt/wayvr/` (or set `PIMAX_WAYVR`) and enable **WayVR** in Envision's **Plugins** tab for an in-headset desktop/launcher overlay.
4. Click **Start** in Envision, put the headset on, and look around a lit room briefly so inside-out SLAM tracking settles.

### Recommended Initial Settings in Envision
Settings marked **Applies live** update immediately without restarting; others require restarting Monado in Envision.

- **Headset → Display**:
  - **Refresh rate (`PIMAX_REFRESH_HZ`)**: `90 Hz` (default), `72 Hz`, or `120 Hz` where supported by your headset EDID.
  - **Render resolution (`XRT_COMPOSITOR_SCALE_PERCENTAGE`)**: set to **`100`% (native)** first — Envision's upstream default (`140`%) is very heavy on 7680×3744 panels.
  - **GPU (`PIMAX_GPU`)**: `Default (NVIDIA)` or `AMD`.
  - **Brightness (`PIMAX_BRIGHTNESS`)** & **Local dimming (`PIMAX_LOCAL_DIMMING`)**: both **apply live** while VR is running.
- **Environment (Passthrough & Room Map)**:
  - **Monochrome passthrough**: launches `xrpassthrough` for head-tracked, 4-camera parallax-compensated stereo passthrough.
  - **Double-tap passthrough (`PIMAX_DOUBLE_TAP_PASSTHROUGH`)**: enabled by default — double-tap the side of the headset to toggle passthrough on/off (**applies live**).
  - **Room map & relocalization (`PIMAX_ROOMMAP`)**: enabled by default (`~/.local/bin/p3c-roommap`). On first launch, look around the room for ~60 seconds so it builds `~/.local/share/pimax-roommap/room`; every later launch automatically restores your room origin across restarts.
- **IPD & Eye Tracking**:
  - Use **Auto-IPD** for one-click motorized lens IPD alignment (58–72 mm), or adjust manually (**applies live**).
  - Run in-headset eye-tracking calibration (`pimax-et-calibrate`) to save `PIMAX_EYE_CALIB` for accurate `XR_EXT_eye_gaze_interaction` and gaze-steered quad-view foveated rendering (`PIMAX_FOVEATION`, defaults to `25°` inset / `40%` periphery).
- **Audio**:
  - Audio endpoints (`Pimax Crystal Super DMAS Speakers`, `Pimax Dream Air Speakers`, `Pimax Dream Air SE Speakers`) appear only while `monado-service` is running and the headset is awake.
  - On Crystal Super (`34a4:0040`), Dream Air (`34a4:0044`), and Dream Air SE (`34a4:0042`), PipeWire defaults to a mic-only profile that hides the speakers until unlocked via **`Pro Audio`**. `install.sh` installs `config/51-pimax-crystal-audio.conf` to `~/.config/wireplumber/wireplumber.conf.d/` to switch them automatically (run `systemctl --user restart wireplumber` after installing, or unlock manually as shown under Troubleshooting). Automatic audio switching in Envision requires `pactl`.
- **Logs & Debugging → Debug**:
  - **Smart Smoothing (`XRT_SMART_SMOOTHING`)**: choose `Off`, `Auto` (locks heavy games to half refresh rate with hysteresis and ATW reprojection), or `Always On (Half-Rate)` (`45→90 Hz`, `36→72 Hz`, `60→120 Hz`).

---

### SlimeVR Full-Body Tracking (Optional)
Native SlimeVR support is built in through the SolarXR IPC protocol (local `monado/0051`); no SteamVR driver is needed.

1. Start **SlimeVR Server v0.14.0+** before Monado/Envision and leave it running. Monado discovers its `SlimeVRRpc`/`SlimeVRInput` sockets in `$XDG_RUNTIME_DIR`, the Flatpak runtime path, or `$XDG_DATA_HOME/dev.slimevr.SlimeVR/`.
2. Start VR from Envision as usual. Monado feeds the headset and controllers to SlimeVR and exposes SlimeVR's solved trackers as generic tracker devices plus `XR_FB_body_tracking` / `XR_META_body_tracking_full_body` body tracking for games that support it.
3. Restart Monado after starting or stopping SlimeVR; hot-plug is not supported. If SlimeVR is not running, Monado logs a socket-path warning and starts normally without SlimeVR devices.

Optional service variables: `SOLARXR_RAW_TRACKERS=1` exposes the physical/raw trackers instead of synthetic trackers, `SOLARXR_LOG=debug` logs feeder registration, and `SOLARXR_STARTUP_TIMEOUT_MS` / `SOLARXR_SYNC_PERIOD_MS` tune startup and update pacing (see [Configuration Reference](../docs/CONFIGURATION.md)).

---

## 5. Running Games

- **Native OpenXR games**: work directly when Monado is active (`Envision` sets `~/.config/openxr/1/active_runtime.json`).
- **SteamVR / OpenVR games**: enable **xrizer** in Envision's profile/plugins to translate OpenVR titles onto Monado's OpenXR runtime.
- **Standalone sanity test** (without Envision): stop Envision first, then run `scripts/pimax-headset-test` (~45 s automated check of views, tracking, and controller alignment).

---

## 6. Updating After `git pull`

Updates pull cleanly and re-run the installer (incremental builds reuse existing checkouts, including `p3c-roommap`):

```sh
git pull
scripts/install.sh --udev --system
```

---

## 7. Troubleshooting

- **Black screen on NVIDIA (`VK_ERROR_UNKNOWN`)**: desktop monitors are occupying non-adjacent CRTCs, leaving no adjacent pair for `2Heads1OR`. Disable one desktop monitor, start Envision, then re-enable it.
- **Tracking won't settle / drifts in dark rooms**: inside-out optical tracking needs visible features — turn on room lighting or an 850 nm IR illuminator. If SLAM ever diverges, the runaway watchdog recovers automatically while keeping floor/heading.
- **No sound / headset missing in audio settings**:
  1. Start VR in Envision first (`monado-service` running and headset awake — USB audio only exposes its endpoints once the headset wakes).
  2. Ensure `~/.config/wireplumber/wireplumber.conf.d/51-pimax-crystal-audio.conf` is installed and restart WirePlumber (`systemctl --user restart wireplumber`) so Crystal Super (`34a4:0040`), Dream Air (`34a4:0044`), and Dream Air SE (`34a4:0042`) automatically unlock their `pro-audio` speaker sinks.
  3. **Manual unlock (without waiting / on stock Envision)**: find the Pimax card ID with `pactl list cards short` and switch it to **Pro Audio** with `pactl set-card-profile <card-id> pro-audio` (or open your desktop Sound Settings / `pavucontrol` → **Configuration** tab and change the Pimax headset profile to **Pro Audio**).
- **Two VR runners fighting**: never run Envision and `scripts/run-vr.sh` at the same time. If an app complains about a missing runtime after stopping Envision, run `scripts/run-vr.sh` or `scripts/pimax-headset-test` (both recreate `active_runtime.json` and clean stale `$XDG_RUNTIME_DIR/monado_comp_ipc`).
