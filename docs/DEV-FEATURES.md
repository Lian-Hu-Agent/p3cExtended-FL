# Features & Planned Additions

Overview of **recently landed features** alongside **planned features not yet implemented**.

---

## 1. Recently Landed
- **Smart Smoothing Stage 1 (`XRT_SMART_SMOOTHING`, `monado/0113`, `envision/0047`)**:
  - Generic half-rate ATW reprojection pacer (`Off`, `Auto` with 6-frame engage / 45-frame disengage hysteresis, and `Always On (Half-Rate)` e.g. 45→90 Hz, 36→72 Hz, 60→120 Hz).
  - Phase-locked `predict_display_time` stepping so intermediate ATW vsyncs never slip cadence.
- **Head-Tracked & Feathered 4-Camera Passthrough (`tools/xrgaze/xrpassthrough.c`)**:
  - Fixed projection space (`XR_REFERENCE_SPACE_TYPE_LOCAL` + live eye poses instead of world-pinned `VIEW` space) so passthrough follows 360° head rotation cleanly.
  - Upgraded stitching from single-camera cuts to 2-camera feathered border blending with per-camera exposure-matched tone curves.
- **Room Map Enabled by Default (`monado/0114`, `envision/0048`, `scripts/install.sh`)**:
  - `Anchor`, `FrameTap`, and Envision's room-map hook now run automatically out of the box (`PIMAX_ROOMMAP=1`), exporting `calibration.json` atomically to `$XDG_RUNTIME_DIR/pimax-p3c/` and building `p3c-roommap` during `install.sh`.
- **Envision UI Reorganization & Tooltips (`envision/0049`)**:
  - Added dedicated **Environment** sidebar page (Passthrough, Double-tap, Room Map, Inside-out tracking, Lighthouse faceplate).
  - Unified On/Off dropdowns into switches, collapsed expert optical overrides, and added plain-English hover tooltips across settings.
- **Live Setup Guide (`setup/README.md`) & Reworked `README.md`**.

---

## 2. Not Yet Implemented (Planned)
Features we intend to build next that do not exist yet:

- **Smart Smoothing Stage 2 (Optical-Flow / Positional Reprojection)**:
  - GPU motion-vector estimation / `XR_FB_space_warp` depth-aware positional synthesis on top of the Stage 1 half-rate ATW pacer, so translational movement stays smooth alongside rotational ATW.
- **Dynamic Foveated Rendering for Non-Quad-View Games**:
  - Vulkan layer using `VK_KHR_fragment_shading_rate` (VRS) steered by 120 Hz Tobii gaze, bringing OpenXR-Toolkit-style foveated rendering performance gains to standard stereo OpenXR and xrizer/OpenVR titles.
- **Hidden-Area Mask for `PIMAX_FOV_PERCENT`**:
  - Mesh mask + in-headset validation so reduced FOV profiles skip unviewable corner pixels cleanly.
- **Live IPD-Coupled Lens-Centre Separation**:
  - Dynamically track `ipd_mm - ipd_at_tuning` in the distortion shader so moving motorized IPD updates optical centres in real time.
- **Additional Validation & Polish**:
  - VRChat OSC gaze streaming (`xrosc`) live testing.
  - Crystal Light hardware validation (`34a4:0016` shares `pimax_p3c`).
  - Analog trigger curve verification and SteamVR Monado plugin polish (`scripts/steamvr-monado.sh`).
