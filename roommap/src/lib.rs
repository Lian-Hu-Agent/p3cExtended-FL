//! Room map and relocalization for Pimax Crystal on Linux.
//!
//! The room map lets a later session recognize the same room and restore the world origin, so
//! content (and SteamVR's chaperone) comes back to the same real place without redrawing it.
//!
//! Ported from [omarchyvr](https://github.com/laughtt/omarchyvr) (`rust/omarchyvr-room`), MIT/Apache-2.0:
//!
//! * [`orb`] — FAST-9 + steered BRIEF ORB features, pure Rust.
//! * [`kb4`] — Kannala-Brandt fisheye model.
//! * [`stereo`] — camera rig, undistorted pinhole views, stereo triangulation.
//! * [`pnp`] — gravity-aware 4-DoF (yaw + translation) absolute pose, RANSAC.
//! * [`map`] — the room map (stereo keyframes in room coordinates), file format, relocalization.
//! * [`geom`], [`quat`] — 3D and quaternion helpers.

pub mod applycmd;
pub mod boundscmd;
pub mod buildcmd;
pub mod calib;
pub mod frames;
pub mod geom;
pub mod headring;
pub mod kb4;
pub mod livebuildcmd;
pub mod livecmd;
pub mod map;
pub mod orb;
pub mod pngread;
pub mod pnp;
pub mod quat;
pub mod reloccmd;
pub mod setup;
pub mod setupcmd;
pub mod stereo;
pub mod synth;
pub mod tracking;
