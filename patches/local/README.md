# Local patches

`main` carries the downstream fixes directly (single-branch model): it is upstream
`DByte308/p3cExtended` plus these patch files. Syncing upstream is a normal merge
into `main`, and `patches/local/` must survive it. Do **not** adopt upstream's
tree with `git read-tree --reset upstream/main` — that deletes this directory.

The packaging PKGBUILD applies these on top of the pinned fork checkouts, in name
order, and aborts if one does not apply:

- `patches/local/monado/*.patch` applies to the Monado fork checkout.
- `patches/local/envision/*.patch` would apply to the Envision fork checkout in
  the same way.

Current patches:

- `0001-pimax_p3c-drain-the-haptic-queue-every-poll.patch` — send up to eight
  queued haptic frames per command poll instead of one, so a continuous effect
  does not arrive ~160 ms late behind a full 16-frame queue.
- `0002-pimax_p3c-refuse-jumps-the-imu-disagrees-with.patch` — compare a jump
  candidate with the fused IMU prediction and (when enabled) refuse it. Agreement
  between exposures alone cannot reject a mirrored or depth-flipped solve, which
  is what makes a controller fly across the room. Only jumps are checked, and the
  veto is off by default (`CONSTELLATION_JUMP_IMU_DEG=0`): enforcing it refused
  real re-acquisitions after an occlusion and made the controllers disappear. With
  it off it only logs `Would refuse ...` so the angle distribution can be measured.

After a sync, `git diff --stat upstream/main` should show only this directory and
the local commits. A patch that upstream accepts is deleted from here.
