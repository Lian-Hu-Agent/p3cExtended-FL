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
- `0002-pimax_p3c-refuse-jumps-the-imu-disagrees-with.patch` — three related
  guards on the tracked jump path:
  - refuse a jump whose orientation disagrees with the fused IMU prediction
    (`CONSTELLATION_JUMP_IMU_DEG`, off by default; it only logs `Would refuse`
    because enforcing it refused real re-acquisitions and the controllers
    disappeared);
  - refuse a jump that lands within `CONSTELLATION_JUMP_EXCLUDE_CM` (6) of the
    other tracked controller — the two LED models are exact mirrors, so one
    hand's ring solves as the other's displaced pose. This is the guard that
    stopped the 130-170 deg flips seen in the 2026-12-04 logs;
  - raise `CONSTELLATION_PRIOR_GATE_TILT_DEG` from 20 to 30, because the left
    controller's fused tilt sat at 21-26 deg and every optical solve was rejected
    at the old limit until the prior-gate escape fired;
  - require a third exposure for a solve beyond `CONSTELLATION_HEAD_MAX_CM` that
    matched fewer than `CONSTELLATION_JUMP_FAR_MIN_LEDS` (6) LEDs, since those
    depth-ambiguous answers produced the 1.2-1.5 m jumps in the logs;
  - reject a solve whose RMS reprojection error exceeds
    `CONSTELLATION_MAX_REPROJ_PX` (6). RANSAC-PnP otherwise accepts anything that
    matched more than four blobs, so a prior that drags the blob search to the
    wrong part of the image can produce a confident-looking wrong pose.
  - upstream's wrist-flick fix now only calls a far pose a jump when re-acquiring
    (`far_from_prior = reacquire && …`). The patch keeps the raw "moved far" test
    for the anti-steal and IMU checks — a stolen ring shows up during continuous
    tracking too — and uses upstream's condition for the exposure agreement, so a
    real flick is still accepted without a third frame.

After a sync, `git diff --stat upstream/main` should show only this directory and
the local commits. A patch that upstream accepts is deleted from here.
