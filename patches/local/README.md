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
- `0004-pimax_p3c-tap-the-ir-stream-the-leds-are-visible-in.patch` — add a second frame tap on the IR stream
  (`PIMAX_ROOMMAP_IR_FRAMES=1`, default off, `$XDG_RUNTIME_DIR/p3c-ir.frames`). The existing tap only mirrors the
  *visual* bands that feed SLAM, so a measurement of "do the controller LEDs blink" was looking at the room, not at
  the LEDs: the LED stream is the IR one, pushed to the constellation tracker. Off by default because a band is
  1.2 MB and 60 Hz of that is ~74 MB/s into a tmpfs.
- `0002` also seeds the first pose: a device with no prior is no longer gated on arm's reach and confirms over
  three exposures with a 50 cm / 30 deg tolerance instead of 5 cm / 5 deg. Both it and the gate exist to protect a
  pose that is already there; on a seed they only block, because the head origin is wherever SLAM started (often a
  desk) and a hand being picked up moves more than 5 cm per exposure. The 2026-12-06 03:38 log holds five first
  poses in a row and reaches its first gated solve 22.2 s after SLAM came up.
- `0003-pimax_p3c-give-the-tracking-origin-an-id.patch` — set
  `xrt_tracking_origin.id` on the driver's origin. Monado 25.1.0-1446 (the
  ultradev merge at pin `69fb635c2`) added an ID requirement to the space
  overseer: an origin left at zero is refused, every device pointing at it fails
  to be added, and the first `xrCreateSession` dereferences the missing space and
  dies with SIGSEGV (139). The driver zero-inits the origin and only fills name,
  type and offset, so it has to call `u_tracking_origin_id_generate()`.
- `0002-pimax_p3c-refuse-jumps-the-imu-disagrees-with.patch` — three related
  guards on the tracked jump path:
  - refuse any solve whose orientation disagrees with the fused IMU prediction
    by more than `CONSTELLATION_JUMP_IMU_DEG` (60). The prior is the fusion's
    IMU relation history propagated to the sample timestamp, so the gyro rotation
    is already in it and a real flick matches it: a disagreement is a flipped
    ring, never a fast move. Enforced since 2026-12-05, when 22 solves in one
    session disagreed with the gyro by 68-168 deg and the exposure agreement had
    confirmed some of them. `CONSTELLATION_JUMP_IMU_WINDOW_S` (0 = always) and
    `CONSTELLATION_JUMP_IMU_DEG=0` restore the old behaviour;
  - refuse a re-anchor more than twice `CONSTELLATION_HEAD_MAX_CM` from the
    head after a prior reset. With no prior to compare against, the escaped
    solve used to be taken as it came: a 13 m mirror-ring answer became the new
    anchor and the controller teleported across the room (2026-12-05);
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
  - the per-camera blob-ownership test (`in_gate_steals_other_device`) runs on
    every in-gate solve, not only when the solve lands near the other device:
    complete overlap with the other device's projected LED footprint always
    refuses, partial overlap still needs the solve to be near it. Two physically
    separate rings cannot fully overlap, so a two-handed grip where they merely
    touch in one camera is not refused;
  - the prior escape may only anchor on a solve worth trusting:
    `CONSTELLATION_ESCAPE_MIN_BLOBS` (4), `CONSTELLATION_ESCAPE_MAX_REPROJ_PX`
    (3), the gyro check and arm's reach. Refusing leaves the fusion alone, so
    the coast/hold logic reports the device as untracked instead of placing it
    somewhere wrong. `CONSTELLATION_ESCAPE_HOLD_S` (5) drops every test in this
    block after that long without one qualifying solve, so a hard case still
    recovers rather than staying frozen;
  - the escape's 10-rejection threshold is counted per *solve*, so when the tracker drops samples it stretches in
    wall-clock time: the 2026-12-06 log has bursts of 1251 dropped samples a minute, and three streaks of exactly 10
    solves spread over 23.8 s, 17.9 s and 8.6 s. The trigger now also fires at 3 solves once 2 s have passed, which
    keeps the 1 s floor when solves flow and caps the starved case at a few solve periods. The IMU veto still stands
    down only at 10 rejections, so a flipped solve cannot anchor on three;
  - escaped solves are the *only* way a pose moves without a confirmed jump
    (`Accepted confirmed jump` was 0 in the 2026-12-05 session while six escapes
    fired), so the escape must not be able to reach a solve the gyro veto refused.
    It cannot: a refusal returns before the escape is evaluated. A prior that has
    already piled up `CONSTELLATION_JUMP_IMU_DEG` rejections makes the veto stand
    down instead, so an escape is still reachable and no device can lock out.

After a sync, `git diff --stat upstream/main` should show only this directory and
the local commits. A patch that upstream accepts is deleted from here.
