# Local patches

`main` carries the downstream fixes directly (single-branch model): it is upstream
`DByte308/p3cExtended` plus these patch files. Syncing upstream is a normal merge
into `main`, and `patches/local/` must survive it. Do **not** adopt upstream's
tree with `git read-tree --reset upstream/main` — that deletes this directory.

The packaging PKGBUILD applies these on top of the pinned fork checkouts, in name
order, and aborts if one does not apply:

- `patches/local/monado/*.patch` applies to the Monado fork checkout.
- `patches/local/envision/*.patch` applies to the Envision fork checkout the same way.

Current patches:

- `0006-pimax_p3c-use-the-calibrated-grip-lever.patch` — `DEFAULT_GRIP_LEVER` becomes `[0, 0.035248, 0.035019]`
  (was `[0, 0.020248, -0.030019]`). Calibrated on 2026-12-06 by matching the rendered hand to the real one: the
  correction is 6.7 cm and flips the sign of z, so the old default was on the wrong side of the ring, not merely
  imprecise.
- `0005` also carries the prior-independent rescue search: `rescue_search.{hpp,cpp}` enumerate contiguous
  angle-sorted blob blocks against every model gap run (both directions) *without reading `matched_device_id`*,
  then PnP each surviving candidate from a neutral seed. It runs only when the gyro veto refused the fast path, and
  accepts only a candidate whose orientation agrees with the IMU prior within `CONSTELLATION_JUMP_IMU_DEG`, so it
  cannot introduce a flip. `CONSTELLATION_RESCUE_SEARCH` (1) disables it entirely; `CONSTELLATION_RESCUE_MAX_CANDIDATES`
  (3) bounds the PnP calls per refusal.

- `0005-constellation-lock-the-correspondence-from-the-gap-pattern.patch` — new `pose_gap_lock.{hpp,cpp}` plus
  matching hooks in `pose_metrics.c`: the ring's angular gap sequence is slid over the observed blob gaps (both
  directions, every start offset) and a run that reproduces them within `CONSTELLATION_MATCH_GAP_TOL_PERCENT` (25)
  becomes a hard blob->LED lock. With a lock, `cross_model_refuses()` fits the *other* hand's mirrored model to the
  same blobs and refuses the solve when it wins by `CONSTELLATION_CROSS_MODEL_MARGIN_PX` (2). Without a lock —
  fewer than 4 blobs, no plausible run, or the tolerance set to 0 — every path falls back to the previous
  unconstrained matcher. Measured basis: 3 consecutive gaps identify a ring position in 14 of 15 cases, 4 in all 15;
  the two LED models are exact mirrors, and the best *proper* rotation between them still leaves 15.4 mm
  (~8 px at 0.6 m), which is what makes the cross-model comparison meaningful.

- `envision/0001-hide-managed-env-vars-and-audit-them.patch` — the Pimax pages are the editor for 46 environment
  variables; the generic Environment Variables lists (Preferences and the profile editor) no longer show those keys,
  and adding one there is refused with a log line. At start-up every managed key is compared against what the
  process actually inherited: a key that only comes from the session environment, or whose session value differs
  from the profile, is logged, because the GUI cannot see that and the session value wins.

- `0001-pimax_p3c-drain-the-haptic-queue-every-poll.patch` — send up to eight
  queued haptic frames per command poll instead of one, so a continuous effect
  does not arrive ~160 ms late behind a full 16-frame queue.
- `0002-pimax_p3c-refuse-jumps-the-imu-disagrees-with.patch` — three related
  guards on the tracked jump path:
  - the gyro veto is back on (`CONSTELLATION_JUMP_IMU_DEG` 60) but only while the fusion's own orientation
    uncertainty is within `CONSTELLATION_JUMP_IMU_MAX_SIGMA_DEG` (10 deg). A prior that admits 30 deg of
    uncertainty must not veto an optical solve; that is exactly what it did on 2026-12-06, when the two sat 79-179
    deg apart and turning the veto off made both controllers steady. The veto is still the only thing that catches
    a mirrored ring repeating the same wrong answer, so it is gated rather than dropped;
  - (superseded) the gyro veto is **off by default** (`CONSTELLATION_JUMP_IMU_DEG=0`) as of 2026-12-06 04:27: with it at 60 the
    fused prior and the optical solves sat 79-179 deg apart for minutes, and turning it off made both controllers
    steady in the same session. That is a statement about which side is wrong - the solves, not the prior - so the
    filter that trusted the prior had to go. Set 60 to restore it;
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
  - that bound is checked on every escape: `prior_untrusted` used to be part of the condition, and since the first
    escape sets it and only an accepted re-acquire clears it, every later escape skipped the check - the 04:06 log
    has no `Held escape` at all while leaping eight times;
  - `ESCAPE_HOLD_S` may relax the blob/RMS quality gates, never the angle bound: the 05:19 log re-anchored on a
    solve "174 deg / 36 cm" because 16 s of rejections had relaxed the check, and that is a flip, not a quality
    problem;
  - a re-anchor may not move the device more than `CONSTELLATION_ESCAPE_MAX_CM` (60) from its prior. The 04:56 log
    escapes once on a solve 9 deg but 132 cm away: a hand cannot travel 1.3 m without rotating, so that is a
    depth-ambiguous answer, and no angle bound can see it;
  - every constellation option that differs from its default is logged once at start-up. These are set in the
    desktop profile rather than on a command line, so a leftover from an experiment is otherwise invisible - and one
    can cancel another (see below);
  - `ESCAPE_MAX_DEG` 0 follows the jump veto, but never down to zero: with the veto turned off the 05:45 log
    re-anchored on 171/168/145/131/121 deg solves, because "follow the veto" followed it into "no limit at all";
  - `CONSTELLATION_ESCAPE_MAX_DEG` (0 = follow `CONSTELLATION_JUMP_IMU_DEG`) can give the escape its own, tighter
    bound. It is 0 by default: with the jump veto off (38) a tight escape bound only freezes a drifted prior it
    cannot reset, instead of the jump veto's
    60 deg: an escape exists to fix a drifted prior, and nothing moved, so a solve a third of the way to a flip is a
    bad solve, not a drift. The 2026-12-06 04:06 log re-anchored eight times on 23-55 deg leaps, every one legal
    under the 60 deg veto, and each one a visible teleport;
  - a re-anchor is refused for `CONSTELLATION_ESCAPE_COOLDOWN_S` (3) after the previous one, and the start-up
    window needs 3 agreeing exposures instead of 2. The 2026-12-06 04:06 log leaps eight times in 37 s - each leap
    to a pose 23-55 deg and up to 69 cm from the prior - while device 0 piles up 1024 refusals, so the two worlds
    bounce off each other. A wrong leap now ends as a frozen controller instead of a flying one;
  - escaped solves are the *only* way a pose moves without a confirmed jump
    (`Accepted confirmed jump` was 0 in the 2026-12-05 session while six escapes
    fired), so the escape must not be able to reach a solve the gyro veto refused.
    It cannot: a refusal returns before the escape is evaluated. A prior that has
    already piled up `CONSTELLATION_JUMP_IMU_DEG` rejections makes the veto stand
    down instead, so an escape is still reachable and no device can lock out.
  - the first pose is seeded without the arm's-reach gate: a device with no prior confirms over three exposures
    with a 50 cm / 30 deg tolerance instead of 5 cm / 5 deg. Both that gate and this one exist to protect a pose
    that is already there; on a seed they only block, because the head origin is wherever SLAM started (often a
    desk) and a hand being picked up moves more than 5 cm per exposure. The 2026-12-06 03:38 log holds five first
    poses in a row and reaches its first gated solve 22.2 s after SLAM came up;
- `0004-pimax_p3c-tap-the-ir-stream-the-leds-are-visible-in.patch` — add a second frame tap on the IR stream
  (`PIMAX_ROOMMAP_IR_FRAMES=1`, default off, `$XDG_RUNTIME_DIR/p3c-ir.frames`). The existing tap only mirrors the
  *visual* bands that feed SLAM, so a measurement of "do the controller LEDs blink" was looking at the room, not at
  the LEDs: the LED stream is the IR one, pushed to the constellation tracker. Off by default because a band is
  1.2 MB and 60 Hz of that is ~74 MB/s into a tmpfs.

`0003` (tracking-origin id) was accepted upstream as `6fdf61a7` and has been removed from this directory: the driver
now calls `u_tracking_origin_init`, which assigns the id.
After a sync, `git diff --stat upstream/main` should show only this directory and
the local commits. A patch that upstream accepts is deleted from here.
