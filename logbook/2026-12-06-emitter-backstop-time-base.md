---
title: "Emitter step backstop bound follows the Knots elapsed since the last shipped frame (a skipped tick at a Throw release no longer trips the Hand bound)"
type: bugfix
date: 2026-12-06
status: complete
phase: "stream delivery contract, Event B fix 1"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - tests/ros/test_trajectory_node.py
  - logbook/2026-12-06-emitter-backstop-time-base.md
  - logbook/INDEX.md
subsystem: [ros-nodes, motion]
tags: [safety, emitter, backstop, hand]
---

# Emitter step backstop time base

**What.** `trajectory_node.py::_emit_once` compares each frame's u0 with the last SHIPPED frame's u0 against a
one-Knot bound (Leg `max_step_rev` 0.3 rev, Hand `hand_vel_limit_rps x knot_dt_s` 5.0 rev). Both bounds are now
multiplied by `_emit_step_knots(t_k, last_ship_t_k, knot_dt_s)`: the grid Knots between the two frames, rounded
to nearest, at least 1, at most `EMIT_STEP_MAX_KNOTS = 2` (owner to confirm the cap). The last shipped frame's
grid knot is kept in `_last_ship_t_k`, written with the two priors on every send. The rejection text now names
the Knot count (`emitter hand step X rev > Y bound (2 knot): froze to hold`). The rates (200 rev/s Hand, 12 rev/s
Leg) and the freeze itself (`HoldPlan(_last_pose)`) are unchanged.

**Why.** On 2026-12-06 15:53:49 (Sitting 2, rotating Columns Attempt 3) tick k ran about 10 to 14 ms late, the
emitter loop skipped tick k+1, and tick k+2 compared a frame 50 ms on with a 25 ms bound: 5.780 rev at the
Throw release (116 rev/s) against 5.000 rev. The freeze stopped the Hand mid-stroke and the Attempt ended
LANE_REFUSED. A freeze tick also ships nothing, so the frame after it is 2 Knots on too. The same trip happened
on 2026-11-06 (Hand 5.310 rev) and its Leg twin on 2026-12-02 (0.354 rev against 0.3).

## Discussion

**Scaling beats raising the bound.** A larger fixed bound (say 10 rev) would also remove this trip but would
double the allowed one-Knot step on every on-time tick, nearly all of them, so a real plan
discontinuity of up to 5 rev in one Knot would ship. Scaling keeps the on-time check bit for bit and widens it
only when the frames really are further apart, so it is the same velocity limit measured over the true interval.
The pump already made this choice for its own gate on 2026-09-17 (`teensy_link/setpoint_pump.py`, a rate over
wall-clock time since the last accepted frame). The emitter counts grid Knots instead of wall time because
both frames sit on the emitter's Knot grid, so the count is exact and needs no lateness floor.

**The cap.** Uncapped, a long pause (the emitter returning early with streaming on, or a long thread stall)
would widen the bound until it checks nothing. The cap is 2: the smallest value that removes the measured
false trip (one skipped tick; of 16,963 emitter wake-gap windows on this flight none was above 50 ms), and the firmware's
cover at the shipped 3-Knot depth (`frame_knots - 1`). Past it the firmware has already run out of the last
frame's Knots and stopped the lane, so a wider bound would protect no continuity. A Throw at peak speed across
two skipped ticks (3 Knots, about 9.5 rev at 127 rev/s) still passes under 10 rev; above about 133 rev/s it
would trip, which is accepted. With deeper frames (7 Knots) the owner may prefer `frame_knots - 1`.

**Owner decision, 2026-12-06: the cap follows the frame depth.** The cap is not a literal 2 but the Setpoint
frame depth minus 1, at least 1 (`_emit_step_cap(self._emitter.frame_knots)`; 2 at the shipped 3 Knots, 6 if
frames go to 7). Reason: past frame depth minus 1 Knots the firmware's cover has lapsed and it has stopped the
lane itself, so the host check need not tolerate more. The 200 rev/s Hand limit and the 0.3 rev Leg bound per
Knot are unchanged. This replaces the "owner may prefer `frame_knots - 1`" note above.

**Accepted false trip beyond the cap.** A gap past the cap (3 or more Knots at depth 3, two consecutive skipped
ticks) is still judged against the capped bound, so a legitimate plan faster than about 133 rev/s on the Hand or
8 rev/s on a Leg still freezes to a hold. Accepted: the firmware has already stopped the lane by then, so the
freeze costs no continuity the lane still had, and uncapped the check would vanish on a long pause. The old code
tripped there too, so it is not a regression.

**Why `_last_ship_t_k` is not reset.** It is read only while a prior frame value exists, is written only together
with the priors at the ship site, and every reset nulls the priors, so a stale stamp can never widen a bound.
`test_the_last_shipped_stamp_is_written_only_with_the_priors_and_resets_clear_them` pins it.

**What it does not fix.** After a real trip, the freeze still holds at the last frame's u0 with no Hand track
(Event B bug 2) and the forwarder can send a pure hold before the stop curve ends (bug 3). Both are separate
design Items.

Verification: Full-tier gate on the integration branch offline/fixes-2026-12-06-int-audit at d94f529e (this change merged with the other four of 2026-12-06), run 2026-12-07, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`: parallel phase 13,012 passed, 58 skipped, 1 xfailed in 1008.51 s; serial phase 18 passed; RESULT PASS. An earlier run on 863b64ad (2026-12-07) failed with 222 failures in four classes, each fixed on the branch before this run. Not yet flown.
- Integration gate (2026-12-07): three backstop tests hard-coded the depth-3 cap of 2 and failed in the depth 7/4 tier; they now take the cap from the node's own `frame_knots` and pause 2 cap + 1 Knots (5 at depth 3, as before), and the Leg pause case became its own test.
- `python -m pytest tests/ros/test_trajectory_node.py -q` (2026-12-07), plain and with `JUGGLEBOT_TEST_FRAME_DEPTH=7/4 ... -m "not nightly"`: **182 passed in 9.31 s** and **182 passed in 9.56 s**.
