---
title: "The joined exchange Throw is made to plan under the continuous Hand release: release pulled in to ±60 mm, aim capped 550 mm toward the stand, and a per-Segment lateral jerk credit for the tilted Hand stroke (I-EXCH-3, PROPOSED); every joined check now runs at the launch file's release shape"
type: investigation
date: 2026-12-13
status: complete
phase: "Offline after the Sitting of 2026-12-13"
related_plan: human-partner-juggling.md
related_issues: [FEAT-82, BUG-224, FEAT-83, BUG-222, IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/segments.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot_interfaces/srv/InstallSegment.srv
  - sim/human_exchange_gate.py
  - tests/launch_shape.py
---

# The joined exchange Throw under the continuous release

## Summary

The joined rehearsal of 2026-12-13 was refused on the robot (`2026-12-13-sitting-debrief.md`): the robot plans the continuous Hand release and the offline checks had planned the stepped one. The owner chose to keep the continuous release. This entry makes the joined Segment plan with it. Held on `offline/joined-exchange`, unflown.

## Discussion

**What binds.** Under a release Tilt of 7 to 11 deg the Hand's stroke has a sideways component in the world frame. The cup QP boxes world xy jerk at `max_jerk_xy` 300 m/s³, a model bound written for Platform translation. The tilted stroke's own sideways jerk is charged against it, which caps the stroke's jerk near 1700 m/s³ instead of 6000. The continuous release needs that jerk to bring the Hand's acceleration through g at the release; the stepped release does not. Columns throws near vertical, and the MAGAZINE Throw is closed form, so neither meets the box. Evidence at the wait Site: 300 mm plans, 400 mm is refused `HAND_LIMIT_ACC`, 450 mm is infeasible, 650 mm is refused `HAND_STROKE`.

**Second cause.** A Catch near the edge of the ±150 mm Cup box fails in the SETTLE tail in either release shape.

**What was ruled out.** The Dwell, the tail length, the release height, a lower or higher Apex and an arrival-time pin do not rescue it: without the box change the reach ends between 350 and 400 mm, and an aim that short puts the owner's hand inside the 150 mm keep-out for part of the lobs (15 of 27 plan).

**What was built (spec J+).**
- Release xy: the caught xy clipped to ±60 mm per axis (a carry of at most 90 mm per axis). One helper, `exchange.joined_release_xy`.
- Aim: on the line from the release to the Partner point, at most 550 mm out, at the Partner point's height. A stand beyond that is thrown toward, never refused (owner decision). `point_max` is checked on the aim; the keep-out and `point_min` on both the stand and the aim.
- Lever box: for this Segment only, `max_jerk_xy` becomes 300 + tan(release Tilt) × `max_jerk_z` (about 1210 m/s³ at 8.6 deg). New `CatchTerminal.lateral_lever_box`, carried on `InstallSegment` so `trajectory_node` plans the same program. Every other Segment is unchanged.
- The Sitting limits are unchanged and `validate_cycle` gates Legs and Hand as before. I-EXCH-3 states this and is marked PROPOSED: the owner has not yet accepted the box change.
- Default Partner point moved from (340, 225) to (550, 300), the measured stand. It only seeds the running mean before the first lob.
- Parity: `tests/launch_shape.py` reads `release_acc_step` from the launch file. The joined tests, the nomination parity test (now with the three joined strings) and the sim gate all use it.

**Tradeoff accepted.** Pulling the release in makes most joined Throws a carried Ball (I-CARRY-1). The sim cannot show the release residual of a carry, so the first flight has to.

## Results

- Replay of the 39 real lobs of 2026-12-12 and 2026-12-13 (design probe): 26 of 27 caught lobs plan at Dwell 0.70, 0.55 and 0.45 (minimum margins 0.076, 0.073, 0.052). The Ball arrives 0 to 160 mm short of the stand, flight 0.83 s.
- Nomination at the measured stand: 9 of 9 cells plan, margins 0.34 to 0.52, release Tilt 8.6 deg.
- One Segment at 600 mm: margin 0.464; Leg jerk 54 % of its cap (binding), Leg acceleration 34 %, Leg speed 25 %; Hand minimum 0.040 rev; Hand acceleration continuous through the release (1887, -184, -2098 rev/s²).
- Sim gate, continuous release, 2026-12-13, `python sim/skills_gate.py --pattern human_exchange --joined --partner-point-mm 550 300 --point-z-mm 1100 --joined-dwell-s 0.70 --seeds 0 1 2 3 4 --n-throws 10 --inject-miss-every 5`:
  - 50 of 50 joined Segments planned, 40 of 40 Catches, Catch to release within 0.018 s of the Dwell;
  - 0 keep-out breaches, 10 empty strokes with no Fault, own Ball never planned;
  - two lines fail as they did before this change: crossing p50 16.9 mm against 10 mm (max 17.4 within 30), and release to ready 2.27 s against 0.50 s (BUG-222, the Hand ends at the stroke bottom).

## Verification

- 2026-12-13, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on the code tip (run 1, before the two test-figure fixes): parallel 2 failed, 13549 passed, 67 skipped, 1 xfailed in 1029.77 s; serial 18 passed. The two failures asserted the old default stand (340, 225) and are fixed in the next commit.
- 2026-12-13, same command on the tip with those fixes (run 2): parallel **1 failed, 13550 passed, 67 skipped, 1 xfailed in 1050.65 s**; serial **18 passed in 65.70 s**. The one failure is `tests/ros/test_ball_tracker_trapped_warn.py::test_warns_and_throttles_to_one_hertz`, a file this branch does not touch; it passed in run 1 and passes alone (`pytest -q tests/ros/test_ball_tracker_trapped_warn.py`, 3 runs, 6 passed each). The gate's own verdict for run 2 is FAIL on that one test; no run was fully green.

## Open

- The owner's acceptance of I-EXCH-3.
- BUG-222: 2.27 s from release to ready in joined mode.
- The joined check's wall time on an idle box: measured 2026-12-13 on an idle box, 9 nomination cells in 0.53 s (about 59 ms each), against a plan lead of 0.62 s. Not measured on the robot under launch load.
- The joined Throw writes no Learner row yet.
