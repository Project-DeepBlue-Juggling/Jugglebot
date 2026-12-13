---
title: "The 2.27 s from release to ready in joined mode was a sim gate artefact, not the plan: the joined Segment already ends with the Hand at REST, and the gate now reads 0.46 s (BUG-222 withdrawn as filed); I-EXCH-3 accepted by the owner"
type: investigation
date: 2026-12-13
status: complete
phase: "Offline after the Sitting of 2026-12-13"
related_plan: human-partner-juggling.md
related_issues: [BUG-222, FEAT-82, IDEA-16]
files_changed:
  - sim/human_exchange_gate.py
  - sim/skills_gate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/sim/test_human_exchange_gate.py
  - tests/motion/test_joined_exchange.py
  - tests/ros/test_skill_node_joined_exchange.py
---

# Joined Throw: ready at the tail's end

## Summary

The owner asked why joined mode still needed 2.3 s from release to ready. It does not. The number came from the sim gate. Held on `offline/joined-exchange`, unflown.

## Discussion

BUG-222 said the joined Segment ends with the Hand at the stroke bottom (0 rev), so every Throw needs a RETURN REST of 1.45 s. That hypothesis is withdrawn. The planned Segment's last Knot has the Hand at REST (0.0614 rev, speed and acceleration 0) and the Platform Level at the wait Site, at all 9 nomination cells and at Dwell 0.70, 0.55 and 0.45.

Two faults in the gate made the delay:
- The sim stopped streaming at the record's end. The firmware twin then extrapolated the tail's braking (545 rev/s² one Knot before the end) and the Hand drifted 2 mm down to 0 rev, which triggered the RETURN REST. The robot's emitter keeps sending the last Knot; with that held, the twin stays at REST.
- The gate waited for the Ball to cross the Partner point (release + 0.82 s). The node decides at the record's end + 0.05 s.

Fix: the `human_exchange` gate holds the last Knot (opt-in `hold_last_knot`) and decides readiness when the node does. The planner, the node, every limit and the 0.40 s tail are unchanged.

I-EXCH-3 (the joined Segment's lateral jerk credit) is now marked ACCEPTED, with the owner's rule of 2026-12-13: only Platform lateral jerk counts against the lateral jerk bound; the apparent lateral jerk of a tilted Hand stroke does not.

## Results

Sim gate, launch release shape, 2026-12-13, `python sim/skills_gate.py --pattern human_exchange --joined --partner-point-mm 550 300 --point-z-mm 1100 --joined-dwell-s 0.70 --seeds 0 1 2 3 4 --n-throws 10 --inject-miss-every 5`:
- 50 of 50 joined Segments planned, 40 of 40 real lobs caught, Catch to release within 0.018 s of the Dwell, 0 keep-out breaches, own Ball declined 80 of 80.
- Release to ready: p50 0.460 s (was 2.27 s), max 0.554 s against the 0.50 s line. The 40 caught lobs are all at 0.46 s; the 10 empty strokes are at 0.55 s because the miss verdict comes 0.5 s after the release.
- Crossing at the aim: p50 16.9 mm against 10 mm, unchanged.

What still stands between this and a cascade (the robot's empty time must be 0.36 to 0.45 s):
- The own-Throw time window declines any lob first seen before release + 1.356 s. It is a backstop behind the identity rule and can be switched off (`human_exchange_own_throw_window`).
- A lob first seen before the tail ends is declined and not picked up later. With the window off, the earliest lob the robot can take touches down about 1.2 s after its release.
- The next Catch must be planned into the tail (a re-plan of the tail into the next Catch window). The executor can splice a Catch onto a running record; the policy, the node's rest-only planning and the per-Attempt bookkeeping cannot yet. That is plan phase P8.

## Verification

- 2026-12-13, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on tip a611c897 (idle box): parallel **13559 passed, 67 skipped, 1 xfailed in 1036.25 s**; serial **18 passed in 65.37 s**; RESULT: PASS.
