---
title: "BUG-176 again: a held-Tilt Catch now inherits its record's levelling frame by identity (same offset, trim and tilt map), not by a 2e-3 rad size bound that read map travel as a re-level; refused human Throws leave the goal's Throw cap and get their own count in the result line"
type: bugfix
date: 2026-12-06
status: complete
phase: "BUG-176 offline fix 2"
related_plan: tilted-frame-cup-solver.md
related_issues: [BUG-176, FEAT-74]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/magazine_throw.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/sim/test_tilt_pin_seed_frame.py
  - tests/ros/test_skill_node_human_catch_audit.py
subsystem: [skills, planner, levelling]
tags: [human-catch, tilt, levelling, tilt-map]
---

# BUG-176 again: the held Catch inherits its frame by identity

## Symptom

Sitting 2026-12-06 (robot-2, `temp/logs/launch_2026-12-06_2.log`): in the
tilted `human_catch` goals, `TILT_PIN` refused 29 of 53 claimed Throws (G4 7,
G5 9, G6 10, G7 3). The first fix (`logbook/2026-12-03-tilt-pin-seed-mismatch.md`)
planned the first Catch after each pre-tilt REST. Then one Catch ended at a
Site far from the wait Site, the return REST brought the Platform back, and
every later lob was refused with one gap per goal (0.1263, 0.1447, 0.1714,
0.2389 deg). A refusal moves nothing, so the record, the seed and the gap
stayed the same until the goal ended. The refused Throws also counted toward
the goal's cap of 15, and the result line lumped them into "not confirmed".

## Root cause

`executor._held_seed_frame` inherited the record's frame only while the live
frame differed from it by less than `FRAME_INHERIT_TOL = 2e-3` rad per
element. It was sized from the 0.06-0.09 deg (1.1-1.5e-3 rad) of 2026-12-02,
where the REST ran from the Active pose. A return REST from a far Catch Site
crosses more of the tilt map: 2.2e-3 to 4.2e-3 rad on the night, and up to
5.2e-3 rad over the +-200 mm box. The guard read that map travel as a
re-level and kept the live frame, so the pin refused as before the fix.

**Probe** (`scratchpad/probe2/probe_gap.py`, 2026-12-06; shipped map
2026-08-10-3bf7964f, the Sitting's offset, `check_segment` with an ended REST
record and the node's re-keyed `seed_rest`, lob 490):

| REST start (platform) | Tilt | Gap | max element diff | shipped | bound lifted |
|---|---|---|---|---|---|
| (0, 0) | 4 deg | 0.0774 deg | 1.23e-3 | plans | plans |
| (127, 10) | 4 deg | 0.1362 deg | 1.71e-3 | plans | plans |
| (-34, 124) | 4 deg | 0.1702 deg | 2.97e-3 | `TILT_PIN` | plans (0.645) |
| (150, -70) | 4 deg | 0.2468 deg | 3.41e-3 | `TILT_PIN` | plans (0.672) |
| (-34, 124) | 8 deg | 0.1697 deg | 2.97e-3 | `TILT_PIN` | plans (0.667) |
| (150, -70) | 8 deg | 0.2437 deg | 3.42e-3 | `TILT_PIN` | plans (0.694) |

The refusal follows the bound exactly: the same Catch at the same gap plans
once the bound is lifted. That confirms the K2 claim (about 85 % sure before
the probe) that the 2e-3 guard is what stood aside.

## Discussion

**Why identity beats widening the tolerance.** The bound was trying to tell
two things apart by size: map travel (the same levelling read at two places,
safe to inherit) and a re-level or a trim (a new levelling, where the old
frame is stale). The two overlap in size. Map travel reaches 5.2e-3 rad over
the box, and a re-level moves the frame by 3e-3 to 12e-3 rad. No single number
separates them. Widening to 6e-3 would cover today's map and box, but it
would also inherit a stale frame after a small re-level, and a new map
capture or a bigger box would need a new number. The difference is not a
magnitude. It is whether the frame was built from the same inputs, and those
inputs are exact: the effective offset (`/gravity_offset` plus
`level_trim_deg`) and the active map's content hash. So the node now builds
a token `(offset_x, offset_y, map_version)` at the one E8 site that builds
the matrix (`trajectory_node._cycle_start_state`), every copy of the matrix
copies the token beside it (`CycleState`/`CycleMeta.levelling_source`), and
the held Catch inherits only when the record's token equals the seed's. This
is also stricter than before: a re-level that moves the frame by less than
2e-3 rad used to be inherited (the red check below shows one at 1e-3 rad);
now it is not.

**What was ruled out.**
- *A node-side epoch counter stamped on the record at install.* A splice
  keeps its predecessor's frame (C-LEVEL-1's in-flight rule). A re-level
  during a streaming record would stamp the new epoch on a record whose frame
  is old, and a held Catch would then inherit the stale frame. The token has
  to travel with the frame. A counter would also need a bump at every writer
  of the offset, the trim and the map (five sites). The token is read at the
  build site and needs none.
- *Keying every REST on its terminal x/y* (option 2 of 2026-12-03, B1(b) of
  the K2 report). It still needs the terminal pose before the solve, and it
  changes the frame of every REST, Columns and Ball Butler Feeds included.
- *Re-seating on a `TILT_PIN` refusal* (B1(c)). It moves the Platform after a
  refusal that promises "nothing moved". That is a behaviour change for the
  owner, not part of this fix.
- *Widening `HOLD_TILT_SEAM_TOL_RAD`.* Rejected again, for the 2026-12-03
  reason: at 0.24 deg the held window would walk the centroid 3.2 mm under a
  line the QP holds fixed.

**Safety property kept.** After a re-level, a trim change or a new map load the
seed's token differs from the record's. The live frame is kept, the next
install takes it (C-LEVEL-1), and the pin may refuse until the next REST
re-seats the Platform, exactly as before. A token that is unknown (`None`)
when a frame is present never counts as the same, so any path that loses the
token fails closed: the Catch is refused, nothing moves. Every sim and pure
caller has no frame and no token, which is unchanged.

**Tradeoffs accepted.**
- The inherited frame can now be up to the map's full change across the box
  (0.30 deg, 5.2e-3 rad) off the map-true frame at the Catch's seed, against
  0.09 deg before. That is the attitude the Platform already holds. On the
  Cup it is up to about 3.9 mm through the 748 mm lever, against Fit-to-aim
  errors of 25 to 85 mm on the night. The return REST is not held: it is
  re-keyed at its own seed and slews, as before.
- The Feed CATCH (`hold_tilt`, Ball Butler Feeds and the Columns lead-in) still keeps the live lookup until a Sitting
  has flown it under I-LEVEL-3.

**Refused Throws and the cap.** The goal's cap now counts `claimed - refused`,
where refused means the policy's `TO_WAITING` outcome: a continuing code
with nothing moved. A Stop, or a code outside the allowlist, ends the
Attempt and is not counted as refused. One consequence: a goal of 15 in which
the planner refuses every lob never reaches its cap. Nothing in the node
bounds that except the operator's Stop (Ctrl-C or a goal cancel). There is no
WAITING timeout, the same as an unbounded goal (`num_cycles` 0). A lob needs
a person to throw it, so the goal cannot loop by itself. Whether a run of
refusals should end the goal is an owner question, not added here.

## Fix

- `motion/skills/INVARIANTS.md` I-LEVEL-3: rewritten first. It names the
  `levelling_source` equality test, explains why a size bound cannot separate
  the cases, and adds the two new tests.
- `motion/unified_cycle.py`: `CycleState.levelling_source` and
  `CycleMeta.levelling_source` (default `None`), copied at every site that
  copies `levelling_correction`: `at_rest`, `release_state_from_meta`,
  `state_at_knot`, `_meta_for` (through `_realize`), the splice's joined meta
  (known only when both halves agree), and the head meta. Also
  `nominate._chain_seed`, `magazine_throw`'s meta and `executor._rest_seed`.
- `trajectory_node._cycle_start_state`: builds the token beside the matrix.
  The degrade path, which is offset-only, names no map.
- `motion/skills/executor.py`: `_same_levelling` replaces `FRAME_INHERIT_TOL`.
  `_held_seed_frame` copies the record's token along with its frame.
- `skill_node.py`: `_goal_human_refused` is counted on `TO_WAITING`, and the
  cap reads `claimed - refused`. The result line appends `, R refused by the
  planner (nothing moved)` after the unchanged `C of N human Throws caught,
  M missed, X not confirmed (...)`, and X no longer includes R.
  `human_catch.HumanCatchPolicy.finished`'s docstring says so.

## Verification

GATE_PLACEHOLDER

- Red check (2026-12-06, `python scratchpad/probe2/red_old.py`, which
  monkeypatches the old `_held_seed_frame` and its 2e-3 rad bound from
  `git show HEAD:...executor.py` into the new tests): **both fail**. The
  far-travel case is refused `TILT_PIN` at 0.2469 deg. The re-level case
  (offset moved 1e-3 rad in x) **inherits the stale frame**, because that
  re-level moves the matrix by less than 2e-3 rad. So the old bound was also
  open on the safety side, for small re-levels. An earlier red run with the
  file swapped (`pytest tests/sim/test_tilt_pin_seed_frame.py -k "far_from or relevel"`)
  failed all three selected cases, the 8 deg far case at 0.2467 deg.
- (2026-12-06, `python -m pytest tests/sim/test_tilt_pin_seed_frame.py -q`)
  with the fix: **6 passed in 80.92 s**.
- Scoped readers (2026-12-06, `flock /tmp/jugglebot-tests.lock python -m pytest`
  over the 37 test files that `grep -rlE` finds reading `levelling_correction`,
  `CycleMeta(`, `_cycle_start_state`, `_held_seed_frame`, `_segment_origin`,
  `_rest_seed`, `_chain_seed`, `magazine_throw`, `_goal_human`, `human_catch result`,
  `finished(`, `solver_worker` or `INVARIANTS.md`, plus `tests/sim/test_human_catch*.py`
  and `tests/sim/test_glossary_avoid_words.py`, `-n 4 --dist loadfile -m "not nightly and not serial"`):
  **2184 passed, 3 failed, 1 xfailed in 2840.05 s** on a box shared with
  other sessions' runs. The 3 were `test_unified_cycle.py::test_the_qp_and_the_gate_stay_within_an_order_of_magnitude`
  (a wall-clock ratio) and two `test_solver_worker.py` round-trip identity
  tests. Rerun alone (2026-12-06, `python -m pytest tests/motion/test_solver_worker.py
  tests/motion/test_unified_cycle.py::test_the_qp_and_the_gate_stay_within_an_order_of_magnitude -q`):
  **27 passed in 7.76 s**.
- The default gate and `--full` were not run here (the unit brief). The change
  is under `ros_ws/` (tier 1) and touches `unified_cycle.py`, which the
  nightly tier reads, so `./run_tests.sh --full` is owed before merge.
