---
title: "BUG-176: REFUSED_TILT_PIN at a held Tilt was a levelling-frame mismatch: a Catch dispatched after its REST ended read the seed through a frame re-keyed on the tilt map at the seed, not the frame the REST commanded it in; a held Catch now takes the record's frame (I-LEVEL-3)"
type: bugfix
date: 2026-12-03
status: complete
phase: "BUG-176 offline fix"
related_plan: tilted-frame-cup-solver.md
related_issues: [BUG-176, FEAT-74]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/sim/test_tilt_pin_seed_frame.py
subsystem: [skills, planner, levelling]
tags: [human-catch, tilt, levelling, tilt-map]
---

# BUG-176: the TILT_PIN seed gap is a levelling-frame mismatch

## Symptom

Sitting 2026-12-02, launch 3 (`~/.ros/log/2026-12-02-22-36-49-593560-jetson-3313562/launch.log`).
In the tilted `human_catch` goals, 24 of 39 Throws ended `REFUSED_TILT_PIN`
("seed attitude off the held receive attitude ... > 0.0573 deg"), nothing moved.
The gap was constant within a run of refusals and varied between goals:

| Goal (log line) | Tilt | Throws | Refused | Gap (deg) | What put the Platform at the Tilt before the refusals |
|---|---|---|---|---|---|
| L3335 | 4 deg | 2 | 2 (L3372, L3399) | 0.0769 | pre-tilt REST, first goal after the fault recovery |
| L3488 | 4 deg | 2 | 0 | none | pre-tilt REST from the wait Site (L3335 ended level there) |
| L3661 | 4 deg | 10 | 7 (L3779-L4341) | 0.0614 | 178 and 179 planned and flown, then the return REST after 179 (123 mm from the wait Site) |
| L5022 | 4 deg | 4 | 0 | none | 4 planned, ended at the Leg 0 fault |
| L5962 | 4 deg | 6 | 6 (L6113-L6316) | 0.0770 | pre-tilt REST, first goal after the Leg 0 recovery |
| L6568 | 8 deg | 15 | 9 (L6730-L7050) | 0.0874 | after the first flown Catch's return REST |

The held attitude is the same in every 4 deg goal, (-2.3511, 3.2361) deg, and
(-4.7023, 6.4721) deg at 8 deg. The gap only changes when a REST has run, so it
depends on where the last REST started, not on the Throw.

## Root cause

The node builds a fresh seed's levelling frame in one of two ways, and which
one it uses depends on timing:

* **Record still streaming** (the Catch is dispatched before the REST ends): no
  `seed_rest`. `executor._rest_seed` seeds from the record's terminal knot in
  **the record's recorded frame**.
* **Record ended** (`t_now >= record.end_s`, every Catch dispatched from
  WAITING): `trajectory_node._cycle_start_state` reads the commanded pose (the
  terminal hold, `CyclePlan.final_pose`, exactly the record's last knot) and
  builds a **new** frame with `levelling.correction_for_pose(offset, tilt_map,
  pose)`, keyed on the seed's x/y.

The tilt map is active (`tilt map loaded: 2026-08-10-3bf7964f`, L41; `levelled:`
L289). The REST that put the Platform at the Tilt was planned in the frame keyed
at **its own** seed, so its terminal attitude `correct(hold, C(start))` is
exactly the hold in that frame. The late Catch reads the same commanded
attitude through `C(end)`, which differs by the map's change across the REST's
travel. `unified_cycle._seed_tilt_pins` therefore reports a gravity-frame seed
that is off the hold by that change, and the pin check at
`unified_cycle.py:2583` refuses it. Both sides compute the attitude correctly in
their own frame. They disagree because they use two frames.

**Evidence.** I replayed this with
`scratchpad/probe/probe_pin.py` and `probe_repro.py` (2026-12-03), using the
shipped map and the Sitting's effective offset (x = -0.003070, y = +0.011941 rad):

* At 4 deg, a pre-tilt REST from platform (0, 0) (the Active pose) to the wait
  Site ends at (-47.1, +2.3) mm. The map residual is (-0.000491, -0.001077) rad
  at the start and (+0.000072, +0.000148) rad at the end. The difference,
  1.35e-3 rad, is **0.0774 deg**. The live log shows 0.0769 (L3335) and 0.0770
  (L5962), the two goals that started after a fault recovery.
* The same REST starting at the wait Site gives 0.0044 deg (L3488 planned
  normally), and starting at (80, 63) gives 0.0406 deg. In each case the size of
  the gap follows how far the REST travelled.
* Through the executor (`check_segment` with the ended record and the
  re-keyed `seed_rest`), the Catch is refused `TILT_PIN` at 0.0774 deg (4 deg)
  and 0.0729 deg (8 deg). With the same record and no `seed_rest` (the
  streaming route), it plans with margin 0.658 and 0.680.
* In the offline gate (`sim/human_catch_gate.py`) every frame is `None`, so
  this cannot happen there. That is why `tests/sim/test_human_catch_tilted_frame.py` passed.

## Discussion

**What was ruled out.**
- *Measured or realised pose:* the seed is the commanded terminal hold
  (`CyclePlan.state_at` returns `final_pose` past the end). Pose and Leg
  feedback play no part.
- *Wire or knot-grid quantisation, FK round trip:* the planner never sees the
  wire. The pin compares two floats from the same plan.
- *The `rz` projection in `_tilts_to_plan`:* with one frame, the round trip
  leaves 1e-4 deg, about 500 times below the gap.
- *A Tilt-map or levelling change between goals:* there was one `levelled:`
  line (L289). The map and the offset did not change across the launch.
- *"The tolerance is tight":* 0.0573 deg is tight on purpose. The gap is a
  frame error, not noise, and it would have grown with a longer REST.

**Why inherit the record's frame, and only for held windows.** I considered
three fixes:
1. *Widen `HOLD_TILT_SEAM_TOL_RAD`.* Rejected. That is an owner threshold, and
   it would not stop a slew. A seed 0.0874 deg off forces the held window to
   close the gap over its first knot or two: 748.2 mm x sin(0.0874 deg) =
   **1.14 mm** of centroid walk under a line the QP holds fixed, or 0.0043 Leg
   rev (0.30 mm of Leg at 70 mm/rev) in 25-50 ms. That stays inside the
   install gate's 0.06 rev, but it is exactly the in-window attitude slew the
   pin exists to prevent.
2. *Key every REST's frame on its terminal x/y.* This is physically the most
   accurate: the attitude would be map-true at the wait Site. But the node
   would have to predict the REST's terminal platform pose before the solve,
   or solve twice. It also changes the frame of every REST, including
   Columns and Ball Butler Feeds.
3. *Make the held Catch use the frame that commanded its seed* (chosen). The
   streaming route, `executor._rest_seed`, `nominate._chain_seed` and every
   splice (I-LEVEL-2) already do this, so only the node's late route was
   different. The rule is narrow: a CATCH whose terminal names `fixed_tilt`
   (the tilted human Catch), whose `seed_rest` sits on the record's terminal
   knot (within 1e-9) and whose live frame is within 2e-3 rad of the record's.
   The `reload` CATCH (`hold_tilt`: Ball Butler Feeds and the Columns lead-in)
   holds an attitude too, but it is left on the live lookup until a Sitting
   has flown it under this rule (audit 2026-12-03). For a held window a frame step at the seam has nowhere to go. Every
   other window re-pins knot 0 to the seed's float and its schedule slews, so
   those windows keep the live lookup (C-LEVEL-2's per-position correction).
   After a re-level or a `level_trim_deg` change the frames differ by more
   than 2e-3 rad, the live frame is kept, and the next install picks up the
   new frame (C-LEVEL-1); the pin may then refuse, as it did before the fix.

**Tradeoffs accepted.**
- The held Catch now holds the attitude the Platform already holds, in the
  REST's frame. By the map that is up to 0.09 deg off true gravity at the wait
  Site, the same as before the Catch. A 0.09 deg error in the Cup axis does not
  matter for a Catch: the arrival residuals are several degrees.
- A re-level during a held span moves the frame by more than the 2e-3 rad
  bound, so the held Catch keeps the live frame and may be refused by the pin
  until the next REST re-seats the Platform.
- The timing-dependent frame derivation still applies to windows that are not
  held. There it is absorbed: knot 0 is pinned, and the attitude belief moves
  by at most 0.09 deg. It is listed as a follow-up rather than changed here,
  because changing it would alter the Throw path.

## Fix

- `motion/skills/INVARIANTS.md`: new row **I-LEVEL-3**, written before the code.
- `motion/skills/executor.py`: `_held_seed_frame` (with `_holds_attitude` and
  `SEED_ON_TERMINAL_TOL = 1e-9`), applied in `_segment_origin`'s fresh branch
  to `seed_rest`. This is the one place both `install_segment` and
  `check_segment` derive a fresh seed, so the live check and the install agree.
- `tests/sim/test_tilt_pin_seed_frame.py`: reproduces the live refusal through
  `check_segment` at 4 and 8 deg, with the two residuals measured from the map
  pinned as constants. It also pins the helper's four branches.

**One cycle with the change (4 deg, pre-tilt from the Active pose).**
1. The pre-tilt REST is planned from (0, 0) in frame `C0 = C(0, 0)`. Its last
   knot is (-47.1, +2.3) mm with plan tilt `T0 = correct(hold, C0)`.
2. While WAITING, the wire holds `T0`, so the Legs hold still.
3. On a Throw, the node seeds the Catch live (`_cycle_start_state`): pose =
   `final_pose`, frame `C1 = C(-47.1, 2.3)`. In `_segment_origin` the pose
   equals the record's last knot and the terminal has `fixed_tilt`, so the
   seed's frame becomes `C0`.
4. `_seed_tilt_pins` gives `uncorrect(T0, C0)`, which is the hold to 1e-4 deg,
   so the pin passes. The schedule is constant at the hold, and
   `_tilts_to_plan(hold, C0)` gives `T0` at every knot. Knot 0 is re-pinned to
   `T0`'s float.
5. At the splice the Legs are commanded exactly what they hold: 0.000 rev of
   drift, no attitude step and no in-window slew. The Catch's translation runs
   at a constant attitude, as before.
6. The return REST is not held. Its frame is keyed live at the Catch's last
   knot, as before. It slews to the hold and ends at `correct(hold, C(landing))`,
   and step 3 applies again to the next Catch.

Before the fix, step 4 read `uncorrect(T0, C1)`, 0.0774 deg off, and the Catch
was refused with nothing moved.

## Verification

- (2026-12-03, `python -m pytest tests/sim/test_tilt_pin_seed_frame.py -q`
  with `executor.py` stashed): **3 failed**. The two parametrised cases fail
  with `TILT_PIN ... 0.0773 deg` (4 deg) and `0.0772 deg` (8 deg). The helper
  test fails with an `AttributeError`.
- (2026-12-03, the same command with the fix): **3 passed in 9.85 s**.
- Scoped run (2026-12-03, `flock /tmp/jugglebot-tests.lock python -m pytest
  tests/sim/test_tilt_pin_seed_frame.py tests/sim/test_human_catch_tilted_frame.py
  tests/motion/test_skills_executor.py tests/ros/test_unified_cycle_levelling.py
  tests/ros/test_levelling_frame.py tests/sim/test_human_catch*.py
  tests/sim/test_no_legacy_item_ids.py -q -n 4 --dist loadfile -m "not nightly"`):
  **429 passed in 252.56 s**. The readers came from `grep -rn` for
  `_segment_origin`, `_rest_seed` and `INVARIANTS.md` under `tests/`. The
  default gate was not run (the unit brief said not to). This change is
  under `ros_ws/`, so it is tier 1 before merge to main.

## Follow-ups

- Bag check (not done): `/trajectory/commanded_position` before L3335 and
  L5962 should show the pre-tilt REST starting near (0, 0). That start point
  is inferred from the 0.0774 deg match and the recovery sequence, not read
  from the bag.
- The non-held fresh windows still get a frame that depends on dispatch
  timing (record streaming: inherited; ended: re-keyed). An owner question:
  should all fresh seeds on a record's terminal inherit (one derivation
  everywhere), or should RESTs key on their terminal (option 2)?
