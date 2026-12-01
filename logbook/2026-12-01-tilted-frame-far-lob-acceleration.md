---
title: "FEAT-74 P2: the far lobs' Leg acceleration at a held Tilt is the stroke's lever (the Platform reaches past the aim, then comes back); a Platform-channel acceleration box sized from the Leg limit plans 469 and 532, 16 of 17 lobs at 2, 4 and 8 deg"
type: feature
date: 2026-12-01
status: complete
phase: "FEAT-74 P2 offline"
related_plan: tilted-frame-cup-solver.md
related_issues: [FEAT-74]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/trajectory/cup_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - tests/motion/test_cup_cycle.py
  - tests/sim/test_human_catch_tilted_frame.py
subsystem: [planner]
tags: [human-catch, tilt, cup-qp, acceleration]
---

**Diagnosis** (lob 469, `fixed_tilt` toward az +36 deg, probe `temp/probes/feat74p2/diag.py`, 2026-12-01). The peak is Leg 5 at t = 0.325 s, 9 ms before touch-down, at 0.01 / 4 / 8 deg: 4305 / 5093 / 5641 mm/s^2. It is `J·a` of the Platform's lateral braking (the `J̇·v` term is 16-33): Platform acceleration there (2888, 7446) / (3131, 8942) / (3366, 9959) mm/s^2.

- (b) the Jacobian is not it: Leg 5's row is (-0.262, -0.479) Level and (-0.267, -0.479) at 8 deg; the tilted plan through the Level-pose Jacobian gives the same peak within 1 %.

- (a) and (c) are one thing, the lever. The Cup rises 144 mm (rest height 685 to catch plane 829 mm) along an axis leaning toward the thrower, which carries it `144·lam` toward the thrower. So at touch-down the Platform stands that far past the aim: reach 169 / 178 / 187 mm.

Then it comes back the same amount for the rest terminal: 0 / 10 / 20 mm toward the thrower, so it arrives already reversing (y velocity at touch-down -30 / +36 / +101 mm/s) and brakes harder.

In plain terms: leaning the Cup toward the thrower moves it toward the thrower as the Hand rises, so a lob that lands beyond the Cup asks the Platform for a longer reach and an overshoot it must undo. The min-mean-square objective gives a triangle-shaped braking profile whose peak (10.5 m/s^2) is far above the 6.7 a flat profile needs for that reach. Leaning toward az 216 shortens the reach instead, hence 3186 mm/s^2 there (plan § 3).

**Change.** `cup_cycle._assemble` writes the `max_acc_xy` box on the Platform channel `a_xy - lam·a_z` when the Catch has a `lateral_lever`. `unified_cycle.plan_cycle` turns it on for such a window only, at `tilted_frame_acc_xy`: the Leg acceleration limit over the worst Leg's `|J_x| + |J_y|` at the Catch's Platform pose (6.93-6.98 m/s^2 for 469 and 532, about 8.8 at the wait Site).

No limit, margin or cap value changed. A Level Catch and every Catch without `fixed_tilt` never sets the lever, so their programs are unchanged.

**Discussion.** The plan's L2-row-norm value (9.5 m/s^2; 8.5 at 0.9 of the limit) does not bind enough: a constant 8.0 still left 469 at 8 deg a `MARGIN` (4700). The L1 norm is the bound that holds for a per-axis box.

Swept constants show a narrow band: 6.0 refuses `CATCH_CLOSING_SPEED`, 6.5 `CUP_SEATING_CONE` (469 at 8 deg), 7.0 passes. The per-Catch value lands at 6.9-7.0 for the far lobs and stays looser near the wait Site. The cost is Leg velocity and jerk: 469 at 8 deg goes from 429 to 489 mm/s and to 166k mm/s^3, against admissible lines of 540 and 180k.

**Result** (2026-12-01, `python temp/probes/feat74p2/aval.py 2,4,8,12 all`, limits 600/5200/200000/4500, az +36 deg). The Level Catch is 15 OK (no lever, unchanged).

The tilted frame plans 16 at 2, 4 and 8 deg (P1: 13): every Level lob plus 541 (Level `LIMIT_JERK`). Median Leg jerk is 72.3k / 71.4k / 69.5k mm/s^3 and 469 reads 4127 / 4154 / 4200 mm/s^2. At 12 deg it plans 16 (P1: 11), gaining 480, 520, 532, 541 and 543; 469 is still lost there, now as `CUP_CONTACT_ACC`. Every planned lob's RETURN REST plans. 480 stays `MARGIN` at 2-8 deg, as on the Level Catch.

**Verification.** (2026-12-01) `flock /tmp/jugglebot-tests.lock pytest tests/motion/test_cup_cycle.py tests/sim/test_human_catch_tilted_frame.py tests/sim/test_human_catch_gate.py tests/motion/test_unified_cycle.py tests/motion/test_unified_cycle_splice.py tests/motion/test_unified_cycle_budget.py tests/motion/test_skills_beats.py -q -n 4 --dist loadfile`: 544 passed, 4 failed in 662 s; the 4 are the wall-clock budget tests (three in `test_unified_cycle_budget.py`, which `run_tests.sh` runs serially, and `test_the_qp_and_the_gate_stay_within_an_order_of_magnitude`), and re-run alone (`pytest tests/motion/test_unified_cycle_budget.py tests/motion/test_unified_cycle.py::test_the_qp_and_the_gate_stay_within_an_order_of_magnitude -q`) they pass, 4 in 5.9 s.
