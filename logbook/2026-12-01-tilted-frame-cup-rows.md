---
title: "FEAT-74 P1: the Cup QP writes a fixed_tilt Catch's lateral objective and lateral jerk box on the Platform channel cup_xy - lam cup_z; the sim gate plans 13 lobs at 4 and 8 deg with median Leg jerk 66k and 63k"
type: feature
date: 2026-12-01
status: complete
phase: "FEAT-74 P1 offline"
related_plan: tilted-frame-cup-solver.md
related_issues: [FEAT-74]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/trajectory/cup_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - tests/motion/test_cup_cycle.py
  - tests/sim/test_human_catch_tilted_frame.py
  - tests/sim/test_human_catch_gate.py
subsystem: [planner]
tags: [human-catch, tilt, cup-qp, jerk]
---

**What.** `cup_cycle.CatchEvent.lateral_lever` (the pair `lam = axis_xy`, None by default; `__post_init__` maps an all-zero pair to None). When it is set, `_assemble` writes the lateral acceleration objective on `a_xy - lam a_z` and the lateral jerk box on `j_xy - lam j_z` (the capture span's row with `lam` for `kappa`); every cup row is unchanged. It refuses a lever with a held `axis` or with a throw in the window (ValueError). `unified_cycle._events_for` sets it from `goals.fixed_tilt` only. The node still refuses `FIXED_TILT_NOT_ON_WIRE`; nothing on the wire changed.

**Why.** Under a constant attitude `decompose` puts the Platform at `cup_xy - lam (cup_z - C)`, so the stroke's lateral projection `lam j_z` reached the Legs unboxed and unpenalised (plan § 1).

**Unchanged.** `fixed_tilt` has one source, `schedule.compile_human_catch`, and only for a nonzero Tilt. A level Catch, every Columns and Feed Catch, and the held-Tilt Feed Catch (`hold_tilt` sets `axis`; `plan_cycle` refuses `fixed_tilt` beside it) never set the field, so they take the old code path byte for byte.

**Result** (2026-12-01, `python temp/probes/feat74/p1_counts.py 0,4,8`, limits 600/5200/200000/4500, az +36 deg): level 15 OK; 4 deg 13 OK, median/max Leg jerk 65.6k/135k mm/s^3; 8 deg 13 OK, 63.4k/168k. Both lose 469 and 532 (plan § 3, P2). This matches the prototype number for number. The test `test_a_4_deg_fixed_pretilt_loses_lobs_the_level_catch_plans` (469 LIMIT_JERK, 543 MARGIN at 4 deg) recorded the old rows. It is replaced: 543 now plans and 469 is a MARGIN.

**Verification.** (2026-12-01) `pytest tests/sim/test_human_catch_tilted_frame.py tests/sim/test_human_catch_gate.py -n 2 --dist loadfile`: 18 passed in 157 s. The scoped motion run is in the commit message.
