---
title: "human_catch (IDEA-32 / TKT-119): a Banking scale and a default-off Banking ladder (1.0, 0.5, 0.0), sim only; lob 541 is lost to LIMIT_JERK 264k on Leg 2 just after touch-down, where the Banking's own jerk adds to the move's 161.5k; a lower rung on a later origin plans nothing"
type: feature
date: 2026-12-01
status: complete
phase: "PWAY-11 P3 offline"
related_plan: null
related_issues: [IDEA-32, TKT-119, IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/trajectory/cup_realize.py
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/segments.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - sim/human_catch_gate.py
  - tests/motion/test_skills_human_catch_banking_ladder.py
  - tests/sim/test_human_catch_gate.py
  - tests/ros/test_skill_node_check.py
  - tests/ros/test_install_segment.py
subsystem: [skills, sim]
tags: [human-catch, banking, sim-gate]
---

**What.** `banking_scale` on `RealizeConfig`, `CycleGoals` and `CatchTerminal` (default 1.0, bit for bit): each seated knot's Banking prescription is multiplied by it before the carry, the pins and the widen loop. `HumanCatchPolicy(banking_scale=1.0, banking_ladder=False)`, `banking_rungs()`, `walk_banking_ladder` (1.0, 0.5, 0.0 of the scale, first rung that plans) and a `HUMAN-CATCH-BANKING` line. `sim/human_catch_gate.py --banking-scale S` or `--banking-ladder` prints each lob's rung and solve times.

**Not on the wire.** `skill_node._installer` refuses a CATCH whose `banking_scale` is not 1.0 (`BANKING_SCALE_NOT_ON_WIRE`); no live caller sets it. Live wiring needs an InstallSegment field and a ladder inside one solve (below).

**Why lob 541 is lost.** Limits 600/5200/200000/4500: with Banking on it refuses `LIMIT_JERK` 264k on Leg 2 at t = 0.350 s, 0.10 s after touch-down; at half or no Banking it plans at 161.5k. The Banking schedule may spend up to half the Leg jerk limit on its own (`TILT_ACCEL_BUDGET_FRACTION` 0.5) and spends most of it.

**Systematic cost.** On the 26-28 mm moves (534, 550) the peak is 98-99k with Banking and 20-22k without, for 0.4-0.6 deg of Banking swung back to the level pin at touch-down. It costs a lob only where it lands on a large move's own peak (541); on 469 it adds 2k.

**Results** (17 lobs reach the planner): on 15 planned, median peak Leg jerk 99k; scale 0.5 16, 100k; scale 0 16, 75k; ladder 16 (541 at 0.5, the rest at 1.0), 99k. 480 misses its margin at every rung (Leg acc 4742-4754 against 4680).

**Timing.** Lob 541 planned 25 ms later is refused `LIMIT_ACC` at every rung, so a rung must be solved on the first install's origin, inside its 150 ms solve budget. In one process here a solve took 20-27 ms median and 35-50 ms worst; live solves are 40-130 ms in the one solver worker, so a three-rung walk does not fit there.

**Verification.** 2026-12-01, `pytest tests/sim/test_human_catch_gate.py -q` (load average 25-41): 20 passed in 317.25 s. 2026-12-01, `pytest` on the new ladder tests, `test_banking_realised_jerk`, `test_cup_realize`, `test_skills_human_catch_policy`, `test_skills_segments`, `test_splice_tilt_rate_seam`, `test_skills_nominate_human_catch`, `tests/ros/test_install_segment.py` and `test_skill_node_check.py` (`-n 3`): 390 passed in 617.37 s. `python tools/probes/columns_golden.py --check`: 227 cases identical.
