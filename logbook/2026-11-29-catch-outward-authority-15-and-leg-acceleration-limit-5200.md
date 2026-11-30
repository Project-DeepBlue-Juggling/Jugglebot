---
title: "Catch outward authority defaults to 15 mm and is bounded at 15 in three layers, and the Leg acceleration Sitting limit goes from 8000 to 5200 mm/s^2 after a late re-aim that passed every limit lifted Leg 1 off its Base joint (BUG-78, BUG-163; not yet flown)"
type: bugfix
date: 2026-11-29
status: complete
phase: "Offline 2026-11-29"
related_plan: learner-efficacy.md
related_issues: [BUG-78, BUG-163, BUG-165]
files_changed:
  - config/hardware_config.yaml
  - config/generated/hardware_config.py
  - config/generated/hardware_config.h
  - ros_ws/src/jugglebot/jugglebot/hardware_config.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/trajectory/cup_realize.py
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/ros/test_skill_node.py
  - tests/ros/test_skill_node_nominate.py
  - tests/ros/test_trajectory_node.py
  - tests/motion/test_skills_nominate.py
  - tests/motion/test_cup_realize.py
  - tests/motion/test_unified_cycle.py
  - tests/sim/test_skills_gate.py
subsystem: [skills, config, legs]
tags: [catch, authority, leg-limits, banking]
---

# Catch outward authority 15 mm (bounded) and Leg acceleration limit 5200 mm/s^2

**What changed.**
- Outward Catch authority: the launch default is 15 mm (`executor.LAUNCH_LATERAL_AUTHORITY_MM`, `skill_node`'s declared default follows) and `executor.CATCH_OUTWARD_AUTHORITY_MAX_MM` = 15 is the bound, enforced in three layers: `ros2 param set` above it is not applied (`skill_node._on_set_parameters`, which now also refuses a string or bool value instead of raising); the nomination refuses it by name before any solve (`CATCH_OUTWARD_AUTHORITY_TOO_LARGE`, `nominate.outward_authority_refusal`); `skill_node._catch_outward_authority_m` clamps a launch override to 15 with an ERROR (an Attempt in flight is never ended over it).
- Leg acceleration Sitting limit: `trajectory_op.leg_acc_limit_mmps2` 8000 -> 5200 in `config/hardware_config.yaml`, with the regenerated config artifacts. No firmware source reads `LEG_ACC_LIMIT_MMPS2`, so no flash. The Banking tilt-acceleration cap re-derives from the live limit, 8.09 -> 5.26 rad/s^2. `INVARIANTS.md` C-CATCH-2 states the bound and I-PLAN-2 the 5200 launch value.

**Why.** In the evening Sitting of 2026-11-28 a late RESEND re-aim at 25 mm authority passed every Leg limit and lifted Leg 1 off its Base joint; nothing on the plan checks Leg tension or Base-joint load (BUG-163). The comparison quantity is the planned Leg acceleration logged per installed Catch (`install_segment CATCH ... leg ... acc N%` of 8000, a running maximum per Attempt):

| Set | Planned (mm/s^2) | Realized (mm/s^2) |
|---|---|---|
| Morning, 379 installs (150 + 229) | at most about 4700 (58.7 %) | 4394 |
| Separation re-aim (Leg 1 lifted) | about 5230 (65.4 %) | 5015 |
| Evening near miss | about 5750 (71.9 %) | 5754 |

Realized values come from /trajectory/diagnostics over the 353 Catches analysed with Mocap.

## Discussion

**Why 5200 and not lower.** At 4500 three Patterns (turned Columns, high-low, rotating) were refused and Columns planned at 1.7 % margin. At 5000 the 74-Throw Columns sim gate ended 3 of 5 seeds on LIMIT_ACC. At 5200 every flown Pattern nominates (Columns 15.0 % margin) and one of five seeds ends on LIMIT_ACC at 73 makes. Owner decision, 2026-11-29.

**Why the two changes land together.** 15 mm at the 8000 limit alone would have planned 5606 mm/s^2 at the worst corner, above the separation's 5230; the lower limit is what makes the 15 mm bound safe to leave to the planner.

**Tradeoffs accepted.**
- 5200 is only about 0.6 % under the separation's planned value: a thin guard until BUG-163's Base-joint load check exists. It is a proxy, not the cause.
- One of five 74-Throw sim seeds ends on LIMIT_ACC; some Catches that needed 5200 to 8000 are refused or re-planned, and the Learner gives them up.
- The Banking cap falls 8.09 -> 5.26 rad/s^2, and `chase.py` and `planner.py` scale with the live limit, so those motions slow down.
- `trajectory/set_limits` can still raise the limit by hand up to the 10000 ceiling, and the executor itself is unbounded; the 15 mm bound lives in `skill_node`'s helper and the nomination, not in the executor.
- The quick one-rung re-aim estimate (`AIM_FULL_WALK = False`, chosen at 8000) now disagrees with the full walk at the default (BUG-165); its pin test runs at explicit 8000 limits.

**Ruled out.** 4500 and 5000 (measurements above). Capping the combined lateral re-aim vector, a Mocap lift guard and the Leg tension check stay as BUG-163's options not taken.

**Nomination margins at 5200** (worst / re-aim): Columns 0.150 / -0.198; columns_turned 0.026 / -0.222; columns_highlow 0.129 / -0.301; centre_orbit 0.223 / 0.025; oval 0.439 / 0.421; polygon_walk 0.189 / -0.087; hop 0.277 / 0.092. Sim gate (skills_gate): default run 5 of 5 seeds 20/20; 74 Throws seeds 0-3 74/74, seed 4 ends LIMIT_ACC at 73.

**Not yet flown. What to expect in the log:** LIMIT_ACC refusals on re-aims, with a re-dispatch at the model command, and an occasional Attempt-ending LIMIT_ACC. The pass bar (BUG-163): no planned Leg acceleration above 5200 at any installed Catch and no Leg base joint moves. The Night Shift branch `night-shift/2026-11-29-BUG-163` (limit 4500) is superseded and must not be flown.

## Verification

- 2026-11-29, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on this change rebased onto main at the BUG-75 re-aim commit: 11,869 passed, 49 skipped, 2 xfailed; serial 18 passed; RESULT PASS (log temp/logs/limits5200-gate4-2026-11-29.log).
