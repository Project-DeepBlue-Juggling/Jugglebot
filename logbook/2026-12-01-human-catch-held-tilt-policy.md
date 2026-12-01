---
title: "FEAT-74 P3: HumanCatchPolicy carries a held Tilt (tilt_deg, tilt_az_deg); the REST schedule, the CATCH plan, the nomination and the sim gate read it; the node stays level"
type: feature
date: 2026-12-01
status: complete
phase: "FEAT-74 P3 offline"
related_plan: tilted-frame-cup-solver.md
related_issues: [FEAT-74]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - sim/human_catch_gate.py
  - tests/motion/test_skills_human_catch_policy.py
  - tests/motion/test_skills_nominate_human_catch.py
  - tests/motion/test_skills_schedule.py
  - tests/ros/test_skill_node_human_catch.py
subsystem: [skills, planner]
tags: [human-catch, tilt, nomination]
---

**What.** `HumanCatchPolicy(tilt_deg=0.0, tilt_az_deg=36.0)`: `tilt_deg` is validated in `[0, tilt_geometry.MAX_TILT_DEG]` (the planner's 12 deg, no new limit); `held_tilt_rad()` is the (rx, ry) it yields (`human_catch.held_tilt_rad`, the gate's former `pretilt`, now shared): the Cup axis leans TOWARD `tilt_az_deg`, schedule frame, from +x toward +y (tested against `cup_axis` at 2/8/12 deg and six azimuths). `compile_reload_wait(rest_tilt=)` and `SkillNode._hc_rest_schedule(rest_tilt=)`: a non-level `rest_tilt` ends the REST at the Tilt over at least `PRETILT_S`; the opening REST and every RETURN REST pass the policy's; `_hc_plan` passes `fixed_tilt` to `compile_human_catch`. No `human_catch_banking` switch (`banking_scale` covers D5).

**Nomination.** `NominationConfig(hc_tilt_deg, hc_tilt_az_deg)` and `HumanCatchPattern.tilt`. A tilted goal is walked by `nominate.walk_held_tilt_chain`: opening REST to the Tilt, the nominal CATCH at `fixed_tilt`, the RETURN REST, the closing level REST (the exit P4 installs). One verdict each; a Segment the planner refuses outright seeds the next from a PROXY (the same Segment at 4x the Sitting limits, clamped to the ceilings), so every refusal shows at once. A level goal walks the old one-CATCH Schedule unchanged. `sim/human_catch_gate.py` reads its Tilt from the policy and keeps clamping an over-limit `--pretilt-deg` at 12.

**Node stays level.** No `human_catch_tilt*` parameter is declared: a tilted opening REST IS on the wire (`rest_tilt`), and the exits that level the Platform (P4, I-PLAN-19) do not exist yet, so a declared parameter would let a tilted REST out with no level exit. `_hc_policy` never passes a Tilt, so no goal reaches a tilted REST; the CATCH still refuses `FIXED_TILT_NOT_ON_WIRE`. P4 and P6 declare the parameters.

**Result** (2026-12-01, `nominate`, Sitting limits 600/8000/200000/4500, az 36): 4, 8 and 12 deg plan OK, worst margins 0.916, 0.836 and 0.760 (the CATCH, jerk); at 350/5000/200000 they are 0.895, 0.788 and 0.680 (acceleration). At 40/300/5000 an 8 deg goal is refused at once: opening REST `TILT_PIN`, CATCH `LIMIT_VEL`, the two later REST Segments `NOT_PLANNED`.

**Verification** (2026-12-01): `pytest tests/motion/test_skills_human_catch_policy.py tests/motion/test_skills_nominate_human_catch.py tests/motion/test_skills_schedule.py tests/ros/test_skill_node_human_catch.py -q`: 384 passed in 66.7 s; `python tools/probes/columns_golden.py --check`: 227 cases identical. Wider scoped run (2026-12-01, `pytest tests/sim/test_human_catch_gate.py tests/sim/test_human_catch_tilted_frame.py tests/motion/test_skills_human_catch*.py tests/motion/test_skills_beats.py tests/motion/test_skills_nominate*.py tests/ros/test_skill_node_nominate*.py -q`): 627 passed in 1103.7 s (a queue on the box test lock included).
