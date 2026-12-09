---
title: "Human Catch launch defaults: learned Landing correction ON, re-aim floor 0.43 s (owner decision 2026-12-10)"
type: feature
date: 2026-12-10
status: complete
phase: "Sitting 2026-12-09 debrief, branch offline/hc-land-2026-12-10"
related_issues: [BUG-188, IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - tests/motion/test_skills_human_catch_policy.py
  - tests/ros/test_skill_node_human_catch.py
  - map/bug-human-lob-aim-is-a-mean-22-mm-lower-in-y-than-the-latest-fit.md
  - map/idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand.md
  - logbook/2026-12-10-human-catch-defaults.md
  - logbook/INDEX.md
---

# Human Catch defaults: correction ON, re-aim floor 0.43 s

**Decision (owner, 2026-12-10).** After the Sitting of 2026-12-09 the learned Landing correction cut the median aim
error from 54 to 23 mm, and the re-aim floor of 0.43 s did no harm. Two launch defaults change:
`human_catch_learned_landing` False -> True (declared in `skill_node.py`; its cap stays `human_catch_learn_cap_mm`
60 mm and every other learn limit is untouched), and `HumanCatchPolicy.reaim_min_lead_s` 0.49 -> 0.43 (the node's
`human_catch_reaim_min_lead_s` reads that default through `_HC_DEFAULTS`, so one source). `human_catch_learn_record`
stays True.

**What it does on the robot.** The Catch aim moves by the learned correction, up to the 60 mm cap, from the first
plan and on every re-aim target (an inactive law with too few Throws corrects nothing). Re-aims are now ASKED down to
0.43 s of lead instead of 0.49 s, so a late re-aim moves the Hand and Platform with less lead and therefore a
higher acceleration; the Feasibility gate (the install-time jerk and window checks) still refuses any that is
infeasible, and no limit changed. Operators can restore the old behaviour per launch with
`ros2 param set /skill_node human_catch_learned_landing false` / `human_catch_reaim_min_lead_s 0.49`.

**Tests.** The pinned old defaults now read the new values (`test_parameters_default...`, the learned-landing default
test, the policy's re-aim default and the below-floor decline test, whose leads moved 0.45 -> 0.40 s). The OFF path is
still covered explicitly: the seven record-only / bit-for-bit tests now set `human_catch_learned_landing=False`
themselves.

**Verification.** 2026-12-10, `pytest tests/ros/test_skill_node_human_catch.py
tests/ros/test_skill_node_human_catch_audit.py tests/motion/test_skills_human_catch_policy.py
tests/ros/test_skill_node_lock_order.py -q`: 224 passed. Full gate runs at the orchestrator.
