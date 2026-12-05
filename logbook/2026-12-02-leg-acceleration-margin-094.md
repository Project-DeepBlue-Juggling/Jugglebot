---
title: "The command check admits Leg acceleration up to 0.94 of its limit (velocity and jerk stay at 0.90): MARGIN_FRAC_ACC, BUG-170"
type: feature
date: 2026-12-02
status: complete
phase: "Sitting follow-up"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/admissible.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot_interfaces/srv/InstallSegment.srv
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - plans/active/learner-efficacy.md
  - tests/ros/test_skill_node_online.py
  - tools/probes/planner_cells.py
  - tools/probes/p4_headroom_cells.py
  - tools/probes/admissible_obviation/online_check_replay.py
  - tools/probes/admissible_obviation/margin_rays.py
  - tests/motion/test_skills_admissible_online.py
  - tests/motion/test_skills_nominate.py
  - tests/sim/test_human_catch_tilted_frame.py
---

# Leg acceleration margin 0.94

## What changed

`admissible.margin` judged Leg velocity, acceleration and jerk against one fraction, `MARGIN_FRAC` 0.9, of the Sitting limits. It now reads the fraction per quantity from one place, `admissible.margin_cells`: `MARGIN_FRAC` 0.9 for velocity and jerk, and the new `MARGIN_FRAC_ACC` 0.94 for acceleration. `binding_detail` (the BUG-170 log text) and `nominate._binding` read the same cells, and the four probe twins of the formula were changed with it. I-ADMIT-1 and I-ADMIT-2 in `INVARIANTS.md` state both fractions.

The check applies at two points: each commanded Throw (I-ADMIT-1) and the nomination of a goal (I-ADMIT-2). Nothing after them changed: an installed Segment is still gated at 100 % of the limits by `validate_cycle`, and the Teensy `MAX_DEVIATION` guard is untouched.

## Why

Owner decision of 2026-12-02 (BUG-170). At the Sitting of 2026-12-02 plain model commands planned Leg acceleration of 4802 to 4824 mm/s^2 and were refused against the 0.90 cap of 4680 (limit 5200), which ended Columns Attempts `NO_ADMISSIBLE_COMMAND`. At 0.94 the cap is 4888.

## Discussion

Why acceleration only. A first build moved the single constant to 0.94 (branch `debrief/margin-094`, not merged). That also loosened velocity and jerk, for which there is no flight evidence, and it flipped planning verdicts: an Oval refused at P4 nominated, a high-low nomination gained an alternative, and two more human lobs planned with the Platform Level. The owner chose acceleration only.

What acceleration only changes in the pinned tests. No nomination verdict and no nearest-viable answer changed; six margins moved and one binding label moved from acceleration to velocity. One planning result did change: human lob 480 (Leg acceleration 4754 mm/s^2 level, 4881 at 4 degrees and 4858 at 8 degrees, all between 0.90 and 0.94 of 5200) now plans, so `tests/sim/test_human_catch_tilted_frame.py` counts 16 lobs level (15 before) and 17 at 4 and at 8 degrees (16 before). Lob 541 is still refused level on Leg jerk and still planned by the tilted frame. With lob 480 in the set the 8 degree jerk median is 0.753 of the level median, so that test's bound moved from 0.75 to 0.76.

The tradeoff accepted. The 10 % headroom exists so that a command the check admits is not one the install gate, sampled on a different mesh, then refuses (I-PLAN-3). On acceleration that headroom is now 6 %. If the mesh gap exceeds it, the cost is an install refused `LIMIT_ACC`, which ends the Attempt; it is not motion beyond the limit. The command check also lets learned commands plan about 4 % more Leg acceleration in a week when Leg 2 nearly lifted out of its Base joint at this working point (BUG-163), so the first flight watches the Base joints. BUG-170's Sitting section now asks for both counts.

## Verification

See the commit message for the gate run (date, command, result).
