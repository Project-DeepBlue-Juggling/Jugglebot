---
title: "human_catch (IDEA-16): a sim gate replaying the 27 recorded lobs of 2026-11-30; landing_drag_k (default 0: the drag correction holds between goals and on 11-27, fails on 11-20); the held-axis pre-tilt cannot take a lob and the receive-pinned 8 deg pre-tilt is refused on most"
type: feature
date: 2026-11-30
status: in-progress
phase: "PWAY-11 P3 offline"
related_plan: null
related_issues: [IDEA-16]
files_changed:
  - sim/human_catch_gate.py
  - sim/human_catch_lobs_2026-11-30.json
  - tests/sim/test_human_catch_gate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tools/probes/human_catch_replay.py
  - tests/motion/test_skills_human_catch_policy.py
  - tests/ros/test_skill_node_human_catch.py
subsystem: [skills, sim]
tags: [human-catch, sim-gate, tilt]
---

**What.** `sim/human_catch_gate.py` replays the 27 lobs of the Sitting of 2026-11-30 that have bag-side numbers (`sim/human_catch_lobs_2026-11-30.json`: the plan-instant Fit, its velocity, the plan lead and the final Fit) through `HumanCatchPolicy.edge_aim`, `schedule.compile_human_catch` and the executor's own `check_segment` from REST at the wait Site, and prints each lob's code, Leg vel / acc / jerk peaks, aim error against the final Fit and the Cup-axis residual angle. `--pretilt-deg/--pretilt-az-deg` seed the REST at a static pre-tilt (clamped at `MAX_TILT_DEG` 12 deg); `--catch-mode receive|held` picks the CATCH branch. It scores planning admissibility only: no skid or bounce-out model.

**Why.** Every later step of the IDEA-16 plan (drag-corrected aim, trim, pre-tilt) needs a gate; none existed (`sim/skills_gate.py` has no `human_catch` mode).

**Oracle check** (the plan's step 2 criterion, at the limits that Sitting flew, 600 / 8000 / 200000, Hand 4500): 10 of the 11 live `SETTLE_SITE` refusals reproduced (480 is edge-aimed and planned here: its plan-time Fit is 31-33 mm outside the box, live it was refused); 15 of the 16 live installs plan OK (541 refuses `LIMIT_JERK` 264k at plan lead 0.544 s, live it installed). Within the plan's "a lob or two".

**Pre-tilt finding (2026-12-01, `python sim/human_catch_gate.py --pretilt-deg N [--catch-mode held]`, limits 600 / 5200 / 200000 / 4500).** Level: 15 OK, 1 MARGIN (480), 1 `LIMIT_JERK` (541), 10 `SETTLE_SITE`; installs' max peaks 386 mm/s, 4438 mm/s^2, 143k mm/s^3. Held-axis branch (the report's design, `hold_tilt`): `CATCH_AXIS` on all 27 (its capture move slides at most 46 mm onto the held line; lob 490, 24 mm from the wait Site, needs 52.6 mm at 8 deg). Receive-pinned at the pre-tilt: 8 deg plans 3 of the 17 (jerk 165-295k, `LIMIT_ACC` to 6839 mm/s^2, `HAND_LIMIT_C2`); 4 deg plans 11 OK, 3 MARGIN, 2 `LIMIT_JERK` (jerk 92-283k). The report's "no Leg cost during the lob" does not hold with either existing CATCH branch.

**Drag correction, out of sample (2026-12-01).** Non-final Fits at lead 0.55-0.66 s scored against each Throw's final Fit on the three lob bags (`/human_throws` of 2026-11-20_12-49-25, 2026-11-27_13-49-34, 2026-11-30_19-47-17). The bias is `truth - Fit = -k * v_xy * lead` (the ball lands SHORT of the Fit, back toward the thrower): the report's `landing_xy += 0.0515 * v_xy * lead` has the sign backwards, and applied literally it drops the share within 35 mm to 5-58 %. Fit k on goal 1 (0.061) -> goal 2: within 35 mm 27 -> 45 %, median 44.7 -> 37.7 mm; goal 2 (0.052) -> goal 1: 19 -> 81 %, 41.4 -> 17.8 mm; either -> 11-27: 77 -> 83 %, 27.5 -> 20.5 mm; either -> 11-20: 91 -> 75-76 %, 20.2 -> 22-25 mm (worse). In-sample k: 11-20 0.013, 11-27 0.036, 11-30 0.052-0.061. The bags differ in the Fit's `gravity_world_xy_mmps2` ((0, 0) on 11-20 and 11-27; (43, 83) on 11-30, while that launch's plumb line read (7.2, 17.4) PENDING) and in lob style (lateral speed 625 vs 966 mm/s): the correction holds for this thrower's lobs at this Fit config, not across all bags. At the single plan-instant revision of the 27 lobs (`sim/human_catch_gate.py --drag-k 0.055`, limits 600/8000/200000/4500) the gain is small: within 35 mm 37 -> 41 %, median 39.8 -> 40.6 mm, and 2 more lobs plan (SETTLE_SITE 10 -> 8). So it is built as `HumanCatchPolicy(landing_drag_k=0.0)` / node parameter `human_catch_landing_drag_k`, default 0 (bit for bit), applied before the edge aim on the first plan and every re-aim target (`reaim_target(evt, now_s)`; the correction shrinks to 0 at touch-down, so a re-aim never steps). Human Throws only.

**Verification.** 2026-12-01, `python -m pytest tests/sim/test_human_catch_gate.py tests/sim/test_sim_import_style.py -q`: 11 passed in 19.18 s. 2026-12-01, `python -m pytest tests/motion/test_skills_human_catch_policy.py tests/ros/test_skill_node_human_catch.py tests/ros/test_skill_node_human_catch_book.py tests/sim/test_human_catch_gate.py tests/tracking/test_human_catch_replay.py -q`: 150 passed, 2 failed (two `reaim_target` callers missed by the first grep); after the fix `python -m pytest tests/motion/test_skills_human_catch_policy.py tests/tracking/test_human_catch_replay.py -q`: 109 passed in 33.92 s.
