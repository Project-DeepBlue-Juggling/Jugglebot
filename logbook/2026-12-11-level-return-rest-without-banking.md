---
title: "A Level human Catch goal's RETURN REST is planned with no Banking (I-LEVEL-7): the Cup is empty, so the 0.6 to 1.7 deg bank and its removal bought nothing. Same 1.5 s; Leg acceleration on the return falls from 693 to 121 mm/s2 median and jerk from 64k to 5k mm/s3 in the replay of 87 returns. Tilted and adaptive goals are unchanged."
type: optimization
date: 2026-12-11
status: complete
phase: "Human Catch"
related_plan: human-partner-juggling.md
related_issues: [IDEA-16, BUG-207]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/sim/test_human_catch_level_return.py
  - tests/ros/test_skill_node_human_catch_tilt.py
---

# The Level return REST carries no Banking

## What and why

Owner decision 2026-12-11, from the study in `logbook/2026-12-11-offline-fixes-after-the-adaptive-tilt-sitting.md`. In a Level human Catch goal the RETURN REST back to the wait Site was planned with default Banking, so the Platform banked an empty Cup by about 1 deg and took it out in the last 0.2 s. `HumanCatchPolicy.level_return` (True for a Level goal without the adaptive held Tilt) is now the one place that decides, and the RETURNING branch of `skill_node._hc_service` passes it as `level_target` to `_hc_rest_schedule`: the explicit-level REST already flown as the closing REST of a tilted goal. The duration (1.5 s), the dispatch time, every limit and every other REST are unchanged. The goal-start HC-ATTITUDE line of a Level goal now ends "RETURN REST level, no Banking". Invariant I-LEVEL-7; I-PLAN-19 names the exception.

## Checks

- **Who changes.** The builder has three callers (opening REST, RETURN REST, goal-end level REST); only the RETURN of a Level goal changes, and only its `rest_tilt` (None to (0, 0)). The compiled RETURN Schedule is identical before and after for fixed 8 deg, adaptive from 8 deg and adaptive from 0.
- **One cycle.** A Level CATCH ends at exactly 0 deg in all 87 replays. The REST's first Knot equals the CATCH terminal, its attitude does not move (bound 1e-12 rad), and it ends on the pose the banked REST ended on, so the next CATCH's seed is unchanged. A RETURN started while the CATCH is still moving was tested on 261 starts: all plan, with no step in position or tilt rate.
- **Replay of the 103 lobs of 2026-12-09 at the Sitting limits** (2026-12-11): 87 planned before and after, 0 RETURN REST refusals either way.

| Per RETURN, median / max | Banking (before) | Level (after) |
|---|---|---|
| Leg acceleration, mm/s2 | 693 / 1115 (13 % / 21 % of the limit) | 121 / 293 (2.3 % / 5.6 %) |
| Leg jerk, mm/s3 | 64k / 99k (32 % / 50 %) | 5.1k / 12.3k (2.5 % / 6.2 %) |
| Leg velocity, of the limit | 6.6 % / 13.5 % | 6.7 % / 15.3 % |
| Platform tilt | 0.96 / 1.69 deg | none |

Leg velocity rises slightly because Banking had been shortening the path a little.

## Not done

- No MuJoCo path runs a human Catch, so there is no before/after Catch outcome from sim.
- An adaptive goal sitting at zero attitude, and the opening REST of a Level goal, still bank an empty Cup. Both were left as they are.
- A Ball still in the Cup on a RETURN (2 of 172 returns on 2026-12-10, both after a miss verdict on a Ball that had seated late) now rides a flat Cup at about 0.05 g sideways instead of a Cup banked about 1 deg. Accepted: the Cup's wall holds a Ball at far more than that, and the bank only offset about 0.02 g. Not covered by a test.
- Unflown. A (0, 0) target together with the Site levelling frame is new on the wire for this REST; the dress rehearsal is the HC-ATTITUDE suffix at goal start and a flat commanded tilt over each RETURN.

## Verification

Full gate (`flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q`, run 2026-12-11 on the branch rebased onto `main`): **PASS**, parallel 1057 s and serial 81 s, total 1138 s, both phases rc 0. One audit pass (2026-12-11): one low behaviour finding, accepted above (a Ball still in the Cup on a RETURN); three narrative findings recorded, not applied (a stale test name and two wording nits).
