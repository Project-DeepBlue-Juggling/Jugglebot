---
title: "A Columns Attempt ending MISSED_CATCH on a Ball whose Throw row the release-evidence rule had already dropped now books that Ball as a Throw and a drop (BUG-225, 102/103 not 102/102)"
type: bugfix
date: 2026-12-15
status: complete
phase: "Night Shift 2026-12-15"
related_issues: [BUG-225]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - tests/motion/test_skills_executor.py
---

# A lost Ball whose row was dropped earlier is still booked

## Summary

Sitting 2026-12-13, Attempt 3: the CATCH of Ball 2 (skill 103) found the Cup EMPTY with "tracker last fit: NO FIT", and the ENDED line, ledger row and drop counter omitted it. The code path is confirmed offline by a test that reproduces the logged line signature; the launch log and bag were not read (the night's fence refused the log read), so that the incident took this path is inferred from the signature, not seen. `_advance_release_evidence` had dropped Ball 2's Throw row (no Fit, no seen release) with a survivor still to catch (DROPPED_SURVIVOR_STOPPED), booking nothing. The already-dispatched CATCH of that Ball then reached its own verdict; `missed_catch_drops` counts only rows still in `_pending_outcomes`, which was empty for that Ball, so 0 was added.

Fix (accounting only): the survivor branch records the dropped row in `_release_dropped_rows[ball_id]`; the MISSED_CATCH verdict adds those rows to the `lost` list it already counts (same `t_release < t_land_scheduled and not shadow_landing` filter). A Cup EMPTY over a live window means the Ball left, so it is a Throw and a drop. Attempt 2's with-Fit path is untouched. No dispatch, timing, Segment or Knot code reads the new dict, so the 40 Hz path and what the robot does in flight are unchanged; only `missed_catch_drops` (and so the ledger) rises by one in this shape.

Not examined: the +25 ms release-offset step at Throw 98 and the cluster of 40 mm Landings (context in the Item, not this slice); the launch log was not read (the guard refused the read), so the reproduction is by test, not by the bag.

## Verification

- 2026-12-15, `python -m pytest tests/motion/test_skills_executor.py tests/ros/test_skill_node.py -q -p no:cacheprovider` (network-fence wrapper, flock): 826 passed in 380.94 s. `tests/motion/test_skills_executor_beats.py` + `..._human_catch.py`: 69 passed in 2.54 s.
- New test `test_a_lost_ball_whose_row_the_release_rule_dropped_is_still_booked` fails without the change (`assert 0 == 1` on `missed_catch_drops`) and passes with it.
