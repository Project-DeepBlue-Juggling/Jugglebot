---
title: "human_catch done line carries the human tally instead of 0/0 (BUG-169)"
type: bugfix
date: 2026-11-30
status: complete
phase: "Sitting 2026-11-30 offline"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/report.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/motion/test_skills_report.py
  - tests/ros/test_skill_node.py
subsystem: [skills]
tags: [human_catch, end-line, records]
---

## Summary

A `human_catch` goal logged `human_catch done: 0/0 caught` (the generic end line, built from Feed ThrowReports it never has) one line before the real `human_catch result: C of N human Throws caught ...` (launch 2 of 2026-11-30, lines 18315 and 19147; the debrief's own done-line grep read both goals as 0 of 0).

## Change

`report.end_line` takes `human_tally=(claimed, caught)`; `SkillNode._human_tally()` supplies it for the `human_catch` label at all four end-line call sites. The done line now reads `human_catch done: 5/15 caught`, the same `N/M caught` shape, so `tools/sitting_times.py` (`done\b.*: \d+/\d+ caught`) and the debrief greps keep matching. The `human_catch result:` line (IDEA-16's pass line) is untouched. Other Patterns and the default (`None`) are byte-identical. No control or timing path touched: a log string only.

## Verification

- 2026-11-30, `pytest tests/motion/test_skills_report.py -q`: 45 passed.
- 2026-11-30, `pytest tests/ros/test_skill_node.py -q -k human_catch_done_line`: 1 passed.
