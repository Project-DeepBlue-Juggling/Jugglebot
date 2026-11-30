---
title: "BUG-170: an ADMISSIBILITY MARGIN refusal and the NO_ADMISSIBLE_COMMAND end reason now name the limiting leg quantity"
type: feature
date: 2026-11-30
status: complete
phase: "Sitting debrief follow-up"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/admissible.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/motion/test_skills_admissible_online.py
  - tests/ros/test_skill_node_online.py
  - logbook/2026-11-30-admissibility-refusal-names-limit.md
subsystem: [skills, admissibility]
tags: [bug-170, logging]
---

## Summary

The 2026-11-30 launch-3 refusals printed `refused MARGIN (margin -0.021)` with only the scalar, so which limit bound had to be inferred from nearby install lines. Logging only: no candidate, threshold or `MARGIN_FRAC` changes.

## Change

`admissible.binding_detail(report, limits)` names the cell of leg velocity / acceleration / jerk with the least headroom, with peak, `0.9 x limit`, the cap value and percent of the cap. `executor.check_segment` appends it to the reply message (`[binding: ...]`) ONLY when the margin is negative (a MARGIN refusal) or on a `CycleInfeasible` refusal that carries a report; the passing path computes nothing new. `skill_node._checker` lifts it into the new `CommandVerdict.detail` (default `''`), and `resolve_command`'s `AdmissibleError` text, the `ADMISSIBILITY ... refused` line and therefore the `NO_ADMISSIBLE_COMMAND` end reason print it after the margin. With no detail the text is byte-identical to before (grep of tools/, mapkit/, tests/ found no parser of the line; tests match `margin -0.061`-style substrings only).

Limits of the naming: the gate report carries the MAXIMUM over the six Legs, not which Leg, and the Hand channels are not part of `admissible.margin`, so neither can be named from this check; the Leg index would need a change inside the gate, not done.

## Verification

2026-11-30, `pytest tests/motion/test_skills_admissible_online.py tests/ros/test_skill_node_online.py -q` plus the wall-clock/CPU budget `tests/motion/test_check_segment_budget.py`: see the commit message for the counts of the scoped run.
