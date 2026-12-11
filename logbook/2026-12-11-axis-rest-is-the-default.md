---
title: "The axis-line rest is now the default for a tilted human Catch (human_catch_axis_rest on, owner 2026-12-11, flown the same day: slide after touch-down 34 mm to about 2 mm). Its per-lob fallback line is logged at INFO with the lob's own id. BUG-207 closed."
type: feature
date: 2026-12-11
status: complete
phase: "Human Catch"
related_plan: human-partner-juggling.md
related_issues: [BUG-207]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - sim/human_catch_gate.py
  - tests/ros/test_skill_node_human_catch_tilt.py
  - tests/sim/test_human_catch_axis_rest.py
---

# The axis-line rest is the default

## What and why

The Sitting of 2026-12-11 flew the axis-line rest at 5, 8 and 10 deg and with the adaptive held Tilt. The Platform's sideways travel after touch-down fell from 34 mm (rest at the Landing) to about 2 mm median, and the owner heard no jerk (`logbook/2026-12-11-sitting-debrief.md`). The owner chose to make it the default.

- `human_catch_axis_rest` defaults to on (`HumanCatchPolicy.axis_rest`). It acts only while a Tilt is held; a Level goal is unchanged. The switch stays for comparisons.
- `sim/human_catch_gate.py` plans with the axis rest by default; `--no-axis-rest` turns it off and `--axis-rest` is still accepted.
- The `HUMAN-CATCH-AXIS-REST-FALLBACK` line is logged at INFO. At DEBUG it never reached the operator's console at the Sitting, where four lobs fell back. It now names the lob ("id N seq M"); before, every line read "id 0 skill 0" because each lob is its own one-skill Schedule.
- I-LEVEL-6 says "default ON since 2026-12-11".

## Planned-motion check

`sim/human_catch_gate.py` on the 103 recorded lobs (2026-12-11): fixed 8 deg plans 93 (18 fall back to the Landing rest), the same count as before the flip with the switch on; adaptive plans 92 against 93 with the switch off (one MARGIN refusal, as recorded on 2026-12-11); Level is identical with and without the switch.

## Verification

See the commit message for the (date, command, result) triple of the full gate.
