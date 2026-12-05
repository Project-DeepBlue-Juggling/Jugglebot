---
title: "trapped_ball_finder no longer calls a Hand parked with a stale pos_cmd a stall (BUG-171)"
type: bugfix
date: 2026-11-30
status: complete
phase: "Sitting debrief offline work"
related_plan: ""
related_issues: []
files_changed:
  - tools/trapped_ball_finder.py
  - tests/sim/test_trapped_ball_finder.py
  - logbook/2026-11-30-trapped-ball-finder-stale-command.md
subsystem: [tooling]
tags: [trapped-ball, hand-stall, bug-171]
---

## Summary

After a LANE_REFUSED end the recovery parks the Hand outside the stream and `/hand_telemetry` keeps the last streamed `pos_cmd` until the next Attempt, so the `|cmd-pos| > 1 rev` test fired at about 2 A (bag 2026-11-30_19-47-17: 20:15:50-20:16:26 cmd 9.51, 2.2 A; 20:17:00-20:18:12 cmd 1.62, 2.7 A).

Data (the bag's `/hand_telemetry`): in both windows `pos_cmd` is bit-constant for the whole window and |iq| < 3 A; the real stalls (20:09:24.763, 71.5 A; 20:20:44.486, 68.3 A) have a command that changes every cycle. Earlier reports (`temp/logs/trapped_*.txt`): every parked-Hand window peaks 1.3-3.4 A at pos -0.01, 14 s to 3 min; the real stalls all peak 67-73 A (clamp test, untouched). The ambiguous 2026-11-20 windows (pos -3.70/-1.13/-5.12, 8.9-9.4 A) stay above the new 5 A ceiling and remain stalls; one 2.7 A / 4 s window (11-20 12:53, pos 1.85, cmd 0.00) would become held if its command was frozen (bag not re-run).

Fix: the position-error test yields a stall unless peak |iq| < `STALE_IQ_MAX_A` (5 A) AND `pos_cmd` peak-to-peak is 0 over the window; those windows go to a new section (c) "Held with a stale command" (`find_held_stale`). The clamp-current test and any window with unknown iq are unchanged. Analysis tool only; no firmware or control path touched.

## Verification

2026-11-30, `pytest tests/sim/test_trapped_ball_finder.py tests/sim/test_trapped_ball_online.py -q`: result in the commit report; bag rerun `tools/trapped_ball_finder.py ~/Desktop/rosbags/2026-11-30_19-47-17` also in the report.
