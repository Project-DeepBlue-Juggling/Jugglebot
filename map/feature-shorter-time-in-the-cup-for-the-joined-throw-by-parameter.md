---
id: FEAT-85
kind: feature
title: Shorter time in the Cup for the joined Throw, by parameter
status: complete
created: '2026-12-14'
updated: '2026-12-14T23:44:25Z'
owners: []
priority: high
effort: xs
hardware: robot
owner: none
radius: local
area: skill-stack
blocked_by: []
links:
- map/feature-joined-exchange-throw-the-throw-back-is-committed-with-the.md
- logbook/2026-12-13-sitting-debrief-4.md
- logbook/2026-12-14-sitting-debrief.md
- logbook/2026-12-15-joined-dwell-default-045.md
parent: human-partner-juggling
filed_by: claude
---

A joined Throw spends 0.70 s in the Cup, set by the parameter `human_exchange_joined_dwell_s`. A shorter Dwell shortens every exchange by the same amount, with no new code.

## Offline result (2026-12-14)
- The real planner, the launch release shape and the measured solve latency charged: the joined Segment plans in all 9 Site cells down to 0.35 s at Level, with minimum margin 0.115.
- 0.45 s has the same margin as the flown 0.70 s. 0.40 s keeps the minimum margin at 0.305.
- Below 0.33 s Leg jerk refuses the plan.

## Not yet known
Whether the Ball seats in a Dwell under 0.3 s. Ball seating was not modelled beyond the planner's check.

## Sitting
- setup: level, armed
- why: measure whether a shorter Dwell still Catches and Throws back reliably.
- do:
  - Fly one joined `human_exchange` goal of 10 Throws at each Dwell of 0.70, 0.45 and 0.40 s, and at 0.35 s if time allows.
  - Keep `human_exchange_joined_rest_tail_s` at 0.40.
- pass: at 0.45 s and at 0.40 s at least 7 of 10 joined lobs are caught and thrown with no Fault, and the owner catches the returns.
- record: the time in the Cup per lob, whether the Ball moved in the Cup, and the result lines.
- minutes: 25

## Sitting result (2026-12-14 19:45)

- verdict: pass
- notes (split into bullets):
  - Looks great to me! (sheet 2026-12-14-robot, step 14) [derived: temp/logs/launch_2026-12-14_1.log result lines: dwell 0.45 7 of 10 joined caught and thrown (L1521), dwell 0.40 8 caught and thrown of 9 joined Segments (13 lobs, L1736), 0 Faults in those goals; sensed Cup time (bag ball_held_raw rise to planned release, median) 0.59 s at 0.70, 0.35 s at 0.45, 0.31 s at 0.40, 0.26 s at 0.35;
  - owner confirms returns caught (Really snappy, Looks great to me). 0.35 had 4 EXCHANGE_JOINED_MARGIN fallbacks (the catches held for a second).]

## Progress

- 2026-12-14: Passed at the Sitting of 2026-12-14: Dwell 0.45 flew 7 of 10 and 0.40 flew 8 of 9 joined Segments caught and thrown, no Fault; measured hold 0.40 and 0.37 s against 0.65 s at 0.70. At 0.35 four of ten lobs fell back on margin (Leg jerk 4 to 8 % over its cap), so 0.40 is the floor to use. The default stays 0.70 until the owner changes it.
- 2026-12-15: 2026-12-15: the default joined Dwell is now 0.45 s (owner decision), landed on main after the full gate; the joined walk plans 9 of 9 cells at the default, worst margin 0.342.
