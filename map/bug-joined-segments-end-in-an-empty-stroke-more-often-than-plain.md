---
id: BUG-228
kind: bug
title: Joined Segments end in an empty stroke more often than plain Catches
status: in_progress
created: '2026-12-14'
updated: '2026-12-14T09:40:23Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: none
radius: local
diagnosis: unknown
area: skill-stack
blocked_by: []
links:
- map/feature-joined-exchange-throw-the-throw-back-is-committed-with-the.md
- logbook/2026-12-13-sitting-debrief-4.md
parent: human-partner-juggling
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-15'
night_skip_note: '2026-12-14: 8 of 39 lobs with no re-aim ended empty against 3 of 21 with one. Cause unknown; the Sitting section collects more.'
---

6 of 30 flown joined Segments were empty strokes against 1 miss in 20 plain Catches (one-sided p about 0.14, not significant).

## Findings (Sitting of 2026-12-13)
- 5 of the 6 had a late Fit move of 13 to 34 mm that was never applied: the re-aim was refused or skipped.
- Joined lobs whose re-aim installed were caught 13 of 13.
- By code and by offline replay the upgrade does not move the Catch: Cup position within 0.44 mm, Tilt within 0.02 deg.
- The cause is not determined. The probe that classifies rim strikes failed its own frame check, so its labels are not trusted.

## Sitting
- setup: level, armed
- why: collect more joined lobs to see whether empty strokes follow refused re-aims.
- do: Fly any joined `human_exchange` goal with the re-aim logging on.
- pass: a data row: no threshold.
- record: for each lob the re-aim outcome (installed, refused with its code, skipped) and whether it was caught or an empty stroke.
- minutes: 10

## Sitting result (2026-12-14 19:45)

- verdict: data
- notes (split into bullets):
  - (sheet 2026-12-14-robot, step 15) [derived: temp/logs/launch_2026-12-14_1.log L1968-2319 two Balls at dwell 0.40: arm A 9 of 14 caught, 10 joined, 9 thrown, 1 empty stroke, 4 SETTLE_SITE refusals; arm B 9 of 12, 10 joined, 9 thrown, 1 empty, 2 refusals; 0 fallbacks, 0 own-Ball declines;
  - 4 lobs (arm B 604 606 609 611) first planned 0.85-0.96 s after the robot's own release and were handled normally. Over all 60 joined lobs: 8 of 39 with no re-aim installed ended empty (20.5 %), 3 of 21 with one installed (14.3 %).]

## Progress

- 2026-12-14: Sitting 2026-12-14, data: 60 joined lobs, 11 empty strokes. 8 of 39 with no re-aim installed ended empty against 3 of 21 with one installed. Two-Ball goals: 20 joined, 18 caught and thrown, 0 fallbacks, 0 own-Ball declines. A late re-aim is declined under the 0.43 s floor on nearly every lob.
