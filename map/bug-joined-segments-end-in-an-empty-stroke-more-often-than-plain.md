---
id: BUG-228
kind: bug
title: Joined Segments end in an empty stroke more often than plain Catches
status: inbox
created: '2026-12-14'
updated: '2026-12-13T22:21:08Z'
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
