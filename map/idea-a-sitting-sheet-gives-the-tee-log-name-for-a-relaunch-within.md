---
id: IDEA-33
kind: idea
title: A Sitting sheet gives the tee log name for a relaunch within a step
status: in_progress
created: '2026-12-02'
updated: '2026-12-02T15:59:09Z'
owners:
- night-shift
priority: low
effort: xs
hardware: none
owner: none
radius: local
area: tests-tooling
blocked_by: []
links:
- logbook/2026-12-01-sitting-debrief.md
filed_by: claude
---

On 2026-12-02 a fault ended launch 2 of sheet 2026-12-01-robot inside step 15 and the operator had to relaunch within the step. The sheet's launch command tees to `~/Desktop/Jugglebot/temp/logs/launch_<date>_<n>.log`, so repeating it would have overwritten the first log; the operator invented `launch_2026-12-01_2-1.log`. The cold reader of that sheet raised the same point and it was left unchanged.

Idea: `/sitting-sheet` writes every launch step's tee with `tee -a`, or the card says what name to use for a relaunch (`_<n>-1`, `_<n>-2`), and `tools/sitting_times.py record` and the debrief read those names.

## Progress

- 2026-12-03: Night Shift 2026-12-03: held on night-shift/2026-12-03-IDEA-33: sheet check needs launch tees to append; 2 audit findings open, not gated; unblocked by TKT-122
