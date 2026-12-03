---
id: IDEA-33
kind: idea
title: A Sitting sheet gives the tee log name for a relaunch within a step
status: complete
created: '2026-12-02'
updated: '2026-12-02T15:54:42Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
area: tests-tooling
blocked_by: []
links:
- logbook/2026-12-01-sitting-debrief.md
- logbook/2026-12-03-sheet-launch-tee-appends.md
filed_by: claude
---

On 2026-12-02 a fault ended launch 2 of sheet 2026-12-01-robot inside step 15 and the operator had to relaunch within the step. The sheet's launch command tees to `~/Desktop/Jugglebot/temp/logs/launch_<date>_<n>.log`, so repeating it would have overwritten the first log; the operator invented `launch_2026-12-01_2-1.log`. The cold reader of that sheet raised the same point and it was left unchanged.

Idea: `/sitting-sheet` writes every launch step's tee with `tee -a`, or the card says what name to use for a relaunch (`_<n>-1`, `_<n>-2`), and `tools/sitting_times.py record` and the debrief read those names.

## Feasibility (2026-12-03)

Built the `tee -a` half: `mapkit sheet check` now refuses a launch step (one whose text holds the launch command) whose tee does not append (`-a` in a short cluster, or `--append`), so a relaunch within the step repeats the command as written and adds to the same log. The app's live re-check of a flown sheet does not apply it, like the other authoring rules.

No reader needs a new name: `tools/sitting_times.py` and the debrief read each launch's own `launch.log` under the ROS log directory, whatever the tee did. Effort xs, hardware none.

Left for a day Session: the rule's sentence in `.claude/commands/sitting-sheet.md` (the night cannot edit `.claude/`); until then the check's own message tells the sheet's author. Risk: one file then holds two launches, which a reader of the tee log has to split by the launch banner.

## Progress

- 2026-12-03: Night Shift 2026-12-03: held on night-shift/2026-12-03-IDEA-33: sheet check needs launch tees to append; 2 audit findings open, not gated; unblocked by TKT-122
