---
id: BUG-169
kind: bug
title: 'human_catch goals log ''done: 0/0 caught'' before the real result line'
status: complete
created: '2026-11-30'
updated: '2026-11-30T12:44:19Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-11-30-sitting-debrief.md
- idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand
- logbook/2026-11-30-human-catch-done-line.md
filed_by: claude
---

Sitting of 2026-11-30, launch 2 (~/.ros/log/2026-11-30-19-47-17-083322-jetson-3915016/launch.log, lines 18315 and 19147). Each human_catch goal ends with the generic summary 'human_catch done: 0/0 caught', built from Feed ThrowReports, which a human_catch goal never has (its lobs are booked separately). The true tally is the next line, 'human_catch result: 5 of 15 human Throws caught ...' and '7 of 15'. The debrief's own done-line grep read both goals as 0 of 0.

Fix direction: for human_catch print the human tally in the done line (or drop the generic one). Check tools/sitting_times.py and the debrief greps, which parse ' done...: N/M caught'.

## Progress

- 2026-11-30: Fixed 2026-11-30: the human_catch done line now carries the human tally (for example 'human_catch done: 5/15 caught'); the 'human_catch result:' line is unchanged.
