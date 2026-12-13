---
id: BUG-222
kind: bug
title: The joined exchange Segment ends with the Hand at the stroke bottom, so every lob gets a 1.45 s return
status: complete
created: '2026-12-12'
updated: '2026-12-13T01:44:47Z'
owners: []
priority: medium
effort: m
hardware: none
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

Sim gate 2026-12-12 (joined mode): release to ready 2.27 s against a 0.50 s line. The joined record ends with the Hand at 0 rev against REST 0.061 rev, so the ready test (0.05 rev) always runs the RETURN REST, on hardware too. Fix candidate: end the SETTLE tail at the REST Hand position in segments._plan_catch_throw for this terminal. Do not widen the ready tolerance: it is the lane-resume bound.

## Progress

- 2026-12-13: Withdrawn as filed 2026-12-13: the joined Segment already ends with the Hand at REST. The 2.27 s was the sim gate (it stopped streaming at the record end, and waited for the Ball's crossing). Gate fixed on offline/joined-exchange: release to ready 0.46 s. Entry on the branch: 2026-12-13-joined-throw-ready-at-tail-end.
