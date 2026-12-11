---
id: BUG-212
kind: bug
title: The Cup seat constant used by the probes is about 19 mm off the measured capture centre
status: inbox
created: '2026-12-11'
updated: '2026-12-11T10:05:53Z'
owners: []
priority: low
effort: s
hardware: none
owner: none
radius: subsystem
diagnosis: hypothesis
area: tracking
blocked_by: []
links:
- logbook/2026-12-11-sitting-debrief.md
filed_by: claude
---

The offline study of 2026-12-11 (17 missed human Throws over two Sittings) puts the capture centre at (-10.0, -16.4) mm, give or take 3.4, from the configured seat (TRACKING_TRAPPED_CUP_SEAT_X/Y_MM, (8, 23) mm from the Platform origin).

Catches are not affected: the planner aims the Platform origin, and Balls already arrive within about 5 mm of the real centre. tools/probes/cup_frame_ball_track.py and tools/trapped_ball_finder.py are affected: the probe read rebounds as a one-sided miss partly because of it.

The estimate rests on 17 misses (90 % interval about 5 mm). Confirm it with resting Balls before changing the constant; the change needs the full gate.
