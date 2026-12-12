---
id: BUG-223
kind: bug
title: A Splice inside a Tilt slew computes a seam Hand rate up to 0.021 rev/s off the spline
status: inbox
created: '2026-12-12'
updated: '2026-12-12T08:52:56Z'
owners: []
priority: low
effort: s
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

Found porting BUG-146 (2026-12-12): _seam_velocity uses a 3-Knot window and differs from the clamped spline by up to 0.021 rev/s in a Tilt slew, so a re-aim or handoff Splice there can still be refused HAND_LIMIT_C2 at the seam. Fail-closed and no worse than main. The fix touches I-PLAN-11, so it needs its own unit.
