---
id: IDEA-32
kind: idea
title: 'Level human Catch with banking off: one more lob planned at a quarter less Leg jerk in the sim gate'
status: inbox
created: '2026-12-01'
updated: '2026-11-30T14:14:28Z'
owners: []
priority: low
effort: s
hardware: robot
owner: decision
radius: local
area: skill-stack
blocked_by: []
links:
- idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand
- logbook/2026-11-30-human-catch-fit-and-pretilt.md
filed_by: claude
---

Side finding of the pre-tilt work, 2026-12-01. In sim/human_catch_gate.py a level Catch with banking off (--pretilt-deg 0.01 --catch-mode fixed) plans 16 of the 17 reachable lobs of 2026-11-30 at a median peak Leg jerk of 75k mm/s^3, against 15 lobs and 99k for today's level Catch, which leaves banking on (receive_tilt (0, 0)).

Not verified on hardware: whether the banking helps the Ball seat. Sim only; the gate has no skid or bounce-out model.
