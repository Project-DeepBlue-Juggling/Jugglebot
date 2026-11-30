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
night_skip: input-decision
night_skip_on: '2026-12-01'
night_skip_note: Builds the default-off banking switch with a sim gate test and writes its A/B Sitting step, if you choose it.
night_skip_input: 'TKT-119: build a banking-off switch and fly an A/B, keep banking on, or fold it into FEAT-74.'
---

Side finding of the pre-tilt work, 2026-12-01. In sim/human_catch_gate.py a level Catch with banking off (--pretilt-deg 0.01 --catch-mode fixed) plans 16 of the 17 reachable lobs of 2026-11-30 at a median peak Leg jerk of 75k mm/s^3, against 15 lobs and 99k for today's level Catch, which leaves banking on (receive_tilt (0, 0)).

Not verified on hardware: whether the banking helps the Ball seat. Sim only; the gate has no skid or bounce-out model.

## Feasibility (2026-12-01)

What it would take: a launch argument (or `receive_tilt` default) that turns banking off for the human Catch, then an A/B at the next IDEA-16 Sitting: level with banking against level without, same lobs. The sim side exists (`sim/human_catch_gate.py --pretilt-deg 0.01 --catch-mode fixed`). Effort s for the switch; the evidence needs a Sitting. Hardware: robot. Risk: the gate has no skid or bounce-out model, so whether banking helps the Ball seat is unknown and only the A/B shows it.
