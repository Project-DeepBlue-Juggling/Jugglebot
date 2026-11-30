---
id: IDEA-32
kind: idea
title: 'Level human Catch with banking off: one more lob planned at a quarter less Leg jerk in the sim gate'
status: in_progress
created: '2026-12-01'
updated: '2026-11-30T23:27:17Z'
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

## Progress

- 2026-12-01: Cause found: Banking may spend half the Leg jerk limit, and lob 541 is refused at 264k of 200k mm/s^3 when Banking's peak lands on the move's own. Built, sim only: a Banking scale and a default-off ladder (1.0, 0.5, 0.0); the ladder plans 16 of 17. Not on the wire (BANKING_SCALE_NOT_ON_WIRE).
- 2026-12-01: A retry does not fit live: the rungs must share the first plan's 150 ms solve budget and live solves take 40 to 130 ms. Owner decision open: a fixed scale chosen up front (one solve) or the rungs inside one solver request. Logbook 2026-12-01-human-catch-banking-ladder.
