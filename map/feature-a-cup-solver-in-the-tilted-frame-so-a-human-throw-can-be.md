---
id: FEAT-74
kind: feature
title: A Cup solver in the tilted frame, so a human Throw can be Caught with the Platform tilted toward the thrower
status: in_progress
created: '2026-12-01'
updated: '2026-11-30T23:27:06Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: decision
radius: subsystem
area: skill-stack
blocked_by: []
links:
- idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand
- logbook/2026-11-30-human-catch-fit-and-pretilt.md
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-01'
night_skip_note: Filed by the owner's IDEA-16 Session today as its next design unit (tilted-frame Cup QP, large); the night leaves it to that Session.
---

From IDEA-16 (owner, Sitting of 2026-11-30: 'when the Platform starts tilting to receive the balls, this will be really good').

The constant-attitude Catch built 2026-12-01 (planner field fixed_tilt, sim only) holds the tilt from the wait pose through touch-down, but the Cup solver plans its lateral motion without knowing the Hand's stroke, so the Legs must cancel sin(tilt) times the stroke.

Over the 17 reachable lobs of 2026-11-30 at the live limits (sim/human_catch_gate.py --catch-mode fixed), only 2 deg keeps every lob the level Catch plans: Cup-axis residual 9.3 deg against 11.2 level, peak Leg jerk 171k against 143k mm/s^3. At 4 deg it plans 12 of 16, at 8 deg 8.

What is asked: a Cup QP posed in the tilted frame (cup = Platform + stroke x axis, Platform lateral free), so the tilt costs no Leg jerk. Estimated at one design unit and one build unit.

Before any tilt is wired to the node, six goal exits must level the Platform before Stow (normal end, cancel, HC_RETURN_UNSCHEDULABLE, a refused lob ending the Attempt, a lane or Guard fault, node shutdown); the last two cannot be levelled by software, so Stow and Homing must refuse or level first.

## Progress

- 2026-12-01: Design landed: plans/active/tilted-frame-cup-solver.md. P1 built (sim only): at 4 and 8 deg the tilted frame plans 13 of 17 lobs at a median Leg jerk of 66k and 63k mm/s^3 (level 15 at 99k). It loses the two long lobs 469 and 532 on Leg acceleration when leaning toward the thrower.
- 2026-12-01: P5 probe (tools/probes/stow_from_tilt.py): Stow from a Tilt of up to 12 deg keeps the Tilt within 0.4 deg at the wait Site, peak rate 35 deg/s against 11 Level. Kinematic only: no Leg loads. Owner decisions D1 to D7 are open in the plan; nothing tilted is on the wire.
