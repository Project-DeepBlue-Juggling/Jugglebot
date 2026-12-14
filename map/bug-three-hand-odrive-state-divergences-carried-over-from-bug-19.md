---
id: BUG-226
kind: bug
title: 'Three Hand ODrive-state divergences carried over from BUG-19: wrong input mode, Guard against the raw plan, RETARGET arbitration'
status: inbox
created: '2026-12-13'
updated: '2026-12-14T15:51:54Z'
owners: []
priority: low
effort: m
hardware: bench-hand
owner: none
radius: subsystem
diagnosis: unknown
area: firmware
blocked_by: []
links:
- map/bug-motor-fb-stale-suppression-leaves-the-odrive-holding-its.md
filed_by: claude
---

Carried over when BUG-19 closed (Sitting 2026-12-13, bench-leg: the suppress-edge hold flush passed on hardware). The 2026-10-28 IDEA-2 survey folded three more ways the Hand's ODrive state can drift from what the can-bridge believes into BUG-19; none was part of its Sitting and none is verified as still true on FW 56.

- A Hand in Closed-loop but in the wrong input mode swallows the stream silently, and no telemetry sees it.
- The Guard measures the Hand's deviation against the raw plan, not the post-slew command (leg_interp.cpp).
- RETARGET sends Set_Traj_Vel_Limit (0x011) and Set_Input_Pos (0x00C) in the same tick; 0x00C wins CAN arbitration, so the move can be planned at the old cruise speed. The 2026-10-05 entry routes around it with the jam anchor.

First step: check each against FW 56 source before any design work.
