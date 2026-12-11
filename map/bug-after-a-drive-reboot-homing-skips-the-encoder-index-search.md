---
id: BUG-209
kind: bug
title: After a drive reboot, Homing skips the encoder index search and loops Homing to Fault with no reason shown
status: inbox
created: '2026-12-11'
updated: '2026-12-11T08:19:50Z'
owners: []
priority: high
effort: s
hardware: none
owner: decision
radius: subsystem
diagnosis: confirmed
area: legs
blocked_by: []
links:
- logbook/2026-12-11-sitting-debrief.md
- bug-leg-0-tripped-spinout-detected-at-its-20-a-current-clamp
filed_by: claude
---

Sitting 2026-12-11, 18:46:19 to 18:47:01, after the owner recalibrated Leg 0: the orchestrator went HOMING, FAULT, BOOT, HOMING about twelve times, every 1.6 s, and each FAULT cause line read 'no robot_state.error[] strings'.

Two defects. (1) A drive reboot clears the homed flag in the bridge node but not its encoder-search-done state, so Homing skips the index search and asks a Leg with no position estimate to home. (2) A failed Homing goes to FAULT, then BOOT, then Homing again with no limit, the failure reason is dropped, and clear_errors is ignored while HOMING.

The fix for (1) and the missing reason are in hand. How to bound the loop is the owner's decision.
