---
id: BUG-209
kind: bug
title: After a drive reboot, Homing skips the encoder index search and loops Homing to Fault with no reason shown
status: complete
created: '2026-12-11'
updated: '2026-12-11T09:58:31Z'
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
- logbook/2026-12-11-homing-after-a-drive-reboot.md
filed_by: claude
---

Sitting 2026-12-11, 18:46:19 to 18:47:01, after the owner recalibrated Leg 0: the orchestrator went HOMING, FAULT, BOOT, HOMING about twelve times, every 1.6 s, and each FAULT cause line read 'no robot_state.error[] strings'.

Two defects. (1) A drive reboot clears the homed flag in the bridge node but not its encoder-search-done state, so Homing skips the index search and asks a Leg with no position estimate to home. (2) A failed Homing goes to FAULT, then BOOT, then Homing again with no limit, the failure reason is dropped, and clear_errors is ignored while HOMING.

The fix for (1) and the missing reason are in hand. How to bound the loop is the owner's decision.

## Progress

- 2026-12-11: 2026-12-11: a fix is held on branch offline/homing-after-drive-reboot (34ea4502, scoped tests only, unflown, not on main): every Leg INITIALIZING or MISSING_ESTIMATE clears the encoder-search state, and the FAULT cause line carries the Homing failure reason. It makes Homing run the index search after every E-stop button release too: owner decision, with how to bound the loop.
- 2026-12-11: Fixed 2026-12-11, unflown: a Leg drive reboot or lost estimate makes the next Homing run the index search; a failed Homing holds in FAULT with its reason until clear_errors (owner: option A); the GUI recovery releases the hold. The next Sitting's first Homing and one E-stop button press exercise it.
