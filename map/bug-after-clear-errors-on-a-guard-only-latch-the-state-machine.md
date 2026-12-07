---
id: BUG-196
kind: bug
title: After clear_errors on a Guard-only latch the state machine goes from FAULT to ACTIVE with the Legs Idle
status: in_progress
created: '2026-12-07'
updated: '2026-12-07T11:05:09Z'
owners: []
priority: medium
effort: xs
hardware: robot
owner: hands
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
filed_by: claude
---

After clear_errors on a Guard-only latch the state machine goes FAULT to ACTIVE even when the Legs are Idle. The docstring says the Legs never disarmed, and nothing checks it.

## Evidence (2026-12-07)

- FaultHandler classifies a Guard-only latch as guard latched, no errors, came from ACTIVE, wire armed (state_machine.py:1286-1290).
- On clear it exits straight to ACTIVE whenever not ctx.guard_latched (state_machine.py:1341-1350).
- After the fast lowering all six Legs were Idle at Stow. The clear_errors at 11:35:16 returned to ACTIVE on Idle Legs. The arm was refused 11 times (u0 0.496 rev against encoder -0.003 rev), then ACTIVE went to FAULT with no cause string.

## Fix (not a threshold)

In the Guard-only branch require ctx.legs_closed_loop (state_machine.py:249, already used by _real_fault_exit at :1450 and :1463). Otherwise demote to the real-fault path as the error promotion does at :1332-1339: disarm, ERROR, BOOT. Pin it with a state machine test.

## Sitting

- setup: bridge-cycled
- why: A Guard-only clear must never return to ACTIVE with the Legs Idle; the fix is host code, flown with the FW 57 bench-first Sitting.
- do:
  - Robot, unarmed, after Activate with the Legs Closed-loop: latch the Guard only (the usual Guard test trip), then clear_errors.
  - Only if a RETURN or other Leg Idle can be staged safely at Stow: clear_errors on a Guard-only latch with the Legs Idle.
- pass: Legs Closed-loop: the state goes FAULT to ACTIVE as before. Legs Idle: the log shows Guard cleared but the Legs are not all Closed-loop (BUG-196) and the state goes to BOOT, never ACTIVE, with no arm attempt.
- record: The state sequence and the notice line with timestamps.
- minutes: 10
- branch: offline/fw57-ladder-lane

## Progress

- 2026-12-07: Fixed in 610d6e9a on offline/fw57-ladder-lane: the Guard-only exit to ACTIVE needs the Legs Closed-loop, else BOOT. Host tests pass; not yet seen on the robot. Logbook: 2026-12-07-fw57-ladder-lane.
