---
id: BUG-196
kind: bug
title: After clear_errors on a Guard-only latch the state machine goes from FAULT to ACTIVE with the Legs Idle
status: complete
created: '2026-12-07'
updated: '2026-12-09T15:53:02Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
- logbook/2026-12-10-guard-only-clear-needs-closed-loop-legs.md
filed_by: claude
---

After clear_errors on a Guard-only latch the state machine goes FAULT to ACTIVE even when the Legs are Idle. The docstring says the Legs never disarmed, and nothing checks it.

## Evidence (2026-12-07)

- FaultHandler classifies a Guard-only latch as guard latched, no errors, came from ACTIVE, wire armed (state_machine.py:1286-1290).
- On clear it exits straight to ACTIVE whenever not ctx.guard_latched (state_machine.py:1341-1350).
- After the fast lowering all six Legs were Idle at Stow. The clear_errors at 11:35:16 returned to ACTIVE on Idle Legs. The arm was refused 11 times (u0 0.496 rev against encoder -0.003 rev), then ACTIVE went to FAULT with no cause string.

## Fix (not a threshold)

In the Guard-only branch require ctx.legs_closed_loop (state_machine.py:249, already used by _real_fault_exit at :1450 and :1463). Otherwise demote to the real-fault path as the error promotion does at :1332-1339: disarm, ERROR, BOOT. Pin it with a state machine test.

## Progress

- 2026-12-10: Night Shift 2026-12-10: held on night-shift/2026-12-10-BUG-196: (g) owner re-rated hands to none on the branch, suite passed; unblocked by your answer on its ticket
