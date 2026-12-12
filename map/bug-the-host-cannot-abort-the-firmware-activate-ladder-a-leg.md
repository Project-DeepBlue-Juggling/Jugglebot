---
id: BUG-213
kind: bug
title: 'The host cannot abort the firmware Activate ladder: a Leg with a wrong commutation reference sits at its current cap until the 10 s timeout'
status: inbox
created: '2026-12-12'
updated: '2026-12-12T01:58:45Z'
owners: []
priority: medium
hardware: robot
owner: decision
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-12-activate-current-check.md
filed_by: claude
---

The host cannot abort the firmware Activate ladder. A Leg with a wrong commutation reference therefore sits at its current cap until the ladder's own 10 s timeout, even though the host's current check (BUG-174) names the fault after about 2.1 s.

## Findings

- Only the firmware can end a running ladder: on a Soft E-stop, a bus-health refusal, or its timeout `A_TIMEOUT_US` (10 s, `leg_activate.cpp`).
- The host has no lever: DEACTIVATE and HOME are refused while an Activate runs, and no RPC raises a Soft E-stop.
- On 2026-12-11 Leg 0 drew 20 A for 9.8 s before the ladder timed out.

## Wanted

- An `ACTIVATE_ABORT` command in the can-bridge firmware that ends the ladder and runs the existing return to Stow. The host check would send it at its 2.0 s trip, cutting the time at the clamp from about 10 s to about 2 s.
- It needs a flash and a bench proof first, so it is an owner decision (the firmware is the safety authority on the Leg path).

## Sitting

- setup: bridge-cycled
- why: the command does not exist yet. This section is a placeholder so the Item is listed honestly; nothing here can fly until the firmware is built and proven on the bench.
- do:
  - Not ready: build the firmware command first. When it exists, flash the can-bridge board from the Jetson and prove the abort on the bench Leg rig before any robot Sitting.
- pass: a bench Activate with a deliberately wrong commutation reference is ended by the host within about 2.5 s and the Leg returns to Stow.
- record: the time from the Activate start to the abort, the Leg current at the abort, and the Platform or Leg state after the return.
- minutes: 30
