---
id: BUG-180
kind: bug
title: hand_move_to is sent before the wire reads disarmed, so a move right after a disarm can be rejected
status: complete
created: '2026-12-05'
updated: '2026-12-05T15:49:48Z'
owners: []
priority: low
effort: s
hardware: bench-hand
owner: none
radius: local
diagnosis: hypothesis
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-05-sitting-debrief.md
- feature-bench-validate-fw-54-with-injected-delivery-stalls-on-the
- logbook/2026-12-06-hand-move-to-waits-for-wire-disarm.md
filed_by: claude
---

Found in the 2026-12-05 bench Sitting debrief (FEAT-73). The hand_move_to service does not wait for the wire to read disarmed, while the arm path does.

A disarm is only staged until the next 10 Hz heartbeat, and the firmware rejects HAND_MOVE_TO while the Setpoint output is active. So a move sent within about 100 ms of a disarm can come back ERR_REJECTED.

The stall probe now waits 0.5 s after each disarm instead. Fix candidate: the service waits (bounded, 1 s) for the wire to read disarmed before it sends. Never retry a rejected Hand move blindly.

## Sitting

- setup: armed
- why: Confirm that a Hand move sent right after a disarm now waits for the wire and arrives, instead of coming back ERR_REJECTED.
- do:
  - Disarm with `/set_setpoint_output` false and, within 100 ms of its reply, call `/hand_move_to` with a target 0.5 rev from the current Hand position.
  - Re-arm with `/set_setpoint_output` true and repeat twice more.
- pass: the /hand_move_to reply is ARRIVED, not ERR_REJECTED, three times out of three.
- record: the three /hand_move_to reply messages.
- minutes: 10
- branch: night-shift/2026-12-06-BUG-180
