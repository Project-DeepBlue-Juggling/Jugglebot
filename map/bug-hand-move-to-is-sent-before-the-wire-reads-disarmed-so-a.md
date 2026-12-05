---
id: BUG-180
kind: bug
title: hand_move_to is sent before the wire reads disarmed, so a move right after a disarm can be rejected
status: inbox
created: '2026-12-05'
updated: '2026-12-05T02:09:54Z'
owners: []
priority: low
effort: s
hardware: none
radius: local
diagnosis: hypothesis
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-05-sitting-debrief.md
- feature-bench-validate-fw-54-with-injected-delivery-stalls-on-the
filed_by: claude
---

Found in the 2026-12-05 bench Sitting debrief (FEAT-73). The hand_move_to service does not wait for the wire to read disarmed, while the arm path does.

A disarm is only staged until the next 10 Hz heartbeat, and the firmware rejects HAND_MOVE_TO while the Setpoint output is active. So a move sent within about 100 ms of a disarm can come back ERR_REJECTED.

The stall probe now waits 0.5 s after each disarm instead. Fix candidate: the service waits (bounded, 1 s) for the wire to read disarmed before it sends. Never retry a rejected Hand move blindly.
