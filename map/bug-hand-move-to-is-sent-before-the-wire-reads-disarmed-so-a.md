---
id: BUG-180
kind: bug
title: hand_move_to is sent before the wire reads disarmed, so a move right after a disarm can be rejected
status: in_progress
created: '2026-12-05'
updated: '2026-12-05T16:44:25Z'
owners:
- night-shift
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
filed_by: claude
---

Found in the 2026-12-05 bench Sitting debrief (FEAT-73). The hand_move_to service does not wait for the wire to read disarmed, while the arm path does.

A disarm is only staged until the next 10 Hz heartbeat, and the firmware rejects HAND_MOVE_TO while the Setpoint output is active. So a move sent within about 100 ms of a disarm can come back ERR_REJECTED.

The stall probe now waits 0.5 s after each disarm instead. Fix candidate: the service waits (bounded, 1 s) for the wire to read disarmed before it sends. Never retry a rejected Hand move blindly.

## Sitting

- setup: armed
- why: Confirm that a Hand move sent right after a disarm now waits for the wire and arrives, instead of coming back ERR_REJECTED.
- do:
  - Disarm and move in one shell line, so the move follows the disarm as closely as the CLI allows: `ros2 service call /set_setpoint_output std_srvs/srv/SetBool "{data: false}"; ros2 service call /hand_move_to jugglebot_interfaces/srv/SetFloat "{data: <current Hand position + 0.5>}"`.
  - Re-arm with `/set_setpoint_output` true and repeat twice more.
- pass: the /hand_move_to reply is ARRIVED, never ERR_REJECTED, three times out of three (the CLI's start-up narrows the race window but may not reach it, so a pass confirms no regression more than the race).
- record: the three /hand_move_to reply messages.
- minutes: 10
- branch: night-shift/2026-12-06-BUG-180

## Progress

- 2026-12-06: Night Shift 2026-12-06: held on night-shift/2026-12-06-BUG-180: bounded wait for the wire disarm built, suite green, 0 findings open, (c) bench-hand; unblocked by a bench-hand Sitting pass
