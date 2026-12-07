---
id: BUG-185
kind: bug
title: After an emitter freeze the hold has no Hand track and the forwarder holds before the stop curve ends, so any freeze on FW 56 ends the Attempt in a refusal
status: in_progress
created: '2026-12-06'
updated: '2026-12-07T01:19:24Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: hypothesis
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-07'
night_skip_note: Design-bearing stop and forwarder hold on FW 56; the Item routes it to plans/active/stream-delivery-contract.md, a day Session's.
---

After the emitter backstop freezes, the hold it installs cannot resume cleanly on the scheduled wire, so on FW 56 any freeze ends the Attempt in a firmware refusal. Design-bearing, so it goes to the plan.

## Found (rotating Columns Attempt 3, 2026-12-06 15:53:49)
- `HoldPlan(self._last_pose)` holds at the last frame's first pose and carries no Hand track, but the firmware has already played that frame's next two Knots, up to 50 ms further on. The Hand runs out of cover mid-stroke.
- The stream forwarder then synthesised a pure hold at the group's final position before the firmware's stop curve had ended (the Hand was still moving at tens of rev/s). The hold was refused against the 0.05 rev, 8 rev/s resume tolerance and the lane latched (STOP_EVENT Hand REFUSAL, latched 1). Medium confidence: the stop curve length and the refusal reason are not logged.
- This is the first forwarder hold to form on the robot.

## Wanted
- Freeze to a profiled stop seeded at the wire horizon, Hand lane included, as `_install_stop_at_wire_horizon` does.
- In `teensy_link/stream_hold.py` (`HoldLogic.tick`), send no hold Knots for an event-known stop until its curve has ended. The firmware holds at the final position by itself, so withholding is safe.
- Log the stop curve length and the refusal reason.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`. Related plan: stream-delivery-contract.md.

## Progress

- 2026-12-07: Still open; the held branch offline/fixes-2026-12-06-int does not change it.
- 2026-12-07: Flown 2026-12-07 on the held branch: rotating Attempt 2 LANE_REFUSED at 11:13:04. Emitter stalled about 50 ms, next frame stamped 75 ms after the playing one, Hand cover (about 70 ms) lapsed, resume refused. Bridge loop gap 6.2 ms. Lead: GIL contention. (detail in logbook/2026-12-07-sitting-debrief.md)
