---
id: BUG-175
kind: bug
title: 'Human-Throw detection has no height floor: a ball resting on the robot Base and slow low tracks hold a goal waiting'
status: inbox
created: '2026-12-03'
updated: '2026-12-02T21:27:24Z'
owners: []
priority: medium
hardware: robot
area: tracking
blocked_by: []
links:
- map/feature-a-cup-solver-in-the-tilted-frame-so-a-human-throw-can-be.md
filed_by: claude
---

Sitting of 2026-12-02, sheet step 24 (owner note): the Tilt goal seemed stuck on a phantom marker, at one point a real ball resting on the robot Base. The launch log shows 65 s with no planned Throw and 105 slow tracks (16 to 162 mm/s) rejected by the 500 mm/s start-speed gate. There is no height floor for human-Throw detection (tracking/human_throw_event.py; tracking/matcher.py documents no height floor on purpose). Owner proposal: below about z = 300 mm a ball is never track-worthy.
