---
id: BUG-179
kind: bug
title: 'The Robot frame moved 146 mm and 10.6 deg through two Columns launches: the base may be creeping on the floor'
status: inbox
created: '2026-12-03'
updated: '2026-12-03T02:32:11Z'
owners: []
priority: medium
effort: s
hardware: robot
owner: hands
radius: subsystem
diagnosis: unknown
area: tracking
blocked_by: []
links:
- logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
filed_by: claude
---

Sitting of 2026-12-02. The launch log's `Robot frame MOVED` lines step the Robot frame's origin from x -91 mm to x -237 mm and its yaw from -37.2 deg to -47.9 deg across the two Columns launches (15 steps in the first, 23 in the second), always the same way, in steps of about 5 mm and 0.3 deg.

The morning launch of the same day has 2 such lines, the human Throw launch none, and the Columns launch of 2026-11-30 has 14. The Tracker follows the frame, so Catches are not affected directly.

Either the robot's base is walking on the floor while it juggles Columns, or the fit of the base markers is drifting. A base that walks 10 deg in half an hour would also change where Ball Butler's Feeds arrive from.

## Sitting

- setup: level, armed, bb-fed
- why: Only a mark on the floor separates a base that really creeps from a marker fit that drifts.
- do:
  - Before the first Columns Attempt, mark the floor at two of the base's feet (tape or pencil at the foot's edge).
  - Fly the Sitting's fed two-ball Columns Attempts.
  - After the last one, look at both marks.
- pass: a data row. The debrief compares what the marks show with the `Robot frame MOVED` lines of the launch log.
- record: how far each foot moved from its mark, in mm, and which way; whether the base's feet are on anything that could slide.
- minutes: 3
