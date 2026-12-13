---
id: BUG-219
kind: bug
title: The Throw back flies 3.6 deg anticlockwise of its plan and 80 mm high
status: in_progress
created: '2026-12-12'
updated: '2026-12-13T04:57:22Z'
owners: []
priority: medium
effort: m
hardware: none
owner: none
radius: subsystem
diagnosis: unknown
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
filed_by: claude
---

Sitting 2026-12-12 (IDEA-16), 14 Throws back: across error +35 mm mean (+9 to +56) to the left, Ball bearing 3.6 deg anticlockwise of plan, and the Platform's measured Tilt azimuth rotated the same way. Apex 1.08 m against 1.00 m; the Ball leaves the Cup about 50 ms after the release Knot. Returns were catchable. Cause not found; probe the commanded against measured Tilt azimuth first.

## Progress

- 2026-12-13: Recurs 2026-12-13 with the same sign: across +36 mm (3.4 deg anticlockwise), 7 of 7 Throws back; Apex 1.09 m against 1.00; crossing +103 ms after the clock fix.
- 2026-12-13: Sitting 2026-12-13 (sheet 2), 20 stand-still Throws back: across error anticlockwise on 20 of 20, mean +32 to +37 mm = 3.1-3.3 deg; along +4 to +73 mm; crossing 90-146 ms late; Partner point 579-688 mm from W. Second Sitting with the same sign and size: systematic.
- 2026-12-13: Diagnosis 2026-12-13: high and late is a release 3.7 % faster than planned, 45-64 ms after the release Knot (Apex 1.078 vs 1.00 m); Columns has the same ratio and its Learner absorbs it, the Throw back has none. Sideways miss about (-2, +43) mm in the Robot frame, offset or yaw not separable at bearings 25-49 deg. Fix: a Learner key for the Throw back, or a fixed correction.
