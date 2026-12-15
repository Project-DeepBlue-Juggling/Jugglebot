---
id: BUG-219
kind: bug
title: The Throw back flies 3.6 deg anticlockwise of its plan and 80 mm high
status: in_progress
created: '2026-12-12'
updated: '2026-12-14T09:40:25Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: none
radius: subsystem
diagnosis: unknown
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-15'
night_skip_note: 2026-12-14 data reads as a yaw (the miss turns with the bearing). The correction needs more stands from its Sitting section.
---

Sitting 2026-12-12 (IDEA-16), 14 Throws back: across error +35 mm mean (+9 to +56) to the left, Ball bearing 3.6 deg anticlockwise of plan, and the Platform's measured Tilt azimuth rotated the same way. Apex 1.08 m against 1.00 m; the Ball leaves the Cup about 50 ms after the release Knot. Returns were catchable. Cause not found; probe the commanded against measured Tilt azimuth first.

## Sitting

- setup: level, armed
- why: the sideways miss of the Throw back (about 43 mm anticlockwise) cannot be told apart as a constant offset or a rotation, because 20 of 28 Throws came from bearings 37 to 42 deg; Throws back from two clearly different bearings separate them.
- do:
  - Detection on, joined mode OFF (the stand-still exchange). Stand A: hand releasing about 850 mm from the wait Site (-50, 0) mm at Robot-frame bearing about 0 deg, which is the point (800, 0) mm. `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_exchange, num_cycles: 6}" --feedback`; lob, catch each return.
  - Stand B: the same goal from Robot-frame bearing about 90 deg, the point (-50, 850) mm, 850 mm out.
  - After both: `grep -nE "HUMAN-EXCHANGE-ORIGIN|HUMAN-EXCHANGE-MISS|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log`
- pass: a data row. The debrief reads each miss vector per stand: a constant (dx about -2, dy about +43 mm) at both stands means an offset, a vector that turns with the bearing means a yaw.
- record: the per-lob HUMAN-EXCHANGE-MISS lines, the HUMAN-EXCHANGE-ORIGIN lines, the result line of each goal, and where each stand was on the floor (tape reading).
- minutes: 8

## Sitting result (2026-12-14 19:45)

- verdict: data
- notes (split into bullets):
  - (sheet 2026-12-14-robot, step 17) [derived: temp/logs/launch_2026-12-14_1.log L2340-2614 (misses are at the clamped 700 mm aim point): stand A bearing 13.9 deg, 4 misses mean (dx +21, dy +26.5) mm, across counter-clockwise +20.7 mm, along +26.8 mm; stand B bearing 122.1 deg, 3 misses mean (dx -46, dy +42.7) mm, across +16.3 mm, along +60.6 mm.
  - Robot-frame vector turns with the bearing, across error counter-clockwise on 7 of 7 (smaller than the 32-43 mm of 2026-12-13). Fourth stand B Throw cut off by the Leg 0 SPINOUT.]

## Progress

- 2026-12-13: Recurs 2026-12-13 with the same sign: across +36 mm (3.4 deg anticlockwise), 7 of 7 Throws back; Apex 1.09 m against 1.00; crossing +103 ms after the clock fix.
- 2026-12-13: Sitting 2026-12-13 (sheet 2), 20 stand-still Throws back: across error anticlockwise on 20 of 20, mean +32 to +37 mm = 3.1-3.3 deg; along +4 to +73 mm; crossing 90-146 ms late; Partner point 579-688 mm from W. Second Sitting with the same sign and size: systematic.
- 2026-12-13: Diagnosis 2026-12-13: high and late is a release 3.7 % faster than planned, 45-64 ms after the release Knot (Apex 1.078 vs 1.00 m); Columns has the same ratio and its Learner absorbs it, the Throw back has none. Sideways miss about (-2, +43) mm in the Robot frame, offset or yaw not separable at bearings 25-49 deg. Fix: a Learner key for the Throw back, or a fixed correction.
- 2026-12-14: Sitting 2026-12-14, data from two other stands (7 flights, scored at the clamped 700 mm aim): the miss vector turns with the bearing, across error anticlockwise 7 of 7, mean 16 to 21 mm (32 to 43 mm on 2026-12-13). Reads as a yaw, not a fixed offset. All 8 Throws back were clamped to the reach limit and landed 220 to 370 mm short of the owner.
