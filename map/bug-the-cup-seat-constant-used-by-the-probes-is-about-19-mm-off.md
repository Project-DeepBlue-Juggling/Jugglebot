---
id: BUG-212
kind: bug
title: The Cup seat constant used by the probes is about 19 mm off the measured capture centre
status: in_progress
created: '2026-12-11'
updated: '2026-12-14T09:40:27Z'
owners: []
priority: low
effort: s
hardware: robot
owner: none
radius: subsystem
diagnosis: hypothesis
area: tracking
blocked_by: []
links:
- logbook/2026-12-11-sitting-debrief.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-12'
night_skip_note: Offline resting-Ball check inconclusive 2026-12-12 (findings on the Item); a Ball placed by hand in the Cup at a Sitting settles the seat.
---

The offline study of 2026-12-11 (17 missed human Throws over two Sittings) puts the capture centre at (-10.0, -16.4) mm, give or take 3.4, from the configured seat (TRACKING_TRAPPED_CUP_SEAT_X/Y_MM, (8, 23) mm from the Platform origin).

Catches are not affected: the planner aims the Platform origin, and Balls already arrive within about 5 mm of the real centre. tools/probes/cup_frame_ball_track.py and tools/trapped_ball_finder.py are affected: the probe read rebounds as a one-sided miss partly because of it.

The estimate rests on 17 misses (90 % interval about 5 mm). Confirm it with resting Balls before changing the constant; the change needs the full gate.

## Findings (2026-12-12)

Night Shift resting-Ball check, offline, verdict **inconclusive**; no constant changed. The study's centre reads as (8 - 10.0, 23 - 16.4) = (-2.0, 6.6) mm in the Platform frame. Hand-still windows in the bags of 2026-12-10 (17:47) and 2026-12-11 (18:36) show one unlabelled marker at the seat-centre height (-24.7 mm) that rides the Hand:

| Bag | Windows (independent) | XY mean (mm) | SD (mm) |
|---|---|---|---|
| 2026-12-10 | 19 (14) | (1.04, 2.37) | (0.78, 1.69) |
| 2026-12-11 | 24 (18) | (1.00, 1.39) | (0.84, 1.99) |
| pooled | 43 (32) | (1.02, 1.83) | (0.81, 1.93) |

- Pooled, 5.65 mm from the study's centre and 22.3 mm from the configured (8, 23). The pre-registered line was within 5 mm of the study's centre to confirm, within 5 mm of (8, 23) to refute, so neither.
- Whether that marker is a seated Ball is not known: a surface marker on a Ball should scatter by up to a Ball radius, and this one stays within 1 to 2 mm over about 700 s and several Balls. It may be a Hand-fixed feature or a Ball that always settles the same way.
- Both readings put the configured seat about 20 mm off; neither is a measurement of the seat.
- Hand-height independence was not testable: all but one window are at the bottom of the stroke (0.03 to 0.06 rev).
- Readers: only `tracking/trapped_ball.py` reads it live (log-only IN_CUP label, a 20 mm disc around the seat), plus `tools/trapped_ball_finder.py` and the Cup-frame Ball track probe. No test pins the values.

## Sitting

- setup: level
- why: A Ball placed by hand in the Cup, the Hand still, shows where the Cup seat really is, which the offline check could not tell apart from a Hand-fixed marker.
- do:
  - With the bag recording, the Platform Level and the Hand still at the bottom of its stroke, place one Ball by hand in the Cup and leave it 10 s, then take it out.
  - Repeat with the Ball turned so its marker faces a different way each time, three placements in all.
  - Note the clock time of each placement.
- pass: the mean marker XY over the three turned placements, in the Platform frame, sits within 5 mm of each placement's mean after the Ball-radius offset is removed, giving a seat that a day Session can write to `trapped_cup_seat_x_mm` and `trapped_cup_seat_y_mm`; a marker at the 2026-12-12 position (1.0, 1.8) mm in all three shows the offline marker was the Ball.
- record: the clock time of each placement and the Hand position; the bag name.
- minutes: 10

## Sitting result (2026-12-14 19:45)

- verdict: inconclusive
- notes (split into bullets):
  - Placement 1 was at 19:02:00. I counted to 10 seconds before removing the ball, then I waited ~5 seconds before placing it back in a different orientation for another 10 seconds.
  - I repeated this for the third placemnet (sheet 2026-12-14-robot, step 19) [derived: Bag ~/Desktop/rosbags/2026-12-14_18-18-54 (/mocap_data in the Platform frame; robot Active at the Active pose, Level 0.4-0.6 deg, Hand at rest): Ball marker (x, y, z) mm = (-0.41, -9.8, -46.15) at 19:02:00-08.6, (+0.43, -8.87, -45.24) at 19:02:13.5-24.8, (+0.85, +18.88, -28.14) at 19:02:31.4-42.3;
  - none near the 2026-12-12 (1.0, 1.8, -24.7) in any, so that marker was not reproduced. The marker direction per placement was not recorded, so the Ball-radius (37 mm) offset cannot be removed and the 5 mm clause cannot be judged.]

## Progress

- 2026-12-14: Flown at the Sitting of 2026-12-14, verdict unresolved: the three placements read (-0.4, -9.8), (0.4, -8.9) and (0.9, 18.9) mm in the Platform frame, none at the 2026-12-12 marker (1.0, 1.8). Which way the marker faced was not recorded, so the Ball radius cannot be removed. Next time note the marker side for each placement.
