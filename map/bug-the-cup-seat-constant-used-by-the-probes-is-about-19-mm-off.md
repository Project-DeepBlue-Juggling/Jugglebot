---
id: BUG-212
kind: bug
title: The Cup seat constant used by the probes is about 19 mm off the measured capture centre
status: inbox
created: '2026-12-11'
updated: '2026-12-11T16:34:29Z'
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
