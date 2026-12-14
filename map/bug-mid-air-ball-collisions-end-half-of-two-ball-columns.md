---
id: BUG-74
kind: bug
title: 'Mid-air ball collisions end half of two-ball Columns Attempts at Apex 1.00: closest approach about 70 mm at Sep. 100, 125 and 135'
status: in_progress
created: '2026-11-06'
updated: '2026-12-14T09:40:34Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: decision
radius: cross-cutting
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- logbook/2026-11-06-sitting-debrief.md
- logbook/2026-11-06-sitting-debrief-2.md
- logbook/2026-11-06-sitting-debrief-3.md
- logbook/2026-11-18-sitting-debrief.md
- logbook/2026-11-20-sitting-debrief.md
- logbook/2026-11-30-sitting-debrief.md
- logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
filed_by: claude
night_skip: waiting-trigger
night_skip_on: '2026-12-15'
night_skip_note: '2026-12-14: one bag-confirmed collision (closest 74 mm) after a re-aimed Feed. Still waits on input shaping (IDEA-27).'
---

At the Sitting of 2026-11-06 four of eight two-ball Columns Attempts (Apex 1.00, Dwell 0.27) ended on a mid-air collision between the two balls; a fifth early end is unclassified. Collisions are now the main Attempt killer for Columns.

## Evidence
- Bag `2026-11-06_13-19-19`, `/balls`: in Attempts 1 and 3 (Sep. 100), 5 (Sep. 125) and 7 (Sep. 135) the two tracked balls came within 65, 71, 76 and 73 mm centre to centre (ball diameter 74 mm) near the Apex, and both tracks show a lateral velocity jump of 350 to 540 mm/s at that instant.
- The two completed Attempts (20/20, Sep. 125 and 135) had a closest approach of 92 and 107 mm and no jump above 30 mm/s.
- Closest approach was about 70 mm at every separation, so the wider gap did not show up in these counts (3, 2 and 2 Attempts: very weak evidence either way). The colliding flights left a straight line by 60 to 78 mm laterally.
- Lateral landing error per separation was 29 to 32 mm RMS. None of the ends involved the admissibility check, the nomination or the Learner at its limit.

## Wanted
- Know what sets the lateral drift of a flight (release velocity error, Platform ring, tilt at release) well enough to say which separation gives a usable collision rate at Apex 1.00, or to reduce the drift. P2 of plan `learner-generalisation.md` (the characterisation Sitting) records the release telemetry this needs.

## Progress

- 2026-11-06: 2026-11-06 afternoon: collisions confirmed again (closest approach 70 to 77 mm, both balls kink) in 8 of 23 MISSED_CATCH ends over 35 endurance goals (Sep. 125 to 133, Apex 0.95 to 1.05) and 2 of 5 at the P2 Sitting (Sep.
- 2026-11-06: 120, pair turned 90 degrees). About 1.2 collision ends per 100 Throws; Sep. 133 was no better than 125 (small n). 5 of 7 collision-like events at P2 did not end the Attempt.
- 2026-11-06: A cause candidate, measured: two-ball Throws land pulled toward the partner Site by 0.18 of the Site coordinate (11 mm at Sep. 120), the same along x and along a pair turned 90 degrees, so the two columns lean together; one-ball Throws show none. Platform tilt at release sets the lateral scatter (r 0.78 x, 0.62 y in one-ball goals).
- 2026-11-06: Evidence: `temp/probes/sitting_debrief_2026-11-06b/unit_B_D.md`, `unit_A_C.md`.
- 2026-11-06: 2026-11-06 20:20 Sitting (Apex 1.00, Sep. 120, Hand at 9 ms): 2 of 4 ends are collisions, goals 1 and 3, both Ball 1: closest approach 71 and 72 mm, both balls kink 257 to 318 mm/s at z about 1390, 1.25 to 1.33 s before the end. Aim asked +160 to +191 mm, +10 applied; no authority would have saved them. Same signature at every Sep. flown so far.
- 2026-11-08: 2026-11-07: 7 collisions in about 300 Throws (2.3 per 100), closest approach 31-74 mm with both balls kinking 200-1550 mm/s, including 2 in 13 Throws at high-low Sep. 100 and 2 at turned 90 deg.
- 2026-11-18: 2026-11-18 debrief: refuted as the main killer for Columns on main. Of 34 MISSED_CATCH ends, 1 certain collision (turned 90 deg, 28 mm at 12:03:23.70) and 1 possible; 0 airborne pairs under 70 mm in the launch 1, 2, 3 and 4 bags.
- 2026-11-20: Sitting of 2026-11-20: closest pair distance 74-78 mm (one Ball diameter) in 6 of 18 Columns Attempts, 1.15-1.25 s before a lost landing in 3, but Kalman-velocity kinks only 17-77 mm/s; a graze is possible, not shown. The position-fit kink read was not run.
- 2026-11-25: position-fit kink read, 5 bags, 195 pair events within 110 mm: 2 confirmed contacts (2026-11-20 13-48-32 Attempt 1, 74 mm, 174 and 281 mm/s; 2026-11-18 highlow Attempt 8, 75 mm) and 1 probable; noise floor 71 mm/s; 114 events unreadable. The Mocap marker sits about 30 mm off the ball centre, so clearances carry that error. Collisions stay a minor Attempt killer.
- 2026-11-29: 2026-11-28 evening: five mid-air collisions in 16 Columns Attempts (step 7 Attempt 5; step 9 Attempts 2, 3, 4, 8), cause undetermined. The Feed trim is ruled out for the Feed's own flight window: the closest marker pair was 102 mm or more in all 16 Attempts
- 2026-11-30: Sitting of 2026-11-30: 5 collision candidates among 22 missed-Catch ends in launch 2 (marker pair within 71 to 78 mm for 7 to 14 frames), 1 probable (step 19 Attempt 4, also the owner's call). The kink read was not run on them.
- 2026-12-02: Sitting of 2026-12-01 (flown 2026-12-02): the owner saw 4 mid-air collisions in 36 Attempts (about 1.0 per 100 Throws, the same rate as before). The /balls topic could not give the closest approach (ghost tracks at Hand height, the two tracks rarely in one message); separating a collision from a wild Throw needs the Mocap-rate tracks.
- 2026-12-03: Bag analysis 2026-12-03 (Sitting of 2026-12-02): contacts happen where the rising ball passes the falling one, about 0.35 m below the Apex, when their sideways distance is 74 mm or less. The pass separation has a core sd of 21 to 22 mm per axis. About two thirds of its variance is the falling ball's launch velocity error (27 mm/s sd, white).
- 2026-12-03: Same analysis: about 40 % of that launch error follows the Platform's measured velocity at release; a third or more of the pass variance is the rising ball's release offset (the Hand releases from where it caught). Core contact rate per pass: 0.53 % at Sep. 125, 0.13 % at 135, 0.009 % at 150. A different Apex for Ball 2 cannot remove the pass. Sitting section added: try Sep. 150.
- 2026-12-03: Owner, 2026-12-03: a wider Separation is not the way; it raises the Leg acceleration and jerk asked for and will likely widen the spread. The direction is input shaping measured with the Platform IMU (IDEA-27), to remove the wobble at the end of Platform moves that gives the ball its sideways velocity at release. The Sep. 150 Sitting step is withdrawn.
- 2026-12-06: Sitting 2026-12-06: owner saw mid-air collisions end 3 of 16 fixed Columns Attempts and 5 of 12 rotating ones (about 0.9 and 2.1 per 100 Throws). Not confirmed from the bag: no closest-approach read was made.
- 2026-12-07: 2026-12-07: the bag read of the lost Attempts is still owed. The Hop meeting Ball 2's first Throw (5 of 25 fed Attempts) is BUG-198; rotating Attempts 1, 7, 8 hit the top of the Platform per the owner, cause not determined.
- 2026-12-09: 3 mid-air collisions in about 550 Throws (0.55 per 100, against 0.9 and 2.1 on 2026-12-06), all contacts about 0.39 m below the Apex with 140-270 mm/s kicks; the Hop's 15 mm outward bias (BUG-198) was on.
- 2026-12-14: Sitting 2026-12-14: one bag-confirmed mid-air collision (turned 90 deg Attempt 1, closest approach 74 mm, after a Feed 59 mm off was re-aimed 35 mm inward) and one in the 40-Throw Columns Attempt (throw 28 landed 216 mm off). The first Columns end the owner called a collision was a Ball jammed under the Hand (BUG-84).
