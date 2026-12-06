---
id: BUG-175
kind: bug
title: 'Human-Throw detection has no height floor: a ball resting on the robot Base and slow low tracks hold a goal waiting'
status: complete
created: '2026-12-03'
updated: '2026-12-06T05:45:23Z'
owners: []
priority: medium
effort: s
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: tracking
blocked_by: []
links:
- map/feature-a-cup-solver-in-the-tilted-frame-so-a-human-throw-can-be.md
- logbook/2026-12-03-human-throw-height-floor.md
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
---

Sitting of 2026-12-02, sheet step 24 (owner note): the Tilt goal seemed stuck on a phantom marker, at one point a real ball resting on the robot Base. The launch log shows 65 s with no planned Throw and 105 slow tracks (16 to 162 mm/s) rejected by the 500 mm/s start-speed gate. There is no height floor for human-Throw detection (tracking/human_throw_event.py; tracking/matcher.py documents no height floor on purpose). Owner proposal: below about z = 300 mm a ball is never track-worthy.

## Sitting

- setup: level, armed
- why: The 150 mm floor was chosen from bags (resting balls and floor markers start at z -75 to +95 mm, the lowest real lob at 187 mm); only the robot shows that a ball resting on the Base no longer opens a track and that real lobs still do.
- do:
  - With the launch up and the Platform Active, place one ball at rest on the robot Base and one on the floor beside it. Start the Level human Throw goal of the Sitting (the IDEA-16 goal counts) and wait 60 seconds before the first lob.
  - Throw 3 lobs from your usual place and height.
- pass: the ball tracker startup line shows `human_throw_min_start_z=150 mm`, no human_throw track appears in the GUI for the resting balls, and all 3 lobs are planned as before.
- record: what the GUI showed for the resting balls and the 3 lob results (the debrief counts the `HUMAN-THROW-REJECTED` lines of the 60 seconds from the log).
- minutes: 5

## Sitting result (2026-12-06 16:43)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-06-robot-2, step 13) [derived: launch.log: startup human_throw_min_start_z=150 mm (line 22); in the 60 s after the goal start (line 21909) 5 HUMAN-THROW-REJECTED (start speed 30 to 138 mm/s), 0 human Catch plans, no Platform move; lobs 685, 687, 688 all planned (688 then refused at SETTLE_SITE).
  - The GUI clause is not in the log: the owner stated at the debrief that no human_throw track appeared for the resting balls, and flipped inconclusive to pass.]

## Progress

- 2026-12-03: Built 2026-12-03: a marker whose first sample is below z 150 mm opens no human_throw track (300 mm would drop 7 of 92 real lobs of 2026-11-02). 32 static markers above any floor remain; widening the exclusion box for them is an owner decision. Waits on its Sitting check.
- 2026-12-06: Passed at the Sitting of 2026-12-06 (sheet 2026-12-06-robot-2): startup human_throw_min_start_z=150 mm, no human_throw track for the resting balls (owner saw none in the GUI), 0 plans and no Platform move in the first 60 s, all later lobs planned
