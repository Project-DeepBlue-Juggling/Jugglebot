---
id: BUG-179
kind: bug
title: 'The Robot frame moved 146 mm and 10.6 deg through two Columns launches: the base may be creeping on the floor'
status: in_progress
created: '2026-12-03'
updated: '2026-12-11T08:19:30Z'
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
- logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-11-sitting-debrief.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-12'
night_skip_note: '2026-12-11: Mocap saw no creep of the Robot frame (one 5.2 mm move came back); the Base note was blank. Watch it again, or close it.'
---

Sitting of 2026-12-02. The launch log's `Robot frame MOVED` lines step the Robot frame's origin from x -91 mm to x -237 mm and its yaw from -37.2 deg to -47.9 deg across the two Columns launches (15 steps in the first, 23 in the second), always the same way, in steps of about 5 mm and 0.3 deg.

The morning launch of the same day has 2 such lines, the human Throw launch none, and the Columns launch of 2026-11-30 has 14. The Tracker follows the frame, so Catches are not affected directly.

Either the robot's base is walking on the floor while it juggles Columns, or the fit of the base markers is drifting. A base that walks 10 deg in half an hour would also change where Ball Butler's Feeds arrive from.

## Sitting

- setup: level, armed, bb-fed
- why: The owner confirmed on 2026-12-03 that the base moves on the floor during hard Columns juggling and is working on a fix. The launch log counts the movement, so the Columns Attempts flown after the fix show whether it holds.
- do:
  - Only once the owner's fix to the base is in place. Fly the Sitting's fed two-ball Columns Attempts for at least 15 minutes.
- pass: no more than 2 `Robot frame MOVED` lines in the launch log over those Attempts (the debrief counts them; 15 and 23 on 2026-12-02), and the frame's yaw at the end within 0.5 deg of its value at the start.
- record: what the fix is, and anything seen at the base's feet during the flights.
- minutes: 2

## Progress

- 2026-12-03: Owner, 2026-12-03: confirmed, the base does move on the floor during hard Columns juggling; the owner is working on a fix. The Sitting section now checks the fix by counting the launch log's Robot frame MOVED lines.
- 2026-12-07: 2026-12-07: the fix to Ball Butler's Base is not in. Lost Feeds rose from 1 (before the owner moved the Base after Attempt 10) to 5 after (Attempts 13, 14, 17, 20, 23); owner saw strut hits on 10, 13, 17, 20. (detail in logbook/2026-12-07-sitting-debrief.md)
- 2026-12-09: the Robot frame origin moved 93.7 mm in x and 17.9 mm in y (yaw 0.22 deg) between launch 1 (18:58) and launch 2 (19:34), fit rms 1.25-1.45 mm both times; mocap reported the frame unsettled 6 times in launch 1 and once in launch 2. Real Base movement or a weak-axis fit is still undecided.
- 2026-12-09: Bag analysis of 2026-12-09: the Base physically crept, not a fit artefact. Raw Base markers moved rigidly by about (-94, -17) mm world between +150 s and +1500 s of launch 1, then stopped; launch 2 starts where launch 1 ended. Static cone and Ball Butler markers held within 1.6 mm.
- 2026-12-09: The creep is about 3.7 mm/min in jolts of 4-5 mm, each a settled=0 report, toward Ball Butler: about (-59, -75) mm in the Robot frame. Next: chock or bolt the Base, then gate on this Item's pass. Do not loosen the frame code. It explains under 5 mm of the human Catch aim bias. Notes: scratchpad bug179/report.md.
- 2026-12-10: Not reproduced in the two later launches of 2026-12-09 (22:35 Ball Butler off; 23:12 Ball Butler on): Robot frame moved at most 3 mm, no jolts, Base not chocked. The 94 mm creep of launch 1 remains unexplained.
- 2026-12-11: 2026-12-11: Mocap shows no creep of the Robot frame over the Sitting (one 5.2 mm move came back). The owner's Base position note at step 2 was left blank.
