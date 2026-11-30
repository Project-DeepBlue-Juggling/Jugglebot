---
id: BUG-167
kind: bug
title: Throws that never flew are counted Caught after a LANE_REFUSED end
status: complete
created: '2026-11-30'
updated: '2026-11-30T12:44:25Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-11-30-sitting-debrief.md
- idea-jp-11-rotating-columns-the-pair-turns-a-few-degrees-every
- logbook/2026-11-30-phantom-throws-after-lane-refused.md
filed_by: claude
---

Sitting of 2026-11-30, launch 2 (~/.ros/log/2026-11-30-19-47-17-083322-jetson-3915016/launch.log). Two columns_rotating Attempts ended LANE_REFUSED with the end line reading 9/9 and 21/21 caught. In the second, Throws 19, 20 and 21 are logged CAUGHT with 'no landing estimate was ever observed' (lines 15644, 15651, 15656); one was announced to the Tracker 325 ms after the firmware STOP and 107 ms after the Guard latch.

In the first, Throws 8 and 9 likewise (lines 14896, 14901). So the end line, the Result and any record row overstate the run by at least 2 and 3 Catches.

Fix direction: count a Throw Caught only when it was released before the end or has Catch evidence, and stop announcing Throws to the Tracker once the STOP is known. Check docs/records.md and the Learner's Memory for rows written from such Throws.

## Progress

- 2026-11-30: Fixed 2026-11-30: a Throw never released before an ended Attempt, with no Fit, gets no report, no Memory row and no record count, and nothing is announced to the Tracker once a lane refusal or Guard latch is fresh. Today's Memory holds no phantom rows (a row needs a fitted landing).
