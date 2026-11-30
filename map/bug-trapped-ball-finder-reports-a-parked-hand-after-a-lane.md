---
id: BUG-171
kind: bug
title: trapped_ball_finder reports a parked Hand after a LANE_REFUSED recovery as a Hand stall
status: inbox
created: '2026-11-30'
updated: '2026-11-30T11:07:16Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: tests-tooling
blocked_by: []
links:
- logbook/2026-11-30-sitting-debrief.md
- bug-hand-stalls-at-the-70-a-clamp-mid-dive-probably-on-a-ball
filed_by: claude
---

Sitting of 2026-11-30, bag 2026-11-30_19-47-17. tools/trapped_ball_finder.py section (b) lists two Hand stalls, 20:15:50 to 20:16:26 (pos -0.01, cmd 9.51 rev, 2.2 A) and 20:17:00 to 20:18:12 (cmd 1.62 rev, 2.7 A). Neither is a stall: after each LANE_REFUSED the recovery parks the Hand outside the stream, and /hand_telemetry keeps the last streamed pos_cmd until the next Attempt. The |cmd-pos| > 1.0 rev test then fires at about 2 A.

Fix direction: require current with the position error, or skip windows that follow a 'hand park' line; or have the bridge echo the park target into pos_cmd.
