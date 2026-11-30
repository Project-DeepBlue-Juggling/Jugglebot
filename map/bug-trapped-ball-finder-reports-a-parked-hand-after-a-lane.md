---
id: BUG-171
kind: bug
title: trapped_ball_finder reports a parked Hand after a LANE_REFUSED recovery as a Hand stall
status: complete
created: '2026-11-30'
updated: '2026-11-30T13:10:14Z'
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
- logbook/2026-11-30-trapped-ball-finder-stale-command.md
filed_by: claude
---

Sitting of 2026-11-30, bag 2026-11-30_19-47-17. tools/trapped_ball_finder.py section (b) lists two Hand stalls, 20:15:50 to 20:16:26 (pos -0.01, cmd 9.51 rev, 2.2 A) and 20:17:00 to 20:18:12 (cmd 1.62 rev, 2.7 A). Neither is a stall: after each LANE_REFUSED the recovery parks the Hand outside the stream, and /hand_telemetry keeps the last streamed pos_cmd until the next Attempt. The |cmd-pos| > 1.0 rev test then fires at about 2 A.

Fix direction: require current with the position error, or skip windows that follow a 'hand park' line; or have the bridge echo the park target into pos_cmd.

## Progress

- 2026-12-01: Fixed 2026-11-30: a position-error window under 5 A whose pos_cmd never changes is listed in a new section (c), held with a stale command, not as a stall. Re-run on bag 2026-11-30_19-47-17: both real stalls (71.5 A, 68.3 A) still found. The 2026-11-20 12:53:17 window (2.7 A) was not re-checked.
