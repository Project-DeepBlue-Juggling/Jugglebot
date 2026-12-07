---
id: BUG-192
kind: bug
title: The trapped-marker WARN test reads wall-clock staleness, so a loaded nightly logs 1 WARN where 3 are asserted
status: complete
created: '2026-12-07'
updated: '2026-12-07T15:49:39Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: tracking
blocked_by: []
links:
- logbook/2026-12-08-trapped-warn-test-wall-clock.md
filed_by: claude
---

The 2026-12-07 nightly went RED on `tests/ros/test_ball_tracker_trapped_warn.py::test_warns_and_throttles_to_one_hertz`. It logged 1 under-the-Hand WARN, at 320 ms, where 3 are asserted.

## Reproduction
- On a quieter box the same night it passes, 6 of 6 in the file, both on `main` (81d8c012) and on the held branch `offline/fixes-2026-12-06-int`.
- Command: `night_shift_nonet.sh python -m pytest -q -p no:cacheprovider tests/ros/test_ball_tracker_trapped_warn.py`.

## Hypothesis
- The detector's pose and Hand staleness checks read `time.monotonic()` (`ball_tracker_node.py`, near lines 531 to 553; `trapped_ball.HAND_STALE_S`, with `POSE_STALE_S` equal to it).
- The test sets the pose and the Hand once, then drives 750 Mocap frames whose stamps advance 2.5 s.
- If that loop takes longer than the stale limit in wall-clock time under the nightly's four-worker load, the pose and Hand go stale, and the detector idles after its first WARN.

## Wanted
- Confirm by timing the drive loop under load, or with a patched `time.monotonic`.
- Then make the test independent of wall clock: patch the clock, or refresh the pose and Hand inside `_drive`.
