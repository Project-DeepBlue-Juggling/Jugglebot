---
id: BUG-221
kind: bug
title: A bump install wait blocked the skill tick 2.0 s and ended a Columns Attempt
status: in_progress
created: '2026-12-12'
updated: '2026-12-13T04:58:04Z'
owners: []
priority: medium
effort: s
hardware: robot
owner: none
radius: subsystem
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

Sitting 2026-12-12 Attempt 1 (launch log lines 1497-1498): trajectory_node refused a bump in 8 ms but skill_node never saw the reply, waited the full 2.0 s (_SERVICE_WAIT_S) under the tick lock, then dispatched the next CATCH 1.2 s after its Landing: WINDOW_TOO_SHORT, -1.426 s, after 4/4 caught. Lost reply against a starved helper executor is unproven. First step: log request and reply times per install.

## Sitting

- setup: level, armed
- why: a fast answer from the trajectory node can be lost before the skill node is listening for it; the tick then waited 2.0 s and ended a clean Columns Attempt (twice). The fix keeps such an answer and, if one is still lost, drops the bump and keeps juggling.
- do:
  - Fly fed Columns on a branch that holds `offline/bug221-lost-reply` (any Columns Attempts on the sheet are the flight).
  - After them: `grep -n "BEAT its registration\|BUMP-DECLINED SERVICE_TIMEOUT\|SERVICE_TIMEOUT" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -20`
- pass: over at least 150 Columns Throws no Attempt ends `WINDOW_TOO_SHORT` after a `SERVICE_TIMEOUT`; a `BEAT its registration` line, if any, is followed by normal juggling.
- record: the lines the grep prints (a `BEAT its registration` line proves the mechanism), and each Attempt's caught of thrown and end code.
- minutes: 5
- branch: offline/bug221-lost-reply

## Progress

- 2026-12-13: Recurs, Sitting 2026-12-13 (sheet 2), launch_2026-12-13_3 lines 200-203: the skill tick was silent 2.137 s after throw 40's CATCH check, throw 42 refused SERVICE_TIMEOUT, then WINDOW_TOO_SHORT -1.368 s after 42/42. No stall watchdog or wake-gap line, solves 50-117 ms. The flown branch does not touch that path. Next: log request and reply times per install.
- 2026-12-13: Cause found 2026-12-13: trajectory_node answered the bump in 0.6 ms and the reply was lost on the skill_node client; the tick then waited the full 2.0 s under its lock. Probable mechanism (not proven): a Foxy rclpy race, the reply arrives before the future is registered. Fix on held branch offline/bug221-lost-reply (default gate run 2026-12-13: code green), unflown.
