---
id: BUG-221
kind: bug
title: A bump install wait blocked the skill tick 2.0 s and ended a Columns Attempt
status: complete
created: '2026-12-12'
updated: '2026-12-14T10:08:18Z'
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
- logbook/2026-12-13-lost-service-reply-blocks-the-tick.md
- logbook/2026-12-14-sitting-debrief.md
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

## Sitting result (2026-12-14 19:45)

- verdict: pass
- notes (split into bullets):
  - $ grep -n "BEAT its registration\|BUMP-DECLINED SERVICE_TIMEOUT\|SERVICE_TIMEOUT" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-14_1.log | tail -20 152:18:22:38.745 skill WARN BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in 0.016 s (schedule bound; the catch keeps its committed plan) 158:18:22:39.907 skill WARN BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in 0.004 s (schedule bound;
  - the catch keeps its committed plan) 211:18:23:24.438 skill WARN BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in 0.000 s (schedule bound; the catch keeps its committed plan) 221:18:23:26.736 skill WARN BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in 0.007 s (schedule bound;
  - the catch keeps its committed plan) 502:18:26:54.368 skill WARN BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in 0.001 s (schedule bound; the catch keeps its committed plan) 554:18:27:36.966 skill WARN BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in 0.010 s (schedule bound;
  - the catch keeps its committed plan) 571:18:27:40.986 skill WARN BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in 0.002 s (schedule bound; the catch keeps its committed plan) (sheet 2026-12-14-robot, step 8) [derived: temp/logs/launch_2026-12-14_1.log: about 181 Columns Throws (170 caught) over 9 fed Attempts, 0 ENDED lines with WINDOW_TOO_SHORT, 0 BEAT its registration lines;
  - 7 BUMP-DECLINED SERVICE_TIMEOUT lines (L152 158 211 221 502 554 571) are 0-16 ms schedule-bound bump drops inside Attempts that kept juggling (one spot-checked reply was a LIMIT_ACC refusal 1.5 ms late), none ended an Attempt. The BEAT branch itself was not exercised.]

## Progress

- 2026-12-13: Recurs, Sitting 2026-12-13 (sheet 2), launch_2026-12-13_3 lines 200-203: the skill tick was silent 2.137 s after throw 40's CATCH check, throw 42 refused SERVICE_TIMEOUT, then WINDOW_TOO_SHORT -1.368 s after 42/42. No stall watchdog or wake-gap line, solves 50-117 ms. The flown branch does not touch that path. Next: log request and reply times per install.
- 2026-12-13: Cause found 2026-12-13: trajectory_node answered the bump in 0.6 ms and the reply was lost on the skill_node client; the tick then waited the full 2.0 s under its lock. Probable mechanism (not proven): a Foxy rclpy race, the reply arrives before the future is registered. Fix on held branch offline/bug221-lost-reply (default gate run 2026-12-13: code green), unflown.
- 2026-12-14: Passed at the Sitting of 2026-12-14: about 181 fed Columns Throws with no WINDOW_TOO_SHORT end. The lost-reply branch itself never fired (0 BEAT its registration lines); the 7 SERVICE_TIMEOUT lines were schedule-bound bump drops that kept juggling. The fix landed on main 2026-12-14.
