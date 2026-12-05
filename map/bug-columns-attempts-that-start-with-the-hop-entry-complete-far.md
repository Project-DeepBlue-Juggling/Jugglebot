---
id: BUG-178
kind: bug
title: Columns Attempts with a Holding start complete far less often than those with an Empty start
status: in_progress
created: '2026-12-03'
updated: '2026-12-03T01:40:11Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-03-offline-after-the-sitting-of-2026-12-02.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-06'
night_skip_note: On the 2026-12-06-robot Sitting sheet; Empty against Holding starts after a failure is measured only in flight.
---

Sitting of 2026-12-02, 50 two-ball Columns Attempts at Sep. 125, Apex 0.95, Dwell 0.27: Attempts with an Empty start completed 16 of 31; Attempts with a Holding start (Ball 1 already held, thrown cross-Site as Ball Butler feeds Ball 2; the launch log says `hop entry`) completed 3 of 19.

9 of the 11 MISSED_CATCH ends at skill 6 or lower had a Holding start. The cause is not diagnosed: candidates are the cross-Site first Throw itself, the timing of the Feed against it, and a ball left badly seated by the previous Attempt.

## Progress

- 2026-12-03: Diagnosed offline 2026-12-03: partly selection (every Holding start follows a failed Attempt; against Empty starts after a failure it is 3 of 19 against 5 of 11). New on 2026-12-02: the held ball is lost at one of its first Catches, 5 of 19 against 1 of 31. The schedule is identical from skill 0; the Holding start alone skips the pre-level move and the seated-ball settle check.

## Sitting

- setup: level, armed, bb-fed
- why: Offline the two leading causes cannot be separated: a run of failures that feeds itself, or a held ball that is badly seated when a Holding start begins. Alternating what is done after a failed Attempt separates them and shows what emptying the Cup is worth.
- do:
  - Fly the Sitting's fed two-ball Columns Attempts (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21); the FEAT-72 Attempts count.
  - After each Attempt that ends early with a ball left in the Cup, alternate: the first time take the ball out so the next Attempt is an Empty start, the next time leave it in so the next is a Holding start, and so on. Do not reseat a ball that is left in.
  - Aim for at least 8 Attempts of each kind after a failure.
- pass: a data row. The debrief compares completed Attempts and ends at skill 6 or earlier between Empty starts and Holding starts that followed a failure.
- record: for each failed Attempt, whether the ball was taken out or left in, and how the left ball sat in the Cup if it looked wrong.
- minutes: 5
