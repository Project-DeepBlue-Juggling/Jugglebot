---
id: BUG-178
kind: bug
title: Columns Attempts with a Holding start complete far less often than those with an Empty start
status: in_progress
created: '2026-12-03'
updated: '2026-12-14T09:40:21Z'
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
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-11-sitting-debrief.md
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-15'
night_skip_note: Results through 2026-12-14 still do not separate Holding from Empty starts. The Sitting section asks for 8 Attempts of each.
---

Sitting of 2026-12-02, 50 two-ball Columns Attempts at Sep. 125, Apex 0.95, Dwell 0.27: Attempts with an Empty start completed 16 of 31; Attempts with a Holding start (Ball 1 already held, thrown cross-Site as Ball Butler feeds Ball 2; the launch log says `hop entry`) completed 3 of 19.

9 of the 11 MISSED_CATCH ends at skill 6 or lower had a Holding start. The cause is not diagnosed: candidates are the cross-Site first Throw itself, the timing of the Feed against it, and a ball left badly seated by the previous Attempt.

## Sitting result (2026-12-06 13:40)

- verdict: data
- notes: (sheet 2026-12-06-robot, step 13) [derived: launch.log start lines: 15 Empty starts (1 end at skill 6 or earlier, 312 of 329 caught), 1 Holding start (ended at Throw 10, no release, 7 of 8 caught); the alternation was not flown, so no comparison]

## Sitting result (2026-12-06 16:43)

- verdict: data
- notes: (sheet 2026-12-06-robot-2, step 7) [derived: launch.log 2026-12-06-15-26-33: start lines match the owner's OUT/IN list 20 of 20 (8 Empty, 12 Holding); of Attempts after a failure, ends at skill 6 or earlier Empty 5 of 7, Holding 4 of 12; mean Catches Empty 11.1, Holding 25.4; none completed 150 Throws. The Item's direction (Holding worse) is not supported at this n.]

## Sitting result (2026-12-07 12:05)

- verdict: data
- notes: (sheet 2026-12-07-robot, step 8) [derived: launch 1 start lines 1229..12484: after a failure, Empty starts 7 (1 completed, 4 ended at skill 6 or earlier, mean 7.0 Catches); Holding starts 8 (2 completed, 4 early, mean 9.6). Fewer than 8 of each kind, as the sheet expected]

## Sitting result (2026-12-09 20:30)

- verdict: data
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 8) [derived: ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log lines 848-16866 (26 fed Columns Attempts). Start kinds from the start lines: Empty 13, Holding 13. Completed (20/20, 'columns done') 18 = Empty 6 + Holding 12; ENDED 8 = Empty 7 + Holding 1.
  - Attempts that followed a failed Attempt (operator OUT/IN tally, 8 failures: Attempts 1,3,7,11,14,16,19,25): Empty starts 2 (Attempts 8 and 17, both completed 20/20, none ended at skill 6 or earlier); Holding starts 6 (Attempts 2,4,12,15,20,26, all completed 20/20, none early).
  - Only 8 post-failure starts against the Sitting's target of at least 8 of each kind; most Empty starts here followed a clean Attempt. The two early ends (skill 6 or earlier) were Attempt 1 (line 1060, skill 3 CATCH of Ball 2, Empty, first Attempt) and Attempt 25 (line 16212, END LIMIT_ACC at skill 2 CATCH, Holding, followed a clean Attempt): neither followed a failure.
  - Operator tally matches the log start kinds 26 of 26 (OUT=Empty start, IN=Holding start).]

## Sitting result (2026-12-13)

- verdict: data
- notes (split into bullets):
  - Started with no ball in hand. Ended with a messy throw after 17 throws. Otherwise clean.
  - Outcomes of the other lines below: (venv) jetson:/home/jetson/Desktop/Jugglebot/ (offline/joined-exchange) $ grep -c HAND_LIMIT_C2 ~/Desktop/Jugglebot/temp/logs/launch_2026-12-13_4.log [23:28:04] 0 (venv) jetson:/home/jetson/Desktop/Jugglebot/ (offline/joined-exchange) $ grep -nE "emitter (hand )?step|LANE_REFUSED|firmware scheduler
  - STOP|MAX_DEVIATION|SPINOUT_DETECTED|NO_ADMISSIBLE_COMMAND|LIMIT_|REJECTED|core bus" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-13_4.log 145:23:29:06.326 skill throw 19/21 CAUGHT apex 0.949 m landed -32, -25 mm release +2 ms arrival -4 ms seat +0.16 s (vs crossing) contact +14 ms settle 150 ms re-aimed 1x, then refused (LIMIT_ACC) (sheet 2026-12-13-robot-3,
  - step 7) [derived: launch_2026-12-13_4.log 95-146: Empty start (ENDED line), ENDED MISSED_CATCH 17/18 at skill 17 (23:29:06.413), HAND_LIMIT_C2 0, no LANE_REFUSED/STOP/MAX_DEVIATION/SPINOUT/jam in the Attempt; first Attempt of the launch, not after a failure]

## Sitting result (2026-12-14 19:45)

- verdict: data
- notes: (sheet 2026-12-14-robot, step 8) [derived: temp/logs/launch_2026-12-14_1.log L81-683: 9 fed Attempts, 8 Empty starts (4 completed) and 1 Holding start (completed, after the ABORTED_NO_RELEASE of L389); after a failure Empty 2 (1 completed) and Holding 1 (completed); no end at skill 6 or earlier; HAND_LIMIT_C2 count 0. n far below 8 of each kind.]

## Progress

- 2026-12-03: Diagnosed offline 2026-12-03: partly selection (every Holding start follows a failed Attempt; against Empty starts after a failure it is 3 of 19 against 5 of 11). New on 2026-12-02: the held ball is lost at one of its first Catches, 5 of 19 against 1 of 31. The schedule is identical from skill 0; the Holding start alone skips the pre-level move and the seated-ball settle check.
- 2026-12-06: Flown at the Sitting of 2026-12-06, data: 15 Empty starts (1 ended at skill 6 or earlier, 312 of 329 caught) and 1 Holding start (ended at Throw 10, no release, 7 of 8 caught). The alternation was not flown, so the comparison stays open.
- 2026-12-06: Data at the Sitting of 2026-12-06: direction not supported. Of Attempts after a failure, Empty starts ended early (skill 6 or earlier) 5 of 7 against Holding starts 4 of 12; the dominant early killer is the hop's first Throw offset, not the start kind (BUG filed for the hop)
- 2026-12-07: Data from 2026-12-07 (25 fed Attempts): after a failure Empty 7 (1 completed, 4 early, mean 7.0 Catches), Holding 8 (2 completed, 4 early, mean 9.6). Every early end was a Hop collision or a lost Feed. Direction not supported again. (detail in logbook/2026-12-07-sitting-debrief.md)
- 2026-12-09: Data at the Sitting of 2026-12-09 (26 fed Attempts, alternating): after a failure, Empty starts 2/2 completed and Holding starts 6/6 completed, no early end; both early ends (Attempts 1 and 25) followed a clean Attempt or none. Fewer than the 8 of each kind wanted.
- 2026-12-11: 2026-12-11: Holding starts completed 1 of 3 Columns Attempts (the 100 of 100 was a Holding start), the one Empty start ended at 40. No support either way.
- 2026-12-12: Sitting 2026-12-12: Empty starts 2, both ended early (a 2 s tick stall at Throw 5 with 4/4 caught; the Hop Ball lost at its first Catch, 27 mm off and 18 ms late). Holding starts 2: one 20/20, one deliberate Hand jam. Neither Empty-start end was caused by the start itself. (An earlier note here said all four were Holding starts; that was a misreading, withdrawn.)
- 2026-12-13: Sitting 2026-12-13 (sheet 2): two Holding starts. One ended at the 3rd Throw (Ball 1 had a Fit, landed 75 mm from its scheduled Landing, Cup EMPTY, 4/5); one ran 102 Throws. Early Throws of all 3 Attempts land +x 40-55 mm. The Empty start ended on BUG-221. No support either way yet.
- 2026-12-14: Flown 2026-12-13 (third Sitting): Columns 17 of 18, ended MISSED_CATCH at the Catch of Ball 2, first Attempt of the launch, HAND_LIMIT_C2 count 0 (launch_2026-12-13_4.log lines 95-146)
- 2026-12-14: Sitting 2026-12-14, data: 9 fed Attempts, 8 Empty starts (4 completed) and 1 Holding start (completed). No end at skill 6 or earlier, HAND_LIMIT_C2 count 0. Still far below 8 of each kind.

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
