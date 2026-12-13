---
id: FEAT-84
kind: feature
title: Two Balls between the owner and the robot in joined mode, own-Throw window off
status: complete
created: '2026-12-13'
updated: '2026-12-13T22:20:22Z'
owners: []
priority: high
effort: s
hardware: robot
owner: none
radius: subsystem
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-13-sitting-debrief.md
- map/idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand.md
- logbook/2026-12-13-sitting-debrief-4.md
filed_by: claude
---

First step from one Ball toward the three-ball cascade (goal number 1, owner 2026-12-13). In joined mode the robot is ready about 0.5 s after its release. With the own-Throw time window off (the identity rule alone tells the robot's Ball from the owner's), the owner can lob a second Ball while the robot's Throw is in the air.

The earliest lob the robot can take touches down about 1.2 s after its release. Planning the next Catch into the tail (plan phase P8) is what a full cascade needs after this.

## Sitting

- setup: level, armed
- why: first flight with two Balls in the air: it shows whether the identity rule, the Tracker and the Partner point hold up when the robot's Throw and your lob overlap. Unproven anywhere; the sim has one Ball.
- do:
  - Only after BUG-214's check shows every own Ball declined by `rule identity` and no `OWN-THROW-BACKSTOP`. Joined mode on. `ros2 param set /skill_node human_exchange_own_throw_window false`
  - One Ball first, 10 planned Throws (`num_cycles: 10`): lob again as soon as you have caught the return.
  - Two Balls, 10 planned Throws: lob Ball 1; when the robot's Throw is at its peak, lob Ball 2; catch the return; carry on. A lob the robot declines just lands: let it fall, hands away from the Cup.
  - `grep -n "HUMAN-CATCH-DECLINED\|HUMAN-CATCH-PLANNED\|HUMAN-EXCHANGE-JOINED-RESULT\|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -80`
  - `ros2 param set /skill_node human_exchange_own_throw_window true`
- pass: no `HUMAN-CATCH-PLANNED` on the robot's own Ball in either goal, no Fault, and in the two-Ball goal at least 3 lobs caught and thrown back that were released while the robot's Throw was in the air.
- record: both result lines word for word, the lines the grep prints, how many exchanges in a row with two Balls, and what limited you (pace, a declined lob, where the returns arrived).
- minutes: 15
- branch: offline/joined-exchange

## Sitting result (2026-12-13 13:41)

- verdict: inconclusive
- notes: (sheet 2026-12-13-robot-2, step 14) [derived: step 14 skipped by the owner; joined mode never flew (0 JOINED-RESULT), no goal ran with the own-Throw window off]

## Sitting result (2026-12-13)

- verdict: pass
- notes (split into bullets):
  - Generally worked quite well! Result from Goal A: Result: success: true outcome: COMPLETED throws: 11 caught: 9 per_throw: - 'human_catch result: 9 of 11 human Throws caught, 1 missed, 0 not confirmed (cup history blind or the Attempt ended first), 1 refused by the planner (nothing moved); not counted as Feeds; 9 thrown back (miss at the Partner point p50 45 / max 69 mm over 5 seen flights),
  - 1 of them clamped to the reach limit, 0 not thrown; own Balls declined: identity 2; joined: 8 Segments flown, 7 caught and thrown, 1 empty strokes (missed), 0 not confirmed; 2 fallbacks to the stand-still Throw back (EXCHANGE_JOINED_PLAN 2)' Goal finished with status: SUCCEEDED grep in the middle had a huge output.
  - I was kinda doing Goal B stuff in Goal A, but I ran B again anyway, just to be thorough.
  - Result was: Result: success: true outcome: COMPLETED throws: 11 caught: 9 per_throw: - 'human_catch result: 9 of 11 human Throws caught, 1 missed, 0 not confirmed (cup history blind or the Attempt ended first), 1 refused by the planner (nothing moved); not counted as Feeds; 9 thrown back (miss at the Partner point p50 49 / max 58 mm over 6 seen flights), 1 of them clamped to the reach limit,
  - 0 not thrown; own Balls declined: identity 2; joined: 8 Segments flown, 7 caught and thrown, 1 empty strokes (missed), 0 not confirmed; 2 fallbacks to the stand-still Throw back (EXCHANGE_JOINED_PLAN 2)' Goal finished with status: SUCCEEDED Got a pretty decent run of 4-5 throws from Jugglebot (so total 8-10 throws) (sheet 2026-12-13-robot-3,
  - step 13) [derived: launch log 754-1102 (goals 4 and 5): 0 HUMAN-CATCH-PLANNED on 37 own flight ids, 0 OWN-THROW-BACKSTOP, no Fault; bag /human_throws flight_start: 6 lobs (goal 4) and 4 (goal 5) thrown 0.69-0.81 s after the previous release (flight 0.831 s), all caught and thrown back]

## Progress

- 2026-12-13: Not flown at the Sitting of 2026-12-13 (sheet 2), verdict unresolved: joined mode never moved (FEAT-82), so step 14 was skipped.
- 2026-12-14: Passed at the Sitting of 2026-12-13 (third robot Sitting, sheet 2026-12-13-robot-3); landed on main 358a5708
