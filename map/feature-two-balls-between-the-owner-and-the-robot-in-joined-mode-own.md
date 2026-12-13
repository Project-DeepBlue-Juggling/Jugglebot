---
id: FEAT-84
kind: feature
title: Two Balls between the owner and the robot in joined mode, own-Throw window off
status: inbox
created: '2026-12-13'
updated: '2026-12-13T02:42:11Z'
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

## Progress

- 2026-12-13: Not flown at the Sitting of 2026-12-13 (sheet 2), verdict unresolved: joined mode never moved (FEAT-82), so step 14 was skipped.
