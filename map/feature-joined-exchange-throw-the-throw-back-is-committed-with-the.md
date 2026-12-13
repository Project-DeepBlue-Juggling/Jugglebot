---
id: FEAT-82
kind: feature
title: 'Joined exchange Throw: the Throw back is committed with the Catch, so Catch to release is the Dwell'
status: in_progress
created: '2026-12-12'
updated: '2026-12-13T02:42:07Z'
owners: []
priority: high
effort: l
hardware: robot
owner: none
radius: subsystem
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
parent: human-partner-juggling
filed_by: claude
---

Owner 2026-12-12: the 1.92 s from Catch to Throw back is too long. Design A (agreed): each lob's Level Catch carries the Throw to the Partner point as one Segment; Catch to release equals the Dwell (0.70 s first, then 0.55 and 0.45). A missed Catch strokes empty; a refused joined plan falls back to the stand-still Throw back. Built on held branch offline/joined-exchange, switch human_exchange_joined, default off.

## Sitting

- setup: level, armed
- why: first flight of the joined exchange Throw (plan P6): the Level Catch carries the Throw back in one Segment, so the Ball leaves 0.70 s after the Catch instead of 1.9 s. Rebuilt 2026-12-13 for the continuous release after the refused rehearsal; all 9 cells plan offline. Unproven: the Ball staying seated through the tilt and a carry of up to 90 mm, the release, the empty stroke, the fallback.
- do:
  - The Throw is aimed at most 550 mm toward your stand, so it arrives up to 160 mm short of where you released: hold your hand a little nearer the robot. (I-EXCH-3 accepted by the owner 2026-12-13.)
  - Check out the held branch and build both packages (the install service changed): `cd ~/Desktop/Jugglebot && git fetch && git checkout offline/joined-exchange && cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`. Then `git -C ~/Desktop/Jugglebot status -sb | head -1` must name `offline/joined-exchange` (on 2026-12-13 the checkout was missed and launch 1 flew main).
  - Launch as on 2026-12-12 (`ros2 launch jugglebot jugglebot_launch.py stall_watchdog_timeout_s:=0.03 2>&1 | tee -ia ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log`). Wait for homing, then hold LEVELLING in the GUI, Cup empty. Check the GUI shows the Hand ball sensor answering.
  - Rehearse, nothing moves: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'human_exchange,joined=1,dwell_s=0.70'}"`. The reply must read success: True. Write down how many of the 9 cells read `OK joined`, the release Tilt and the smallest margin (expected: 9 cells, about 8.6 deg, margin above 0.3). Any refused cell: stop the joined steps and keep the reply.
  - `ros2 param set /skill_node human_exchange_joined true` (Dwell 0.70 s and tail 0.40 s are the defaults), then `ros2 param set /ball_tracker_node detect_human_throws true`. Activate as usual, Hand between -0.12 and 0.02 rev.
  - First goal, 5 planned Throws, you do NOT catch the returns: `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_exchange, num_cycles: 5}" --feedback`. Hands away from the Cup the moment you release: the Platform tilts and throws within 0.7 s of the Catch. Watch whether the Ball stays in the Cup through the tilt.
  - Lob again no sooner than 1.5 s after each release (the robot is ready about 0.5 s after it, and the own-Throw window declines a lob first seen before 1.36 s).
  - Second goal, same with `num_cycles: 15`: catch the returns where you released. Count your lobs and the Balls you caught.
  - `grep -n "HUMAN-EXCHANGE-JOINED\|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -60`
  - `ros2 param set /skill_node human_exchange_joined false` and `ros2 param set /ball_tracker_node detect_human_throws false`.
- pass: in the 15-Throw goal at least 5 lobs end `HUMAN-EXCHANGE-JOINED-RESULT ... CAUGHT and thrown` and you catch those returns; every `HUMAN-EXCHANGE-JOINED-REFUSED` lob falls back with no Fault; an empty stroke raises no Fault; no `HUMAN-CATCH-PLANNED` on the robot's own Ball.
- record: the result line of each goal word for word, the lines the grep prints, whether the Ball moved in the Cup during the tilt, where each return arrived against your hand, how the faster Throw felt to catch, and the clock times.
- minutes: 30
- branch: offline/joined-exchange

## Sitting result (2026-12-13 01:53)

- verdict: inconclusive
- notes: (sheet 2026-12-13-robot, step 13) [derived: Not flown: step skipped. temp/logs/launch_2026-12-13_2.log: the joined rehearsal was refused by the planner at the wait Site and 6 of 8 offsets; 0 HUMAN-EXCHANGE-JOINED lines.]

## Sitting result (2026-12-13 13:41)

- verdict: fail
- notes (split into bullets):
  - Same result as Step 11: 13:25:03.749 skill HUMAN-CATCH-REFUSED INFEASIBLE (nothing moved) (sheet 2026-12-13-robot-2, step 12) [derived: launch_2026-12-13_3.log lines 1158 and 1212: joined mode attempted in two goals, 0 HUMAN-EXCHANGE-JOINED-RESULT, 9 JOINED-REFUSED (7 + 2; install refused HAND_LIMIT_ACC 5, LIMIT_ACC 2, CATCH_CLOSING_SPEED 2) and the fallback Catch also refused, nothing moved,
  - no Fault; step 12 stopped by the operator at 2 lobs (13:25:09.793)]

## Progress

- 2026-12-12: 2026-12-12: built on offline/joined-exchange (stage 2 of the design), switch default off. Sim gate: 40 of 40 Catches, Catch to release within 0.018 s of the Dwell, own Ball never planned; but only 19 of 50 lobs went joined and release to ready is 2.27 s (BUG-222). Unflown.
- 2026-12-13: Not flown 2026-12-13: the joined rehearsal was refused on the robot. Cause: the robot plans the continuous Hand release, every offline check planned stepped. Continuous: 0 of 39 real lobs plan joined; stepped 20 of 39. Owner: keep continuous and make it work; release near the Catch position, aimed to arrive at the target.
- 2026-12-13: 2026-12-13: rebuilt for the continuous release on offline/joined-exchange (release clipped to 60 mm, aim capped 550 mm, lever jerk credit I-EXCH-3 PROPOSED). Replay 26 of 27 caught lobs plan; sim gate 50 of 50 planned, 40 of 40 Catches. Full gate result in the branch logbook.
- 2026-12-13: Failed at the Sitting of 2026-12-13 (sheet 2): 9 of 9 joined lobs refused, nothing moved. Cause: the check solved at about 0.61 s lead, the install solved again 0.1 s later at 0.47-0.51 s, past the Catch-from-rest limit (Hand acc 4606-4811 vs 4500, Leg acc up to 6070 vs 5200). Fix in work: install the plain Catch first, splice the joined Segment on as an upgrade.
