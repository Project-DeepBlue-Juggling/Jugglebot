---
id: FEAT-82
kind: feature
title: 'Joined exchange Throw: the Throw back is committed with the Catch, so Catch to release is the Dwell'
status: complete
created: '2026-12-12'
updated: '2026-12-13T22:20:18Z'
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
- logbook/2026-12-13-sitting-debrief-4.md
parent: human-partner-juggling
filed_by: claude
---

Owner 2026-12-12: the 1.92 s from Catch to Throw back is too long. Design A (agreed): each lob's Level Catch carries the Throw to the Partner point as one Segment; Catch to release equals the Dwell (0.70 s first, then 0.55 and 0.45). A missed Catch strokes empty; a refused joined plan falls back to the stand-still Throw back. Built on held branch offline/joined-exchange, switch human_exchange_joined, default off.

## Sitting

- setup: level, armed
- why: the joined Throw flew nowhere on 2026-12-13 (9 of 9 lobs refused at the install). It now installs each lob's plain Catch first and splices the joined Segment (Catch plus Throw back) on as an upgrade, by one solve with a margin check; a refused upgrade leaves the plain Catch running. Unproven on hardware: the upgrade ask, the Ball staying seated through the tilt, the release, the empty stroke.
- do:
  - Joined mode: the plain Catch is installed as in stand-still mode, then the upgrade is asked about 0.445 s before touch-down, only 12-15 ms above the 0.43 s floor, so some lobs decline (code `UPGRADE-LEAD`) and get the stand-still Throw back. That is not a fault. The joined Throw is aimed at most 550 mm toward your stand: hold your hand a little nearer the robot.
  - Check out the held branch and build both packages (the install service gained `require_margin`): `cd ~/Desktop/Jugglebot && git fetch && git checkout offline/joined-exchange && git merge --ff-only origin/offline/joined-exchange && cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`. `git log --oneline -1` must start `f614e138`; `grep -c require_margin` on the installed `InstallSegment.srv` must print 1 or more.
  - Launch as on 2026-12-12 (`ros2 launch jugglebot jugglebot_launch.py stall_watchdog_timeout_s:=0.03 2>&1 | tee -ia ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log`). Wait for homing, then hold LEVELLING in the GUI, Cup empty. Check the GUI shows the Hand ball sensor answering.
  - Rehearse, nothing moves: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'human_exchange,joined=1,dwell_s=0.70'}"`. Write down how many of the 9 cells read `plain Catch OK at planner lead 0.570 s; upgrade OK at lead 0.445 s` (expected: 9 of 9, margins 0.34 to 0.53, continuous release). A cell that reads `upgrade REFUSED`: keep the reply.
  - `ros2 param set /skill_node human_exchange_joined true` (Dwell 0.70 s and tail 0.40 s are the defaults), then `ros2 param set /ball_tracker_node detect_human_throws true`. Activate as usual, Hand between -0.12 and 0.02 rev.
  - First goal, 5 planned Throws, you do NOT catch the returns: `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_exchange, num_cycles: 5}" --feedback`. Hands away from the Cup the moment you release. Watch whether the Ball stays in the Cup through the tilt.
  - Lob again no sooner than 1.5 s after each release (the own-Throw window declines a lob first seen before 1.36 s).
  - Second goal, same with `num_cycles: 15`: catch the returns a little nearer the robot than where you released. Count your lobs and the Balls you caught.
  - `grep -n "HUMAN-EXCHANGE-JOINED\|UPGRADE-LEAD\|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -80`. Per lob: upgraded (`HUMAN-EXCHANGE-JOINED-PLANNED`), declined or refused (`HUMAN-EXCHANGE-JOINED-REFUSED`, with its code), or error.
  - `ros2 param set /skill_node human_exchange_joined false` and `ros2 param set /ball_tracker_node detect_human_throws false`.
- pass: in the 15-Throw goal at least 5 lobs end `HUMAN-EXCHANGE-JOINED-RESULT ... CAUGHT and thrown` and you catch those returns; every refused or declined upgrade falls back to the stand-still Throw back with no Fault and the Ball is still caught and returned; an empty stroke raises no Fault; no `HUMAN-CATCH-PLANNED` on the robot's own Ball.
- record: the result line of each goal word for word, per lob whether it upgraded, declined `UPGRADE-LEAD` or was refused (the grep lines), whether the Ball moved in the Cup during the tilt, where each return arrived against your hand, how the faster Throw felt to catch, and the clock times.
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

## Sitting result (2026-12-13)

- verdict: pass
- notes (split into bullets):
  - Generally quite good! There were a few quite slow dwells, though. Not sure why.
  - Result: success: true outcome: COMPLETED throws: 16 caught: 11 per_throw: - 'human_catch result: 11 of 16 human Throws caught, 4 missed, 0 not confirmed (cup history blind or the Attempt ended first), 1 refused by the planner (nothing moved); not counted as Feeds; 11 thrown back (miss at the Partner point p50 45 / max 66 mm over 11 seen flights), 1 of them clamped to the reach limit, 0 not thrown;
  - own Balls declined: identity 4; joined: 10 Segments flown, 7 caught and thrown, 3 empty strokes (missed), 0 not confirmed; 5 fallbacks to the stand-still Throw back (EXCHANGE_JOINED_PLAN 5)' Goal finished with status: SUCCEEDED (sheet 2026-12-13-robot-3, step 12) [derived: Owner flipped fail to pass 2026-12-14: launch log 380-726, 7 joined lobs CAUGHT and thrown (5 needed), 0 Faults,
  - 0 own-Ball PLANNED, returns caught by the owner; the one uncaught fallback (lob 132) was a plain Catch miss on an edge lob, not a fault of the fallback path]

## Progress

- 2026-12-12: 2026-12-12: built on offline/joined-exchange (stage 2 of the design), switch default off. Sim gate: 40 of 40 Catches, Catch to release within 0.018 s of the Dwell, own Ball never planned; but only 19 of 50 lobs went joined and release to ready is 2.27 s (BUG-222). Unflown.
- 2026-12-13: Not flown 2026-12-13: the joined rehearsal was refused on the robot. Cause: the robot plans the continuous Hand release, every offline check planned stepped. Continuous: 0 of 39 real lobs plan joined; stepped 20 of 39. Owner: keep continuous and make it work; release near the Catch position, aimed to arrive at the target.
- 2026-12-13: 2026-12-13: rebuilt for the continuous release on offline/joined-exchange (release clipped to 60 mm, aim capped 550 mm, lever jerk credit I-EXCH-3 PROPOSED). Replay 26 of 27 caught lobs plan; sim gate 50 of 50 planned, 40 of 40 Catches. Full gate result in the branch logbook.
- 2026-12-13: Failed at the Sitting of 2026-12-13 (sheet 2): 9 of 9 joined lobs refused, nothing moved. Cause: the check solved at about 0.61 s lead, the install solved again 0.1 s later at 0.47-0.51 s, past the Catch-from-rest limit (Hand acc 4606-4811 vs 4500, Leg acc up to 6070 vs 5200). Fix in work: install the plain Catch first, splice the joined Segment on as an upgrade.
- 2026-12-14: Passed at the Sitting of 2026-12-13 (third robot Sitting, sheet 2026-12-13-robot-3); landed on main 358a5708
