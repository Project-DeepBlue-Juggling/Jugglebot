---
id: BUG-201
kind: bug
title: skill_node deadlocks on its own lock when the Robot frame goes unsettled between human Catch lobs
status: complete
created: '2026-12-09'
updated: '2026-12-09T23:42:24Z'
owners: []
priority: high
effort: s
hardware: robot
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- bug-a-waiting-human-catch-goal-survives-a-fault-and-is-live-when
- logbook/2026-12-09-sitting-debrief.md
- logbook/2026-12-09-human-catch-reload-lock-deadlock.md
- logbook/2026-12-10-hop-branch-lands.md
filed_by: claude
---

Sitting 2026-12-09, steps 14 and 18: during a human_catch goal skill_node stopped catching and stopped answering ros2 param get/set and the action cancel, twice. Launch 1 hung at 19:28:55 (HOLDING after a Catch), launch 2 at 19:41:23 (RETURNING after the REST retired). Mocap reported robot_frame_settled=0 0.08 s and 0.57 s after each hang's last skill_node line (the operator saw the Base measured to have moved).

Cause, confirmed and reproduced offline on the flown code 173666aa: BUG-197's fix (7ddf372a, held branch offline/fixes-2026-12-07-hop, not on main) builds the machine snapshot inside _hc_service's _reload_lock. _hc_machine_end calls _observations, whose robot_frame_settled term calls _attempt_running when the frame is unsettled, and _attempt_running takes _reload_lock.

threading.Lock is not reentrant, so the tick thread blocks forever holding _tick_lock and _reload_lock. The next ticks park the rest of the 5-thread executor pool, and nothing else in the node runs.

Physically benign both times: a rest-terminal Segment was already installed, and the orchestrator's Deactivate still worked. But the action cancel and BUG-197's own Fault watch were dead for the length of each hang.

Fix on offline/fixes-2026-12-07-hop: the snapshot is taken before the lock and passed in. Three regression tests (WAITING, HOLDING, RETURNING with an unsettled frame) fail on the old code and pass on the fix. Until the fix is on the flown branch, do not fly human_catch on anything carrying 7ddf372a.

## Sitting

- setup: level, armed
- why: Check that skill_node keeps answering through a human Catch goal when mocap reports the Robot frame unsettled between lobs, on the branch that carries the BUG-201 fix.
- do:
  - Fly the human Catch goals of the next Sitting on offline/fixes-2026-12-07-hop at a54bd386 or later (both packages built), 15 lobs each.
  - During one goal, after a Catch, run ros2 param get /skill_node plant_id in a second terminal (Terminal 2 holds the goal).
- pass: Every human Catch goal ends by itself with its human_catch result line before the launch is stopped, and ros2 param get answers during the goal; any robot_frame_settled=0 report inside a goal is followed by more skill_node lines within 1 s.
- record: The result line of each goal, the param get reply, and the times of any robot_frame_settled=0 report from the bag.
- minutes: 5
- branch: offline/fixes-2026-12-07-hop

## Sitting result (2026-12-09)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-09-robot-2, step 17) [derived: All 7 goals ended by themselves (result lines :1451 :2541 :2858 :3729 :4636 :5684 :6736, 0 ENDED); /mocap/status robot_frame_settled=0 in 13 samples inside goals 6 and 7 (the deadlock trigger occurred) with skill_node lines after each, one 1.69 s gap (event-only logging); the mid-goal ros2 param get answer was not recorded.
  - Owner flipped inconclusive -> pass (2026-12-10): the trigger fired 13 times inside goals and nothing hung.]

## Progress

- 2026-12-09: Fixed on offline/fixes-2026-12-07-hop at a54bd386 (snapshot before the lock, three regression tests; gate 2026-12-09 ./run_tests.sh PASS, 13067 + 9 passed). Unflown: the next human Catch goal on that branch is its check.
- 2026-12-10: Passed at the Sitting of 2026-12-09 (sheet 2, step 17), owner flip: robot_frame_settled=0 fired 13 times inside goals 6-7 and all 7 goals ended by themselves. Lands with the hop branch, still held.
- 2026-12-10: Landed on main 2026-12-10 with offline/hc-land-2026-12-10 (the Hop branch plus BUG-205 and the owner's human Catch defaults), after its Sitting pass; --full gate PASS.
