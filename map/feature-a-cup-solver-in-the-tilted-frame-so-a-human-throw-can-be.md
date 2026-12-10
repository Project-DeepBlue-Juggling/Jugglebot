---
id: FEAT-74
kind: feature
title: A Cup solver in the tilted frame, so a human Throw can be Caught with the Platform tilted toward the thrower
status: complete
created: '2026-12-01'
updated: '2026-12-09T23:42:04Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: decision
radius: subsystem
area: skill-stack
blocked_by: []
links:
- idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand
- logbook/2026-11-30-human-catch-fit-and-pretilt.md
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-10-hop-branch-lands.md
filed_by: claude
---

From IDEA-16 (owner, Sitting of 2026-11-30: 'when the Platform starts tilting to receive the balls, this will be really good').

The constant-attitude Catch built 2026-12-01 (planner field fixed_tilt, sim only) holds the tilt from the wait pose through touch-down, but the Cup solver plans its lateral motion without knowing the Hand's stroke, so the Legs must cancel sin(tilt) times the stroke.

Over the 17 reachable lobs of 2026-11-30 at the live limits (sim/human_catch_gate.py --catch-mode fixed), only 2 deg keeps every lob the level Catch plans: Cup-axis residual 9.3 deg against 11.2 level, peak Leg jerk 171k against 143k mm/s^3. At 4 deg it plans 12 of 16, at 8 deg 8.

What is asked: a Cup QP posed in the tilted frame (cup = Platform + stroke x axis, Platform lateral free), so the tilt costs no Leg jerk. Estimated at one design unit and one build unit.

Before any tilt is wired to the node, six goal exits must level the Platform before Stow (normal end, cancel, HC_RETURN_UNSCHEDULABLE, a refused lob ending the Attempt, a lane or Guard fault, node shutdown); the last two cannot be levelled by software, so Stow and Homing must refuse or level first.

## Sitting

- setup: level, armed
- why: plan tilted-frame-cup-solver.md step P7, the first human Catches with the Platform held at a Tilt toward the thrower: a level goal, then 4 deg, then 8 deg, in one Sitting, so the Catch counts can be compared. Every tilted goal must end Level (I-PLAN-19).
- do:
  - Before the launch, rebuild: `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`, then start every node from one fresh launch (the install message changed; a node left running from before the build refuses with TILT_NOT_HONOURED or times out).
  - Launch, home and Level the Platform. Cup empty.
  - Rehearse, nothing moves: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'human_catch,tilt_deg=4.0,tilt_az_deg=36.0'}"`, then the same with `tilt_deg=8.0`; each reply must read success: True.
  - `ros2 param set /ball_tracker_node detect_human_throws true`, then Activate.
  - Level goal: `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_catch, num_cycles: 15}" --feedback`. Stand where you stood on 2026-11-30 and lob one Ball at a time, Apex about 1.8 m or more; take each caught Ball out by hand. Count every lob.
  - `ros2 param set /skill_node human_catch_tilt_deg 4.0`. Send the same goal with `num_cycles: 2`: the Platform leans toward you at the wait Site. After the first Catch press Ctrl-C on the goal: the Platform must level before the end line prints.
  - Send the 15-lob goal again at 4 deg. The launch log's `HC-ATTITUDE` line must name Tilt 4.0 deg toward az 36.
  - If the 4 deg goal ended Level with no refusal you did not expect: `ros2 param set /skill_node human_catch_tilt_deg 8.0` and send the 15-lob goal once more.
  - Restore: `ros2 param set /skill_node human_catch_tilt_deg 0.0` and `ros2 param set /ball_tracker_node detect_human_throws false`. If the Platform moves in a way you do not expect at any point, press the E-stop button.
- pass: every tilted goal ends with the Platform Level (Mocap Platform tilt under 0.5 deg within 2 s of the end line, and the level REST's install in the log), no TILT_NOT_HONOURED line, and the 4 deg goal's Catches are at least the level goal's.
- record: every result line word for word, lobs thrown per goal, the Tilt per goal, where you stood, start and end clock times, the bag directory, and anything you saw when the Platform levelled.
- minutes: 30

## Sitting result (2026-12-01 10:23)

- verdict: inconclusive
- notes: (sheet 2026-12-01-robot, step 39) [derived: Not flown: the Sitting stopped after launch 2 (step 16); steps 17 to 42 were not reached, so there is no evidence either way.]

## Sitting result (2026-12-02)

- verdict: fail
- notes (split into bullets):
  - Leg0 had a current limit violation and had to be re-calibrated with the ODrive GUI. After recovering, catching human throws didn't work; no attempt was actually made to catch a ball.
  - (sheet 2026-12-02-robot, step 25) [derived: ~/.ros/log/2026-12-02-22-36-49-593560-jetson-3313562/launch.log line 5191: the 4 deg goal ended ABORTED_FAULT with the Platform left at its Tilt (Leg 0 CURRENT_LIMIT_VIOLATION, line 5176); 2 of 4 caught there, below the level goal 5. TILT_NOT_HONOURED count 0. REFUSED_TILT_PIN refused 7 of 10, 6 of 6 and 9 of 15 Throws in three tilted goals.]

## Sitting result (2026-12-06 16:43)

- verdict: fail
- notes (split into bullets):
  - (sheet 2026-12-06-robot-2, step 18) [derived: launch.log: 4 deg goals caught 1/2, 4/15, 2/15 against the level goal's 8/15 (line 22940); a level REST was dispatched after every tilted goal (HC-LEVEL-ON-END lines 24916, 25713, 26640, 27506, 27862), 0 TILT_NOT_HONOURED; Mocap tilt after the end not read from the bag.
  - The shortfall is TILT_PIN refusals (BUG-176), not the tilted Cup solver: of 20 tilted lobs actually flown, 12 were caught.]

## Sitting result (2026-12-07 12:05)

- verdict: inconclusive
- notes: (sheet 2026-12-07-robot, step 19) [derived: step 19 not flown: the Sitting stopped at step 14 on core CAN bus Faults]

## Sitting result (2026-12-09 20:30)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 19) [derived: step 19 skipped, not flown.
  - Earlier flown 4 deg goals partly decide: step 17 (goal at ~/.ros/log/2026-12-09-19-34-38-456411-jetson-932546/launch.log 1702, 1/2 caught) ended COMPLETED and HC-LEVEL-ON-END line 1815 dispatched a level REST in place (level at 1796805530.081, 1.7 s after the end), Mocap tilt not read; step 18 (goal 1985, 4 deg, 15 lobs: 7 of 20 caught, 3 missed, 3 not confirmed,
  - 7 refused SETTLE_SITE) never ended by itself (hang, Ctrl-C, deactivate line 3748 'platform stowed') and has no HC-LEVEL-ON-END line, so 'every tilted goal ends Level' is not shown; TILT_NOT_HONOURED count 0 in both launches. Catch comparison: level goal 7 of 13 (launch 1) against 4 deg 7 of 20 (7 refused); the 8 deg goal not flown.]

## Sitting result (2026-12-09)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-09-robot-2, step 13) [derived: HC-LEVEL-ON-END launch.log :2852, :3723, :4630 with level REST installs :2856, :3727, :4634; TILT_NOT_HONOURED 0. Mocap Platform tilt min within 2 s of the end line 0.54 / 0.61 / 0.63 deg, but a Level Platform reads 0.4-0.6 deg in the same bag (the 0.5 deg threshold is at the Mocap floor). 4 deg goal 9 of 17 (corrected 12/15) vs level goal 1 7 of 17.
  - Owner flipped inconclusive -> pass (2026-12-10): the 0.5 deg limit is below the Mocap reading of a Level Platform (0.4-0.6 deg).]

## Progress

- 2026-12-01: Design landed: plans/active/tilted-frame-cup-solver.md. P1 built (sim only): at 4 and 8 deg the tilted frame plans 13 of 17 lobs at a median Leg jerk of 66k and 63k mm/s^3 (level 15 at 99k). It loses the two long lobs 469 and 532 on Leg acceleration when leaning toward the thrower.
- 2026-12-01: P5 probe (tools/probes/stow_from_tilt.py): Stow from a Tilt of up to 12 deg keeps the Tilt within 0.4 deg at the wait Site, peak rate 35 deg/s against 11 Level. Kinematic only: no Leg loads. Owner decisions D1 to D7 are open in the plan; nothing tilted is on the wire.
- 2026-12-01: P2 landed: a Platform-channel acceleration box for a held-Tilt Catch. Leaning toward the thrower now plans 16 of 17 lobs at 2, 4, 8 and 12 deg (level 15), median Leg jerk 71k and 70k mm/s^3 at 4 and 8 deg. The box works in a narrow band (6.5 m/s^2 refuses lob 469 at 8 deg, 7.0 passes).
- 2026-12-01: P3 and P4 landed: the Tilt in the policy and the nomination (default 0), and I-PLAN-19, a tilted Attempt ends Level through SkillNode._hc_close. The node declares no Tilt parameter and the wire still refuses a tilted Catch. Left: P6 (wire) and P7 (first Rung), both waiting on the owner's decisions in the plan.
- 2026-12-01: P6 landed: human_catch_tilt_deg (default 0) and human_catch_tilt_az_deg (36) reach the wire; the closing level REST is the nominated one (margins 0.97, 0.94, 0.91 at 4, 8, 12 deg); a dropped Tilt is refused TILT_NOT_HONOURED. Owner, 2026-12-01: first Rung 4 deg then 8; Stow from a Tilt is allowed. Left: P7, the Sitting.
- 2026-12-02: Not flown at the Sitting of 2026-12-01 (flown 2026-12-02): the Sitting stopped after launch 2, before the Human Catch steps. Verdict unresolved; stays for the next sheet.
- 2026-12-03: Failed at the Sitting of 2026-12-02: the 4 deg goal ended on the Leg 0 fault with the Platform at its Tilt (2 of 4 caught), and REFUSED_TILT_PIN refused 7 of 10, 6 of 6 and 9 of 15 Throws in three tilted goals (BUG-176). No TILT_NOT_HONOURED.
- 2026-12-06: Failed at the Sitting of 2026-12-06: 4 deg goals caught 1 of 2, 4 of 15, 2 of 15 against 8 of 15 level; the Cup solver is not at fault, 29 of 53 tilted lobs were refused TILT_PIN (BUG-176); the tilted Catches flown were the cleanest yet, 12 caught of 20
- 2026-12-07: Its 2026-12-06 failure was the TILT_PIN refusals of BUG-176, fixed on the held branch offline/fixes-2026-12-06-int; fly this with BUG-176 after the Sitting build.
- 2026-12-07: Not flown at the Sitting of 2026-12-07 (stopped at step 14 of 28 on the core CAN bus fault, BUG-193); verdict inconclusive. The held branch is unflown for this.
- 2026-12-09: Flown at the Sitting of 2026-12-09, verdict unresolved: the 8 deg goal (step 19) was skipped after the second skill_node hang. At 4 deg: 0 TILT_NOT_HONOURED; the two-lob goal ended Level through HC-LEVEL-ON-END; the 15-lob goal (7 of 20, 7 refused) hung before its end.
- 2026-12-10: Passed at the Sitting of 2026-12-09 (sheet 2, step 13), owner flip: every tilted goal ended Level by the log; Mocap 0.54-0.63 deg is the Level floor of this bag (0.4-0.6). 4 deg 12/15 and 8 deg 14/15 by the Cup sensor against Level 7/15. Lands with the hop branch, still held.
- 2026-12-10: Landed on main 2026-12-10 with offline/hc-land-2026-12-10 (the Hop branch plus BUG-205 and the owner's human Catch defaults), after its Sitting pass; --full gate PASS.
