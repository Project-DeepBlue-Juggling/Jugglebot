---
id: IDEA-32
kind: idea
title: 'Level human Catch with banking off: one more lob planned at a quarter less Leg jerk in the sim gate'
status: in_progress
created: '2026-12-01'
updated: '2026-12-09T21:59:43Z'
owners: []
priority: low
effort: s
hardware: robot
owner: decision
radius: local
area: skill-stack
blocked_by: []
links:
- idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand
- logbook/2026-11-30-human-catch-fit-and-pretilt.md
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-10'
night_skip_note: '2026-12-09: Banking off 7 of 21, full Banking 7 of 13 before the hang. Re-fly once Banking visibly moves the Cup.'
---

Side finding of the pre-tilt work, 2026-12-01. In sim/human_catch_gate.py a level Catch with banking off (--pretilt-deg 0.01 --catch-mode fixed) plans 16 of the 17 reachable lobs of 2026-11-30 at a median peak Leg jerk of 75k mm/s^3, against 15 lobs and 99k for today's level Catch, which leaves banking on (receive_tilt (0, 0)).

Not verified on hardware: whether the banking helps the Ball seat. Sim only; the gate has no skid or bounce-out model.

## Feasibility (2026-12-01)

What it would take: a launch argument (or `receive_tilt` default) that turns banking off for the human Catch, then an A/B at the next IDEA-16 Sitting: level with banking against level without, same lobs. The sim side exists (`sim/human_catch_gate.py --pretilt-deg 0.01 --catch-mode fixed`). Effort s for the switch; the evidence needs a Sitting. Hardware: robot. Risk: the gate has no skid or bounce-out model, so whether banking helps the Ball seat is unknown and only the A/B shows it.

## Sitting

- setup: level, armed
- why: owner decision of 2026-12-01: fly Banking full against Banking off on the level human Catch, to learn whether half a degree of Banking helps a Ball seat before any work on Banking's jerk budget. Banking costs about half the Leg jerk limit on every Catch.
- do:
  - Fly right after FEAT-74's level goal (Banking full, the default): that goal is this A/B's first arm, same standing place and lobs.
  - Rehearse, nothing moves: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'human_catch,banking_scale=0.0'}"`; the reply must read success: True.
  - `ros2 param set /skill_node human_catch_banking_scale 0.0`, with `human_catch_tilt_deg` at 0.0.
  - `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_catch, num_cycles: 15}" --feedback`. The launch log's `HC-ATTITUDE` line must read "Level (Tilt 0); Banking off (scale 0)". Lob as in the first arm and count every lob.
  - Restore: `ros2 param set /skill_node human_catch_banking_scale 1.0`.
- pass: both goals end by themselves and both result lines are recorded. A data row: the debrief compares Catches, bounce-outs and peak Leg jerk between the two arms.
- record: both result lines word for word, lobs thrown per goal, any Ball that landed in the Cup and bounced or skidded out, start and end clock times, the bag directory.
- minutes: 10

## Sitting result (2026-12-01 10:23)

- verdict: inconclusive
- notes: (sheet 2026-12-01-robot, step 36) [derived: Not flown: the Sitting stopped after launch 2 (step 16); steps 17 to 42 were not reached, so there is no evidence either way.]

## Sitting result (2026-12-02)

- verdict: data
- notes (split into bullets):
  - First attempt only had one ball caught. I think I wasn't standing in a good position. Second attempt had a ball jam under the hand (that was correctly detected). THird attempt also had a hand jam.
  - (sheet 2026-12-02-robot, step 22) [derived: ~/.ros/log/2026-12-02-22-36-49-593560-jetson-3313562/launch.log: the Banking-off arm was three goals (lines 1785, 2431, 2828); two ended ABORTED_FAULT on Hand jams (2493, 3028), so they did not end by themselves. Banking full 5 of 15 Throws caught (5 of 11 flown Catches); Banking off 3 of 21 (3 of 10 flown).
  - One LIMIT_JERK re-aim refusal (234910) in the full goal, none in the off goals.]

## Sitting result (2026-12-06 16:43)

- verdict: data
- notes (split into bullets):
  - The results speak for themselves: this was generally less successful than Step 13, though many 'missed' or 'not confirmed' catch attempts were extremely close, with the ball just bouncing off the Cup or Platform.
  - (sheet 2026-12-06-robot-2, step 14) [derived: launch.log: Banking-off goal (line 23642) done 4/15 (4 caught, 2 missed, 3 not confirmed, 6 refused at SETTLE_SITE) against the full-Banking level goal (line 21909) done 8/15 (8, 4, 3 refused); both ended by themselves; the start at 23565 was a false start (detection off, cancelled after 2.6 s). Bounce-outs and Leg jerk not read from the bag.]

## Sitting result (2026-12-07 12:05)

- verdict: inconclusive
- notes: (sheet 2026-12-07-robot, step 15) [derived: step 15 not flown: the Sitting stopped at step 14 on core CAN bus Faults]

## Sitting result (2026-12-09 20:30)

- verdict: data
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 15) [derived: ~/.ros/log/2026-12-09-19-34-38-456411-jetson-932546/launch.log line 478 HC-ATTITUDE 'Level (Tilt 0); Banking off (scale 0)', goal 479-1412 ended by itself COMPLETED, line 1413: '7 of 21 human Throws caught, 7 missed, 1 not confirmed, 6 refused by the planner'.
  - Full-Banking arm = step 14 goal, ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log line 22988: '7 of 13 caught, 4 missed, 2 not confirmed, 0 refused', which did NOT end by itself (skill_node hung, result printed at shutdown after Ctrl-C), so the criterion's first clause (both goals end by themselves) is not met by the first arm.
  - Banking off: 6 SETTLE_SITE refusals (0 in the full arm), 7 caught of 15 flown Catches against 7 of 13. Bounce-outs and peak Leg jerk not read from the bag.]

## Sitting result (2026-12-09)

- verdict: data
- notes (split into bullets):
  - Result: success: true outcome: COMPLETED throws: 21 caught: 9 per_throw: - 'human_catch result: 9 of 21 human Throws caught, 4 missed, 2 not confirmed (cup history blind or the Attempt ended first), 6 refused by the planner (nothing moved); not counted as Feeds' Goal finished with status: SUCCEEDED (sheet 2026-12-09-robot-2, step 9) [derived: launch.log :1451 Banking 1.0 7 of 17 (2 refused),
  - :2541 Banking 0.0 9 of 21 (6 refused SETTLE_SITE); both ended by themselves. Cup-sensor corrected: 7/15 vs 11/15 planned (Fisher p=0.26). Median aim error 54 vs 32.5 mm. Rim strikes 8 vs 3. Peak Leg jerk not read.]

## Progress

- 2026-12-01: Cause found: Banking may spend half the Leg jerk limit, and lob 541 is refused at 264k of 200k mm/s^3 when Banking's peak lands on the move's own. Built, sim only: a Banking scale and a default-off ladder (1.0, 0.5, 0.0); the ladder plans 16 of 17. Not on the wire (BANKING_SCALE_NOT_ON_WIRE).
- 2026-12-01: A retry does not fit live: the rungs must share the first plan's 150 ms solve budget and live solves take 40 to 130 ms. Owner decision open: a fixed scale chosen up front (one solve) or the rungs inside one solver request. Logbook 2026-12-01-human-catch-banking-ladder.
- 2026-12-01: Owner, 2026-12-01: fly a fixed Banking scale as an A/B (full against off); a per-move jerk budget waits for its result. Built: node parameter human_catch_banking_scale (default 1.0) on the wire. The ladder stays sim only.
- 2026-12-02: Not flown at the Sitting of 2026-12-01 (flown 2026-12-02): the Sitting stopped after launch 2, before the Human Catch steps. Verdict unresolved; stays for the next sheet.
- 2026-12-03: Data from the Sitting of 2026-12-02: Banking full 5 of 11 flown Catches, Banking off 3 of 10. Two of the three Banking-off goals ended on Hand jams, so the arms are not comparable yet.
- 2026-12-03: Bag analysis 2026-12-03: the Platform's tilt changed by less than 1 deg in both arms on 2026-12-02, so the Banking-full and Banking-off goals compared two flat Cups. The comparison has to be flown again once Banking is seen to move the Platform.
- 2026-12-06: Data at the Sitting of 2026-12-06: Banking off caught 4 of 15 against 8 of 15 with Banking, confounded by 6 SETTLE_SITE refusals against 3 (lob placement); bounce-outs and Leg jerk not read
- 2026-12-07: Not flown at the Sitting of 2026-12-07 (stopped at step 14 of 28 on the core CAN bus fault, BUG-193); verdict inconclusive.
- 2026-12-09: Data at the Sitting of 2026-12-09: Banking off 7 of 21 caught (6 refused SETTLE_SITE, ended by itself); full Banking 7 of 13 when skill_node hung (BUG-201), so the first arm did not end by itself. Bounce-outs and peak Leg jerk not read.
- 2026-12-10: Data, Sitting of 2026-12-09 (sheet 2, step 9): Banking 0 caught 11/15 planned against Banking 1.0 7/15 by the Cup sensor (p=0.26); 6 against 2 SETTLE_SITE refusals; rim strikes 3 against 8; median aim error 32.5 against 54 mm. Peak Leg jerk not read. Goal 1 was the launch's first goal.
