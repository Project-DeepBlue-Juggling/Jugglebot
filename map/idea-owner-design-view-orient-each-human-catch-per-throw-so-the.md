---
id: IDEA-34
kind: idea
title: 'Owner design view: orient each human Catch per Throw so the Cup axis is colinear with the ball velocity at the Catch'
status: in_progress
created: '2026-12-06'
updated: '2026-12-10T07:43:18Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: decision
radius: subsystem
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-10-human-catch-adaptive-held-tilt.md
filed_by: claude
night_skip: waiting-trigger
night_skip_on: '2026-12-07'
night_skip_note: 'Feasibility noted 2026-12-07 (effort l): builds on FEAT-74 and BUG-176, which fly first; the Cup-axis residual read is the offline first step.'
---

The owner's design view for how a Catch should be oriented, from the Sitting of 2026-12-06. It is a direction for the Catch planner, not a gate or a fix.

## The view
- Compute the Catch orientation per Throw, so the Cup axis is colinear with the ball's velocity at the Catch, instead of a fixed Tilt angle.
- For three-ball robot and human juggling the Platform should probably still stay tilted between Catches and Throws, but that held attitude should fall out of moving from the Catch pose to the Throw pose, not out of an enforced magic number.
- On today's evidence the owner prefers a 4 deg Tilt to Level.

## The owner's step 18 note, verbatim
> "Overall, it seems pretty clear to me that tilting into the catch is the right approach, but I don't think we should force a certain angle here. I think the orientation for each catch should be calculated on the fly for each throw, so that each catch is perfectly colinear with the ball's velocity at the moment of the catch.

> Then, (for three-ball robot/human juggling) the Platform should probably still remain tilted between the catches and throws, but this 'resting'/'dwell' orientation should come out as a result of moving from the catch pose to the throw pose, NOT as a result of some enforced 'magic number'."

## Context
- Human Catch arrival angles at the Fit were 5.6 to 13.0 deg off vertical, so a fixed 4 or 8 deg Tilt toward azimuth 36 is within a few degrees of the arrival on average; the log has no Cup-axis residual to say how much a per-Throw angle would gain.
- Related: FEAT-74 (the tilted-frame Cup solver), IDEA-16, BUG-176.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`.

## Feasibility (2026-12-07)

- **What it would take.**
  - Take the Catch attitude per Throw from the Fit's velocity at the Catch plane, instead of the held Tilt.
  - Let the CATCH window slew to that attitude, where today a fixed-Tilt CATCH is planned as a held-attitude window (I-LEVEL-3, `fixed_tilt`).
  - Let the rest attitude between Catch and Throw follow from the Catch-to-Throw move, not a set Tilt.
  - This builds on the tilted-frame Cup solver (FEAT-74) and the frame-identity fix (BUG-176), both on the held branch `offline/fixes-2026-12-06-int` and not yet flown. I-LEVEL-3 would need rewording first.
- **Effort.** l: planner and invariant work, then a Sitting.
- **Hardware.** robot.
- **One risk.**
  - The Fit settles late. Re-aims arrived 0.31 to 0.46 s before the Catch against `human_catch_reaim_min_lead_s` 0.49 on 2026-12-06.
  - So a per-Throw attitude must come from an early Fit, or it adds a late attitude slew, and more Leg jerk, to a window that is already short.
- **Offline first step (s).**
  - Read the Cup-axis residual the Context says is missing: the angle between the held Cup axis and the Fit velocity at each 2026-12-06 Catch.
  - That gives the gain to expect before any planner work.

## Sitting

- setup: level, armed
- why: Fly the adaptive held Tilt (one throw/catch attitude per goal, moved only on the return to the wait Site toward the average arrival so far) against a Level Cup and a fixed 8 deg Tilt, and show it converges when the owner throws from a different position.
- do:
  - Turn human Throw detection on: ros2 param set /ball_tracker_node detect_human_throws true
  - Warm-up, not scored: ros2 param set /skill_node human_catch_tilt_deg 0.0, then ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_catch, num_cycles: 5}" --feedback and lob 5 from your usual spot.
  - Block A1 (Level): ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_catch, num_cycles: 12}" --feedback and lob 12 from the same spot.
  - Block B (fixed 8 deg): ros2 param set /skill_node human_catch_tilt_deg 8.0, then the same 12-lob goal.
  - Block A2 (Level): ros2 param set /skill_node human_catch_tilt_deg 0.0, then the same 12-lob goal.
  - Block C1 (adaptive from 8 deg, usual spot): ros2 param set /skill_node human_catch_tilt_deg 8.0 and ros2 param set /skill_node human_catch_adaptive_tilt true, then the same 12-lob goal.
  - Block C2 (adaptive from Level, a different spot): ros2 param set /skill_node human_catch_tilt_deg 0.0, stand somewhere clearly different, then the same 12-lob goal; afterwards ros2 param set /skill_node human_catch_adaptive_tilt false and ros2 param set /ball_tracker_node detect_human_throws false.
- pass: in both adaptive goals no Catch is refused TILT_PIN after a HUMAN-CATCH-ATTITUDE change, every return installs or logs one HUMAN-CATCH-ATTITUDE-ROLLBACK and carries on, each goal ends Level by itself, and in block C2 the LOB lines' cup_res_deg median over the last 5 Throws is below the first 5. A data row beside it: Catches of planned Throws and rim strikes for Level against 8 deg against adaptive.
- record: each block's result line word for word, the lobs thrown, where you stood for C2, any Ball that hit the rim and stayed out, any move that looked abrupt on a return, the start and end clock times of each block.
- minutes: 18

## Sitting result (2026-12-10 18:42)

- verdict: pass
- notes (split into bullets):
  - Result: success: true outcome: COMPLETED throws: 14 caught: 12 per_throw: - 'human_catch result: 12 of 14 human Throws caught, 0 missed, 0 not confirmed (cup history blind or the Attempt ended first), 2 refused by the planner (nothing moved); not counted as Feeds' Goal finished with status: SUCCEEDED (sheet 2026-12-10-robot,
  - step 13) [derived: temp/logs/launch_2026-12-10_1.log: C1 (L916-1071) 12 of 12, C2 (L1082-1253) 12 of 12 flown, 2 refused SETTLE_SITE. 8 attitude changes, largest 2.00 deg, each on a return; no ROLLBACK, no TILT_ refusal; both goals ended Level (L1068, L1250). C2 cup_res_deg median 5.4 first 5, 1.5 last 5. Catch of flown lobs: Level 35/39, tilted 35/36 (Fisher p 0.36).]

## Progress

- 2026-12-07: Unchanged. The learned human Catch landing correction on the held branch offline/fixes-2026-12-06-int (BUG-188) is a first learned element on the Catch side.
- 2026-12-10: Bag read of 2026-12-09 (launch 2): a Level human Catch commands Level (schedule.py passes receive_tilt=(0,0)), so the Cup axis misses the arrival by the full arrival angle, median 7.9 deg (4-10.5, 92 Throws). Held 8 deg left 1.5 deg and was the best goal (14/15). Rim strikes vs residual: p=0.55 Level, too few failures to tell.
- 2026-12-10: Offline 2026-12-10: per-Throw colinear pin built on offline/idea34-colinear-cup (switch human_catch_colinear_cup, default off) but not flyable as built: the sweep plans 1 of 103 lobs (LIMIT_JERK, HAND_LIMIT_C2, LIMIT_ACC) against 93 of 103 for a held 8 deg Tilt (1.7 deg residual). Sitting section: Level against 8 deg in alternating blocks.
- 2026-12-10: Adaptive held Tilt landed on main 2026-12-10 behind human_catch_adaptive_tilt (default off): one attitude per goal from the Tilt prior, moved only on the return toward the mean arrival (2 deg per return, 0.5 deg deadband, 12 deg clamp), rollback on a refused return, no memory across goals (owner). Invariant I-LEVEL-5.
- 2026-12-10: Sweep on the 2026-12-09 lobs: adaptive plans 93 of 103 like the fixed 8 deg and from a Level start reaches 7.7 deg. The per-Throw pin is withdrawn (1 of 103 planned).
- 2026-12-10: Sitting 2026-12-10: the adaptive held Tilt flew and passed (24 of 24 flown lobs caught, 8 attitude changes of at most 2.00 deg, no rollback, both goals ended Level). Benefit unproven: Level 35 of 39, tilted 35 of 36 (p 0.36). The owner felt a jerk after each Catch: a held Tilt slides the Platform 17 to 37 mm after touch-down (new Bug).
