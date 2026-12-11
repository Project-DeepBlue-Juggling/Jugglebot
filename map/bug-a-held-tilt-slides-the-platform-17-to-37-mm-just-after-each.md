---
id: BUG-207
kind: bug
title: 'A held Tilt slides the Platform 17 to 37 mm just after each human Catch: the Cup rest is pinned to the Landing while the tilted frame trades Cup height for sideways travel'
status: complete
created: '2026-12-10'
updated: '2026-12-11T08:50:23Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: decision
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- map/idea-owner-design-view-orient-each-human-catch-per-throw-so-the.md
- logbook/2026-12-11-offline-fixes-after-the-adaptive-tilt-sitting.md
- logbook/2026-12-11-sitting-debrief.md
- logbook/2026-12-11-axis-rest-is-the-default.md
filed_by: claude
---

## What happens

In every human Catch with a held Tilt (fixed or adaptive) the Platform nearly stops at touch-down, then slides sideways toward the thrower from about 0.15 to 0.45 s after it, with the attitude held. Sitting 2026-12-10: 28 mm at a fixed 8 deg, 37 mm at 9.5 deg (adaptive, with 4 out-and-back reversals up to 31 mm), 17 mm in the adaptive goal from Level, 5 mm Level. Peak speed 200 to 260 mm/s. The owner felt it as a jerk after each Catch in both adaptive goals.

## Cause

The tilted-frame Cup solver (FEAT-74) maps the Cup to the Platform as centroid_xy = cup_xy - sin(tilt) x (cup_z - C), and compile_human_catch pins the Cup's rest to the Landing xy. As the Cup descends from the Catch height to the 685.5 mm settle height, the Platform must slide sin(tilt) times that descent (190 to 225 mm measured). The adaptive goal commands nothing the fixed goal does not.

## Options (owner decision)

1. Rest on the Cup's axis line through the touch-down (segments.hold_axis_site, as the Feed Catch does): no slide, and the Cup rests 20 to 25 mm from the Landing. Touches compile_human_catch, executor._catch_rest_mm and the goal-end level REST; changes a stated contract.
2. A longer tail after touch-down for the tilted human Catch only (0.30 to 0.60 s cuts peak acceleration about 4 times; 0.3 s more before rest).

## Also seen

The Level goal's return REST undoes Banking at 837 deg/s2 median (1108 max), Leg acceleration near 20 rev/s2 against 2 to 5 in the tilted goals. Report: logbook/2026-12-10-sitting-debrief.md.

## Sitting

- setup: level, armed
- why: Fly the axis-line rest (human_catch_axis_rest, default off) against today's rest at the same Tilt, and hear whether the jerk after each Catch is gone.
- do:
  - Turn human Throw detection on: ros2 param set /ball_tracker_node detect_human_throws true
  - Rest at the Landing (today): ros2 param set /skill_node human_catch_tilt_deg 8.0, then ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_catch, num_cycles: 10}" --feedback and lob 10.
  - Axis-line rest: ros2 param set /skill_node human_catch_axis_rest true, then the same 10-lob goal.
  - Axis-line rest with the adaptive held Tilt: ros2 param set /skill_node human_catch_adaptive_tilt true, then the same 10-lob goal.
  - Restore: set human_catch_adaptive_tilt false, human_catch_axis_rest false, human_catch_tilt_deg 0.0 and detect_human_throws false.
- pass: in both axis-rest goals the HC-ATTITUDE line says "axis rest on", no Catch is refused for a reason the first goal did not show, each goal ends Level by itself, and the bag shows the Platform's sideways travel after touch-down under 5 mm on Catches without a HUMAN-CATCH-AXIS-REST-FALLBACK line (about 28 mm in the first goal). The owner's note on the jerk is recorded beside it.
- record: for each goal, whether the Platform jerked after the Catches (none, slight, clear), the result line, and any Catch that looked different from the first goal.
- minutes: 9

## Sitting result (2026-12-11 19:18)

- verdict: pass
- notes (split into bullets):
  - Result: success: true outcome: COMPLETED throws: 11 caught: 7 per_throw: - 'human_catch result: 7 of 11 human Throws caught, 3 missed, 0 not confirmed (cup history blind or the Attempt ended first), 1 refused by the planner (nothing moved);
  - not counted as Feeds' Goal finished with status: SUCCEEDED (venv) jetson:/home/jetson/Desktop/Jugglebot/ (main) $ grep -n "HC-ATTITUDE\|HC-LEVEL-ON-END\|HUMAN-CATCH-ATTITUDE\|AXIS-REST-FALLBACK\|HUMAN-CATCH-REFUSED\|TILT_PIN\|TILT_NOT_HONOURED\|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-11_1.log | tail -16 597:18:43:00.995 skill HC-LEVEL-ON-END: END COMPLETED left the
  - Platform at its Tilt (8.0 deg at (-50, 0) mm) -- a level REST in place, dispatched at 1796974981.068 (no earlier than 1796974980.972), level at 1796974982.793; the goal ends after it 600:18:43:01.132 skill human_catch result: 8 of 10 human Throws caught, 2 missed, 0 not confirmed (cup history blind or the Attempt ended first), 0 refused by the planner (nothing moved);
  - not counted as Feeds 610:18:43:57.403 skill HC-ATTITUDE human_catch goal: Tilt 5.0 deg toward az 36 deg (rx -0.0513, ry +0.0706 rad), held through every CATCH; Banking off (a held Tilt has none; banking_scale 1 not used); axis rest on (a tilted CATCH rests on the Cup axis line through its touch-down, I-LEVEL-6) 648:18:44:06.403 skill human_catch result: 1 of 2 human Throws caught, 0 missed,
  - 1 not confirmed (cup history blind or the Attempt ended first), 0 refused by the planner (nothing moved); not counted as Feeds 926:18:47:51.233 skill HC-ATTITUDE human_catch goal: Tilt 5.0 deg toward az 36 deg (rx -0.0513, ry +0.0706 rad), held through every CATCH; Banking off (a held Tilt has none; banking_scale 1 not used);
  - axis rest on (a tilted CATCH rests on the Cup axis line through its touch-down, I-LEVEL-6) 1055:18:48:42.201 skill HC-LEVEL-ON-END: END COMPLETED left the Platform at its Tilt (5.0 deg at (-50, 0) mm) -- a level REST in place, dispatched at 1796975322.272 (no earlier than 1796975322.170), level at 1796975323.997;
  - the goal ends after it 1058:18:48:42.328 skill human_catch result: 10 of 10 human Throws caught, 0 missed, 0 not confirmed (cup history blind or the Attempt ended first), 0 refused by the planner (nothing moved); not counted as Feeds 1067:18:49:31.612 skill HC-ATTITUDE human_catch goal: Tilt 10.0 deg toward az 36 deg (rx -0.1026, ry +0.1412 rad), held through every CATCH;
  - Banking off (a held Tilt has none; banking_scale 1 not used); axis rest on (a tilted CATCH rests on the Cup axis line through its touch-down, I-LEVEL-6) 1197:18:50:21.746 skill HC-LEVEL-ON-END: END COMPLETED left the Platform at its Tilt (10.0 deg at (-50, 0) mm) -- a level REST in place, dispatched at 1796975421.819 (no earlier than 1796975421.744), level at 1796975423.544;
  - the goal ends after it 1199:18:50:21.924 skill human_catch result: 7 of 10 human Throws caught, 3 missed, 0 not confirmed (cup history blind or the Attempt ended first), 0 refused by the planner (nothing moved); not counted as Feeds 1213:18:51:41.164 skill HC-ATTITUDE human_catch goal: Adaptive held Tilt (IDEA-34, I-LEVEL-5): prior 8.0 deg toward az 36 deg weighted 4 Throws,
  - follows the mean arrival at each RETURN REST by at most 2 deg, deadband 0.5 deg, clamp 12 deg; Banking off while tilted (banking_scale 1 applies only while level); axis rest on (a tilted CATCH rests on the Cup axis line through its touch-down, I-LEVEL-6) 1243:18:51:50.374 skill HUMAN-CATCH-ATTITUDE throws=2 mean_arrival=8.4 deg az 34: 8.0 deg toward az 36 -> 8.4 deg toward az 34 (step 0.51 deg),
  - last Catch residual 1.5 deg 1304:18:52:14.562 skill HUMAN-CATCH-ATTITUDE throws=6 mean_arrival=8.0 deg az 32: 8.4 deg toward az 34 -> 8.0 deg toward az 32 (step 0.51 deg), last Catch residual 1.0 deg 1313:18:52:17.548 skill HUMAN-CATCH-REFUSED SETTLE_SITE (nothing moved) 1369:18:52:38.486 skill HC-LEVEL-ON-END: END COMPLETED left the Platform at its Tilt (8.0 deg at (-50,
  - 0) mm) -- a level REST in place, dispatched at 1796975558.548 (no earlier than 1796975558.471), level at 1796975560.273; the goal ends after it 1372:18:52:38.608 skill human_catch result: 7 of 11 human Throws caught, 3 missed, 0 not confirmed (cup history blind or the Attempt ended first), 1 refused by the planner (nothing moved); not counted as Feeds (sheet 2026-12-11-robot,
  - step 12) [derived: Flipped to pass by the owner at the confirmation (literal reading: fail by one Catch).
  - Bag 2026-12-11_18-36-50, commanded Platform sideways travel 0.15 to 0.8 s after touch-down: step 8 (rest at the Landing) 34 mm median, 46 max; axis rest on: step 9 2.5 mm median (max 5.4, lob 117), step 10b 1.9 (max 2.5), step 11 2.0 (max 2.1), step 12 2.2 (lob 239 at 12.5 mm was an AXIS-REST-FALLBACK lob and does not count). One Catch of 32 is over the 5 mm line, by 0.4 mm.
  - Every other clause holds: "axis rest on" in all four goals, no new refusal reason (one SETTLE_SITE in step 12, as in step 8), each goal ends Level by itself. The aborted first try of step 10 ended on a Leg 0 SPINOUT, a drive fault outside this criterion. Owner on the jerk: step 8 more jerky than Level; steps 9, 10, 11 clean; step 12 none.]

## Progress

- 2026-12-11: Built 2026-12-11 behind human_catch_axis_rest (default off): a tilted human Catch rests on the Cup axis line, slide 20 mm to 0.2 mm in replay, same planned count at fixed 8 deg (edge lobs fall back to the Landing rest). Invariant I-LEVEL-6. Needs a Sitting: switch on against off at the same Tilt.
- 2026-12-11: Passed at the Sitting of 2026-12-11 (owner flipped a literal fail: one Catch of 32 at 5.4 mm): sideways travel after touch-down 34 mm with the rest at the Landing, about 2 mm median with the axis rest at 5, 8, 10 deg and adaptive; no jerk heard. Peak jerk at touch-down itself is unchanged. Owner: the axis rest becomes the default; this closes when that lands.
- 2026-12-11: Closed 2026-12-11: the axis-line rest is the default (human_catch_axis_rest on). Passed at the Sitting of 2026-12-11; the fallback line is now at INFO.
