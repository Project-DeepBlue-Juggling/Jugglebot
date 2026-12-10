---
id: BUG-207
kind: bug
title: 'A held Tilt slides the Platform 17 to 37 mm just after each human Catch: the Cup rest is pinned to the Landing while the tilted frame trades Cup height for sideways travel'
status: inbox
created: '2026-12-10'
updated: '2026-12-10T07:43:58Z'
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
- why: Show whether the felt jerk scales with the Tilt (the slide) or belongs to the adaptive switch, before choosing a fix.
- do:
  - Turn human Throw detection on: ros2 param set /ball_tracker_node detect_human_throws true
  - Fixed 5 deg: ros2 param set /skill_node human_catch_tilt_deg 5.0, then ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_catch, num_cycles: 8}" --feedback and lob 8.
  - Fixed 9.5 deg: ros2 param set /skill_node human_catch_tilt_deg 9.5, then the same 8-lob goal.
  - Adaptive that cannot move: ros2 param set /skill_node human_catch_adaptive_tilt true and ros2 param set /skill_node human_catch_adaptive_deadband_deg 90.0, then the same 8-lob goal; afterwards set human_catch_adaptive_deadband_deg 0.5, human_catch_adaptive_tilt false, human_catch_tilt_deg 0.0 and detect_human_throws false.
- pass: data only. The debrief reads the slide after touch-down per goal from the bag (expected near 17 mm at 5 deg and 33 mm at 9.5 deg, the same in the last two goals) beside the owner's note on which goals felt jerky.
- record: for each goal, whether the Platform jerked after the Catches and how strongly (none, slight, clear), and the result line.
- minutes: 8
