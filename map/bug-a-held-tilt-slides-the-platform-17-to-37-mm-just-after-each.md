---
id: BUG-207
kind: bug
title: 'A held Tilt slides the Platform 17 to 37 mm just after each human Catch: the Cup rest is pinned to the Landing while the tilted frame trades Cup height for sideways travel'
status: in_progress
created: '2026-12-10'
updated: '2026-12-10T13:19:42Z'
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
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-11'
night_skip_note: Axis-line rest is on main behind human_catch_axis_rest (default off); its Sitting section flies it on against off at 8 deg.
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

## Progress

- 2026-12-11: Built 2026-12-11 behind human_catch_axis_rest (default off): a tilted human Catch rests on the Cup axis line, slide 20 mm to 0.2 mm in replay, same planned count at fixed 8 deg (edge lobs fall back to the Landing rest). Invariant I-LEVEL-6. Needs a Sitting: switch on against off at the same Tilt.
