---
title: "Plumb line on real data: Tracker start-up crash fixed, the built bracket is not the CAD bracket (finder refused), a hand reading of the bag disagrees with the config vector, and a GUI Plumb Line layer"
type: bugfix
date: 2026-11-29
status: in-progress
phase: "FEAT-27 kinematic calibration acceptance"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/ball_tracker_node.py
  - ros_ws/src/jugglebot/jugglebot/plumb_line_monitor.py
  - ros_ws/src/jugglebot/jugglebot/mocap_node.py
  - ros_ws/src/jugglebot/jugglebot/mocap_status.py
  - ros_ws/gui/js/plumb-line-model.js
  - ros_ws/gui/js/plumb-line.js
  - ros_ws/gui/js/main.js
  - tests/ros/conftest.py
  - tests/ros/test_mocap_node.py
  - tests/ros/test_mocap_node_plumb_line.py
  - tests/ros/test_gui_plumb_line.py
  - tests/ros/js/plumb_line_harness.js
subsystem: [tracking, ros, gui]
tags: [kinematics, testing]
---

## Summary

The owner recorded 107 s with the plumb line hanging still (launch and bag `2026-11-29_23-35-21`), the first real data
for `logbook/2026-11-29-plumb-line-gravity-vector.md`. Three things came out of it:

1. **`ball_tracker_node` died at start-up** on the merged code. Fixed here.
2. **The finder never saw the line** (`Plumb line not seen yet (NO_BRACKET)`), live and in the offline tool. The line was
   in view the whole time; the built bracket's marker triangle differs from the CAD template by more than the finder's
   1.5 mm side tolerance. Not fixed here: it needs the owner to say which marker is off.
3. **A hand reading of the same bag puts the lean at about +1.4 to +3.2 mrad in x and +2.0 to +2.6 mrad in y**, against
   the config vector's +4.4 and +8.5. FEAT-27's pass criterion (each axis within 1.5 mrad) is not met in y under any
   reading of the bracket.

Also added: the GUI's 3D scene gets a Plumb Line layer (View menu), on the owner's request.

## Diagnosis

### 1. Tracker crash

`AttributeError: 'BallTrackerNode' object has no attribute '_plumb_last'`, raised inside
`declare_parameter('plumb_line_gravity', True)`. rclpy (Foxy) runs the registered on-set-parameters callback inside
`declare_parameter`; the callback calls `_on_plumb_toggle`, which reads `_plumb_last`, and that attribute was assigned
two lines after the declare. The test mock's `declare_parameter` did not run callbacks, so 182 scoped tests and the full
gate were green on code that cannot start.

The class of failure is "a parameter callback that reads state set up after a declare". Fix at both ends: the state is
now assigned before the declare, and `tests/ros/conftest.py`'s `MockNode.declare_parameter` now runs every registered
callback as rclpy does (and raises on a refusal). With the new mock and the old node,
`tests/ros/test_ball_tracker_plumb_gravity.py` fails at node construction, which is the regression test.

### 2. The bracket as built

The four markers are in every frame of the bag (3,206 sampled frames, none missed), unlabelled, residuals 0.23 to
0.37 mm (the scene's other markers: median 0.42 mm), each marker's position scatter under 0.12 mm per axis.

| side | CAD template (mm) | measured mean (mm) | sd (mm) | difference (mm) |
| --- | --- | --- | --- | --- |
| M1 to M2 | 48.946 | 49.062 | 0.054 | +0.12 |
| M1 to M3 | 84.491 | 82.373 | 0.144 | -2.12 |
| M2 to M3 | 90.812 | 89.879 | 0.046 | -0.93 |

Both sides that end at M3 are short, and M1 to M2 is right, so M3 sits about 2.6 mm from its CAD position, in the
bracket plane, toward the M1 to M2 edge (solving the measured triangle puts it at local (11.3, 81.6) against the CAD's
(13.2, 83.5)). `SIDE_TOL_MM` is 1.5, so no triangle matches and the finder reports `NO_BRACKET`. The finder is right to
refuse: M3 is the marker nearest the string hole (34 mm), and where it really is decides where the suspension point is.

The offline tool on the same bag gives the same answer (REFUSED, `NO_VALID_FRAMES` and `VALID_FRACTION_LOW` in all 48
windows). Nothing was adopted and no state file was written.

### 3. What the line says, read by hand

Tip marker mean (-727.57, 217.15, 700.29) mm, sd 0.34 mm in x and y, drift 0.09 mm over the recording: the line was
still. The suspension point depends on how the bracket mismatch is resolved:

| bracket fit | line length (mm) | lean x (mrad) | lean y (mrad) | gravity_world_xy (mm/s^2) |
| --- | --- | --- | --- | --- |
| CAD template, three markers weighted equally | 1587.8 | +2.58 | +2.64 | (25.3, 25.9) |
| CAD template, M1 and M2 trusted (M3 is the one off) | 1588.2 | +1.44 | +1.99 | (14.1, 19.5) |
| CAD template, M3 trusted | 1587.2 | +3.21 | +2.53 | (31.4, 24.8) |
| config vector, for comparison | | +4.38 | +8.46 | (43.0, 83.0) |

Probe: `/tmp` scratch scripts over `/mocap_data` of the bag (every tenth frame), rigid fit by Kabsch.

## Discussion

**The reading in y does not depend on the bracket question.** The three fits span 1.8 mrad in x and 0.65 mrad in y; the
gap to the config vector in y is about 6 mrad, which is 9.5 mm at the tip of a 1.59 m line. No reading of the bracket
closes that. In x the gap is 1.2 to 2.9 mrad, so x may or may not pass once the bracket is settled.

**What could make the plumb line and the config vector disagree**, none of it tested here:

- The config vector came from 1,139 free flights (`logbook/2026-11-27-gravity-vector-default-on.md`). Anything that
  accelerates a ball horizontally in a consistent direction reads as gravity lean in a flight Fit: drag on Throws that
  mostly travel one way is the obvious candidate, and it would not move a plumb line.
- The Mocap frame may have been recalibrated since those flights; that tilts the frame and moves both numbers.
- The suspension model may be wrong by more than the bracket mismatch suggests (the string leaving the hole somewhere
  other than its modelled bottom exit). It would need about 10 mm, against a 1.5 mm hole.

**Had the finder matched, nothing would have been applied.** Every reading above is 6 mrad or more from the config
vector, outside the 1.0 mrad adopt band, so the launch would have reported PENDING and waited for the accept call.

**Not done: loosening `SIDE_TOL_MM` or re-templating from the bag.** Either makes the finder match today, and either
bakes in a suspension point whose error (up to 1.8 mrad in x) is the size of the thing being measured. The template
should follow the owner's answer on which marker is off, or a corrected CAD.

**Why the GUI arrow exaggerates.** The real lean is a few mrad, under a pixel at any useful zoom. The arrows multiply
the lean by 25 (4.4 mrad draws as 6.3 degrees) and say so in the label; the string, when the line is seen, is drawn where
it really is, next to a dashed true vertical.

## Fix

- `ball_tracker_node.py`: plumb state assigned before `declare_parameter('plumb_line_gravity', ...)`.
- `tests/ros/conftest.py`: `MockNode.declare_parameter` runs the on-set-parameters callbacks.
- `mocap/status` gains `plumb_line_suspension_mm` and `plumb_line_tip_mm` ('x,y,z', Mocap frame, empty until a window
  has numbers), informational like the other plumb keys.
- GUI: `plumb-line-model.js` (pure, runs under node) and `plumb-line.js` (three.js), fed from `mocap/status`, so it works
  live and in replay. View menu entry `Plumb Line`, on by default, remembered like the other toggles. It draws the real
  string and weight when seen, a dashed true vertical, a big arrow along the vector in force coloured by state, a lighter
  second arrow when the line measures something else, a 5 mrad floor ring with a spoke to where the arrow lands, and a
  label with the numbers. Until the line has been measured in a launch it stands at the position read from this bag.

Control implications: none reaches a motor command. The Tracker fix restores start-up; with no plumb vector published
the Tracker runs on its launch parameter exactly as before the plumb line work.

## Verification

All 2026-11-29 on the Jetson, scratch worktree on `main`:

- `python -m pytest tests/ros/test_ball_tracker_plumb_gravity.py -q -x` with the new mock and the node as merged:
  1 failed at node construction. With the fix,
  `python -m pytest tests/ros/test_mocap_node_plumb_line.py tests/ros/test_mocap_node.py tests/ros/test_ball_tracker_plumb_gravity.py tests/ros/test_ball_tracker_gravity_tilt.py -q`:
  79 passed in 22.22 s.
- `python -m pytest tests/ros/test_gui_plumb_line.py -q`: 10 passed in 0.68 s.
- `flock /tmp/jugglebot-tests.lock ./run_tests.sh`: parallel phase 1 failed, 11990 passed, 55 skipped, 2 xfailed in
  925.02 s; serial phase 9 passed in 31.11 s. The failure was
  `tests/ros/test_gui_trails_wiring.py::test_init_trails_follows_init_mocap_markers_and_ui_follows_camera_presets`, a
  source pin that `initTrails()` directly follows `initMocapMarkers()` in `main.js`; `initPlumbLine()` had been put
  between them and now comes before both. Then
  `python -m pytest tests/ros/test_gui_*.py tests/ros/test_mocap_node_gui_copy.py -q -n 3 --dist loadfile`:
  725 passed, 1 skipped in 146.42 s. The full gate was not rerun after that one-line reorder. The stricter mock broke no
  other node's tests.
- The layer was rendered once in headless Chromium from a throwaway page (PENDING and NOT_SEEN pictures); screenshot at
  `temp/reports/plumb_line/gui-layer-preview-2026-11-29.png`. Not yet seen in the live GUI.

## Outcome

- The Tracker starts again. Not yet confirmed on a launch.
- The plumb line is still not read by the finder, and FEAT-27's plumb check is not passed. Open with the owner: which
  bracket marker differs from the CAD, and whether the Mocap frame was recalibrated since 2026-11-13.
