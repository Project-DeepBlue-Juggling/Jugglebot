---
title: "Mocap plumb line measures the gravity vector for the Fit: finder, launch-time accept process and offline tool (FEAT-27), built and not yet run on real data"
type: feature
date: 2026-11-29
status: in-progress
phase: "FEAT-27 kinematic calibration acceptance"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/plumb_line.py
  - ros_ws/src/jugglebot/jugglebot/plumb_line_monitor.py
  - ros_ws/src/jugglebot/resources/plumb_line.json
  - ros_ws/src/jugglebot/jugglebot/mocap_node.py
  - ros_ws/src/jugglebot/jugglebot/mocap_status.py
  - ros_ws/src/jugglebot/jugglebot/ball_tracker_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - ros_ws/docs/choreography.md
  - tools/plumb_line_gravity.py
  - tests/ros/conftest.py
  - tests/ros/test_plumb_line.py
  - tests/ros/test_plumb_line_resource.py
  - tests/ros/test_mocap_node_plumb_line.py
  - tests/ros/test_ball_tracker_plumb_gravity.py
  - tests/sim/test_plumb_line_gravity_tool.py
subsystem: [tracking, ros, tools]
tags: [kinematics, testing]
---

## Summary

The owner built and installed a plumb line in view of the Mocap cameras to measure the gravity vector the Tracker's Fit
uses (`ball_tracking.gravity_world_xy_mmps2`, set to the hand-measured `[43.0, 83.0]` by
`logbook/2026-11-27-gravity-vector-default-on.md`). The software to read it is written and tested on synthetic data
only. Nothing has seen real marker data yet.

The line: a fixed bracket with three 14 mm markers, a string through a 1.5 mm hole, and a weight 1.5 to 2 m below with one
14 mm marker on its tip on the string axis. All four markers are unlabelled in QTM (owner decision, 2026-11-29).
Geometry comes from the owner's CAD (`Mocap Plumb Line Assem.step` and `.glb`, which agree to 0.001 mm): bracket sides
48.946 / 84.491 / 90.812 mm, tip marker 0.000 mm off the hole axis. Background: `map/feature-kinematic-calibration-acceptance-the-flying-frame-check-and.md`.

## Motivation

The vector was a constant measured offline from 1,139 free flights. A plumb line measures it directly and repeatably, and
re-measures it after a QTM recalibration moves the Mocap frame.

## Design

- `plumb_line.py`: pure finder, estimator and decision module (numpy only, no ROS). The bracket is found by its side
  lengths (they differ by at least 6.3 mm, which fixes marker identity and the rigid fit's handedness); the tip is the
  one other marker in a cone below the suspension point; the estimator averages the static bracket and the swinging tip
  over a window and gates the quality; `decide` returns ADOPT, PENDING or REFUSED against the last accepted record.
  Every failed gate is listed, not just the first.
- `plumb_line_monitor.py`: the per-launch monitor.
- Mocap node: latched topic `plumb_line/gravity_world_xy`, service `plumb_line/accept` (`std_srvs/Trigger`), eleven
  `plumb_line_*` keys on `mocap/status` that never change its level, state file outside the repo at
  `~/bb_calibration_sessions/plumb_line_last_accepted.json`.
- Tracker node: subscribes (a change is deferred past a flight in progress), reports a `plumb_line_gravity` bool.
  A manual `ros2 param set gravity_world_xy_mmps2` is still last writer wins.
- `tools/plumb_line_gravity.py`: offline bag tool. Report under `temp/reports/plumb_line/<bag>/`, never writes config;
  `--write-state` only on ADOPT, `--accept-pending` for a held change.

## Discussion

Owner decisions, asked and answered 2026-11-29:

1. **Acceptance.** A launch adopts automatically when the quality gates pass AND the vector is within 1.0 mrad of the
   last accepted record; a bigger change is held until one explicit command. Chosen over always-automatic (a knocked
   bracket or a snagged line would shift every Fit with only a log line) and over check-only-owner-commits (a vector
   gone stale after a QTM recalibration would persist until someone acted).
2. **Scope is the gravity vector only.** The Robot frame stays yaw-only and the kinematic calibration is untouched.
   Tilting the Robot frame was the alternative; it touches every consumer and would be planned separately.
3. **Markers stay unlabelled.** The finder uses geometry, not QTM labels, because labels are not guaranteed (precedent:
   the Ball Butler shelf base, `bb_base_frame.py`).
4. **No bag with the line in view exists yet**, so everything is validated on synthetic data built from the CAD template.

Why one adoption per launch: the Learner's Memory absorbs the vector (see the 2026-11-27 entry), so the Fit must not
shift mid-Sitting.

The audit of the first draft (same day) found these, and the fixes closed them:

- A settling or creeping bob passed the swing gate (5.5 mm of creep over 12 s gave 1.57 mrad error at 1.75 m). Now an
  uncertainty gate, `DIRECTION_UNSTABLE` at 0.2 mrad, plus three consecutive agreeing windows (0.3 mrad).
- Stray tip frames were averaged in (2 % of frames 85 mm lateral gave about 1 mrad). Now a median, a 9 mm stray cut and
  a full-range swing cap.
- The offline tool could bypass the hold. Now `--accept-pending` is the only way.
- The `plumb_line_gravity` bool was not a working off switch mid-launch. It now restores the parameter value or
  re-applies.
- The accept band ratcheted (up to 1 mrad per launch). Now an anchor (the last owner-accepted record) with one WARN past
  2 mrad. The Tracker's 21 mrad cap sits above the Mocap side's 20 mrad gate. Drift WARN has hysteresis.

Tradeoffs accepted:

- The last accepted record is republished at every launch and supersedes the config value even when the line is not
  seen.
- An explicit accept call may change the vector mid-launch.
- `ros2 param get gravity_world_xy_mmps2` shows the launch value; the Tracker's INFO line is the truth.
- The three confirming windows overlap by 10 s, so they are a settling check, not three independent measurements.
- Absolute accuracy (a bias, not noise): the string sits up to 0.75 mm off the modelled hole exit, 0.4 mrad at 1.75 m
  and 0.75 mrad at 1.0 m; a 0.5 mm bias on one bracket marker is about 0.3 mrad at 1.5 m. These repeat between launches,
  so they bias the vector rather than trip the band. Prefer the longest line.

## Implementation

Control implications. The vector enters only the Fit's landing prediction (shift = 0.5 * g_xy * t^2). An automatic
adoption is bounded by 1.0 mrad, about 9.8 mm/s^2, which is under about 2 mm of landing shift at 0.6 s of flight; it
happens once per launch and is deferred past any flight being fitted. Nothing reaches a motor command, and the Robot
frame is untouched.

## Verification

All 2026-11-29 on the Windows dev box, with local stub packages for `sensor_msgs` and `builtin_interfaces` on
`PYTHONPATH` (this box has no ROS):

- `python -m pytest tests/ros/test_plumb_line.py tests/ros/test_plumb_line_resource.py tests/ros/test_mocap_node_plumb_line.py tests/ros/test_ball_tracker_plumb_gravity.py tests/ros/test_ball_tracker_gravity_tilt.py tests/ros/test_mocap_node_robot_frame.py tests/ros/test_mocap_status.py tests/ros/test_choreography_map.py tests/sim/test_plumb_line_gravity_tool.py -q`:
  182 passed in 18.83 s.
- `python -m pytest tests/tracking -q`: 111 passed in 3.02 s.
- `tests/ros/test_skill_node.py`: 448 passed in 153.64 s.
- Mutation checks: a sign flip, an x/y swap, a vertex-correspondence swap and each new gate constant set to a no-op each
  fail a test.

On the Jetson, 2026-11-29, branch `plumb-line-gravity` in a scratch worktree (the run also covers the GUI Platform model
commit on the same branch, `logbook/2026-11-29-gui-platform-model-refresh.md`):

- `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`: parallel phase 1 failed, 11984 passed, 52 skipped, 2 xfailed
  in 929.46 s; serial phase 18 passed in 62.15 s. The one failure was `tests/ros/test_mocap_node.py::test_status_publishes_all_keys`,
  which pins the exact key set of `mocap/status` and had not been given the eleven `plumb_line_*` keys. The test was
  updated (no production change), then
  `python -m pytest tests/ros/test_mocap_node.py tests/ros/test_mocap_node_plumb_line.py tests/ros/test_mocap_status.py -q`:
  70 passed in 21.97 s. The full gate was not rerun after that test-only edit.
- First run of the bag reader: `python tools/plumb_line_gravity.py ~/Desktop/rosbags/2026-11-28_19-38-37 --end 90`
  (a Sitting bag with no plumb line in view) read 90 s of `/mocap_data` and returned REFUSED, 0 of 3588 frames in the
  window, `NO_VALID_FRAMES` and `VALID_FRACTION_LOW`, config vector kept. The robot's and the balls' markers gave no
  false plumb line. 74 s of CPU for about 27,000 frames (decode and unhinted-or-hinted find together, under 3 ms a
  frame), so the 30 Hz feed in the Mocap node is affordable on this box.

## Outcome

Built, not accepted. Open:

- Nothing has seen real marker data. The finder has not run inside the live Mocap node yet.
- The line's real length and position are unknown. Until the position is known the plumb markers are not excluded from
  the Tracker's human-Throw detection (off by default).
- The check on hardware is FEAT-27's `## Sitting` section.
