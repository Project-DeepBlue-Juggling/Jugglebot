---
title: "Plumb line template follows the bracket as built (M3 moved 2.65 mm in plane); the finder now reads the 2026-11-29 bag: (13.3, 19.0) mm/s^2, PENDING"
type: bugfix
date: 2026-11-30
status: in-progress
phase: "FEAT-27 kinematic calibration acceptance"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/resources/plumb_line.json
  - ros_ws/src/jugglebot/jugglebot/plumb_line.py
  - tests/ros/test_plumb_line_resource.py
subsystem: [tracking, ros]
tags: [kinematics]
---

## What changed

`resources/plumb_line.json`: marker M3 moved from the CAD's (13.154, 83.461, 0) to (11.265, 81.599, 0), the point in
the bracket plane that matches the two distances measured on the built bracket (M1 to M3 82.373 mm, M2 to M3 89.879 mm,
bag `2026-11-29_23-35-21`). M1, M2, the suspension point, the hole and `design_down` stay the CAD's. The provenance block
records it. `plumb_line.py`: two comments that quoted the old side gap.

## Why

`logbook/2026-11-29-plumb-line-first-real-data.md` found the built bracket outside the finder's 1.5 mm side tolerance, so
the line was never read. The owner (2026-11-30): the CAD is right as far as he can tell, the mounting may be off in a way
that is hard to see, and M1 and M2 should be trusted.

Moving M3 in the template does exactly that. M1 and M2 fix the bracket's position and two rotations; M3 only fixes the
roll about the M1 to M2 edge, and an in-plane change to M3 leaves that roll alone. The alternative, a looser tolerance
or a weighted fit against the CAD triangle, would leave a 2.6 mm residual on M3 in every frame and trip the 1.0 mm
bracket RMS gate, or need that gate loosened too.

What this cannot see: an out-of-plane error at M3 changes a side length by microns, and would tilt the roll by about
0.6 mrad of lean per mm. The reading below carries that as an unknown bias.

## Verification

2026-11-30 on the Jetson, scratch worktree on `main`:

- `python tools/plumb_line_gravity.py ~/Desktop/rosbags/2026-11-29_23-35-21`: exactly one bracket match in 32051 of
  32051 frames, 48 of 48 windows pass quality. `Plumb line PENDING owner acceptance (not applied):
  gravity_world_xy=(13.3, 19.0) mm/s^2, tilt 2.4 mrad (x +1.4, y +1.9), line 1588 mm, swing 0.5 mm`; 1-sigma 0.02 mrad;
  7.20 mrad from the config vector. Before the change the same command found the bracket in 0 frames.
- `python -m pytest tests/ros/test_plumb_line_resource.py tests/ros/test_plumb_line.py tests/ros/test_mocap_node_plumb_line.py tests/sim/test_plumb_line_gravity_tool.py -q`:
  106 passed in 44.39 s.
- `flock /tmp/jugglebot-tests.lock ./run_tests.sh`: parallel phase 11993 passed, 55 skipped, 2 xfailed in 852.58 s;
  serial phase 9 passed in 30.81 s; RESULT PASS. This run also covers, in full, the `main.js` reorder that the previous
  entry's gate left to a scoped rerun.

## Outcome

The line is readable. Nothing is adopted: the reading is PENDING and waits for the owner's accept call at a launch.

The owner also confirmed (2026-11-30) that QTM was recalibrated within the last few days, date not known. The config
vector (43.0, 83.0) came from flights up to 2026-11-22 in the earlier frame, so the 7.2 mrad gap is expected and the
tool's `FEAT-27 x/y` lines, which compare against +4.4 and +8.5 mrad, no longer test anything. FEAT-27's Sitting section
is rewritten for that.
