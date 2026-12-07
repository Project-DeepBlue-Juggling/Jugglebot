---
title: "Three tests no longer depend on the box's uptime"
type: bugfix
date: 2026-12-07
status: complete
phase: "test hygiene"
related_issues: []
files_changed:
  - tests/ros/test_install_segment.py
  - tests/ros/test_bridge_merge_timers.py
  - logbook/2026-12-07-tests-depend-on-uptime.md
  - logbook/INDEX.md
---

# Three tests no longer depend on the box's uptime

**What.** `test_the_emitter_stamps_each_frame_emit_lead_knots_ahead_of_its_tick` (and `test_emit_lead_derivation`, which runs it
in a subprocess) and `test_both_modes_publish_identical_messages` failed after the Jetson rebooted at 11:38 on 2026-12-07.
Test-only fix, no node code, no threshold.
- The emitter-stamp test freezes `perf_counter` at a literal 5000.0 but never re-stamped `_robot_state_mono`, which the node set
  at construction from the real clock. It looked fresh only while uptime exceeded 5000 s (the box had been up about 12 days).
  It now calls `_refresh(node)` after the freeze, the file's documented convention.
- `_drive` freezes the clock at 1.0e6 s while the camera auto-record worker (a real daemon thread) still reads it; its 1 Hz publish
  gate tripped on a fresh boot and landed one tick apart between the two modes. `_drive` now stops and joins that worker first.

**Why it matters.** The gate went red on a code-free condition (diagnosis: `unit12-red-tests`, scratchpad). Nothing on the robot
is affected: `_robot_state_fresh` and the worker behave correctly for any monotonic origin.

**Audit of the class.** Files that freeze a clock (`grep -rln` for `perf_counter`/`monotonic` lambdas and `setattr(time,`):
`test_install_segment.py` (every other freeze goes through `_frozen_perf`/`_refresh`), `test_stop_at_wire_horizon.py`,
`test_bridge_merge_timers.py`, `tests/motion/test_motor_guard.py`. No others fail at either origin.

**Verification.** (2026-12-07, the five files above with `pytest -q`, uptime 3590 s: 196 passed in 72 s; same command with a
plugin adding 2.0e6 s to `time.monotonic` and `time.perf_counter` (`-p uptime_shift`): 196 passed in 59 s.) Gate: see the hand-off.
