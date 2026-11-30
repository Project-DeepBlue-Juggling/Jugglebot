---
title: "bridge_merge_timers: a default-off switch on teensy_bridge_node that merges its static default-group timers into one executor timer per period, for FEAT-72's arm D"
type: feature
date: 2026-12-01
status: complete
phase: "Sitting debrief offline work"
related_plan: stream-delivery-contract.md
related_issues: [BUG-58, FEAT-72]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/timer_merge.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - tests/ros/test_bridge_merge_timers.py
  - tools/probes/bridge_tick_profile.py
  - tools/probes/README.md
  - tests/sim/test_bridge_tick_profile.py
  - logbook/2026-12-01-bridge-merge-timers-switch.md
subsystem: [can-bridge, tooling]
tags: [bug-58, feat-72, gil, bridge-stall, executor]
---

**What.** A launch argument and node parameter `bridge_merge_timers` (default false). Off, `_default_group_timer` is `self.create_timer(period, callback)` and the node creates main's 22 timers in main's order (pinned literally, with `gc_probe` off and on).

On, the 19 static default-group timers register with `jugglebot.timer_merge.TimerMerge` (pure Python) and one timer per distinct period is built after `_health_check`: three `RateDispatch` timers (100 Hz x6, 10 Hz x4, 1 Hz x7, members in main's order) and plain timers for the lone periods (Hand fan 0.25 s, BB ODrive 0.5 s). Timers in their own callback groups (IMU, Wave intent, the two version polls) are untouched. One INFO line names the merge.

**Why.** `logbook/2026-12-01-bridge-status-callback-not-the-stall.md`: the monkeypatched `mergerate` arm cut setpoint-thread stalls >= 20 ms from 56 to 10. No timer handle is kept, cancelled or reset anywhere, so all 19 are eligible. Exceptions are not caught: Foxy's MultiThreadedExecutor re-raises a callback's exception in `spin()` and `main()` shuts the node down, as before; on that tick the batch's later members do not run.

**Measured** with the probe's new `mergeswitch` arm (the node built with `bridge_merge_timers:=true`, no monkeypatch), 4 interleaved rounds of 30 s, `--load 36 --gc-freeze`, box load 33-36, `live_session` checked before each run (stalls >= 20 ms / >= 30 ms / worst max ms / wait-set rebuilds per second):
- base: 16 (1, 7, 3, 5) / 0 / 29.1 / about 1,230
- `mergeswitch`: 0 / 0 / 12.8 / about 257
- `mergerate` (the prototype): 0 / 0 / 12.8 / about 255

The real switch reproduces the prototype. The box was lighter than the 2026-12-01 morning run (load 40-50, base 56 stalls), so base stalled less.

**Verification.**
- (2026-12-01, `python -m pytest -q tests/ros/test_bridge_merge_timers.py`) 13 passed: off-mode sequence pinned against main's node file (also checked by running the test against main's file), on-mode grouping and order, the INFO line, exception propagation, launch plumbing, and 250 driven 10 ms ticks in each mode giving equal messages on every topic, the same callbacks per tick and the same publishes per tick.
- (2026-12-01, `flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4 --dist loadfile` over the 82 test files under tests/ that name `teensy_bridge` (hardware and archived excluded), the launch-file readers, `tests/sim/test_bridge_tick_profile.py` and the logbook/docs tests) 2558 passed, 1 failed: `tests/motion/test_unified_cycle.py::test_the_qp_and_the_gate_stay_within_an_order_of_magnitude`, a planner timing-ratio test this change does not reach; alone it passed (1 passed in 0.30 s).
- Not run: the nightly `tests/rclpy_smoke`; `test_logbook_index.py` (the main checkout regenerates the index).
