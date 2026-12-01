---
title: "The launch argument gc_freeze now defaults to true (owner decision, 2026-12-01); gc_freeze:=false turns it off"
type: feature
date: 2026-12-01
status: complete
phase: "BUG-58 offline"
related_plan: null
related_issues: [BUG-58]
files_changed:
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - ros_ws/src/jugglebot/jugglebot/stream_tuning.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - tests/ros/test_stream_tuning.py
  - tests/motion/test_solver_worker_lateness.py
---

## What

`jugglebot_launch.py` declares `gc_freeze` with `default_value='true'` (was `'false'`). The launch passes it to two nodes only, `trajectory_node` and `teensy_bridge_node`; each runs `stream_tuning.freeze_gc()` once at the end of `__init__` (collect, freeze, thresholds 50000/50/1000), before any streaming thread starts. The nodes' own parameter default stays False (a bare node or a test builds without it); the launch is what every real run uses. The CATCH-solve worker is a separate process and is not frozen. `gc_freeze:=false` turns it off. `cpu_partition` is unchanged (default off).

## Why

`logbook/2026-12-01-bridge-status-callback-not-the-stall.md`: without the freeze, a generation-2 collection held the GIL 58 ms inside the bridge's 10 Hz callback, once per 30 s run; with it, never. `2026-11-21-bug-58-gc-probe-stats.md`: three frozen launches logged zero collections in 51 min against 17 pauses of 47 to 95 ms in 179 min without it. Firmware cover is 70 ms (Hand).

## Memory (what was checked)

- Frozen objects are still freed by reference counting; only cyclic garbage that reaches an old generation stays until a full pass, and with these thresholds a full pass practically never runs. `gc.disable()` is not used, so young cycles are still collected.
- Bound, from the 2026-11-21 entry: the sim oval promoted 18 objects/s; at that rate 2 hours is about 130k objects, order 20 MB if every one leaked (most do not). The live cadence of 60 to 170 promotions/s would be 0.4 to 1.2 M objects, order 100 MB at the very worst; not measured live over 2 hours.
- BUG-149 (install CPU grows with record Knots) is a list-copy cost in the splice, not a collector effect; the freeze does not touch it.

## Verification

- 2026-12-01, `pytest tests/ros/test_stream_tuning.py tests/motion/test_gc_probe.py tests/motion/test_solver_worker_lateness.py tests/sim/test_logbook_front_matter.py -q`: all passed (64 with `test_logbook_index.py`, whose 2 failures are the stale index the main session regenerates).
- 2026-12-01, `pytest tests/ros/test_launch_nodes.py tests/ros/test_bridge_merge_timers.py tests/ros/test_launch_console.py tests/ros/test_launch_priority.py tests/ros/test_dds_shm.py tests/motion/test_blas_threads.py tests/ros/test_stream_tuning.py -q`: 126 passed in 7.78 s.
- Not run: the default gate, a live launch (the log should now show `BUG-58 gc_freeze ON` from both nodes without the flag), a 2-hour memory measurement.
