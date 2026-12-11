---
title: "Emitter tick instruments: per-tick timing split, run delay and context-switch deltas in the wake-gap WARN, an EMIT_SLOW_TICK line, and the stall watchdog armed on the emitter loop"
type: feature
date: 2026-12-11
status: complete
phase: "stream delivery contract, emitter gap diagnosis"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/emit_tick_instruments.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - tests/motion/test_emit_tick_instruments.py
  - tests/ros/test_trajectory_node_instruments.py
  - logbook/2026-12-11-emitter-tick-instruments.md
  - logbook/INDEX.md
---

# Emitter tick instruments (observation only)

**Why.** The 17 emitter wake-gap WARNs (2026-12-06..09, 46-54 ms) put the lost 20-45 ms inside the tick, after the wake, and the data cannot say whether that is the OS not running the thread or a GIL / `_plan_lock` wait (diagnosis: `emitter_gap_findings`, scratchpad of 2026-12-11). Two instruments close that.

**What.** `jugglebot/emit_tick_instruments.py` records per tick: wake lateness, `_plan_lock` wait, wake to send, send to end of tick, and the deltas of the thread's scheduler run delay (`/proc/thread-self/schedstat` field 2, opened once from the emitter thread and read with `os.pread`) and of voluntary / involuntary context switches (`getrusage(RUSAGE_THREAD)`), across the tick and across the sleep. Window maxima are appended to the existing `emitter wake gap` WARN (its prefix is unchanged). A tick whose lateness plus duration exceeds 20 ms goes into a bounded deque; the 5 Hz status timer logs the worst one per second as `EMIT_SLOW_TICK ...` at INFO. Reading it: lost time about `run_delay` = OS preemption; lost time with `run_delay` near 0 and a voluntary switch = GIL or lock wait.
The StallWatchdog now runs in `trajectory_node` with the emitter loop as heartbeat (node parameters `stall_watchdog`, `stall_watchdog_timeout_s` 0.03, `stall_watchdog_dir`; launch arguments `emitter_stall_watchdog` default true, `emitter_stall_watchdog_timeout_s` 0.03). The heartbeat is the seconds the loop is OVERDUE (in a tick: since the wake; asleep: past the grid instant), because the watchdog withholds its re-arm past one period (5 ms) and a plain period age would read the normal 25 ms sleep as a stall. Stacks go to `temp/logs/stall_trajectory_node_*.txt`.

**Emit timing is unchanged.** No new blocking call, file open, or log call on the tick path: marks are attribute stores, the slow line is written from the status timer. Cost measured by `probe_tick_cost.py` (10,000 iterations, this box, 2026-12-11): p50 10.8 us, p99 14.0 us per 25 ms tick (one outlier of 36 ms was the box preempting the probe, which is the thing being measured). Defaults: timing fields ON (`emitter_tick_instruments` true; 0.04 % of a tick), watchdog ON at launch like the bridge's, node default off.

**Verification (2026-12-11).** `pytest -q tests/motion/test_emit_tick_instruments.py tests/ros/test_trajectory_node_instruments.py tests/ros/test_trajectory_node_rt_param.py tests/ros/test_launch_nodes.py tests/ros/test_stall_watchdog.py`: all pass. Gate (2026-12-11, `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q` from the worktree: RESULT PASS (parallel phase 1003 s rc=0, serial phase 37 s rc=0, total 1040 s; -q prints no count).) Not yet flown (needs `colcon build` of the jugglebot package and a launch).
