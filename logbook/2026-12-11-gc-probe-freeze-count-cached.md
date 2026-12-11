---
title: "GC probe: the frozen-object count is read once at startup instead of every second (gc.get_freeze_count walked about 51,000 objects holding the GIL)"
type: bugfix
date: 2026-12-11
status: complete
phase: "stream delivery contract, emitter gap diagnosis"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/gc_probe.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - tests/motion/test_gc_probe.py
  - logbook/2026-12-11-gc-probe-freeze-count-cached.md
  - logbook/INDEX.md
---

# GC probe: no `gc.get_freeze_count()` at 1 Hz

**Why.** `GcProbe.state()` called `gc.get_freeze_count()` once a second in both `trajectory_node` and `teensy_bridge_node`. It walks the permanent generation (about 51,000 objects) in C holding the GIL, and the bridge's stall watchdog caught `gc_probe.py:118` mid-stall in 35 of 177 dumps (2026-12-06..10). In `trajectory_node` 10 or 11 of 16 emitter wake gaps fell in the status window holding that tick.

**What.** `GcProbe.frozen` is read once in the constructor and refreshed by `note_frozen(n)`, which both nodes call with the value `freeze_gc()` returns. `state()['frozen']` reports the cached value, so the `gc_frozen=` field stays in the `GC_PROBE` line (the count changes only when `gc.freeze()` runs, at startup).

**Readers checked** (`grep -rIn "get_freeze_count\|gc_frozen\|GC_PROBE"`): `tools/probes/sched_probe.py` (regex for appended fields incl. `gc_frozen`; unchanged, field still present), `tests/sim/test_sched_probe.py` (fixture lines), `tests/motion/test_gc_probe.py`, `tests/ros/test_trajectory_node_rt_param.py` and `test_teensy_bridge_node_gc_probe.py` (line prefix only), `jugglebot_launch.py` description text. `stream_tuning.freeze_gc` calls it once at startup (kept). No skill or doc parses the value.

**Verification (2026-12-11).** `pytest -q tests/motion/test_gc_probe.py tests/sim/test_sched_probe.py tests/ros/test_teensy_bridge_node_gc_probe.py tests/ros/test_trajectory_node_rt_param.py`: all pass; the new test fails if `state()` calls `gc.get_freeze_count()`. Gate (2026-12-11, `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q` from the worktree: RESULT PASS (parallel phase 1003 s rc=0, serial phase 37 s rc=0, total 1040 s; -q prints no count).)
