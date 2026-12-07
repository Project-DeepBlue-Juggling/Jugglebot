---
title: "The console names a CAN bus fault, its onset and its error counters (logging only)"
type: feature
date: 2026-12-07
status: complete
phase: "CAN bus forensics, Sitting 2026-12-07"
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/can_bus_log.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - tests/ros/test_can_bus_log.py
  - tests/ros/test_teensy_bridge_node_read.py
  - logbook/2026-12-07-can-bus-fault-console-lines.md
  - logbook/INDEX.md
---

# The console names a CAN bus fault

**Why.** On 2026-12-07 the core bus (CAN3) had bit-error storms and the bridge controller went BUS_OFF for
milliseconds three times. Each time `robot_state.error[]` carried only "Fatal CAN bus issue.", the orchestrator
Faulted and Stowed, and the console never said which condition fired (BUS_OFF or the firmware bus-down), when the
bus began to degrade, or what the counters read. Only the 1 Hz WARN-to-OK recovery was logged, with the text
"may have power-cycled". The cause came out of the bag afterwards (all three were BUS_OFF, bit1-dominated).

**What changed (logging only; no Fault condition, threshold, published field or timing moved).**
- New pure helper `jugglebot/can_bus_log.py`: the fatal text, counter deltas by kind, `BusHealthTracker` and
  `CanFaultWatch`.
- The `error[]` string keeps its prefix and appends the cause and the counters, e.g.
  `Fatal CAN bus issue. BUS_OFF on the Jugglebot core bus (CAN3). CAN3 counters: tecInc=... bit1=... `
  (or `firmware CAN_BUS_DOWN: leg 2 silent 2003 ms (trip #1 since boot)`). The orchestrator's FAULT cause line and the
  GUI (`error[0]`) print it unchanged. Only the two assertions in `test_teensy_bridge_node_read.py` matched the old
  exact element; they now match the prefix.
- `_publish_link_status` (10 Hz) feeds the trackers: onset (OK to degraded) with counter deltas since the last OK,
  BUS_OFF at ERROR level the moment a sample shows it, recovery with duration and episode deltas, at most one
  summary line per 10 s while degraded, one line per `can_fault_count` increment and per deferred-Stow flag set,
  naming the Leg. The 1 Hz cold-start re-read keeps its trigger; its text no longer claims a power cycle.
- Hot path: the quiet path (bus OK, count unchanged) is integer compares and a shared empty tuple, no formatting;
  strings are built only on a transition or a summary; the error-text build runs only while the fatal flag is set.

**Verification.** (2026-12-07, on the final tip including the test-only commit `fix(tests): three tests no longer depend on the box's
uptime`: `flock /tmp/jugglebot-tests.lock ./run_tests.sh` gave 12908 passed, 62 skipped, 1 xfailed in 877.8 s parallel, serial phase
9 passed, RESULT PASS, total 925 s. An earlier run of this commit alone had 3 red tests that also failed on pristine origin/main; they
depended on box uptime and are fixed in that commit, see `logbook/2026-12-07-tests-depend-on-uptime.md`.) New tests:
`pytest tests/ros/test_can_bus_log.py -q`, 13 passed.
