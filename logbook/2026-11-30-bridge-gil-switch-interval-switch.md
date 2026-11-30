---
title: "bridge_gil_switch_interval_ms: a default-off GIL switch-interval switch on teensy_bridge_node for FEAT-72's arm C, and a per-arm stall-phase probe"
type: feature
date: 2026-11-30
status: complete
phase: "Sitting debrief offline work"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/stream_tuning.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - tests/ros/test_stream_tuning.py
  - tests/ros/test_teensy_bridge_node_console.py
  - tools/probes/bridge_stall_phase.py
  - tools/probes/README.md
  - tests/sim/test_bridge_stall_phase.py
  - logbook/2026-11-30-bridge-gil-switch-interval-switch.md
subsystem: [can-bridge, tooling]
tags: [bug-58, feat-72, gil, bridge-stall]
---

**What.** A launch argument and node parameter `bridge_gil_switch_interval_ms` (default 0 = off). Non-zero, `teensy_bridge_node`'s `main()` calls `sys.setswitchinterval(ms/1000)` once, before its executor exists (`stream_tuning.apply_switch_interval`); accepted 0.5 to 5 ms, anything else logs one ERROR and keeps Python's 5 ms. One INFO line when applied, and `/link_status` carries `gil_switch_interval_ms` (the interval in force) whenever the value is non-zero, so a bag names arm C. At 0 nothing is called, nothing is logged and the key is absent. Separately, `/link_status` gains `tick_wall_s` in every arm: the wall time the 10 Hz callback started (the message is a DiagnosticStatus with no header, so a bag only had the recorder's receive time, the END of the callback). `tools/probes/bridge_stall_phase.py` computes per arm the share of stalls >= 20 / 30 ms that start in the 25 ms before a `/link_status` receive and in the 25 ms after a tick start, against a shuffled-phase null.

**Why.** The offline bridge-stall unit traced the 20-54 ms setpoint-thread stalls to GIL contention with the node's own 10 Hz / 1 Hz timer callbacks; in its harness a 1 ms switch interval halved the stalls >= 20 ms. FEAT-72 can fly it as an optional arm C (forwarder off, `bridge_gil_switch_interval_ms:=1`). No guard, grace, cover, timer rate or callback group changes. The control-cycle walk (why a shorter interval cannot lengthen a forwarding gap, the pump's rate gate or the RX path) is in the unit's report, `offline/report-bridge-switch-interval.md` in the debrief scratchpad; its short form: the interval bounds only how long a thread that wants the GIL waits before the holder is asked to drop it. GIL holds inside one C call are unchanged.

**Verification.**
- (2026-12-01, `flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4 --dist loadfile` over the 36 tests/ros files that read `/link_status`, the launch file, the bridge's `main()` or `stream_tuning`, plus tests/ros/test_teensy_bridge_node_setpoint.py, test_stall_watchdog.py and tests/sim/test_bridge_stall_phase.py) 743 passed, 1 failed: `test_teensy_bridge_node_console.py::test_main_destroys_action_servers_before_node`, whose fake node lacked the new `_apply_gil_switch_interval` that `main()` calls; the fake now has it.
- (2026-12-01, `python -m pytest -q tests/ros/test_teensy_bridge_node_console.py tests/ros/test_stream_tuning.py tests/sim/test_bridge_stall_phase.py`) 48 passed.
- Not run: the nightly `tests/rclpy_smoke` (real rclpy `main()`); it skips in a worktree without `ros_ws/install`.
- Offline harness re-run (2026-12-01 00:17-00:20, box load 5-7, ROS_DOMAIN_ID 142, 2 rounds x 40 s): 5 ms: 2 and 4 stalls >= 20 ms, max 25.6 / 27.9 ms; 1 ms: 1 and 0, max 21.7 / 18.6 ms; stalls >= 10 ms 64/64 vs 70/70; process CPU 18.4 / 17.0 s vs 18.4 / 19.5 s per 40 s.
- Probe on 2026-11-30 launch 2 (2026-12-01, `python tools/probes/bridge_stall_phase.py <launch.log> ~/Desktop/rosbags/2026-11-30_19-47-17 --reps 500`): 449 of 709 stalls >= 20 ms (63 %) and 32 of 65 >= 30 ms (49 %) start in the 25 ms before a receive, p 0.002 (the debrief's 66 % / 55 % came from a fitted timer phase).
