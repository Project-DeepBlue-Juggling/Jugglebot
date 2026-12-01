---
id: FEAT-72
kind: feature
title: Fly the stream forwarder A/B on FW 53 and name the bridge stall
status: inbox
created: '2026-11-29'
updated: '2026-11-30T23:26:51Z'
owners: []
priority: high
effort: s
hardware: robot
owner: hands
radius: subsystem
area: can-bridge
blocked_by: []
links:
- plans/active/stream-delivery-contract.md
- logbook/2026-11-30-sitting-debrief.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-01'
night_skip_note: 'Flight only: the forwarder A/B arms are built and the Sitting section names each arm; nothing offline is left for the night.'
---

Plan `plans/active/stream-delivery-contract.md`, phase PS2. The setpoint forwarding path can now run in its own process with no rclpy (`stream_forwarder:=true`, I-STREAM-3), so nothing inside `teensy_bridge_node` can delay a Knot. This Sitting compares it with the in-process path on unchanged firmware (FW 53) and, with the stall watchdog at 30 ms, names what stalls the bridge for 34 to 58 ms.

Expected with the forwarder on, on FW 53: the firmware sequence-gap count climbs at about 10 per second and the setpoint echo runs at 10 Hz. Neither is a fault.

## Sitting

- setup: level, armed, bb-fed
- why: Show that moving the forwarding path out of the bridge process removes the 34 to 58 ms stalls behind the Hand MAX_DEVIATION ends, measure the delivery latency that sets the FW 54 tolerance, and capture a stack dump of a stall.
- do:
  - Before the launch, rebuild: `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot` (the launch file, the node and the watchdog are installed copies).
  - Arm A, forwarder off: add `stall_watchdog_timeout_s:=0.03 gc_freeze:=true` to the usual launch command. Fly fed two-ball Columns Attempts until at least 15 minutes of Attempt time is logged.
  - Arm D, timers merged: relaunch with `stall_watchdog_timeout_s:=0.03 gc_freeze:=true bridge_merge_timers:=true` and the forwarder off. Check the launch log shows `FEAT-72 bridge_merge_timers ON`. Fly the same Pattern for at least 15 minutes of Attempt time.
  - Arm B, forwarder on: relaunch with `stall_watchdog_timeout_s:=0.03 gc_freeze:=true stream_forwarder:=true`. Check the launch log shows the forwarder started and names its scheduling class. Fly the same Pattern for at least 15 minutes of Attempt time.
  - Arm C, 1 ms switch interval: relaunch with `stall_watchdog_timeout_s:=0.03 gc_freeze:=true bridge_gil_switch_interval_ms:=1` and the forwarder off. Check the launch log shows `FEAT-72 bridge_gil_switch_interval_ms ON`. Fly the same Pattern for at least 15 minutes of Attempt time. Offline this arm changed nothing; it is flown for completeness.
  - In every arm, note the time of any Attempt that ends in a Hand MAX_DEVIATION or LANE_REFUSED, and what else was open on the box.
- pass: in arm B no `forwarder loop stall` line reports a gap above 25 ms, and no firmware STOP inside an Attempt follows a forwarder gap; arm A records at least one `setpoint loop stall` line above 30 ms with a stack dump under temp/logs, or the comparison is inconclusive and arm A is flown longer.
- record: both launch log paths; per arm the Attempt minutes and the counts of `setpoint loop stall` or `forwarder loop stall` lines (with sizes), drain drops, firmware STOPs and Hand MAX_DEVIATION latches; in arm B the `fwd_lat_min_ms`, `fwd_lat_p50_ms`, `fwd_lat_max_ms` and `fwd_sched` values from /link_status; the stall dump files written.
- minutes: 45

## Progress

- 2026-11-30: Sitting of 2026-11-30 lead: bridge stalls start on mocap_node's 1 Hz timer phase (120 of 709 starts at x.70 s in launch 2; the peak moves with that timer in launch 3). Add a stall-phase histogram per arm to the A/B.
- 2026-11-30: (offline) the mocap_node lead of the debrief is withdrawn. The bridge's own 1 Hz diag timers ran within 4 ms of mocap's in both launches of 2026-11-30; the 2026-11-28 19:38 launch separates them (6 of 25 drop ends on the bridge's phase, 0 of 25 on mocap's). Record per arm the share of stalls against the bridge's /link_status phase.
- 2026-11-30: Arming is needed: the setpoint thread exists only while armed.
- 2026-12-01: (2026-12-01) arm C is built: stall_watchdog_timeout_s:=0.03 gc_freeze:=true bridge_gil_switch_interval_ms:=1 with the forwarder off. Check the ON line in the launch log and gil_switch_interval_ms=1.000 on /link_status, then run tools/probes/bridge_stall_phase.py once per arm with --label A, B or C.
- 2026-12-01: (offline) the 10 Hz status callback is not the stall: making it a no-op left stalls of 20 ms or more at 80 against 81. The executor's wait-set rebuilds are (about 1,100 per second). Arm D is built: bridge_merge_timers:=true, one timer per rate; offline, stalls of 20 ms or more fell from 16 to 0.
- 2026-12-01: (offline) arm C (1 ms switch interval) did not help the real node in the probe: 71 stalls of 20 ms or more against 56 for today's timers. Keep it as an arm, expect nothing. Evidence: logbook 2026-12-01-bridge-status-callback-not-the-stall and 2026-12-01-bridge-merge-timers-switch.
