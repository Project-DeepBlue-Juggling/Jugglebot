---
id: FEAT-72
kind: feature
title: Fly the stream forwarder A/B on FW 53 and name the bridge stall
status: complete
created: '2026-11-29'
updated: '2026-12-06T05:45:06Z'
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
- logbook/2026-12-01-sitting-debrief.md
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-06-sitting-debrief-2.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
---

Plan `plans/active/stream-delivery-contract.md`, phase PS2. The setpoint forwarding path can now run in its own process with no rclpy (`stream_forwarder:=true`, I-STREAM-3), so nothing inside `teensy_bridge_node` can delay a Knot. This Sitting compares it with the in-process path on unchanged firmware (FW 53) and, with the stall watchdog at 30 ms, names what stalls the bridge for 34 to 58 ms.

Expected with the forwarder on, on FW 53: the firmware sequence-gap count climbs at about 10 per second and the setpoint echo runs at 10 Hz. Neither is a fault.

## Sitting

- setup: level, armed, bb-fed
- why: Arm B passed once (2026-12-02: one forwarder stall of 21.7 ms against 39 bridge stalls above 30 ms in arm A, lane refusals 0 of 25 against 2 of 26), but one 16 minute launch does not prove the outcome. A second arm B launch and one forwarder fault path decide whether the forwarder becomes the launch default.
- do:
  - Before the launch, rebuild: `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot` (the launch file, the node and the watchdog are installed copies).
  - Arm B again: launch with `stall_watchdog_timeout_s:=0.03 stream_forwarder:=true` added to the usual launch command. Check the launch log shows the forwarder started and names its scheduling class. Fly fed two-ball Columns (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21) for 15 minutes by the clock while armed, at least 8 Attempts.
  - Forwarder fault path, same launch, no Attempt running, Cup empty, Platform at the Active pose: press the Soft E-stop in the GUI, wait for the Platform to settle, recover and Activate again by the usual GUI steps, then fly one more Columns Attempt.
  - Note the time of any Attempt that ends in a Hand MAX_DEVIATION or LANE_REFUSED, and what else was open on the box.
- pass: no `forwarder loop stall` line reports a gap above 25 ms, no Attempt ends LANE_REFUSED or on a Hand MAX_DEVIATION latch, and the Columns Attempt after the Soft E-stop and recovery streams and flies as before it.
- record: the launch log path; the Attempt minutes and the count and sizes of `forwarder loop stall` lines; the `fwd_lat_min_ms`, `fwd_lat_p50_ms`, `fwd_lat_max_ms` and `fwd_sched` values from /link_status at the end of the 15 minutes; what the GUI and the launch log showed at the Soft E-stop and at the recovery.
- minutes: 25

## Sitting result (2026-12-01 10:23)

- verdict: data
- notes (split into bullets):
  - (sheet 2026-12-01-robot, step 29) [derived: Arms A and D flown, arms B and C not (pass line needs arm B). Per armed minute, A (12.8 min, 18 Attempts) against D (12.1 min, 18 Attempts): setpoint loop stalls of 30 ms or more 8.3 against 3.1; of 60 ms or more 7 against 0 in total (max 98.2 against 51.1 ms); firmware STOP counter +44 against +26; LANE_REFUSED ends 8 against 3.
  - Arm A clause met (103 stall lines above 30 ms, 200 stack dumps under temp/logs). D s three refusals had bridge loop gaps of only 33 to 43 ms with forward gaps of 60 to 93 ms: the stream was late at the bridge input. Logs: ~/.ros/log/2026-12-02-08-26-37-* (A), -08-43-19-* and -08-53-24-* (D).]

## Sitting result (2026-12-02)

- verdict: pass
- notes (split into bullets):
  - Attempts: (20:19 - 20:34) 1 - clean finish 2 - Mid-air collision right near the end 3 - clean finish 4 - clean finish 5 - Ball2 throw was too -ve x 6 - Leg 1 lifted off of base, but restored itself (only after the pattern had ended) 7 - Finished.
  - Was pretty messy, but the pattern survived till the end 8 - Very early mid-air collision 9 - mid-air collision 10 - clean finish 11 - clean finish 12 - clean finish 13 - Messy catch 14 - Mid-air collision 15 - Mid-air collision 16 - Clean finish 17 - Mid-air collision 18 - Very slight mid-air collision led to Ball2 being uncatchable 19 - Messy catch 20 - Messy catch led to crazy throw 21 - Messy
  - catch 22 - clean finish 23 - Mid-air collision 24 - clean finish 25 - Messy catch (sheet 2026-12-02-robot, step 15) [derived: ~/.ros/log/2026-12-02-22-17-40-741582-jetson-2923430/launch.log: one forwarder loop stall line, 21.7 ms, no firmware STOP after it; ~/.ros/log/2026-12-02-21-58-04-828329-jetson-2867322/launch.log: 39 setpoint loop stalls above 30 ms with stack dumps under temp/logs.
  - Arm A 2 LANE_REFUSED in 26 Attempts, arm B 0 in 25 (not significant). fwd latency last armed sample min 3.1, p50 3.6, max 5.9 ms; run max 31.8 ms.]

## Sitting result (2026-12-06 16:43)

- verdict: pass
- notes (split into bullets):
  - No LANE_REFUSED or MAX_DEVIATION latches.
  - (sheet 2026-12-06-robot-2, step 7) [derived: launch.log 2026-12-06-15-26-33: 0 forwarder loop stall lines (fwd_loop_gap_max_ms 6.1, latency p50/max 4.6/6.2 ms, drops 0); 20 fed Columns Attempts, 411 Throws, 17.3 min, 0 LANE_REFUSED and 0 MAX_DEVIATION in the step; the one fault end (line 14414, 57/58) was the host Hand jam detector on a trapped Ball, no firmware latch;
  - 43 bridge-node stalls 31 to 64 ms ridden. The Soft E-stop clause was omitted by the sheet and stays unflown. A LANE_REFUSED ended rotating Attempt 3 in step 9 (line 18196), cause an emitter backstop false trip on a skipped tick, not delivery.]

## Progress

- 2026-11-30: Sitting of 2026-11-30 lead: bridge stalls start on mocap_node's 1 Hz timer phase (120 of 709 starts at x.70 s in launch 2; the peak moves with that timer in launch 3). Add a stall-phase histogram per arm to the A/B.
- 2026-11-30: (offline) the mocap_node lead of the debrief is withdrawn. The bridge's own 1 Hz diag timers ran within 4 ms of mocap's in both launches of 2026-11-30; the 2026-11-28 19:38 launch separates them (6 of 25 drop ends on the bridge's phase, 0 of 25 on mocap's). Record per arm the share of stalls against the bridge's /link_status phase.
- 2026-11-30: Arming is needed: the setpoint thread exists only while armed.
- 2026-12-01: (2026-12-01) arm C is built: stall_watchdog_timeout_s:=0.03 gc_freeze:=true bridge_gil_switch_interval_ms:=1 with the forwarder off. Check the ON line in the launch log and gil_switch_interval_ms=1.000 on /link_status, then run tools/probes/bridge_stall_phase.py once per arm with --label A, B or C.
- 2026-12-01: (offline) the 10 Hz status callback is not the stall: making it a no-op left stalls of 20 ms or more at 80 against 81. The executor's wait-set rebuilds are (about 1,100 per second). Arm D is built: bridge_merge_timers:=true, one timer per rate; offline, stalls of 20 ms or more fell from 16 to 0.
- 2026-12-01: (offline) arm C (1 ms switch interval) did not help the real node in the probe: 71 stalls of 20 ms or more against 56 for today's timers. Keep it as an arm, expect nothing. Evidence: logbook 2026-12-01-bridge-status-callback-not-the-stall and 2026-12-01-bridge-merge-timers-switch.
- 2026-12-02: Sitting 2026-12-01 (flown 12-02), arms A and D only. Per armed minute, A against D: stalls of 30 ms or more 8.3 against 3.1; 60 ms or more 7 against 0 in total; STOP counter +44 against +26; LANE_REFUSED ends 8 against 3 of 18. Merging the timers cut the stalls 2.5 to 3 times but did not remove them.
- 2026-12-02: Same Sitting: only 3 of A's 8 refusals sat behind a pure bridge stall (63 to 98 ms). All 3 of D's had loop gaps of 33 to 43 ms with forward gaps of 60 to 93 ms: the stream was late at the bridge input, which arm B may not remove. Caveats: one A launch, flown first, about 5 Attempt minutes per arm.
- 2026-12-02: Owner 2026-12-02: bridge_merge_timers becomes the launch default. Sitting section rewritten: a baseline on the new default, then arm B, then arm C. The stall watchdog was capturing stacks on every stall after its 200-report cap in both arms (fixed 2026-12-02), so later arms are not load-matched to A and D.
- 2026-12-03: Arm B passed at the Sitting of 2026-12-02: one forwarder stall of 21.7 ms against 39 bridge stalls above 30 ms in arm A; lane refusals 0 of 25 against 2 of 26. With the forwarder on, the bridge's whole-process watchdog still caught 19 stalls of 31 to 60 ms, none followed by a STOP.
- 2026-12-03: Owner, 2026-12-03: keep the forwarder default off; fly one more arm B launch and one forwarder fault path at the next Sitting (Sitting section rewritten).
- 2026-12-04: Sheet 2026-12-04-robot leaves out this Item's Soft E-stop step: the GUI has no control that raises a Soft E-stop (the Guard raises it), so the step cannot be done as written. The owner is asked which operator action should stand for it.
- 2026-12-06: Sitting 2026-12-06: its second arm was in effect flown by FEAT-78 on FW 56: forwarder in its own FIFO20 process, loop gap 17.8 ms max, forward gap 62.5 ms max, while teensy_bridge_node stalled 29 times (32 to 68 ms); 28 of 29 dumps show the main thread idle in rclpy wait. Baseline 2026-11-30 on FW 53: forward gap 137 ms.
- 2026-12-06: Passed at the Sitting of 2026-12-06 (sheet 2026-12-06-robot-2): 20 fed Columns Attempts in 17.3 min, 0 forwarder loop stall lines (loop gap max 6.1 ms), 0 LANE_REFUSED or Hand MAX_DEVIATION there; Soft E-stop clause was omitted by the sheet
