---
id: FEAT-78
kind: feature
title: 'First robot flight of the stall work: FW 56 with 7-Knot frames and the forwarder hold, 150 Throws of fed Columns'
status: complete
created: '2026-12-05'
updated: '2026-12-06T02:43:14Z'
owners: []
priority: high
effort: m
hardware: robot
owner: hands
radius: subsystem
area: can-bridge
blocked_by: []
links:
- plans/active/stream-delivery-contract.md
- logbook/2026-12-05c-sitting-debrief.md
- logbook/2026-12-06-sitting-debrief.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
---

First flight of the stall work on the robot, plan `plans/active/stream-delivery-contract.md` phase PS7: can-bridge FW 56 / PROTOCOL 15, 7 Knots per frame with 4 committed, and the stream forwarder with its hold.

## What is built

- Two bench Hand Sittings passed (2026-12-05): FW 56 rides through a late frame, and a longer stall ends in a forwarder hold, never a MAX_DEVIATION latch.
- The Legs and real flying are unshown: the bench has no Legs, no Ball Butler and no Catches.
- Held build branch `sitting/fw56-robot-r1`; the sheet states its tip. FW 55 goes back on the bridge at the end.

## Sitting

- setup: level, armed, bb-fed
- why: Two bench Hand Sittings passed, but the robot's Legs and real flying are unshown; only fed two-ball Columns on the robot can show that the 7-Knot frames and the forwarder hold keep Attempts from ending on a STOP, a refused lane or a Hand MAX_DEVIATION.
- do:
  - On main with the launch down, read the identity from the board (a BridgeIdentity one-liner, never the bridge tool with --duration 15): it must read fw_version=55, protocol_version=14. Paste the line into the notes.
  - Check out `sitting/fw56-robot-r1`, run `python config/generate_config.py` (it must change nothing), check that frame_knots reads 7 and committed_knots 4 in `config/hardware_config.yaml`, then `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`.
  - Flash FW 56 with a bare `pio run -e teensy41 -t upload` in `ros_ws/src/jugglebot/Teensy_code_canbridge`, launch down.
  - Launch with `stall_watchdog_timeout_s:=0.03 stream_forwarder:=true`. The launch log must name the stream forwarder and its scheduling class; /link_status must read bridge_fw_version `56 (proto 15)`, rig_bench 0 and fwd_fault_injection 0.
  - Fly fed two-ball Columns (Sep. 125, Apex 0.95, Dwell 0.27) until at least 150 Throws have been flown.
  - Stow from the Active pose and watch it come down.
  - Stand down (IDLE, Stow, Ctrl-C, Cup empty, Ball Butler off).
  - Roll back: check out main, build it, flash FW 55 and read the identity again (fw_version=55, protocol_version=14); paste the line into the notes.
- pass: at least 150 Throws of fed two-ball Columns flown; no Attempt ended by a firmware STOP, a LANE_REFUSED or a Hand MAX_DEVIATION; no Guard latch after any STOP; no forwarder loop stall above 25 ms; every Stow completes.
- record: launch log and bag paths; Attempts with Catches of Throws and the end code; every firmware STOP_EVENT line; the forwarder hold counters from /link_status (fwd_hold_frames, fwd_hold_arm_releases, fwd_hold_events_rx, fwd_lat_min_ms, fwd_lat_p50_ms, fwd_lat_max_ms, fwd_loop_gap_max_ms); every Hand SPINOUT line; the max emit gap; the wire budget line; minutes.
- minutes: 90

## Data for the debrief, not pass clauses

- The Catch rate against the 2026-12-02 baseline (25 Attempts with the forwarder on).
- The plan's emitter tick CPU under 2 ms: no measurement of it exists yet.

## Sitting result (2026-12-06 13:40)

- verdict: pass
- notes: (sheet 2026-12-06-robot, step 13) [derived: launch.log 2026-12-06-12-38-04: 337 Throws in 16 fed Columns Attempts (571 with rotating); 28 ends = 26 MISSED_CATCH, 2 ABORTED_NO_RELEASE; LANE_REFUSED 0, MAX_DEVIATION 0; all 56 STOP_EVENT lines latched 0; bag /link_status fwd_loop_gap_max 17.8 ms, gt25 = 0; Stows at 12:42:07 and 13:10:37 ended Idle]

## Progress

- 2026-12-05: Sitting sheet 2026-12-06-robot drafted (FW 56 on the robot, build branch sitting/fw56-robot-r1).
- 2026-12-06: Build sitting/fw56-robot-r1 (9eeba4fc) is for fed Columns and rotating Columns only: at 7-Knot frames human_catch plans fewer lobs (12 of 17 level against 16 at the default depth), so no human Throws on this build. In the sim a fed Columns Attempt ends LIMIT_ACC near 70 Throws at either depth.
- 2026-12-06: Passed at the Sitting of 2026-12-06: 571 Throws in 28 Attempts (337 fed Columns), no end caused by a delivery delay, no Guard latch, forwarder loop gap 17.8 ms max while the bridge node stalled 29 times (to 68 ms). The 7-Knot frames and the hold were never exercised. Owner: merge with the forwarder on, frames stay 3.
