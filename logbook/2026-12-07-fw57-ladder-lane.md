---
title: "FW 57 / PROTOCOL 16: every Leg position frame slew-bounded, ladders ramp on a bridge-generated Leg lane, a running ladder owns its drives, an unparked Hand never returns the Legs, BUS_OFF faults only as a sustained episode"
type: investigation
date: 2026-12-07
status: in-progress
phase: "FW 57, BUG-194 / BUG-195 / BUG-196"
related_issues:
  - BUG-194
  - BUG-195
  - BUG-196
sessions: []
files_changed:
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_interp.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_interp.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_activate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_activate.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_deactivate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_stow_gate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/rpc.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/can_buses.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/can_buses.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/Teensy_code_canbridge.ino
  - ros_ws/src/jugglebot/Teensy_code_canbridge/canbridge_config.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/README.md
  - ros_ws/src/jugglebot/Teensy_code_canbridge/BRINGUP.md
  - config/hardware_config.yaml
  - config/generate_udp_protocol.py
  - teensy_link/client.py
  - teensy_link/ladder_event.py
  - teensy_link/rpc_args.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/state_machine.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/firmware/test_leg_position_choke_lint.py
  - tests/firmware/test_ladder_wire.py
  - tests/ros/test_teensy_bridge_node_ladder_wait.py
  - logbook/2026-12-07-fw57-ladder-lane.md
  - logbook/INDEX.md
subsystem:
  - firmware
  - teensy_link
  - safety
tags:
  - safety
  - firmware
  - unflown
---

# FW 57: the Leg lane, the choke, ladder ownership, sustained BUS_OFF

## Summary

Branch `offline/fw57-ladder-lane`, ten implementation commits plus this documentation unit, **built and gated in
pieces, never flashed, never flown**. It answers the 2026-12-07 Sitting (`logbook/2026-12-07-sitting-debrief.md`):
the Activate ladder timed out on a Hand that sat 0.0613 rev from its park, and its return to Stow stepped all six
Legs from 2.194 to -0.12 rev at 11.8 to 12.4 rev/s (the drives' own 12 rev/s limit) because it sent one far
`Set_Input_Pos` of 0.0 rev to Legs the host had put in PASSTHROUGH (BUG-194). The same night one 100 ms sample of
BUS_OFF forced a Fault and a Stow (BUG-195), and a Guard-only clear returned to ACTIVE with the Legs Idle (BUG-196).

What FW 57 does, in one line each:

- **I-FW-24.** Every Leg position frame passes one slew-bounded send, `leg_position_tx`; clamp, count, never refuse.
- **The Leg lane.** Activate, its return, Deactivate, the freeze and the deferred Stow become bridge-generated 500 Hz
  ramps (2.5 rev/s cruise, 30 rev/s^2 brake). A Leg stays in PASSTHROUGH for its whole Closed-loop life.
- **I-FW-25.** A running ladder owns its drives: ownership refusals (`ERR_LADDER_ACTIVE`), arm refused, ladder state
  on every heartbeat, `LADDER_EVENT` on abnormal ends, safety counters.
- **The Hand never holds the Legs.** Legs end ACTIVATE_OK at their own arrival; Hand park tolerance 0.03 rev.
- **I-FW-26.** BUS_OFF faults only as a sustained episode (open 50 ms, 20 ms re-entry gap), timed in firmware.
- **BUG-196** (host): the Guard-only exit to ACTIVE needs the Legs Closed-loop.
- **Host.** The bridge node waits for the ladder, refuses to configure or arm during one, names a protocol mismatch once.

Versions: `FW_VERSION` 56 to 57, `PROTOCOL_VERSION` 15 to 16 (`HeartbeatT2J` 380 to 428 B). Lockstep: a host on the
other protocol is dark by design.

## Symptoms

From the debrief and BUG-194 / 195 / 196 (not repeated in full):

1. 11:34:44, ACTIVATE_TO AXIS_ALL: the Hand never reached 0.0 rev within 0.01 rev. The host watched the Legs only,
   switched them to PASSTHROUGH and armed. At the 10 s timeout the firmware ran its return to Stow; the bag shows
   `iq_setpoint` exactly -8.0 A on six Legs and a 0.26 s fall at the drive limit past the -0.11 rev Stow window.
   For 8.6 s the firmware sent no stream frame while the host believed it was streaming.
2. Three isolated BUS_OFF samples on `/robot_state` (11:34:10, 11:35:41, 11:44:31) each forced FAULT and a Stow.
3. `clear_errors` on a Guard-only latch went FAULT to ACTIVE with all six Legs Idle; the arm was refused 11 times.

## Diagnosis

The mover was a class, not a line. Nine direct `Set_Input_Pos` sites existed (`leg_activate.cpp:226, :328, :775`;
`leg_deactivate.cpp:311, :356`; `leg_stow_gate.cpp:281`; `leg_interp.cpp:1804, :2387, :2450`). Eight of them
delegated a far target to the drive's TRAP_TRAJ planner by a one-shot frame whose safety rested on an earlier mode
frame that nobody read back, while another owner (the host's post-Activate configure) could change the mode in
between. Only the deferred Stow generated its own ramp. Any Leg left in PASSTHROUGH at the moment of a far target
steps at the drive's 12 rev/s limit. The Hand case then turned a harmless Hand-only timeout into a Leg return.

## Discussion

Written before the Fix, because the central choice is a tradeoff a reader could not infer from the code.

### Why bridge-generated ramps, and not TRAP_TRAJ ladders with a mode read-back

The alternative that touches least: keep ACTIVATE, RETURN and DEACTIVATE as one far TRAP_TRAJ target, and read the
drive's input mode back before each one (BUG-194's fix 3). Rejected, for three reasons.

1. **It leaves the class open.** A read-back closes the window between the read and the send, not the window between
   the send and the drive acting on it, and it needs a new read path per ladder. The class is "a far one-shot target
   whose safety depends on a mode frame". The choke makes a far one-shot target impossible at one enforcement point
   (I-FW-24); once it exists, the ladders cannot stay TRAP_TRAJ, because the choke would clamp a ladder's single
   target to one tick of motion and the ladder would never arrive. The choke and the lane had to land together.
2. **Immunity swaps sides, it is not a pure loss.** TRAP_TRAJ made a ladder immune to a lost position frame (the drive
   owned the profile) and exposed it to a lost or wrong mode frame, which is exactly what happened. A lane makes the
   ladder immune to the mode (PASSTHROUGH by construction, re-asserted in every SETUP, and I-FW-25 forbids anyone
   changing it during a ladder) and exposed to lost position frames, which is the exposure the flown stream already
   has at 8.5 rev/s. Under a bus storm a lane move stutters: each outage is a stop at the drive and a resume step of at
   most 2.5 rev/s times the outage (0.125 rev at 50 ms). That is bounded and slow; a wrong-mode step was 12 rev/s and
   unbounded in distance.
3. **The mechanism already existed.** The deferred Stow generated its own 500 Hz ramp. FW 57 generalises it to a lane
   with a brake and routes it through the choke. The stream tracking regime is flown; the lane for Activate and
   Deactivate is not (see "Not verified on hardware").

The price: ladder bus load equals the stream's 6-frame burst at 500 Hz, and the lane's Activate and Deactivate have
never run on a robot.

### Why clamp and count, not refuse

In PASSTHROUGH a refused frame leaves the drive on its last target. At the 8.5 rev/s flight peak that is a stop at the
20 A flight limit, and the next frames would be refused as well (the reference does not move), so refusal turns any
violation into a hard stop; a Fault on top adds a Stow in the middle of a Throw. A clamp keeps the command continuous
at the bound, which is never faster than the drive's own limit. The counters (`leg_slew_clamps`,
`leg_slew_excess_max`) and the lane-clamp count make it loud.

### Why the stream backstop is 9.25 rev/s

The design proposed 0.024 rev per 500 Hz tick (12 rev/s) as the backstop. The numbers showed it equals the drives' own
limit (`LEG_VEL_LIMIT_RPS` 12), so it would not have slowed the 2026-12-07 descent (11.8 to 12.4 rev/s): it would have
bounded nothing the drive did not already bound. The owner tightened it to 0.0185 rev per tick, scaled by the measured
tick interval (9.25 rev/s), 1.09 x the planned 8.5 rev/s peak and below the drive limit. Cost: it clips any Sitting
Leg speed limit raised above about 650 mm/s, and a lead-clamp catch-up after an encoder gap can reach the wire ramped
and counted. The YAML comment says to raise it with the limit, and a native test fails if the planned peak at the
configured limit exceeds it. The lane bound is 0.005 rev per tick (2.5 rev/s); the bound scales with the measured dt
(a fixed per-frame 0.024 would clip the 8.5 rev/s peak on any tick later than 0.82 ms).

### Why the ladder brake is 30 rev/s^2 and the deferred Stow accel stays 10

30 is the value every Activate and Deactivate had decelerated at since FW 1 (`TRAP_DEC_LIMIT_RPS2`), and the freeze's
stopping-distance formula and the return's apex bound already use it: 0.104 rev (7.3 mm) in 83 ms from 2.5 rev/s. The
deferred Stow keeps its flown accel of 10 (owner default: unchanged behaviour).

### Why BUS_OFF is an episode and not a literal 50 ms

The host sees `bus1_health` once per 10 Hz heartbeat. A 1.4 ms bus-off (FlexCAN auto-recovery, 128 x 11 bit times at
1 Mbit/s) is sampled with about 1.4 % probability and cannot be timed there; the firmware reads FLTCONF every 1 ms.
After auto-recovery the error counter restarts at 0, so a storm re-enters bus-off after 32 more errored transmissions:
at the debrief's 570 to 3439 errors/s that is every 56 to 9 ms (an estimate). FLTCONF never stays at bus-off for 50 ms
unless the bus is held dominant, so a literal "50 ms continuous" timer would almost never fire and would hide exactly
the storm BUG-195 is about. The episode rule (open at an entry, stay open while entries recur within 20 ms, sustained at
50 ms open, flag held 200 ms after the close so a 10 Hz reader cannot miss it) faults on a storm and on a stuck bus-off
and never on an isolated 1.4 ms entry. The 20 ms gap is a modelling choice, not a measurement; the native test pins it
and the next Sitting records `busoff_entries` and episode lengths to check it.

### What was NOT built, by owner decision (2026-12-07)

- **Hand park re-send.** Re-sending the park target while the Hand sits outside its band would have recovered a lost
  frame, but the standing rule is never to blind-re-dispatch a Hand move. A lost park frame still costs a Hand timeout,
  now Hand-only and harmless to the Legs.
- **Short-BUS_OFF extras** (count 5 entries in 10 s; refuse arming for 10 s after an entry; a host latch that needs 10 s
  of quiet; a TEC-growth rate gate): none. The 2026-12-07 blips (about 0.3 errors/s) would never reach them, and a
  storm is caught by the episode rule.
- **The firmware command gate stays instant.** `classify_command_gate` still refuses on one instantaneous BUS_OFF, so a
  1.4 ms bus-off during an ACTIVATE still aborts that ladder (`activate_allowed`). Unchanged by decision; it is the
  second trigger the debrief named and remains open.
- **Fix 4 of BUG-194 (RETURN and DEACTIVATE check the mode record)** is moot under the lane and was not built.
- The CAN self-test (U9, for BUG-193) is owner-approved to be built last, after this unit's gate. Not built here.

## Fix

Commits on `offline/fw57-ladder-lane` (base origin/main dfb4bcff, already contained: no merge was needed):

| Unit | SHA | What |
|---|---|---|
| U1 | 1378b70a | `leg_position_tx`: the choke, its counters, `encode_hand_*` split, stream and hold flush migrated, lint |
| U2 | 0c456d8f | the Leg lane in the ISR (goal mailbox, accel, cruise, brake, ownership); the deferred Stow as a lane client |
| U3 | b3d4d39f | ACTIVATE on the lane, PASSTHROUGH SETUP, the Hand split (0.03 rev), freeze as a lane stop |
| U4 A | 89ea1c8b | the lane seed is the measured position, never clipped to zero (floor -0.11 rev for lane frames) |
| U4 B | 750ef0a1 | DEACTIVATE on the lane; `idle_hand_now` result honoured; lint allowlist empty |
| U5 | af4ef3e6 | PROTOCOL 16, safety block, ladder ownership, `ERR_LADDER_ACTIVE`, `LADDER_EVENT`, arm refusal |
| U6 | ff2d824c | `busoff_episode_step`, heartbeat fields, flags bit 28, console `busoff_sim` |
| BUG-196 | 610d6e9a | the Guard-only exit needs the Legs Closed-loop |
| U7a | 5f1ab8fa | host decode and reporting, sustained BUS_OFF to `has_fatal_can_error` |
| U7b | 93fe14d9 | the host waits for the ladder; arm and configure refused during one; ERROR logs |
| host fix | see git log | a protocol version mismatch is named once at ERROR |
| U8 | see git log | INVARIANTS I-FW-24..26 (I-FW-19, I-FW-23 reworded), firmware docs, this entry, Sitting sections |

Design numbers (all from the design, section 11 overriding): lane cruise 2.5 rev/s (0.005 rev per tick), brake 30
rev/s^2, stream backstop 9.25 rev/s, gap 6 ms, Hand park tolerance 0.03 rev (Legs 0.01 rev), BUS_OFF sustain 50 ms,
re-entry gap 20 ms, flag hold 200 ms. New YAML keys: `leg_stream_backstop_rps`, `ladder_dec_limit_rps2`,
`hand_target_reached_pos_tol_rev`, `can_busoff_sustain_ms`, `can_busoff_episode_gap_ms`.

### Departures from the design, as the unit handoffs list them

U1:
- Backstop 9.25 rev/s stored as `leg_stream_backstop_rps` (rev/s, because the bound scales with dt); the design's key
  list did not name it.
- `leg_position_tx(i, p, v, tor, who, anchor, now_us)` returns an outcome; the anchor is passed in because
  `leg_clamp_anchor` has side effects (it steps the dead-reckoned shift) and a second call per tick would corrupt the
  lead clamp.
- A timestamp of 0 (no encoder frame since boot) counts as fresh, as `leg_clamp_anchor` does. Reachable only until the
  next 10 Hz fault-task pass; identical to FW 56.
- The invalidation hooks outside `leg_interp.cpp` (a state change through the gate, SET_ABSOLUTE_POSITION, Homing end)
  are not wired: `leg_stow_gate.o` links without `leg_interp` in several native tests. The 6 ms gap covers them in
  practice (none happens within 6 ms of a stream frame). Still open.
- The target cache keeps the stream's command, not the clamped wire value (the FW 31/32 lead-clamp cases read it); the
  hold-flush record carries the wire value.
- `LADDER_EVENT SLEW_CLAMP` is not posted by any unit (the wire constant is reserved); a clamp is counted only.
- NaN position holds the reference and counts as a clamp; non-finite feedforward goes out as 0 uncounted.
- A native `test_fault_machine` BUG-19 case was changed: its hold flush fell past the 6 ms gap with a stale encoder and
  is correctly refused now. Consequence: a hold flush after an ISR stall longer than 6 ms with a stale encoder sends
  nothing.

U2:
- The lane freezes while Stow output is off (no virtual descent that no drive receives); a Stow owns present Legs only;
  a refused Stow start is retried every tick.
- A lane that is not yet owned starts from the choke's record when it is within the gap, else the clipped encoder, so
  the first frame cannot be clamped.
- Landing is exact only from at most two braking decrements (0.12 rev/s); the last velocity step can be twice a normal
  brake step.
- `fault_golden.json` was not regenerated: the lane changes none of its stow scenarios.

U3:
- Release at rest (`lane_release_at_rest`) instead of the immediate release for every exit: an immediate release
  mid-brake leaves the drive holding a frame while the Leg still moves.
- The freeze without a lane owner starts from the measured speed (moot after U4 B); `interp_end_stow` keeps a pending
  stop; a Leg whose lane start was refused is judged by its encoder only.
- `encode_hand_park` replaces `encode_hand_setpoint` for the park, to keep the streamed Hand setpoint single-producer.
- Restore-frame failures in the Stow gate are not counted (the restore bit already retries).

U4:
- Part A replaced U3's clipped seed: the seed is the measured encoder, an out-of-range seed (below the floor by more than
  0.01 rev or above the maximum) is refused and counted, never clipped. A seed between floor - 0.01 and the floor counts
  one clamp.
- A failed Hand IDLE now ends the Hand FAILED, not OK (the safer way for a host that reads OK as de-energised).
- DEACTIVATE posts its event only at its end, not at the abort site.

U5:
- `ladder_owned_mask` rides the heartbeat in one of the two pad bytes the design left; the heartbeat grew 48 B, not 40.
- REBOOT_ODRIVES is not in the refused set (the design's list). The refusal count is firmware-only.
- A ladder that starts while armed does not disarm the stream. Homing and the deferred Stow publish ownership but post
  no event.

U6:
- The pure function lives in `can_buses.h` (header-inline) so the existing native binary tests it; a sub-tick entry is a
  counter in `poll_bus_errors` with a heuristic 2 ms dedupe (a rare double count inflates `busoff_entries` by one but
  cannot create or lengthen a sustained episode by more than the gap). `busoff_episode_open_ms` includes up to 20 ms of
  quiet gap before the close is detected. The command gate is unchanged by decision.

U7a / U7b:
- A counter rise holds `has_fatal_can_error` for 2 s (the flag itself is held 200 ms by firmware); the first heartbeat
  sets the baseline, a decrease means a bridge reboot.
- A stream-forwarder change was added (LADDER_EVENT relayed to the parent; before it they were counted as bad datagrams
  and lost).
- The host twin `teensy_link/activate.py` keeps its 0.05 rev Hand band; the firmware judges the 0.03 rev park and the
  host now waits for the firmware.
- `ERR_LADDER_ACTIVE` is never retried; the host pre-waits instead (configure, the Hand jam current). The post-Activate
  PASSTHROUGH switch is kept as an idempotent re-assert. With no heartbeat ever received `_await_ladder_end` returns ok
  (every following RPC fails on its own); with one it is fail-closed. The deferred Stow is the only ladder that can
  start under an armed wire and has no arm edge, so `_check_arm_refused` does not fire for it.
- Trailers: U1, U2, U7a, U7b commits carry `Co-Authored-By: Claude Opus 5.5` (the sessions' own attribution); U3 and
  later carry `Claude Fable 5.2`. Amend if the arc wants one trailer throughout.

## Verification

Honest account. Every run below is a scoped run by the unit that made the change; **no run covered the final tree**.
All on 2026-12-07 under `flock /tmp/jugglebot-tests.lock`; firmware compile (`pio run -e teensy41`, no upload) SUCCESS
after U1, U2, U3, U4, U5 and U6.

| Unit | Command (scope) | Result |
|---|---|---|
| U1 | `python -m pytest tests/firmware tests/motion/test_leg_torque_ff.py tests/motion/test_hand_jam.py tests/motion/test_skills_segments.py tests/ros/test_teensy_bridge_node_{leg_cmd,read,recover,recover_lane}.py tests/ros/test_gui_geometry.py tests/ros/test_trajectory_node.py tests/teensy_link tests/sim/test_night_shift_gate.py tests/sim/test_night_shift_landed.py -q -p no:cacheprovider` | 1 failed, 2223 passed, 4 skipped in 987.78 s (the failure was the BUG-19 case, fixed); then `tests/firmware/test_native_firmware.py tests/firmware/test_stall_stop_guard_chain.py`: 37 passed in 432.58 s |
| U2 | `python -m pytest tests/firmware tests/ros/test_config_identity.py tests/sim/test_mjcf_drift.py tests/sim/test_motor_kt_canonical_source.py tests/motion/test_hand_ball_detect_config.py tests/motion/test_frame_depth_config.py tests/motion/test_friction_ff_params.py tests/motion/test_leg_torque_ff.py tests/ros/test_gui_geometry.py tests/sim/test_night_shift_gate.py -q -p no:cacheprovider` | 865 passed, 4 skipped in 785.92 s |
| U3 | same scope as U2 | 864 passed, 4 skipped, 1 failed in 786.21 s (a source-text test of the old RETURN line, rewritten); then the three lint and stop-limit files: 17 passed |
| U4 | `python -m pytest tests/firmware tests/motion/test_leg_torque_ff.py tests/motion/test_kt_lib.py -q -p no:cacheprovider` | 657 passed, 4 skipped, 1 failed in 586 s (the same source-text test for DEACTIVATE, rewritten); then the three files: passed |
| U5 | `python -m pytest tests/firmware tests/teensy_link tests/motion/test_leg_torque_ff.py tests/ros/test_teensy_bridge_node_install_skew.py tests/ros/test_teensy_bridge_node_bridge_diag.py -q` | 1500 passed, 4 skipped, 17 failed in 690 s (all 17 pinned 380 B or version 15, fixed); `python -m pytest tests/teensy_link -q`: 944 passed in 85 s |
| U6 | `python -m pytest tests/firmware tests/teensy_link -q -x` | 1413 passed, 4 skipped in 675 s; after a comment-only regeneration, `test_udp_protocol_xlang`, `test_ladder_wire`, `test_protocol_codec`: 107 passed |
| U7a | `python -m pytest tests/teensy_link tests/firmware/test_ladder_wire.py tests/firmware/test_ladder_gate_xref.py tests/firmware/test_udp_protocol_xlang.py tests/ros/test_teensy_bridge_node_*.py tests/ros/test_can_bus_log.py tests/ros/test_bridge_merge_timers.py tests/ros/test_hand_lane_stall_host.py -q` | 1830 passed in 348 s |
| BUG-196 / U7b | `python -m pytest tests/ros/test_orchestrator_node.py tests/ros/test_orchestrator_conduit_integration.py tests/ros/test_state_machine.py` | 353 passed; bridge activate, home, deactivate, hand_jam, armed_gate, fw53_host, coldstart and hand files: 108 passed |
| U7b | `python -m pytest tests/teensy_link tests/ros -q -n 4 --dist loadfile` (20:42 to 21:58) | **7 failed**, 5970 passed, 2 skipped in 4536 s: six in `test_teensy_bridge_node_recover.py` (a static heartbeat never advanced, so the recovery Hand park failed closed; fixed by dropping the freshness floor for `_park_hand` only) and the known CPU-load worker flake `test_install_segment.py::test_a_fresh_throw_installs_through_the_real_worker_process`. After the fix only `test_teensy_bridge_node_recover.py`, `test_teensy_bridge_node_ladder_wait.py`, `test_install_segment.py`: 155 passed in 33 s. **The full host scoped run was not repeated after the `_park_hand` edit.** |
| host fix | `python -m pytest tests/teensy_link/test_client.py -q -p no:cacheprovider` | 24 passed |

Native binaries (direct g++ builds with `build.py`'s flags): `test_leg_interp` 132/132, `test_leg_activate` 86/86,
`test_leg_deactivate` 49/49, `test_fault_machine` 48/48, `test_rpc_dispatch` 56/56, `test_leg_stow_gate` 23/23,
`test_platform_relay` 39/39 (seven new "busoff episode:" cases), measured at the unit that last touched each.

**Full gate** (2026-12-07 23:38-23:56, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on 7909d4b1): parallel 13002 passed, 1 failed, 57 skipped, 1 xfailed in 958.57 s; serial 18 passed in 71.96 s; RESULT FAIL. The one failure was `tests/sim/test_map_items.py::test_item_bodies_are_readable`: three Sitting blocks over the 500-character cap, two in the ladder Item from b89d7fa1 and one in the BUG-193 swap check added here; split into shorter bullets (no wording change). Scoped rerun (2026-12-07, `pytest -q tests/sim/test_map_items.py tests/sim/test_mapkit*.py tests/sim/test_docs_links.py`): 286 passed. The full gate needs one more run on the final tip.

**Full gate** (2026-12-08, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on 22964244): parallel 2 failed, 13001 passed; serial 18 passed; RESULT FAIL. Both failures were test races under xdist load, not production regressions: `test_teensy_bridge_node_hand_jam.py::test_a_wedged_ball_anchors_each_stalled_lower_at_the_hand_and_never_restores` (its fake Hand moved per thread tick, so a starved thread slowed the Hand and the recovery's wall-clock raise tracking check rightly held at the measured +2.95 rev) and `test_teensy_bridge_node_recover.py::test_the_park_fails_when_the_hand_is_not_closed_loop_after_the_ladder` (its arrival and its IDLE were sent back to back, so the park's ActivateMonitor could miss the arrival and fail the park as DROPPED before the post-ladder backstop it pins was reached).
Fixed in the tests only (the fake Hand integrates over wall time; the park test orders arrival, ladder-end wait, IDLE, heartbeats by an event). Scoped rerun (2026-12-08, `flock /tmp/jugglebot-tests.lock python -m pytest -q -p no:cacheprovider -n 4 --dist loadfile tests/ros/test_teensy_bridge_node_*.py`): 791 passed in 74.50 s; the two failing tests run back to back 5x: 5/5 pass (1/5 before the fix).

Documentation unit (tier 3 plus the host fix): named tests only, see the commit message.

## U9: cantest (BUG-193)

Built the optional CAN self-test as the console command `cantest [n]` (`can_selftest.h`, `can_buses.cpp`, the `.ino` console). The vendored FlexCAN_T4 does support per-controller loopback: `enableLoopBack(true)` (lib `FlexCAN_T4.tpp:1849`) enters freeze, sets CTRL1.LPB and clears MCR.SRXDIS; `enableLoopBack(false)` sets SRXDIS and clears LPB, which is the state `begin()` leaves (tpp:164), so restore is exact. Loopback is the controller's own and excludes the transceiver and bus. Differences from the design 3.6: no watchdog suppression (a pass is at most about 250 ms and the axis-silence timeout is 2.0 s), the frame count is 1..200 at 1 kHz, and the normal pass is skipped on a bus with no partner seen (a frame nobody can ACK errors by itself and would be misread). Test id 0x7C0 is ODrive node 62 cmd 0; nodes in use are 0..8 and every other id block (Platform 0x6E0.., Ball Butler 0x7D0..0x7D9, time sync 0x7DD, cone 0x7E0..) is clear of it. The interlock is busoff_sim's plus every Leg and Hand Idle. Restore on every exit is an RAII guard, pinned in `tests/firmware/native/test_can_selftest.cpp` including a port that throws inside the window. Verified compile-only here (`pio run -e teensy41`, 2026-12-07, SUCCESS); not run on hardware. Native: `test_can_selftest` 10 cases, 87/87 assertions (2026-12-07, `python tests/firmware/native/build.py` then the binary). Audit-fix close-out: the runner had exited rc=1 because `test_rpc_dispatch.cpp` lacked `#include "lane_stub.h"` (fixed, rc=0, no golden changed). Scoped run (2026-12-07, `flock /tmp/jugglebot-tests.lock pytest -q tests/firmware tests/teensy_link tests/ros/test_teensy_bridge_node_recover.py tests/ros/test_teensy_bridge_node_ladder_wait.py tests/ros/test_teensy_bridge_node_fw53_host.py tests/ros/test_state_machine.py tests/ros/test_orchestrator_node.py`): 1837 passed, 4 skipped in 253.56 s. It cannot separate the transceiver from the loom.


## U10: CAN bus roles from one table; Jugglebot to CAN1 (BUG-193)

The owner swapped the looms on 2026-12-07 after the Jugglebot bus showed bit1 error storms and BUS_OFF on its controller's transmit side (BUG-193, the 2026-07-31 signature): the Jugglebot core bus is now cabled to the CAN1 transceiver, Ball Butler to CAN2, the Wave camera stays on CAN3. The swap is a workaround and an experiment: if the errors are gone, the old CAN2 channel was at fault; if they stay on CAN1, it is the loom, a node or the termination. FW 57 now takes every bus role from one table, `config/protocol_config.yaml` `can_bus.bridge_roles` (`jugglebot: CAN1`, `ball_butler: CAN2`, `wave_camera: CAN3`), generated into `protocol_config.h` as `CanBusRoles::` and into the host's `protocol_config.py` as `CAN_BRIDGE_ROLE_CONTROLLERS`. `can_roles.h` (FlexCAN-free) holds the per-controller facts (pins 22/23, 1/0, 31/30 from the vendored FlexCAN_T4 DEF mux; register base; only CAN3 FD-capable) and static_asserts three distinct controllers and any FD role on CAN3; `can_buses.cpp` derives the three FlexCAN_T4 instance types from it (one templated `send_on` replaces the three overloads), plus the ESR1 base for each role's error counters, `cantest` and `[cantiming]` labels. Two latent defects went with it: `[cantiming]` still read the pre-July bases (it printed CAN2 timing as the cone's and CAN3 as the Jugglebot's), and the host console said "Jugglebot core bus (CAN3)" while the bus was on CAN2. The board prints `[boot] can-bridge bus roles: jugglebot=CAN1 ball_butler=CAN2 wave_camera=CAN3` and reports the map in `BridgeIdentity` (grows 3 to 6 B inside the unflashed PROTOCOL_VERSION 16); the bridge node logs `can-bridge bus roles: ...` once per change, names the Jugglebot bus controller in every CAN console line from the reported map, and refuses to arm with a `can-bridge bus role MISMATCH` ERROR if the board's map differs from its own table. What speaks on the third bus today: the Wave camera adapter (0x7E3 HEARTBEAT, 0x7E4 REC_EVENT, 0x7E5 INFO, relayed verbatim as CONE_FRAME; the bridge sends 0x7E2 WAVE_CMD there) plus the 0x7DD time sync; the cone's 0x7E0 / 0x7E1 still ride the same verbatim relay if a cone is on the drop instead, so the role is named `wave_camera` and the internal `can_cone_*` symbols and wire fields keep their names. Tests: `tests/firmware/test_can_roles.py` (both mappings compile against `can_roles.h` with the derived pins asserted; duplicate and FD refusals by the generator and by static_assert), role-map decode, log line, mismatch refusal and console naming in `tests/ros/test_can_bus_log.py` and `tests/ros/test_teensy_bridge_node_read.py`; the wire digest re-pinned in `test_udp_protocol_xlang.py`. Compile-only `pio run -e teensy41` SUCCESS (2026-12-07). Not flown.

## U11: Jugglebot back on CAN2 (2026-12-08, BUG-193)

The storm had followed the loom from the CAN2 port to the CAN1 port. The owner then found a loom section with a high series resistance, and re-seating its connectors brought the bus to about 60 ohm (it had read about 70). The connector was ODrive 3's end of the 2-3 cable or ODrive 1's end of the 0-1 cable; which one is not known. With the loom suspected rather than the port, the owner chose the old mapping again: `bridge_roles` is now jugglebot=CAN2, ball_butler=CAN1, wave_camera=CAN3. FW_VERSION stays 57: only the table changed, and `BridgeIdentity` carries the map, so a host built for the other map refuses to arm.

Flashed 2026-12-08 21:20 (firmware.hex sha256 21171324...); the board reported fw 57, protocol 16, roles 2/1/3, and all seven drives heard and Idle.

Soak, 2026-12-08 21:22 to 22:22, link up, never armed, 45 V off: 7.49 M frames received, about 535 k sent plus 359 `cantest 200` bursts (71.8 k frames). Every error kind 0, TEC and REC never above 0 in 3,583 samples at 1 Hz, no bus-off, no silent drive. Before the re-seat, `cantest 100` on CAN1 gave 447 bit1 and 215 form errors. Log: `temp/logs/can_soak_2026-12-08_jugglebot_can2.log` (gitignored). That soak had 45 V off and no motion. Three more checks followed the same evening:

- Connector flex, 22:30: a watch from 22:29:43 to 22:33:44 around the owner's flexing of the two suspect connectors, 0 errors. The 45 V power-up at 22:32:37 fell inside it, also clean.
- 45 V on, unarmed, 22:34 to 22:44: 1.25 M frames received, 0 errors, all seven drives at about 45.2 V with no drive error.
- Juggle test on FW 56: the board was reflashed from `main` at about 22:48, because FW 57 has not moved a motor. Bag `2026-12-08_22-56-51` (121 s, Armed 59 s): columns 20 of 20 caught, about 3,650 frames/s sent at 64 % bus load, every CAN error counter 0 in 1,206 `/link_status` samples, no Fault.

BUG-193 stays open until a full-length Sitting is clean: the first sustained storm of 2026-12-07 came about 36 minutes into the launch, and Armed time since the repair is one minute.

## Audit

A read-only audit of the branch (2026-12-07, HEAD 93fe14d9) found nothing BLOCKING and five SHOULD FIX behaviour findings; all five are fixed on this branch, each with a test that fails without it.

1. **Choke rule 3 let a stream frame cross the encoder** (up to 0.20 rev in one tick). Rule 3 now also needs `(p - anchor) * (ref - anchor) >= 0`: the frame lies between the last frame and the anchor, or on it; a crossing frame is clamped onto the bound and counted. The FW 31/32 anchor snap (the clamped command follows a backward anchor snap) and the re-enable slew's first frame (onto the encoder) both stay between and pass unchanged. `leg_interp.cpp::leg_tx_decide`; `test_leg_interp.cpp` "rule 3 never admits a frame that crosses the encoder".
2. **Lane ownership outlived the registry.** `ladder_owned_mask()` is now the registry OR `lane_owned_mask()`, so the RPC gate, the arm refusal, the heartbeat mask and the suppressed-stream count all see the Leg the lane still drives after its ladder ended; the stream skipping a lane-owned Leg is counted in `stream_suppressed_ticks` (the deferred Stow excepted). A DEACTIVATE that ends DROPPED releases the dropped Leg at once, as ACTIVATE's return does. Tests in `test_rpc_dispatch.cpp`, `test_fault_machine.cpp`, `test_leg_interp.cpp`, `test_leg_deactivate.cpp` (the lane stub gained a settable `lane_owned_mask`).
3. **A refused arm armed by itself when the ladder ended** (the J2T flag is a level). The refusal now latches until the host's flag drops, and `arm_refused_ladder` counts once per attempt. The host's `_check_arm_refused` disarms on any rise while armed, so one count still disarms it, and its disarm drops the flag, which clears the latch. `fault_machine.cpp::fault_set_mpc_active`; `test_fault_machine.cpp`.
4. **The recovery Hand park lost its post-request heartbeat requirement in U7b.** Restored (`min_gen = gen_req + _LADDER_FRESH_HEARTBEATS`, as `_run_activate`), and the park fails if the Hand is not Closed-loop after the ladder ends. The six recover tests had a fake bridge that stopped heartbeating; their fixture now keeps heartbeating. Two new tests in `tests/ros/test_teensy_bridge_node_recover.py`.
5. **The event deduper dropped the first events after a bridge reboot as duplicates.** `StopEventDeduper.accept` now detects a reboot first, by the record's `tx_mono_us` going back more than 1 s, and resets. This fixes STOP_EVENT as well as LADDER_EVENT (the STOP_EVENT bug predates FW 57).

Notes:
- 6 (the registry overwritten for up to 10 ms on acceptance): each module's `publish_ladder()` now computes and stores under PRIMASK, so the ladder task can no longer write a stale "no ladder" over an acceptance. The suggested re-check of the arm when the start is consumed was not added: the arm and the request are both handled on the net task, so they are serialized, and the request already refuses an armed wire; with the registry correct from acceptance, no arm can land between. Pinned by a source lint in `tests/firmware/test_ladder_gate_xref.py`.
- 7 (a lane frame after a gap over 6 ms counted as a lane slew clamp): such a frame is still clamped, and the lane follows it, but it is counted only in a new firmware-internal counter `interp_leg_lane_reanchors()` and not in `leg_slew_clamps` or the lane slew-clamp count, so the bench's "zero lane clamps" criterion reads true. Nothing is added to the wire.
- 8 (I-FW-24 bounds the frame queued, not delivered): accepted by design (section 9); no change here.
- 9 (BUG-196 read Closed-loop from telemetry that could be stale): the resume now also needs the Leg states to be fresh by the existing `LEG_STATES_MAX_AGE_S` (1.0 s, A6's bound on the same reading), else the real-fault path. The 100 ms window inside a live stream is unchanged; ActiveHandler sees a drop on its next tick.
- 10 (REBOOT_ODRIVES not refused): left as is; the design excluded it deliberately.
- 11 (stale TRAP_TRAJ comments): reworded in `leg_deactivate.cpp` and `leg_deactivate.h`; the others the audit lists are left.
- 12 (protocol skew reported only indirectly): fixed before this audit pass (0dd4e749).
- The `leg_position_tx_invalidate()` hooks (SET_ABSOLUTE_POSITION, Homing end, gate state change) stay unwired. The audit's check of the re-zero and Homing cases found the 6 ms gap rule covers them (SET_ABSOLUTE_POSITION is refused while Armed or owned, Homing needs every Leg IDLE, and every Closed-loop entry goes through `lane_seed`, which invalidates), except the lane tail, which finding 2 now closes by ownership.

INVARIANTS: I-FW-25 now says ownership includes the lane's tail and that a refused arm latches until the flag drops; I-FW-24's rule 3 now says the frame never crosses the anchor.

## Not verified on hardware

Nothing has been flashed, so every item below is unverified. Bench first (the Items' `## Sitting` sections).

1. That the lane drives a real Leg in PASSTHROUGH through Activate and Deactivate: tracking lag at 2.5 rev/s, the
   encoder landing inside 0.01 rev and 0.1 rev/s promptly, the 8 A Stow limit during a lane descent.
2. The seed at the measured position (a Leg at -0.10 rev on its stop), and the first CLOSED_LOOP engagement under it.
3. A return mid-rise (reversal at 2.5 rev/s through zero), and the freeze as a lane stop.
4. Zero `leg_slew_clamps` in a stream run at the Sitting limit; the 9.25 rev/s backstop against lead-clamp catch-ups.
5. `ERR_LADDER_ACTIVE` by name against a real host, the arm refusal and `arm_refused_ladder`, the ladder bits on a live
   heartbeat, `LADDER_EVENT` on the wire and its ERROR line.
6. The Hand outside 0.03 rev at the 10 s clock: Legs OK, Hand Idle, event naming axis 6; the 0.02 rev case.
7. `busoff_sim` against the real host (isolated entry: no Fault; a train: Fault, flag held 200 ms), and the 20 ms gap
   against a real storm.
8. The deferred Stow on the lane (needs a forced CAN3 loss).
9. The host: configure, arm and Activate waits against a live ladder; the Hand jam recovery restore.
10. A Guard-only clear with Legs Idle (BUG-196) on the robot.
11. The Legs' and stops' mechanical condition after the 2026-12-07 overshoot to -0.12 rev (BUG-194's mechanical check).

## Open Questions

- Invalidation hooks for SET_ABSOLUTE_POSITION, a gate state change and Homing end are covered only by the 6 ms gap.
- `HELD` and `SLEW_CLAMP` LADDER_EVENT kinds are defined and never posted.
- The firmware command gate still aborts an ACTIVATE on one 1.4 ms bus-off (decision: left instant).
- The file-top comments of `leg_deactivate.cpp` / `.h` still describe the TRAP_TRAJ ladder.
- Whether Hand-only park timeouts occur often enough to want a re-send (decision: no).

- Full gate, final (2026-12-08, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on 7482c0f0, quiet box): **13003 passed, 57 skipped, 1 xfailed in 970.57 s (parallel); 18 passed (serial); RESULT PASS.** Flashed to the bridge 2026-12-08 from 1fcdaa92 (firmware sources identical to this tip except the cantest verdict wording of 22964244, which is not on the board).
