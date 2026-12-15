---
title: "can-bridge FW 58: the firmware ends a six-Leg Activate whose Leg draws a wrong-commutation current (BUG-213), and the host can reboot the can-bridge when no drive is live (FEAT-81). Native tests and host tests pass; not flashed, not flown."
type: feature
date: 2026-12-15
status: in-progress
phase: "Legs"
related_issues: [BUG-213, FEAT-81]
files_changed:
  - config/generate_udp_protocol.py
  - config/generated/udp_protocol.h
  - config/generated/udp_protocol.py
  - docs/teensy-udp-protocol.md
  - ros_ws/src/jugglebot/Teensy_code_canbridge/README.md
  - ros_ws/src/jugglebot/Teensy_code_canbridge/Teensy_code_canbridge.ino
  - ros_ws/src/jugglebot/Teensy_code_canbridge/can_buses.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/canbridge_config.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_activate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_activate.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/rpc.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/rpc.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/axis_state.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_stow_gate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/telemetry.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/udp_protocol.h
  - ros_ws/src/jugglebot/jugglebot/ARMING_CONTRACT.md
  - ros_ws/src/jugglebot/jugglebot/activate_current_check.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - teensy_link/activate.py
  - teensy_link/protocol.py
  - teensy_link/rpc.py
  - teensy_link/rpc_args.py
  - tests/firmware/native/test_leg_activate.cpp
  - tests/firmware/native/test_rpc_dispatch.cpp
  - tests/firmware/test_leg_iq_check_xref.py
  - tests/firmware/test_udp_protocol_xlang.py
  - tests/teensy_link/test_reboot_bridge.py
  - tools/probes/teensy_link_profiling/jetson/udp_protocol.py
  - tools/teensy_link_bridge.py
  - ros_ws/src/jugglebot/jugglebot/ARMING_CONTRACT.md
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - map/bug-the-host-cannot-abort-the-firmware-activate-ladder-a-leg.md
  - map/feature-reboot-the-can-bridge-from-the-host-without-a-flash.md
subsystem:
  - can
  - ros
tags:
  - safety
  - firmware
  - unflown
---

# can-bridge FW 58: Activate Leg current check and REBOOT_BRIDGE

## Summary

Two firmware changes, built as one image (can-bridge FW 58, protocol stays 15), owner decisions of 2026-12-15 on TKT-130 (BUG-213) and TKT-129 (FEAT-81). First, the can-bridge now ends a six-Leg Activate by itself when one Leg draws more than 3 times the median of the other five and more than 8 A for 2.0 s, instead of letting the Leg sit at its 20 A cap for the 10 s ladder timeout. Second, a new RPC, REBOOT_BRIDGE, resets the can-bridge CPU from the host so a bench swap no longer needs a flash. The host half (client, launch-down CLI, trip reporting, expected FW 58) is in the same branch. Flashed to the robot can-bridge board and the REBOOT validated on 2026-12-15 (Hardware validation below); the Leg current check has not yet seen an Activate.

## Discussion

**BUG-213, why the firmware and not the host (option B).** On 2026-12-11 Leg 0 drew 20 A for 9.8 s because its commutation reference was wrong. The host check of 2026-12-12 (I-ACT-1) names that fault after about 2 s, but the host cannot act on a running ladder: DEACTIVATE and HOME are refused while an Activate runs and no RPC raises a Soft E-stop. Option A (a host ACTIVATE_ABORT) would have kept the host as the detector, and the host sees Leg current only in the Diagnostic frame, about once a second; that is why the host check was blind at the Sitting of 2026-12-12 and needed a second fix. The can-bridge receives every Leg's Iq about every 9 ms (confirmed on all seven drives by the 2026-12-11 USB readback) and the firmware is the safety authority on the Leg path, so the check belongs there. Option C (a host Soft E-stop) is broader than this case and a new lever on every state; option D (leave it) accepts 10 s at the cap.

**Enforcing from the first flash.** A report-only first build would have left the Leg at the cap for 10 s on the one event it exists for. The owner chose to enforce at once.

**Choices inside the check, and why.**
- Measured Iq, not setpoint: a wrong commutation reference shows in the measured current. Same numbers as the host (3 times, 8 A, 2.0 s) so the two detectors agree and the margin evidence carries over.
- A reading older than 50 ms (about five 9 ms periods), non-finite, or from a Leg whose heartbeat is silent is unknown. Unknown never starts a run and never breaks one, as in the host check. Reading unknown as healthy would hide the fault; reading it as over would trip on a bus hiccup.
- Six-Leg rise only. A bench has fewer than six Legs, so there is no median of five. This has a consequence the owner accepted: the bench Leg rig cannot trip the rule, so the proof is the native tests plus one watched robot Activate.
- No firmware at-rest window. The host check keeps it, and the Stow-resting current is not what the rule was calibrated on.
- A trip takes exactly the mid-rise timeout's abort (a native test compares frames, phase, results and targets), so no new motion path exists: in MONITOR the Platform returns to Stow at the 8 A Stow current limit (I-FW-19, I-FW-23), never an immediate Idle that could drop a held Platform.

**The margin is a measurement still to be confirmed.** Healthy rises measured at most 5.6 A for about 1.1 s, from Diagnostic-rate data (the 2026-12-12 replay), so 2.4 A under the floor. Nobody has seen raw 9 ms peaks of a healthy rise. They cannot sustain 2.0 s because the whole rise lasts about 1.1 s, but the floor's margin is judged on the 5.6 A figure. The firmware therefore prints every Leg's raw peak per checked rise on the USB console (`[activate-iq]`), so the first watched Activate measures the margin.

**FEAT-81, why a reboot (option A) and not FORGET_DRIVES (option B).** The bridge remembers every drive heard since boot (`heartbeat_seen`, latched once). After a loom swap it counts six silent Legs, latches CAN_BUS_DOWN and refuses every Hand move. A reboot restores the exact boot state every reader of `heartbeat_seen` was written against. FORGET_DRIVES would have to be safe against every reader of a flag that is latched-once today (Homing, the Stow gate, the bus-health count). Option C (keep flashing the same image) costs a flash per swap.

**Refusal rule.** The reset is refused unless nothing is Armed, no Activate, Deactivate, Homing or HAND_MOVE_TO is running, no Stow is pending or descending, the stream output is off, and every drive (the Hand included) was either never seen since boot or last reported Idle, and a drive that has been sent a non-Idle state request or a host SDO write since boot (stamped at the send wrappers in `leg_stow_gate.cpp`) additionally has a heartbeat at least 300 ms after that request saying Idle (pre-flash audit: a Leg heartbeat is up to 99 ms old, so the last heartbeat alone accepted a reset a few tens of ms after a Closed-loop request). A drive gone silent while last reported in Closed-loop refuses too: in a BUG-193-style bus storm the silent Legs may still be holding the Platform, and a reset that forgets them is the wrong moment. The reply names every reason at once (`refuse_mask`, with `axis_mask` for the drives). Closed-loop Legs holding a posed Platform are exactly the case a reboot must not touch.

**Launch down only.** The CLI is the only caller. A reboot under a running launch reads as link loss, which raises a false Fault and a pending Stow, and the UDP link is single-owner anyway, so the CLI's exclusive bind refuses while the launch is up.

**No retry, no uptime floor.** The method carries a magic number (so a stray packet cannot reset the bridge) and is never retried: a retry after a lost reply could land on the fresh boot and reset it again, and the firmware does no request-id dedup. The owner declined an uptime argument or floor ("no reason to limit based on uptime"), so there is none.

**Firmware choices made in implementation (not on the owner's list).** While the reset is latched (50 ms) every other RPC is refused and the heartbeat's armed bit is ignored, so nothing can start a ladder or arm between acceptance and reset. The refusals are asked again at the reset instant and the reset is abandoned if one holds (the CLI reports ABANDONED). The cost: for up to 50 ms a SET_AXIS_STATE Idle or CLEAR_ERRORS is refused; accepted because at acceptance every drive is Idle or absent.

**Base and numbering.** Built on main as FW 58. FW 57 is skipped: it is the held, unflown branch `offline/fw57-ladder-lane` (protocol 16), which must be renumbered and should take a port of this check as a ladder reason when it lands. Both changes are additive (a new RPC, a new Diagnostic flag bit, a new u8 enum), so the protocol stays 15 by the long precedent of ACTIVATE_TO and the stall flag.

**What is unproven.** The SCB_AIRCR reset on this board and that the reply leaves before the reset; the CLI's abandoned-versus-reset timing (it reads a reset as an uptime below what the old boot's clock would read now, and ABANDONED needs 0.5 s-fresh heartbeats with no such drop); and a real trip on hardware. A real trip would need a deliberately wrong commutation reference, so it is covered by native tests and not provoked.

## Fix

Firmware (`ros_ws/src/jugglebot/Teensy_code_canbridge/`):
- `leg_activate.cpp` and `.h`: `leg_iq_check` inside `activate_step_ladder`, after the timeout and the Hand stall guard, evaluated only in COMMAND and MONITOR of a six-Leg ACTIVATE; the trip sets the sticky Diagnostic flag bit6 `DIAG_FLAG_LEG_IQ_TRIP` (0x40, cleared when the next ACTIVATE naming that Leg starts) and takes the timeout's abort. Per-rise raw peaks are folded in the CAN decode (`can_buses.cpp`) and printed by `task_diag` as one `[activate-iq]` line.
- `canbridge_config.h`: `LEG_IQ_RATIO`, `LEG_IQ_FLOOR_A`, `LEG_IQ_HOLD_US`, `LEG_IQ_FRESH_US`; `FW_VERSION` 58.
- `rpc.cpp` and `.h`: REBOOT_BRIDGE (0x0067), the refusal set, the 50 ms latch, the fire-time re-check, the reset from `task_net` after the reply.
- `config/generate_udp_protocol.py` and the generated protocol files: the method, `RebootRefuse`, `ArgRebootBridge`, `ResultRebootBridge`, the magic and the delay.

Host:
- `teensy_link/rpc_args.py` (`EXPECTED_BRIDGE_FW_VERSION` 58, packer and result decoder, refusal text), `rpc.py` (REBOOT_BRIDGE is non-idempotent, never retried; `RpcError.payload`), `protocol.py` re-exports, `tools/teensy_link_bridge.py --reboot-bridge`.
- `teensy_link/activate.py`, `activate_current_check.firmware_trip_message`, `teensy_bridge_node.py`: bit6 fails the Leg as `LEG_CURRENT_IMBALANCE` with the firmware named, before the HELD reading (the firmware holds the Legs in the same abort, and HELD would mask the cause). When both detectors trip, one headline is returned and the host verdict is a trailing clause, so `note_activate_failure` still arms the FAULT hold exactly once.
- Pre-flash audit fixes (the same branch, found by the audit before any flash):
  - F1, `axis_state.h` (`last_state_req_us`), `leg_stow_gate.cpp` (`odrive_set_state_tx` stamps every non-IDLE request, `odrive_sdo_write_tx` every SDO write except the Hand ball-sensor poller), `rpc.cpp` `reboot_bridge_refusals`, `canbridge_config.h` `REBOOT_STATE_REQ_SETTLE_US` (300 ms, a little over the 190 ms engage latency plus a heartbeat period): the refusal rule above. The check reads the stamp and the heartbeat with `atomic_read_u64`, heartbeat time before state. The +50 ms re-check uses the same predicate. Command-side only, no uptime argument.
  - F2, `tools/teensy_link_bridge.py` `reboot_bridge_session`: a reset is an uptime below what the OLD boot's clock reads now (modulo 2**32, 500 ms slack), no longer "below the previous maximum", which missed a reset within seconds of a power-up and printed ABANDONED falsely.
  - F3, REBOOT_BRIDGE refused while a PLATFORM_FW or BB_FW relay session is open: NOT built. The bridge relays those ops one frame per RPC with no session state (`platform_relay.cpp` has no open/closed flag), so there is nothing to read; inventing one is a design decision left open.
  - F4, `teensy_bridge_node.py`: the Activate comment now says the firmware ends a rise itself from FW 58.
- Docs: `ARMING_CONTRACT.md` I-ACT-1 and its enforcement row, `INVARIANTS.md` I-FW-24, the can-bridge README, `docs/teensy-udp-protocol.md` (generated), and the Sitting sections of BUG-213 and FEAT-81.

Control walk-through of one ladder tick (six-Leg ACTIVATE in MONITOR): the 100 Hz `activate_step_ladder` runs the bus-down, dropped-Leg, Soft E-stop and timeout checks, then the Hand stall guard, then `leg_iq_check`, then the phase work. ABORT_WAIT and RETURN return before the check, so a return to Stow is never re-judged; SETUP, HAND_MOVE_TO and a bench fail the applicability test. A trip lands in practice in MONITOR (COMMAND lasts about 0.41 s, under the 2.0 s hold). The Platform's motion on a trip is the existing profiled RETURN, so no step command and no new feedforward path.

## Verification

Dates are 2026-12-15 unless stated.
- `cd ros_ws/src/jugglebot/Teensy_code_canbridge && pio run -e teensy41` (no upload): SUCCESS, no warnings from touched files.
- `python tests/firmware/native/build.py` then `pytest -q tests/firmware/test_native_firmware.py`: 26 passed; `test_leg_activate` 83/83 cases (3704 assertions), `test_rpc_dispatch` 58/58 (671 assertions).
- `pytest -q tests/firmware/ tests/teensy_link/ tests/sim/test_docs_links.py -m "not nightly"` on the firmware commits: 1405 passed, 4 skipped, 3 failed, all three the expected host-half items (FW version pin 56, REBOOT_BRIDGE method entry), fixed by the host commit.
- `pytest -q tests/teensy_link/test_reboot_bridge.py tests/firmware/test_leg_iq_check_xref.py`: 20 passed.
- `pytest -q tests/firmware/ tests/teensy_link/ tests/ros/ -m "not nightly" -n 4 --dist loadfile` on the host commit: 6708 passed, 6 skipped, 560 s.
- Rebased onto `origin/main` (five commits ahead, no conflicts) before the docs commit.
- Pre-flash audit fixes (F1-F4): see the results line below the pre-audit gate.
- Final full gate on the flashed tip, after the audit fixes and a rebase onto main (`flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, run 2026-12-15): **RESULT: PASS**, parallel phase 13690 passed, 64 skipped, 1 xfailed in 1061 s; serial phase 18 passed in 66 s. An earlier run the same day on the pre-rebase tip failed: one real failure (a FEAT-81 Item bullet over the 500 character cap, fixed) and 5 serial failures in `tests/rclpy_smoke/test_rclpy_smoke.py` that did not reproduce on a quiet box (`flock /tmp/jugglebot-tests.lock pytest -q tests/rclpy_smoke/test_rclpy_smoke.py -m serial -p no:cacheprovider`, 2026-12-15: 6 passed, twice on this branch and once on main).
- Pre-audit full gate (`flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, run 2026-12-15 on the rebased branch at the docs commit): **RESULT: PASS**, parallel phase 13687 passed, 64 skipped, 1 xfailed in 1076 s; serial phase 18 passed in 66 s; total 1162 s.

## Hardware validation (2026-12-15, robot can-bridge board, launch down)

- Flash: `pio run -e teensy41 -t upload` from `Teensy_code_canbridge/`, SUCCESS in 10.2 s. Receipt: the CLI's identity read, can-bridge FW 58 / protocol 15.
- REBOOT, run twice with `python tools/teensy_link_bridge.py --reboot-bridge`:
  - Run 1, 12.6 s after the flash boot: accepted, `RESET CONFIRMED: uptime went 17.1 s -> 4.4 s, link back 4.5 s after the request`, exit 0. This is the just-powered-up case the audit's CLI fix covers.
  - Run 2, uptime 30.7 s: accepted, `RESET CONFIRMED: uptime went 35.2 s -> 4.4 s, link back 4.5 s after the request`, exit 0.
  - After the second reset a 4 s link probe read telemetry at 100 Hz with Leg 0's position present, so the Jugglebot bus came back.
- Shown: the SCB_AIRCR reset works on the board, the reply reaches the Jetson before the reset, Ethernet and CAN come back, and the CLI tells a reset from an abandon. The link is back about 4.5 s after the request.
- Not shown: a refusal on hardware (every drive was Idle or absent both times), the ABANDONED path, a reboot after an actual bench swap, and anything about the Leg current check, which has not seen an Activate. BUG-213's Sitting section is the watched robot Activate that reads the per-Leg `[activate-iq]` peaks.
- The relay refusal the audit suggested (refuse REBOOT while a firmware relay to the Platform Teensy or Ball Butler is open) was left out by owner decision, 2026-12-15: the relays are stateless and both tools are launch-down and single-client.

## Items

- BUG-213 and FEAT-81: Decision sections and Sitting sections written; neither is closed (closing waits for hardware validation).
