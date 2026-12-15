---
id: FEAT-81
kind: feature
title: Reboot the can-bridge from the host without a flash
status: complete
created: '2026-12-12'
updated: '2026-12-15T03:03:13Z'
owners: []
priority: medium
effort: s
hardware: none
owner: decision
radius: subsystem
area: can-bridge
blocked_by: []
links:
- feature-bench-hand-a-late-setpoint-frame-followed-at-once-by-its
- logbook/2026-12-15-fw58-activate-current-check-and-reboot.md
filed_by: claude
---

Sitting 2026-12-12. The bench Hand shares the one can-bridge with the robot: the robot loom is swapped for the bench Hand on the Jugglebot bus port.

The bridge remembers every drive heard since boot (heartbeat_seen is sticky). After the swap it counts six silent Legs, latches CAN_BUS_DOWN two seconds into the launch and refuses every Hand move. CLEAR_ERRORS does not clear it.

The bridge is powered with the Jetson, so the owner cannot power-cycle it alone. The only way found was to flash the same image again, which reboots the board (done 14:15; the 14:16 launch was clean). Two sheets told the operator to power-cycle the bridge, which cannot be done.

Wanted, one of:

- A host command that restarts the bridge, refused unless every drive is Idle or absent.
- A rule that forgets drives on a deliberate re-cable.

Either is a firmware and protocol change and touches the Guard, so it is an owner decision.

The bench swap step is now the one under Decision (2026-12-15), once FW 58 is flashed. Before then, flash the current production image (launch down, bare pio run -e teensy41 -t upload) and read the identity.

## Options (2026-12-15)

Read from the firmware by the Night Shift: `heartbeat_seen` is set by the CAN receive path (`can_buses.cpp`) and never cleared; `leg_present()` (`axis_state.h`), Homing, the Stow gate and the bus-health count all read it, so the bridge's idea of which drives exist can only shrink by a reboot.

- A. A host `REBOOT` command, refused unless every drive is Idle or absent and nothing is Armed. Effort s in firmware plus a client call; it also drops the UDP link, so the host must reconnect.
- B. A host `FORGET_DRIVES` command, refused under the same conditions, that clears `heartbeat_seen` and the bus-health latch so presence is re-learned from the next heartbeats. Effort s; the link stays up, but every reader of `heartbeat_seen` must tolerate it going false.
- C. No firmware change: keep the reflash step in the bench swap sheets. Effort none; costs a flash per swap.

Recommendation: A. A reboot restores the exact boot state every reader was written against, so it cannot leave a half-forgotten drive; B touches every reader of a flag that is latched-once today. Both need a flash and a bench check, so either one is built in a day Session.

## Decision (2026-12-15)

Option A, built as can-bridge FW 58 (logbook `2026-12-15-fw58-activate-current-check-and-reboot`; on `main` and flashed to the robot can-bridge board 2026-12-15). A reboot restores the boot state every reader of `heartbeat_seen` was written against; FORGET_DRIVES would touch every reader.

- The command is launch-down only. A reboot under a running launch reads as link loss (a false Fault and a pending Stow), and the UDP link is single-owner.
- Refused unless nothing is Armed, no Activate, Deactivate, Homing or Hand move runs, no Stow is pending, the stream output is off, and every drive is Idle or was never seen. A drive silent while last in Closed-loop refuses too, because in a bus storm the silent Legs may be holding the Platform.
- A drive sent a non-Idle state request (or a host SDO write) since boot also needs an Idle heartbeat at least 300 ms after that request, since a Leg heartbeat is up to 99 ms old (pre-flash audit). All reasons are named at once.
- A magic number guards it and it is never retried. The owner declined an uptime floor: no reason to limit based on uptime.
- The firmware refuses every other RPC during its 50 ms latch, and re-checks the refusals at the reset instant (the CLI reports ABANDONED if it did not reset).

## Bench swap step (from FW 58)

Swap the loom, launch down, then:

`source ~/Desktop/PDJ_venv/venv/bin/activate && python tools/teensy_link_bridge.py --reboot-bridge`

Read `RESET CONFIRMED` and the line `can-bridge FW 58 / protocol 15`. A refusal prints each reason and sends nothing. Unproven on hardware until the first bench run: the reset itself and the reply reaching the host before it.

## Progress

- 2026-12-15: Owner chose option A; built as can-bridge FW 58 now on main and flashed 2026-12-15 (detail above)

## Result (2026-12-15)

Flashed to the robot can-bridge board and validated with the launch down: `python tools/teensy_link_bridge.py --reboot-bridge` was accepted twice and printed RESET CONFIRMED both times (link back 4.5 s after the request, FW 58 / protocol 15, telemetry at 100 Hz afterwards). Not shown on hardware: a refusal, the ABANDONED path, and a reboot after an actual bench swap. Closed by owner instruction (validate by issuing a REBOOT); logbook `2026-12-15-fw58-activate-current-check-and-reboot`.
