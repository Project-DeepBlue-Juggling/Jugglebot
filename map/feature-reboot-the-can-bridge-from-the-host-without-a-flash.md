---
id: FEAT-81
kind: feature
title: Reboot the can-bridge from the host without a flash
status: inbox
created: '2026-12-12'
updated: '2026-12-12T03:36:23Z'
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
filed_by: claude
night_skip: input-decision
night_skip_on: '2026-12-15'
night_skip_note: Records your choice on the Item; A or B is firmware, so a day Session builds it.
night_skip_input: Choose A (host REBOOT command), B (FORGET_DRIVES command) or C (keep reflashing at each bench swap), in TKT-129.
---

Sitting 2026-12-12. The bench Hand shares the one can-bridge with the robot: the robot loom is swapped for the bench Hand on the Jugglebot bus port.

The bridge remembers every drive heard since boot (heartbeat_seen is sticky). After the swap it counts six silent Legs, latches CAN_BUS_DOWN two seconds into the launch and refuses every Hand move. CLEAR_ERRORS does not clear it.

The bridge is powered with the Jetson, so the owner cannot power-cycle it alone. The only way found was to flash the same image again, which reboots the board (done 14:15; the 14:16 launch was clean). Two sheets told the operator to power-cycle the bridge, which cannot be done.

Wanted, one of:

- A host command that restarts the bridge, refused unless every drive is Idle or absent.
- A rule that forgets drives on a deliberate re-cable.

Either is a firmware and protocol change and touches the Guard, so it is an owner decision.

Until then a bench swap step reads: swap the loom, then flash the current production image (launch down, bare pio run -e teensy41 -t upload), then read the identity.

## Options (2026-12-15)

Read from the firmware by the Night Shift: `heartbeat_seen` is set by the CAN receive path (`can_buses.cpp`) and never cleared; `leg_present()` (`axis_state.h`), Homing, the Stow gate and the bus-health count all read it, so the bridge's idea of which drives exist can only shrink by a reboot.

- A. A host `REBOOT` command, refused unless every drive is Idle or absent and nothing is Armed. Effort s in firmware plus a client call; it also drops the UDP link, so the host must reconnect.
- B. A host `FORGET_DRIVES` command, refused under the same conditions, that clears `heartbeat_seen` and the bus-health latch so presence is re-learned from the next heartbeats. Effort s; the link stays up, but every reader of `heartbeat_seen` must tolerate it going false.
- C. No firmware change: keep the reflash step in the bench swap sheets. Effort none; costs a flash per swap.

Recommendation: A. A reboot restores the exact boot state every reader was written against, so it cannot leave a half-forgotten drive; B touches every reader of a flag that is latched-once today. Both need a flash and a bench check, so either one is built in a day Session.
