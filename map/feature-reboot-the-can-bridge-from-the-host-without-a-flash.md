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
---

Sitting 2026-12-12. The bench Hand shares the one can-bridge with the robot: the robot loom is swapped for the bench Hand on the Jugglebot bus port.

The bridge remembers every drive heard since boot (heartbeat_seen is sticky). After the swap it counts six silent Legs, latches CAN_BUS_DOWN two seconds into the launch and refuses every Hand move. CLEAR_ERRORS does not clear it.

The bridge is powered with the Jetson, so the owner cannot power-cycle it alone. The only way found was to flash the same image again, which reboots the board (done 14:15; the 14:16 launch was clean). Two sheets told the operator to power-cycle the bridge, which cannot be done.

Wanted, one of:

- A host command that restarts the bridge, refused unless every drive is Idle or absent.
- A rule that forgets drives on a deliberate re-cable.

Either is a firmware and protocol change and touches the Guard, so it is an owner decision.

Until then a bench swap step reads: swap the loom, then flash the current production image (launch down, bare pio run -e teensy41 -t upload), then read the identity.
