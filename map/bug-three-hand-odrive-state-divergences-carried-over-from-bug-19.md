---
id: BUG-226
kind: bug
title: 'Three Hand ODrive-state divergences carried over from BUG-19: wrong input mode, Guard against the raw plan, RETARGET arbitration'
status: inbox
created: '2026-12-13'
updated: '2026-12-14T15:51:54Z'
owners: []
priority: low
effort: m
hardware: bench-hand
owner: none
radius: subsystem
diagnosis: unknown
area: firmware
blocked_by: []
links:
- map/bug-motor-fb-stale-suppression-leaves-the-odrive-holding-its.md
filed_by: claude
night_skip: frozen-path
night_skip_on: '2026-12-15'
night_skip_note: 'Checked against the FW 56 source 2026-12-15 (Findings on the Item): every fix is firmware, built in a day Session and proven on the bench Hand.'
---

Carried over when BUG-19 closed (Sitting 2026-12-13, bench-leg: the suppress-edge hold flush passed on hardware). The 2026-10-28 IDEA-2 survey folded three more ways the Hand's ODrive state can drift from what the can-bridge believes into BUG-19; none was part of its Sitting and none is verified as still true on FW 56.

- A Hand in Closed-loop but in the wrong input mode swallows the stream silently, and no telemetry sees it.
- The Guard measures the Hand's deviation against the raw plan, not the post-slew command (leg_interp.cpp).
- RETARGET sends Set_Traj_Vel_Limit (0x011) and Set_Input_Pos (0x00C) in the same tick; 0x00C wins CAN arbitration, so the move can be planned at the old cruise speed. The 2026-10-05 entry routes around it with the jam anchor.

First step: check each against FW 56 source before any design work.

## Findings (2026-12-15)

Night Shift, read from the can-bridge source at `FW_VERSION = 56` (`canbridge_config.h:55`); no hardware touched.

- **1. Wrong input mode: PARTLY TRUE.** The Activate handoff sends the Hand's POSITION / PASSTHROUGH mode and IDLEs the Hand if the send fails (`leg_activate.cpp` ~853). Telemetry now carries `ctrl_mode` / `input_mode` (`telemetry.cpp:100-101`), but those are the COMMANDED values (`axis_state.h:45`: the ODrive broadcasts no mode). A Hand whose ODrive changed mode behind the bridge still reads correct.
- Fix for 1: a periodic re-assert in the arm or stream path, or a readback if the ODrive can report its mode.
- **2. Guard against the raw plan: STILL TRUE.** The Hand deviation is `dev_cmd = h_pos - fb_ex` on the raw interpolated command (`leg_interp.cpp` ~2092-2107), read before the lead clamp, the stroke clip and the recovery slew (~2175) change what is sent; under a latched hold it reads the refused incoming command. The FW 56 I-FW-21 note (`leg_interp.cpp:971`) moved the Legs' reference only. A fix moves the Hand residual after the clamp and slew, or adds a second residual against the sent command.
- **3. RETARGET arbitration: the sends are STILL TRUE, the wire order is UNREAD.** The RETARGET branch (`leg_activate.cpp:581-597`) sends Set_Traj_Vel_Limit (0x011) and then, in the same call, `command_targets()`'s Set_Input_Pos (0x00C), with no delay between them. Whether 0x00C overtakes 0x011 depends on the transmit mailbox use in `can_buses.cpp`, which was not read.
- Fix for 3: defer `command_targets()` by a tick after the limit, as the cold-start path already does.

Every fix is firmware, so each is built in a day Session and proven on the bench Hand.
