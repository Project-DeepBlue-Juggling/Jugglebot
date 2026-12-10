---
id: BUG-195
kind: bug
title: A single 100 ms BUS_OFF sample forces a Fault and a Stow and the host does not latch it, so the operator re-arms onto the same bus
status: complete
created: '2026-12-07'
updated: '2026-12-09T15:57:12Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
- logbook/2026-12-10-bus-off-fault-latches-until-the-core-bus-is-quiet.md
filed_by: claude
---

One 100 ms /robot_state sample of BUS_OFF forces ACTIVE to FAULT and a Stow, and the host does not latch it, so the operator re-arms onto the same bus.

## Mechanism

- The bridge ORs core_bus_health == BUS_OFF into has_fatal_can_error (teensy_bridge_node.py:4974-4977 at 21998fdb). The orchestrator force-FAULTs on any non-empty error[].
- BUS_OFF is instantaneous and self-recovering (FlexCAN recovers in about 1.4 ms at 1 Mbit/s), so one sample is all the host sees (11:34:10, 11:35:41 and 11:44:31 on 2026-12-07).
- The firmware command gate uses a 1.0 s sustain for error-passive (CAN_PASSIVE_SUSTAIN_US). BUS_OFF has none.
- The Fault clears itself, so nothing forces a re-home or a power cycle and the storm resumed after each re-arm.

## Owner decision

Should a single BUS_OFF sample force a Fault and a Stow, or must it be sustained (a staleness or guard threshold)? A sustain would not cure the wiring and would let the Platform keep moving on a bus that is dropping frames. Whether the Fault should latch on the host until the bus is quiet is a second question.

The bus fault itself is BUG-193. Console lines naming the fault, onset and counters are approved and being built separately.

## Options (2026-12-08)

- **A. Single sample, latched on the host until the bus is quiet (recommended).** Keep today's one-sample Fault and Stow, and refuse clear_errors until the core bus has read OK with no transmit-error growth for a quiet window you name (for example 10 s). Stops the re-arm onto a storming bus seen three times on 2026-12-07; the Platform never moves on a dropping bus.
- **B. Single sample, latched until the operator clears it.** As A without the quiet window: the Fault stays until clear_errors, which is accepted at once. Simpler, but the operator can still re-arm into a storm.
- **C. Sustained BUS_OFF only.** Fault only after BUS_OFF on N consecutive samples (for example 2, 200 ms), like the firmware's 1.0 s error-passive sustain. Fewer Stows on a single blip, but the Platform keeps moving on a bus that is dropping frames.
- **D. Leave it.** Single sample, self-clearing; the approved console lines tell the operator what happened.

Recommendation: A. The wiring fault is BUG-193; until it is found, a latch that waits for a quiet bus is the only option that stops the cycle of re-arm, storm, Fault.

## Progress

- 2026-12-10: Night Shift 2026-12-10: held on night-shift/2026-12-10-BUG-195: (b) 2 audit findings open, (g) owner re-rated; suite passed; unblocked by your answer on its ticket
