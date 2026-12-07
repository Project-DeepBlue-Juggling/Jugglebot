---
id: BUG-195
kind: bug
title: A single 100 ms BUS_OFF sample forces a Fault and a Stow and the host does not latch it, so the operator re-arms onto the same bus
status: inbox
created: '2026-12-07'
updated: '2026-12-07T01:16:14Z'
owners: []
priority: medium
effort: s
hardware: none
owner: decision
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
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
