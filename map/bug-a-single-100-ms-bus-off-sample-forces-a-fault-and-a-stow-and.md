---
id: BUG-195
kind: bug
title: A single 100 ms BUS_OFF sample forces a Fault and a Stow and the host does not latch it, so the operator re-arms onto the same bus
status: in_progress
created: '2026-12-07'
updated: '2026-12-07T11:05:00Z'
owners: []
priority: medium
effort: s
hardware: bench-leg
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

## Sitting

- setup: bridge-cycled
- why: BUS_OFF now faults only as a sustained episode, timed in firmware; prove the rule on the bench with synthetic entries before it matters on the robot.
- do:
  - After the FW 57 flash of BUG-194 (bench first, launch up, Leg homed and Idle, not armed): at the can-bridge USB console type busoff_sim 1 10, then busoff_sim 7 10, then busoff_sim 20 25. Read the printed state with the bare command busoff_sim after each.
  - Watch the launch log and /link_status after each command.
- pass: busoff_sim 1 10: flag stays 0, entries up by 1, max_ms 1, the host raises no Fault and logs no BUS_OFF fatal error. busoff_sim 7 10: flag 1 at about 50 ms, held at least 200 ms after the last entry, sustained_eps up by 1, the host logs the sustained BUS_OFF Fault once. busoff_sim 20 25: sustained_eps unchanged and no Fault. All three: the instantaneous bus health word is not changed by the command.
- record: The busoff_sim state line after each command; the host log lines; the measured flag-held time from the log timestamps.
- minutes: 15
- branch: offline/fw57-ladder-lane

## Progress

- 2026-12-07: FW 57 built on offline/fw57-ladder-lane: BUS_OFF faults only as a sustained episode (open 50 ms, 20 ms re-entry gap), timed in firmware; host faults on the flag. NOT flashed. Bench check via console busoff_sim. Logbook: 2026-12-07-fw57-ladder-lane.
