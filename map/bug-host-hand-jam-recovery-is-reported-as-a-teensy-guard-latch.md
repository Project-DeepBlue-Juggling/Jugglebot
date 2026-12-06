---
id: BUG-187
kind: bug
title: Host Hand jam recovery is reported as a Teensy guard latch, and a wild release refused by the tracker identity bound as never left the Hand
status: inbox
created: '2026-12-06'
updated: '2026-12-06T05:47:55Z'
owners: []
priority: medium
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
---

Two end messages say the wrong thing. Both were found at the Sitting of 2026-12-06 and the owner approved the wording fixes. No threshold changes.

## Wording 1: a host jam recovery is reported as a firmware latch
- `fault_state` RECOVERING (the host Hand jam recovery) is printed as "Teensy guard latched" in `motion/skills/executor.py` (the ABORTED_FAULT end message, about line 5404) and "Teensy guard LATCHED" in `trajectory_node.py` (about lines 2391 and 2456).
- At 15:46:30 no firmware Guard latched: every STOP_EVENT read latched 0. It would wrongly count against the "no Guard latch after any STOP" line.
- Fix: for RECOVERING say "host recovery in progress (Hand jam or guard-recovery park), no firmware latch"; keep "Guard latched" for firmware states.

## Wording 2: a wild release is reported as "never left the hand"
- A release the tracker confirmed at the release instant, whose fitted landing was refused by the 200 mm identity bound (221 and 350 mm), ends ABORTED_NO_RELEASE "never left the hand".
- Fix: end it as a wild Throw (MISSED_CATCH, "left the Hand wild: landed N mm from the Site") and keep ABORTED_NO_RELEASE for no confirmed launch. `INVARIANTS.md` section 8 is amended first. The identity bound does not move.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`. Related: BUG-183.
