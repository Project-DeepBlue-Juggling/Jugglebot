---
id: BUG-187
kind: bug
title: Host Hand jam recovery is reported as a Teensy guard latch, and a wild release refused by the tracker identity bound as never left the Hand
status: in_progress
created: '2026-12-06'
updated: '2026-12-07T01:18:51Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-06-fault-wording.md
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-07'
night_skip_note: Wording fix built on the day Session's held branch offline/fixes-2026-12-06-int; it merges with that branch, no flight needed.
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

## Sitting

- setup: level
- branch: offline/fixes-2026-12-06-int
- why: text-only fix (RECOVERING is a host word, a wild release says so); it needs no flight of its own, so this is a low-priority check that rides along if a Hand jam or a wild release happens during another Item's flight.
- do:
  - Nothing to fly. If a Hand jam or a wild release happens in any flight of the Sitting, read the end line: `grep -E "RECOVERING|left the hand wild|never left the hand" launch.log`.
- pass: a Hand jam recovery reads "a host recovery is in progress" and never "Teensy guard latched"; a refused-by-identity-bound release reads "left the hand wild: landed N mm from the Site"; if neither happened, the check is not flown and no verdict is drawn.
- record: the end line word for word, or that neither event happened.
- minutes: 2

## Sitting result (2026-12-07 12:05)

- verdict: inconclusive
- notes: (sheet 2026-12-07-robot, step 25) [derived: step 25 not flown: the Sitting stopped at step 14 on core CAN bus Faults]

## Progress

- 2026-12-07: Wording fix built and gated on the held branch offline/fixes-2026-12-06-int; awaits a robot Sitting (entry logbook/2026-12-06-fault-wording.md): RECOVERING is a host word, a wild release says so. Text only; needs no flight, read the text if a Hand jam or wild release happens.
- 2026-12-07: Not flown at the Sitting of 2026-12-07 (neither a Hand jam recovery nor a wild release happened); verdict inconclusive.
