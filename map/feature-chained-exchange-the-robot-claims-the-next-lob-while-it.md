---
id: FEAT-87
kind: feature
title: 'Chained exchange: the robot claims the next lob while it still holds the previous Ball, for a 3-Ball exchange with one human hand'
status: in_progress
created: '2026-12-14'
updated: '2026-12-15T01:37:44Z'
owners: []
priority: high
effort: l
hardware: robot
owner: none
radius: subsystem
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-14-sitting-debrief.md
parent: human-partner-juggling
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-15'
night_skip_note: Built on offline/3b2h-chained-catch behind human_exchange_chained; the executor hand-off is the next unit, in a day Session.
---

Owner goal, 2026-12-14: a 3-Ball exchange between the owner's one hand and the robot's Hand.

Offline study the same evening (real planner, launch release shape, solve latency charged): holding a Ball until the next lob is seen is not feasible at today's lob heights (trigger to release at least 0.78 s against a first-Fit lead of 0.68 s).

Chaining is feasible: keep the joined Segment (Catch, Dwell 0.40 to 0.45 s, Throw back) and let the robot claim the next lob while it still holds the previous Ball, splicing that Catch onto the Segment after its release.

Numbers: the lob must touch down at least 0.45 s after the robot's release; period about 0.9 s per hand; the owner's hold about 0.5 s; the owner throws about 0.4 s before the robot releases.

A Throw back and a lob in one vertical plane pass within 16 to 22 mm (contact is 74 mm), so they must be separated sideways: the owner lobs to one side of the Cup and catches the return on the other. Lobs should land on the +y side: a fixed pillar stands at -y (BUG-229).

Build: branch `offline/3b2h-chained-catch`, switch `human_exchange_chained` (default off). Owner approved the build 2026-12-14.

## Sitting

- setup: level, armed
- branch: offline/flight-2026-12-15
- why: the chained Catch has never flown, and no lob has ever been thrown before a robot release.
- do:
  - Rehearse with `/skills/nominate` (the chained walk) at Dwell 0.45 on the loaded Jetson; every cell inside the landing mark must be admissible.
  - Rung 1, two Balls, robot empty: lob one, and lob the second the moment the first lands in the Cup, so it lands at least 0.52 s after the robot's release (a lob released before that Catch is too early). 5 pairs.
  - Rung 2, two Balls kept going in that rhythm: aim for 10 chained Catches in a row.
  - Rung 3, three Balls, robot empty at the start.
- pass: rung 1: in at least 3 of 5 pairs the second lob is caught after the first Ball's release and the two Balls do not touch.
- record: per pair the chain code logged, whether the Balls touched, and where the owner stood and lobbed.
- minutes: 25

## Progress

- 2026-12-14: 2026-12-14: policy, plan instant and lateral offsets built on offline/3b2h-chained-catch behind human_exchange_chained (default off). The chain cannot fire on the node yet: the previous Ball's executor is still live at the next lob's plan instant. The executor hand-off is the next unit.
- 2026-12-15: 2026-12-15: built and gated on offline/3b2h-chained-catch (full gate PASS on 04133f37, one audit pass applied). Unflown. The rehearsal walk plans 101 of 162 cells: lobs landing 0.52 to 0.53 s after the release are refused nearly everywhere (a hole at the lead table's switch), and at solve latency 0.150 s those landing 0.45 to 0.50 s lose their joined Throw back.
- 2026-12-15: 2026-12-15: lead rule re-derived, then the seam artefact fixed (I-PLAN-20) on offline/3b2h-seam, full gate PASS, one audit pass, unflown. Earliest chained lob 0.515 s after the release at the slowest solve (0.445 s at 0.08 s). Walk 486 of 540 cells at Dwell 0.40, 0.45 and 0.70; all refusals at solve latency 0.150 s. Fly offline/3b2h-seam, not offline/3b2h-chained-catch.
