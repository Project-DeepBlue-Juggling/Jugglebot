---
id: BUG-224
kind: bug
title: Nomination and offline gates plan the stepped Hand release while the robot flies continuous
status: complete
created: '2026-12-13'
updated: '2026-12-14T16:02:15Z'
owners: []
priority: high
effort: s
hardware: none
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-13-sitting-debrief.md
- logbook/2026-12-13-exchange-reach-and-release-shape-parity.md
- logbook/2026-12-15-skills-gate-release-shape-one-parser.md
filed_by: claude
---

Found at the Sitting of 2026-12-13: the joined exchange rehearsal was refused on the robot after a green offline gate.

The launch default is the continuous release (release_acc_step false, 2026-12-05). SegmentConfig's module default is stepped, and the design probes, tests/motion/test_joined_exchange.py and the sim gate never set the shape.

On main, nominate.walk_exchange calls plan_magazine with cfg None, so the MAGAZINE nomination also checks stepped.

Fix: one source for the release shape in every offline check, and a test that runs each nominate string at the launch default and asserts success.

## Progress

- 2026-12-13: 2026-12-13: main now tests each nominate string at the launch file's release shape. plan_magazine ignores its cfg, so the stand-still nomination never differed. The joined walk's half is on the held branch.
