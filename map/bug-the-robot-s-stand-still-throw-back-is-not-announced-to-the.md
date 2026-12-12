---
id: BUG-214
kind: bug
title: The robot's stand-still Throw back is not announced to the Tracker, so its own Ball can be promoted to a human Throw
status: inbox
created: '2026-12-12'
updated: '2026-12-12T06:12:26Z'
owners: []
priority: medium
hardware: none
owner: decision
area: tracking
blocked_by: []
links:
- logbook/2026-12-12-human-exchange-throw-back.md
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

The robot's stand-still Throw back (Pattern `human_exchange`) is not announced to the Tracker, so the Tracker can promote the robot's own Ball to a human Throw. The policy's `OWN_THROW` decline is the only guard.

## Findings

- `_release_physics` in `skill_node.py` returns None for a MAGAZINE Throw, so `_maybe_announce` returns early. Only a THROW and a CATCH carrying `then_throw` are announced. (The P4 design note said MAGAZINE releases were announced; that was wrong.)
- The Tracker's shape rule for a human Throw (up at least 2500 mm/s, horizontal at most 1500 mm/s) admits the robot's Throw: about 4.4 m/s up.
- In the sim the policy declined 22 of 22 own events and planned 0. On the robot it is unproven that the Tracker's first event for the Ball arrives inside the decline window.

## Wanted

- Decide whether to announce the MAGAZINE release. It would change the `magazine` Pattern too, so it needs its own gate run.
- Until then, the first flight watches for any `HUMAN-CATCH-PLANNED` line after a Throw back.

## Progress

- 2026-12-12: Sitting 2026-12-12: the Tracker reported the robot's own Throw back as a human lob 14 times; the skill's OWN_THROW window declined all 14 (first event 1.44 to 1.50 s in, about 0.9 s margin). No Catch was planned on an own Ball. The seated Ball seen during the PRE also becomes a phantom track.
