---
id: IDEA-37
kind: idea
title: Wait and Catch already tilted toward the human in joined mode
status: inbox
created: '2026-12-14'
updated: '2026-12-13T22:21:06Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: decision
radius: cross-cutting
area: skill-stack
blocked_by: []
links:
- map/feature-joined-exchange-throw-the-throw-back-is-committed-with-the.md
- map/feature-shorter-time-in-the-cup-for-the-joined-throw-by-parameter.md
- logbook/2026-12-13-sitting-debrief-4.md
parent: human-partner-juggling
filed_by: claude
night_skip: waiting-trigger
night_skip_on: '2026-12-15'
night_skip_note: Offline result written 2026-12-14; it recommends stepping the Dwell at Level first (FEAT-85). Reopens after that flight.
---

The owner's idea of 2026-12-13: in joined mode, wait and Catch with the Platform already tilted toward the human, so it need not tilt as far between the Catch and the Throw.

## Offline result (2026-12-14)
- The shortest planable Dwell falls from 0.35 s at Level to 0.28 s at 4 deg, 0.24 s at 6 deg and 0.18 to 0.20 s at 8.6 deg.
- The Cup axis colinear with the incoming lob is about 10 deg, toward the human (the angle of IDEA-34).

## Cost
- Joined mode refuses any held Tilt today in three places, among them `EXCHANGE_JOINED_TILTED`.
- It needs about 5 code sites and amendments to the invariants I-EXCH-2 and I-LEVEL-5.
- The Segment's tail must end at the held Tilt. Otherwise each next lob waits about 1.0 s for the Platform to tilt again.

## Recommendation
Step the Dwell parameter at Level first (FEAT-85). Build the pre-tilt only if more time is wanted.
