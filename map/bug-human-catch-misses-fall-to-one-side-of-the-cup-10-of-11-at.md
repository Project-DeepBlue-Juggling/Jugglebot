---
id: BUG-210
kind: bug
title: 'Human Catch misses fall to one side of the Cup: 10 of 11 at the Sitting of 2026-12-11'
status: complete
created: '2026-12-11'
updated: '2026-12-14T09:48:52Z'
owners: []
priority: medium
effort: m
hardware: none
owner: none
radius: local
diagnosis: unknown
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-11-sitting-debrief.md
- idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand
filed_by: claude
---

Of the 11 missed human Throws on 2026-12-11, ten had the Ball 45 to 207 mm to the same side of the Cup (toward azimuth 126 deg, across the Tilt direction), at Level and at every Tilt. Seven were rim strikes or edge cases (51 to 79 mm from the Cup centre) and four were aim misses (157 to 207 mm). The Fit error at plan time does not separate them: 54 mm median for misses, 58 mm for Catches.

Not known: whether the flight curves late, the Fit is biased, or the learned Landing correction leaves a one-sided error. An offline study of the two bags (2026-12-10 and 2026-12-11) can tell: compare the Fit at plan time, the last Fit and the measured crossing for every lob, by direction.

Numbers: the bag unit's table in the debrief entry.

## Progress

- 2026-12-11: Closed 2026-12-11, premise withdrawn by the offline study (136 lobs, 17 misses, both bags): no aim misses (the 157 to 207 mm were rebounds; all 17 arrived 40 to 89 mm from the Cup seat) and not one-sided (the two Sittings' misses sit on opposite sides). Misses are the lobs whose plan-time Fit scatters most (56 mm against 29 mm). No small fix gains a Catch.
- 2026-12-14: 2026-12-14: over 124 human Catches in the bags of 2026-12-13 and 2026-12-14, Balls arriving at y below -20 mm in the Platform frame missed 10 of 22 against 10 of 102 elsewhere. A fixed pillar stands on that side of the Cup, so part of these rim strikes are probably pillar strikes (see the Bug filed 2026-12-14).
