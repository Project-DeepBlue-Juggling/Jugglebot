---
id: BUG-186
kind: bug
title: The hop (first Throw of Ball 1) lands about 44 mm and 47 mm off every Attempt and writes no Memory row, so it never learns
status: inbox
created: '2026-12-06'
updated: '2026-12-06T05:47:46Z'
owners: []
priority: high
area: learner
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
---

The hop (the first Throw of Ball 1 of every Attempt) lands on a fixed offset, scatter small, and writes no Memory row, so the Learner can never correct it. It is the dominant early killer of fed Columns.

## Measured (Sitting 2026-12-06 robot-2, 19 fed Columns Attempts)
- First-Throw mean offset (+44, -47) mm, scatter (16, 11) mm; every later Throw has mean (+0.3, -1.6) mm. Rotating Columns: (+25, -35) mm. The earlier Sitting of the day: (+24, -30) mm.
- With a first-Throw error of 70 mm or more, 6 of 10 Attempts were lost at Throw 1; under 70 mm, 0 of 10 (one-sided Fisher p 0.005).
- It lost 6 of 19 non-fault ends (32 %). Fixed Columns ends fell at 9.4 per 100 Throws in the first 8 Throws against 2.4 in the earlier Sitting.
- `HOP-COMMAND` is a model-only correction (`executor._hop_command`, queries `learner.model_command`, writes no row); its y part sits at the 30 mm clip in 13 of the first 17 Attempts.

## Wanted
- Owner approved (2026-12-06): let the hop write a Memory row in its own context so its offset is learned.

## Open owner question
The outward Catch authority is 15 mm against 35 mm inward. A +44 mm offset leaves about 29 mm after the clamp, which the Cup rim does not forgive; the clamp is the common mechanism in 9 of the 19 fed ends. Widen it for Throw 1 only, or leave it once the hop learns?

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`. Related: BUG-178.
