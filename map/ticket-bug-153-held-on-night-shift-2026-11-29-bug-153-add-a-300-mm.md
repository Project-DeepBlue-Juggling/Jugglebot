---
id: TKT-114
kind: ticket
title: 'BUG-153 held on night-shift/2026-11-29-BUG-153: add a 300 mm cap to the recovery run, merge as is, or drop?'
status: complete
created: '2026-12-01'
updated: '2026-11-30T21:43:51Z'
owners: []
priority: low
effort: xs
hardware: none
owner: decision
radius: local
area: learner
blocked_by: []
links: []
parent: bug-plant-model-a-release-kind-with-no-rows-rejects-every-row
type: question
---

BUG-153's run-length recovery (your TKT-102 option 1) was brought up to date with main tonight and re-audited. The audit found one gap: a run of five rows that agree with each other is accepted at any size, so five identical stale or stuck-tracker rows a metre off would be learned. The live Memory replay showed no change today, so this is hardening, not a regression.

## Options

1. Add a cap: `LATERAL_RECOVERY_MAX_M` = 0.300 m, a run only forms from rows under it, plus a test that five identical 1 m rows stay rejected. The next night builds it, re-audits, gates and merges on MERGE. The oval's 179 mm offset still recovers.
2. Merge as is: the next night re-gates the branch with the finding accepted.
3. Drop the branch: a cold release kind stays unable to learn an offset past about 130 mm.

## What each answer unblocks

1: a merge the next night if the gate says MERGE. 2: the same, without the cap. 3: the Item reopens without a branch.

Recommendation: 1. The cap costs one constant and one test, and 300 mm is well past the oval's 179 mm and well short of a lost-track row.

## Answer

Agreed. Go with Option 1
