---
id: TKT-120
kind: ticket
title: 'BUG-153 held on night-shift/2026-11-29-BUG-153: apply the audit''s 3 test fixes and merge, merge as is, or drop?'
status: complete
created: '2026-12-02'
updated: '2026-12-01T21:24:07Z'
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

BUG-153 now has your TKT-114 cap: a recovery run forms only from rows under 300 mm on both axes, five identical 1 m rows stay rejected, and the oval's 179 mm offset still recovers. The re-audit found that the cap weakened two older tests, so the branch is held again and was not gated.

## Open findings

1. The "four agreeing rows then a wild one" test uses a 450 mm wild row, which the cap now rejects first, so nothing tests a wild row inside the cap restarting the run. The fix uses a wild row inside the cap.
2. The warm-kind test alternates rows at plus and minus 300 mm; every second one is now past the cap, so the test passes on the cap, not on the rows disagreeing. The fix alternates plus and minus 200 mm.
3. The test of a row at exactly 300 mm relies on floating-point rounding. The fix builds the row from the innovation directly.

## Options

1. Apply all three: the next night changes only the tests, re-audits, gates and merges on MERGE.
2. Merge as is: the next night gates it with the findings accepted.
3. Drop the branch.

## What each answer unblocks

1 or 2: a merge the next night if the gate says MERGE. 3: the Item reopens without a branch.

Recommendation: 1. All three are test-only changes; the code the cap added is unchanged, and the tests are what keep the wild-row rule honest.

## Answer

I'm happy to go with your recommendation. Go with Option 1
