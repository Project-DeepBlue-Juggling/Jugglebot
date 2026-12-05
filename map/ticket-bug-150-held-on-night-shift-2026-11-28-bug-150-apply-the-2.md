---
id: TKT-115
kind: ticket
title: 'BUG-150 held on night-shift/2026-11-28-BUG-150: apply the audit''s 3 fixes, apply 2 of them, merge as is in your Session, or drop?'
status: complete
created: '2026-12-01'
updated: '2026-11-30T21:27:44Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: gui
blocked_by: []
links: []
parent: bug-odrive-charts-throw-catch-markers-disappear-for-future-event
type: question
---

BUG-150 has your TKT-112 fixes tonight: the span scan retries when the replay source arrives late, and the fallback test checks its key. The re-audit then left three findings open, so the branch is held again and was not gated.

## Open findings

1. A small leftover flag: if replay ends right after the scan found no source, the retry flag stays set. It does nothing today. The fix clears it when leaving replay.
2. Selecting an IMU capture narrows the scan to that capture, so the ODrive charts lose every marker outside it. Your TKT-108 answer (every marker in the visible window) then holds only with no capture selected. The fix always scans the whole recording, which also covers the IMU charts, and drops the per-capture scan.
3. The wiring is pinned only by tests that read the source text. The fix drives the module under node with a stub replay source, or moves the scan choice into a small helper the harness can call.

## Options

1. Apply all three: the next night makes the changes, re-audits, gates and merges on MERGE.
2. Apply 1 and 2 only, and accept source-text tests for the wiring.
3. Merge as is in your Session, with the GUI open to look at a replay.
4. Drop the branch.

## What each answer unblocks

1 or 2: a merge the next night if the gate says MERGE. 3: your Session merges. 4: the Item reopens without a branch.

Recommendation: 2. Finding 2 is a real gap against your answer and its fix is simpler code; finding 3 needs a page stub that costs more than the risk it covers. Look at one replay afterwards: whether the markers look right needs eyes.

## Answer

I agree with your recommendation: go with Option 2
