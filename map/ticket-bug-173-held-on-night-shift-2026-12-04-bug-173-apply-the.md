---
id: TKT-123
kind: ticket
title: 'BUG-173 held on night-shift/2026-12-04-BUG-173: apply the audit''s per-bit edge fix, leave it as is for the Sitting, or drop?'
status: complete
created: '2026-12-04'
updated: '2026-12-03T22:05:27Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: hand
blocked_by: []
links: []
parent: bug-a-hand-spinout-detected-leaves-the-hand-homed-so-nothing
type: question
---

BUG-173 is built on night-shift/2026-12-04-BUG-173 from your TKT-121 answer (option 1): a Hand SPINOUT_DETECTED now counts as a reference loss, so the bridge clears `is_homed` and the FAULT exit homes. It is held for a Sitting anyway (it changes the recovery path), and the audit left one behaviour-affecting finding open.

## Open finding

1. The reference-loss watch takes its edge on all the Hand's watched bits together. While a SPINOUT stays latched in the Hand's `disarm_reason`, a MISSING_ESTIMATE that rises later gives no second event.

   The SPINOUT has already cleared the flag, so this misses a loss only if `is_homed` were set true again while the SPINOUT was still latched, that is, a Homing that did not clear errors first. The same masking already exists on main for Legs between MISSING_ESTIMATE and INITIALIZING. The fix: take the edge per bit, with a test.

## Options

1. Apply the per-bit edge fix: the next night makes it with a test, re-audits and gates it; it stays held for the Sitting.
2. Leave it as is: the branch waits only for its Sitting, and `/sitting-debrief` merges it on a pass.
3. Drop the branch.

## What each answer unblocks

1 or 2: the branch is ready for the Sitting in its `## Sitting` section, which `/sitting-debrief` merges on a pass. 3: the Item reopens without a branch.

Recommendation: 1. It is a few lines in one function, and it also closes the existing Leg case, where a drive reboot during a latched MISSING_ESTIMATE would go unseen.

## Answer

Go with Option 1
