---
id: TKT-126
kind: ticket
title: 'BUG-196 held on night-shift/2026-12-10-BUG-196: merge as is, keep it for your Session, or drop?'
status: complete
created: '2026-12-10'
updated: '2026-12-09T22:51:22Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: skill-stack
blocked_by: []
links: []
parent: bug-after-clear-errors-on-a-guard-only-latch-the-state-machine
type: question
---

## Context

The Night Shift of 2026-12-10 built BUG-196's fix on `night-shift/2026-12-10-BUG-196`: when a Guard-only Fault's latch clears, the machine resumes ACTIVE only if all six Legs read Closed-loop; otherwise it publishes ERROR, disarms on a tick of its own and takes the real-fault exit (BOOT, or the exit Stow). The full suite passed on the branch tip (exit 0, 13015 tests collected against 13011 on main) and the audit left no behaviour finding open.

The gate held it at (g) only: the Item was filed with `owner: hands`, and the night re-rated it `owner: none` because nothing physical is needed to build or test it offline. The gate does not merge on a rating the night changed by itself. Main now carries the same rating, so a re-gate will pass (g).

## Options

- **A. Merge as is (recommended).** The next night re-gates the branch with main merged in and merges it on MERGE. The fix flies at the next Sitting whenever a Guard latch clears; nothing else changes.
- **B. Keep it for your own Session.** Rate it back to `owner: hands`; the branch stays for you to merge or fly by hand.
- **C. Drop it.** The night removes its claim and leaves the Item open; you delete the branch.

Recommendation: A. The change only stops a resume onto Idle Legs, the case seen on 2026-12-07, and leaves a Closed-loop resume exactly as before.

## Answer

Agreed. Go with Option A
