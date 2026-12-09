---
id: BUG-204
kind: bug
title: The final ENDED (MISSED_CATCH) line names the carried skill again, not the lost Catch (BUG-114 regression)
status: inbox
created: '2026-12-10'
updated: '2026-12-09T22:01:03Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- bug-missed-catch-end-line-names-the-empty-carried-throw-not-the
- logbook/2026-12-09-sitting-debrief-2.md
filed_by: claude
---

Found by the debrief of the Sitting of 2026-12-09 (launch 23:12, main). In three ends (skill 46 named 48, 9 named 11, 94 named 96) the final 'ENDED (MISSED_CATCH) at the CATCH: the CATCH of Ball N (skill K)' line names skill K+2, the carried Throw, while the verdict and MISSED-BALL lines name the lost Catch. BUG-114 was closed complete on 2026-11-25 saying the ENDED line already names it. An Empty-start end (skill 8) was right.
