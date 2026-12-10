---
id: BUG-204
kind: bug
title: The final ENDED (MISSED_CATCH) line names the carried skill again, not the lost Catch (BUG-114 regression)
status: complete
created: '2026-12-10'
updated: '2026-12-10T13:19:41Z'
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
- logbook/2026-12-11-offline-fixes-after-the-adaptive-tilt-sitting.md
filed_by: claude
---

Found by the debrief of the Sitting of 2026-12-09 (launch 23:12, main). In three ends (skill 46 named 48, 9 named 11, 94 named 96) the final 'ENDED (MISSED_CATCH) at the CATCH: the CATCH of Ball N (skill K)' line names skill K+2, the carried Throw, while the verdict and MISSED-BALL lines name the lost Catch. BUG-114 was closed complete on 2026-11-25 saying the ENDED line already names it. An Empty-start end (skill 8) was right.

## Progress

- 2026-12-10: Sitting 2026-12-10: another instance. The ENDED line names the CATCH of Ball 1 (skill 76) and MISSED-BALL names skill 74, while the real loss was the Ball 1 Throw one flight earlier (log Throw 73, landing (+62, -17) mm).
- 2026-12-10: Root cause: the Ball's next Catch is dispatched about 0.16 s before the first verdict, so its own window later fired a second MISSED_CATCH verdict on the same lost Ball and overwrote the end message. Fix on offline/2026-12-10-183 (unflown): one verdict per lost Ball, later Catches resolved by it (I-CATCH-10).
- 2026-12-11: Fixed 2026-12-11 with BUG-183: a Ball that has its verdict gets no second one, and the end message names the Catch that lost it. Unflown.
