---
id: BUG-230
kind: bug
title: 'Columns ends ABORTED_NO_RELEASE when the Ball was lost at the Catch before: the Catch verdict abstains on SEATED samples left by the previous Ball'
status: inbox
created: '2026-12-14'
updated: '2026-12-14T09:49:03Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-14-sitting-debrief.md
filed_by: claude
---

At the Sitting of 2026-12-14 two fed Columns Attempts ended `ABORTED_NO_RELEASE` ("throw 21/21 never left the hand", "throw 32/40 never left the hand"; launch log lines 389 and 683).

Neither was a stuck Ball: the Ball had been lost at the Catch before (throw 19 landed (+91, -115) mm off, throw 28 landed (-216, +44) mm off after a mid-air collision). The Catch verdict abstained on SEATED samples left in the Cup history by the previous Ball, so the schedule asked an empty Cup to throw.

The end should read MISSED_CATCH with the lost Ball named. Same family as the liveness work of I-CATCH-10 (BUG-183, BUG-204) and the wording of BUG-187. Evidence: scratch `deb9/turned-diag.md`, last section.
