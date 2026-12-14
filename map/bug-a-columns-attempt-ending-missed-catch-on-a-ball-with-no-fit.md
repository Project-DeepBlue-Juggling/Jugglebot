---
id: BUG-225
kind: bug
title: A Columns Attempt ending MISSED_CATCH on a Ball with no Fit books no Throw and no drop (102/102, not 102/103)
status: complete
created: '2026-12-13'
updated: '2026-12-14T16:06:08Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- map/sheets/2026-12-13-robot-2.yaml
- logbook/2026-12-15-lost-ball-after-release-drop-is-booked.md
filed_by: claude
---

Sitting 2026-12-13 (sheet 2), Attempt 3 (launch_2026-12-13_3 line 467): the CATCH of Ball 2 (skill 103) found the Cup EMPTY, the lost Ball had 'tracker last fit: NO FIT', and the ENDED line, the ledger row and the drop counter all omit it. Attempt 2's lost Ball (with a Fit) was booked.

Counted only if missed_catch_drops (executor.py:7365) finds the row in _pending_outcomes; the release-evidence drop (executor.py:7525-7615) removes an unconfirmed row and books nothing. Suspected, not confirmed: the bag would show whether the Ball left the Cup.

Also seen: the release offset stepped +25 ms at Throw 98 (from -7 to +18 ms), three Throws before the lost Ball, and 13 of the 19 Landings of 40 mm or more fell in Throws 79-101.
