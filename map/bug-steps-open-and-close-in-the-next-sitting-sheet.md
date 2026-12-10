---
id: BUG-206
kind: bug
title: Steps open and close in the Next Sitting Sheet
status: complete
created: '2026-12-10'
updated: '2026-12-09T23:52:18Z'
owners: []
priority: medium
effort: m
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: map-app
blocked_by: []
links:
- logbook/2026-12-10-sheet-step-reopen-flicker.md
filed_by: harrison
---

When I mark a Step as complete, it will usually close, then a few seconds later, reopen, then a few seconds later close again. This is annoying as it messes around with the page structure and causes me to lose my spot.

## Progress

- 2026-12-10: Fixed in jugglebot-map 4538d08 (pending saves are an overlay; sheet payload cache no longer keyed on results), deployed 2026-12-10
