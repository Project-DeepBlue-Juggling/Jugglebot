---
id: BUG-177
kind: bug
title: GUI no longer shows the records and the total drop count
status: complete
created: '2026-12-03'
updated: '2026-12-02T22:31:12Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: gui
blocked_by: []
links:
- logbook/2026-12-03-gui-records-drop-count.md
filed_by: claude
---

Owner report at the debrief of the Sitting of 2026-12-02: the records and the total drop count were missing from the GUI during the Sitting. The owner wants them back.

## Progress

- 2026-12-03: Fixed 2026-12-03: the GUI process (running since 2026-11-23) held a records parser older than the columns_rotating Pattern, so /api/records answered 500 against the current ledger. The GUI now re-loads the parser when records.py changes. The running GUI must be restarted once.
