---
id: BUG-150
kind: bug
title: ODrive Charts' Throw/Catch markers disappear for future events
status: complete
created: '2026-11-27'
updated: '2026-12-01T16:28:46Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: unknown
area: gui
blocked_by: []
links:
- logbook/2026-11-28-chart-markers-for-future-events.md
filed_by: harrison
---

This should not happen. The Throw/Catch blue/pink arrows and lines should always be visible on all charts with the appropriate zoom level

Filed from the Robot tab at 2026-11-27T17:39:52+11:00.

## Progress

- 2026-11-28: Night Shift 2026-11-28: held on night-shift/2026-11-28-BUG-150: gate suite red on main's own BUG-154 test plus one load flake, not this change; 0 audit findings open
- 2026-11-29: Night Shift 2026-11-29: held on night-shift/2026-11-28-BUG-150: whole-recording markers with no capture selected, per TKT-108; 2 small audit findings open, not gated; unblocked by TKT-112
- 2026-12-01: Night Shift 2026-12-01: held on night-shift/2026-11-28-BUG-150: TKT-112 fixes applied, 3 new audit findings open, not gated; unblocked by TKT-115
- 2026-12-02: Night Shift 2026-12-02: held on night-shift/2026-11-28-BUG-150: TKT-115 fixes applied, 0 findings open; gate suite red on two load-timing tests outside this change; unblocked by the next night's gate
