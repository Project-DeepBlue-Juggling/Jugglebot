---
id: BUG-172
kind: bug
title: 'Map app frontend: three drawer tests fail in the app suite (DrawerRoute, DrawerIds)'
status: inbox
created: '2026-12-01'
updated: '2026-11-30T14:14:33Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: unknown
area: map-app
blocked_by: []
links:
- logbook/2026-11-30-sheet-close-readable-results.md
filed_by: claude
---

Found 2026-12-01 running tools/night_shift_app_suite.sh against ~/night-shift/jugglebot-map (19fa7c9). Typecheck, build and the contract check pass; 'npm run test' fails 3 tests, on fixtures, identically with main's mapkit and with the changed one:

- DrawerRoute.test.tsx: 'a pasted ?item= URL opens the drawer; closing replaces the URL' (expected '/now?item=idea1' to be '/now').
- DrawerRoute.test.tsx: 'with an item open the rail is still in the document and the drawer is a flex child, not fixed'.
- DrawerIds.test.tsx: '?item=IDEA-12 (and idea12, 12) opens the drawer, whose header shows the ID' (no data-testid short-id).

Gate condition (h) for any mapkit branch reads this suite, so a Night Shift branch that touches mapkit would be held on it. Not diagnosed: a real drawer regression, or a test that depends on timing.
