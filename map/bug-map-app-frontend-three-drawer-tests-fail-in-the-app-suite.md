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
night_skip: waiting-trigger
night_skip_on: '2026-12-01'
night_skip_note: Not reproduced at app HEAD 19fa7c9 (17 of 17 under load, suite 390 passed); findings on the Item. Reopens when the drawer tests fail again.
---

Found 2026-12-01 running tools/night_shift_app_suite.sh against ~/night-shift/jugglebot-map (19fa7c9). Typecheck, build and the contract check pass; 'npm run test' fails 3 tests, on fixtures, identically with main's mapkit and with the changed one:

- DrawerRoute.test.tsx: 'a pasted ?item= URL opens the drawer; closing replaces the URL' (expected '/now?item=idea1' to be '/now').
- DrawerRoute.test.tsx: 'with an item open the rail is still in the document and the drawer is a flex child, not fixed'.
- DrawerIds.test.tsx: '?item=IDEA-12 (and idea12, 12) opens the drawer, whose header shows the ID' (no data-testid short-id).

Gate condition (h) for any mapkit branch reads this suite, so a Night Shift branch that touches mapkit would be held on it. Not diagnosed: a real drawer regression, or a test that depends on timing.

## Findings (2026-12-01)

- Not reproduced by the Night Shift at app HEAD 19fa7c9: the two drawer test files passed 17 of 17 alone, and 17 of 17 beside eight busy-loop processes (slowest test 1.3 s).
- The full frontend suite passed 390 with 1 skipped and the typecheck was clean; the same HEAD's app suite log from the FEAT-63 night also shows 390 passed. No recent commit touches the drawer code.
- Likely cause, unconfirmed: the tests chain async steps of 0.3 to 1.3 s each under testing-library's 1000 ms `waitFor` default, so a heavily loaded box can time one out.
- Candidate fix, not landed: `configure({ asyncUtilTimeout: 5000 })` in `frontend/src/setupTests.ts`. If it fails again, note the load average and which wait timed out.
