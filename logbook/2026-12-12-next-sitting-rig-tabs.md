---
title: "Map app: Next Sitting picks a rig with tabs and a waiting-Items pill; past sheets sit behind Past Sittings"
type: feature
date: 2026-12-12
status: complete
phase: "map app"
subsystem: map-app
files_changed:
  - mapkit/sheet.py
  - tests/sim/test_mapkit_sheet.py
  - "jugglebot-map: frontend/src/pages/NextSitting/NextSitting.tsx"
  - "jugglebot-map: frontend/src/pages/NextSitting/rigs.ts"
  - "jugglebot-map: frontend/src/pages/NextSitting/RigSheets.test.tsx"
  - "jugglebot-map: frontend/src/pages/NextSitting/SheetPage.test.tsx"
  - "jugglebot-map: frontend/src/api/schemas.ts"
  - "jugglebot-map: frontend/src/ui/KeyboardShortcutsDialog.tsx"
  - "jugglebot-map: server/app.py"
  - "jugglebot-map: tests/test_sheets.py"
---

# Next Sitting: rig tabs, waiting-Items pills, Past Sittings

**What and why.** The Next Sitting page chose a sheet from one native select that listed every sheet (32 by 2026-12-12) grouped by rig, so the bench sheets sat at the bottom of a long scroll. The owner only ever opens a rig's newest sheet. Four prototypes were built on the real route (jugglebot-map branch `prototype/sitting-picker`, local only). The owner chose rig tabs, and asked for a pill above each tab instead of the "no sheet" lines.

- **A rig's new Sitting** is its newest sheet until the debrief closes its results (`closed.at`, written by `close_sheet`). Only a rig with a new Sitting has an enabled tab. The page opens a Sitting in progress first, then the newest new one.
- **The pill** above each tab counts that rig's Runbook rows. On a rig with no sheet the pill is amber and copies `/sitting-sheet <rig>`.
- **Past Sittings (N)** opens a dialog with every sheet, newest first, and a rig filter. Each sheet carries a status: Debriefed, Never flown, Not debriefed, Ready, In progress, or Flown, awaiting debrief. A past sheet opens under an amber banner that has a way back.
- **mapkit:** `list_sheets` rows carry `closed_at` (new `closed_at(results)`). The app's `/sheets` defaults it to null for an older mapkit. A closed sheet's payload skips the live `check_sheet` against today's Items. That check only said the sheet was old, and it cost about 2 s per load. The closed flag is in the payload cache key.

**Verification.**
- 2026-12-12, `flock /tmp/jugglebot-tests.lock python -m pytest -q tests/sim/test_mapkit*.py tests/sim/test_sitting_debrief_protocol.py`: **342 passed**. The scoped set was chosen by `grep -rn "mapkit.sheet\|from mapkit import sheet"`, whose readers are `mapkit/sitting.py`, `tests/sim/test_mapkit_sheet.py` and `tests/sim/test_sitting_debrief_protocol.py`. The new test is `test_list_sheets_closed_at`.
- 2026-12-12, app commit 795053f, with `MAPKIT_SRC` set to this change's tree: `python -m pytest -q` gave **153 passed** (new: `test_a_closed_sheet_lists_its_close_time_and_skips_the_live_check`). `npx eslint . --max-warnings 0` and `npx tsc -b --noEmit` were clean, `npx vitest run` gave **398 passed, 1 skipped**, and `scripts/check_no_upstream_name.sh` was clean.
- 2026-12-12, headless Chromium against the new server on :8766 with real `map/sheets`: Robot 12 Dec is new, and Bench leg and Bench hand are disabled with amber "1 Item waiting" pills. The dialog lists 32 sheets. A debriefed sheet (10 Dec) loaded in 118 ms with no stale banner, and no console errors appeared.
