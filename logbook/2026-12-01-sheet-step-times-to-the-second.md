---
title: "Map app: a Sitting sheet step is stamped to the second (FEAT-75)"
type: feature
date: 2026-12-01
status: complete
phase: "night-shift"
subsystem: map-app
files_changed:
  - "jugglebot-map: frontend/src/pages/NextSitting/today.ts"
  - "jugglebot-map: frontend/src/pages/NextSitting/today.test.ts"
  - "jugglebot-map: frontend/src/pages/NextSitting/NextSitting.tsx"
  - "jugglebot-map: server/app.py"
  - "jugglebot-map: tests/test_sheets.py"
---

# Sitting sheet step times to the second (FEAT-75)

**What and why.** The map app stamped a Sitting sheet step's `saved_at` to the minute, so `tools/sitting_times.py` (which already reads `HH:MM:SS`, with a 1 s slack instead of 60 s) could not tell apart steps saved in the same minute. The app now sends `HH:MM:SS` for a step save (`localTimeSeconds` in `today.ts`, used by the sheet's `onSaveStep`), and the step endpoint accepts `HH:MM` or `HH:MM:SS` and refuses anything else. A Sitting result keeps `HH:MM`: its `## Sitting result (<date> HH:MM)` heading is read by mapkit and the Night Shift report, so that endpoint is unchanged. mapkit needs nothing (`saved_at` is a free string there).

**Verification.**
- New tests: `tests/test_sheets.py::test_save_step_keeps_seconds_and_refuses_a_malformed_time` (the old `^\d{2}:\d{2}$` check returns 422 for `10:05:42`, so it fails without the change) and `frontend/src/pages/NextSitting/today.test.ts` (`localTimeSeconds` does not exist without the change).
- 2026-12-01, `night_shift_nonet.sh tools/night_shift_app_suite.sh --app ~/night-shift/jugglebot-map --mapkit . --log D/app-FEAT-75.log` on the committed app branch: every step rc=0 (pytest, upstream-name check, lint, typecheck, vitest, build, contract check).
- Whether the step times read right in the live app needs a saved step on the next Sitting sheet.
