---
title: "Next Sitting: a Step marked Done no longer reopens and closes again while its save is in flight (BUG-206)"
type: bugfix
date: 2026-12-10
status: complete
phase: map-app
subsystem: map-app
related_items: [BUG-206]
files_changed:
  - jugglebot-map:frontend/src/api/hooks.ts
  - jugglebot-map:frontend/src/pages/NextSitting/SheetPage.test.tsx
  - jugglebot-map:server/app.py
  - jugglebot-map:tests/test_sheets.py
---

# Next Sitting: a Step marked Done no longer reopens and closes again while its save is in flight (BUG-206)

## What and why

The owner's report: a Step marked Done folds, a few seconds later unfolds, then folds again, so the
page jumps. Reproduced with a headless browser against a copy of the live server on the loaded Jetson
(Steps clicked Done 3 s apart): Step 7 folded at 37.0 s, unfolded at 72.2 s when Step 6's answer
landed, and folded at 72.9 s when its own answer landed. Two causes, one amplifying the other.

- **Client (the bug).** The page patched the sheet cache when a save was made, then overwrote the
  cache's results with each POST's answer. An earlier save's answer knows nothing of a later Step, so
  it unfolded the later Step until that Step's own answer came. A sheet read the server answered before
  the save was written (an SSE refetch, a tab coming back) did the same. Now the saves still in flight
  are an overlay that `useSheet` lays on whatever the cache holds, in the order they were made, never a
  cache write, so nothing landing in the cache can undo them; a refused save drops out of the overlay,
  which is the rollback. A save's answer also drops any sheet read still in flight, which may predate
  the write.
- **Server (the amplifier).** The sheet payload's cache was keyed on the results file too, so every
  save threw it away and the next read re-ran the live sheet check, which parses every sheet file
  (84 of them) with the pure-Python YAML loader: 5 to 50 s on the loaded box, holding the store lock,
  so the next save queued behind it and landed after the operator's next click. The slow part is now
  keyed without the results files (every other sheet file is keyed explicitly, since the check reads
  them all), and the results are read fresh on every request (about 2 ms). A read after a save went
  from 5 to 50 s to 0.6 s.

Ruled out on the way: the git writer's `pull --rebase` and the data clone's auto-pull (neither rewrites
the results file under a reader: the store lock covers the rebase, and the auto-pull is `--ff-only`).

Not fixed here: a save can still wait a few seconds on a loaded box behind the Runbook read that every
SSE invalidate triggers (it holds the store lock and also parses every sheet). The page no longer
flickers while it waits.

## Verification

- Frontend, red then green: the two new BUG-206 tests failed on the old `hooks.ts` and pass on the new
  (2026-12-10, `npx vitest run src/pages/NextSitting/SheetPage.test.tsx -t BUG-206`: 2 failed, then 2 passed).
- App gate (2026-12-10, in jugglebot-map `frontend/`: `npm run lint && npm run typecheck && npx vitest run`):
  **394 passed, 1 skipped**; server (`MAPKIT_SRC=~/Desktop/Jugglebot pytest -q`): **148 passed in 102 s**.
  Landed as jugglebot-map 4538d08 and deployed on the Jetson the same morning (health 200; a cached
  sheet read 0.05 s).
- Browser probe on the fixed build, same copy of the live server (Steps 14 to 18 clicked 1.5 s apart,
  answers landing 3 to 4 s late and out of step with the clicks): no Step unfolded.
