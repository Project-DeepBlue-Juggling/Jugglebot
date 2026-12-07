---
title: "Night Shift 2026-12-07: 1 merged (BUG-189), 0 new held, 0 new questions, 18 skipped; nightly RED filed as BUG-191 and BUG-192"
type: process
date: 2026-12-07
status: complete
phase: "night-shift"
subsystem: tooling
files_changed:
  - docs/night-shift/2026-12-07.md
---

# Night Shift 2026-12-07

Report: [docs/night-shift/2026-12-07.md](../docs/night-shift/2026-12-07.md).

- Delta of 19 Items, most changed by the 2026-12-06 debriefs. 11 have fixes on the day Session's held branch `offline/fixes-2026-12-06-int`, so they were skipped with reasons naming that branch.
- Merged: BUG-189 in the map app (`logbook/2026-12-07-inbox-card-leads-with-the-item-id.md`). An Inbox card's header leads with the Item ID pill, and the kind shows once.
- BUG-190 was branched and then dropped before any code: on main the Hop release kind and its 70 mm cap do not exist yet (they are only on the held branch), and the probe reads only v1 Memory files. It is skipped `waiting-trigger`.
- IDEA-34 has a feasibility note: effort l, robot. It builds on FEAT-74 and BUG-176, and its offline first step is the Cup-axis residual read.
- Nightly RED, 2 failures, both filed:
  - BUG-191: the ticker claim test's stamp is computed at collection, so a run that straddles 02:30 reads STALE. It is a never-list test, so a day Session fixes it.
  - BUG-192: the trapped-marker WARN test passed 6 of 6 tonight on main and on the held branch. The probable cause is a wall-clock staleness check expiring under load.
- The API run ended at launch (credit balance), so the whole night ran on the Claude subscription (opus).
- Nightly: CLAIMED RED 12922/12975 passed, 2 failed, 0 errored, 1 xfailed, 50 skipped 2026-12-07T02:00:57+11:00.

**Verification.** 2026-12-07:
- `night_shift_nonet.sh tools/night_shift_app_suite.sh --app ~/night-shift/jugglebot-map --mapkit . --log D/app-BUG-189.log` on jugglebot-map c5f0552: EXIT=0. pytest gave 144 passed and 3 skipped; vitest gave 392 passed and 1 skipped; lint, typecheck, build and the contract check all passed.
- `night_shift_gate.py --app-repo ~/night-shift/jugglebot-map --branch night-shift/2026-12-07-BUG-189 --item BUG-189`: **MERGE**.
- `night_shift_nonet.sh python -m pytest -q -p no:cacheprovider tests/ros/test_ball_tracker_trapped_warn.py`: 6 passed on main 81d8c012, and 6 passed on `origin/offline/fixes-2026-12-06-int` in a detached worktree.
