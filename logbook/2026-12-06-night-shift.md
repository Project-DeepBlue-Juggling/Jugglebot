---
title: "Night Shift 2026-12-06 (full walk): 2 merged (BUG-150, BUG-149), 1 held (BUG-180), 0 new questions, 82 skipped, IDEA-30 findings"
type: process
date: 2026-12-06
status: complete
phase: "night-shift"
subsystem: tooling
files_changed:
  - docs/night-shift/2026-12-06.md
---

# Night Shift 2026-12-06

Report: [docs/night-shift/2026-12-06.md](../docs/night-shift/2026-12-06.md).

- Sunday full walk of 92 Items. Every one was re-examined, and 82 skip reasons were rewritten in one batch. Items on the 2026-12-06-robot Sitting sheet now say so.
- Merged: BUG-150 (re-gated on a quiet box after the 2026-12-02 load-flake hold) and BUG-149 (TKT-105 option 1).
- BUG-149 was re-audited against tonight's main, because main had changed `unified_cycle.py` since its last audit (the FEAT-74 tilted-frame work). The audit was clean.
- BUG-149's first MERGE could not land: its no-ff merge conflicted on the generated `logbook/INDEX.md` after BUG-150 merged. The merge was aborted on main, re-merged into the branch, and gated a second time (MERGE).
- Held: BUG-180 (`logbook/2026-12-06-hand-move-to-waits-for-wire-disarm.md`), rated bench-hand and given a `## Sitting` section, so the gate held it at (c).
- IDEA-30, offline over two launches of 2026-11-27: Mocap against encoder FK lags 0.5 ms, and against command FK 14.0 ms. So the Leg lag is about 13.5 ms (agreeing with BUG-151), and the Mocap latency is about 0.5 ms, read as a bound. The findings are on the Item; nothing on the live path changed.
- BUG-181 was not built: its wire check and firmware twin live only on the day Session's `offline/stall-fw56-int` line.
- The API run ended at launch (credit balance), so the whole night ran on the Claude subscription (opus).
- Nightly: CLAIMED GREEN 12608/12654 passed, 0 failed, 0 errored, 1 xfailed, 45 skipped 2026-12-06T02:03:27+11:00.
- Cost: 3 Sonnet agents (2 audits, 1 bag analysis), 4 gate runs. Wall clock 02:46 to about 04:45.

**Verification.** 2026-12-06, `night_shift_gate.py --base origin/main` (suite `./run_tests.sh --full` in the gate's worktree):
- BUG-180 at eb5f325a: **HOLD** (c), suite exit 0 in 1434 s, 12654 tests at the base and 12656 at the tip.
- BUG-150 at a60f9fe3: **MERGE**, suite exit 0, 12654 tests at the base and 12658 at the tip.
- BUG-149 at 6c55ce3e: **MERGE**, suite exit 0 in 1500 s, 12654 / 12662 (did not land).
- BUG-149 at 7277dea0: **MERGE**, suite exit 0 in 1425 s, 12658 / 12666.
