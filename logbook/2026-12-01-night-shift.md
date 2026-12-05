---
title: "Night Shift 2026-12-01: 3 merged (FEAT-75, BUG-162, BUG-164), 5 held, 6 questions, 20 skipped"
type: process
date: 2026-12-01
status: complete
phase: "night-shift"
subsystem: tooling
files_changed:
  - docs/night-shift/2026-12-01.md
---

# Night Shift 2026-12-01

Report: [docs/night-shift/2026-12-01.md](../docs/night-shift/2026-12-01.md).

- Delta of 28 Items: 3 merged through the gate (FEAT-75 in the map app, BUG-162 re-gated after the 2026-11-29 killed run, BUG-164 re-gated once after a generated-file conflict with BUG-162's merge), 5 held (BUG-146, BUG-150, BUG-153, plus BUG-163 and FEAT-31 carried for their Sittings), 20 skipped (8 with new reasons, 12 unchanged).
- Answered holds: TKT-109 applied on BUG-146 (BUG-152's knot-0 test held to a tolerance plus a C2 check); TKT-112 applied on BUG-150, whose re-audit then opened three findings (TKT-115). BUG-153's re-audit opened one (no size cap on the recovery run, TKT-114).
- Six question tickets filed: TKT-114 to TKT-119. BUG-172 (app drawer tests) did not reproduce; findings on the Item, no fix landed.
- Left for a Session: `tools/sitting_times.py` comments still describe minute-only `saved_at` stamps (FEAT-75's audit; the code already reads seconds).
- Nightly: CLAIMED GREEN 12250/12303 passed, 0 failed, 0 errored, 2 xfailed, 51 skipped 2026-12-01T02:03:57+11:00.
- Cost: 8 Sonnet agents; the session ran on the Claude subscription (opus) after the API credit ran out; wall clock 02:46 to 04:08.

**Verification.** Each merge's gate: 2026-12-01, `night_shift_gate.py --base origin/main --branch <branch>` (suite `./run_tests.sh --full` in the gate's worktree): BUG-162 **MERGE**, suite exit 0 in 1440 s; BUG-164 **MERGE**, suite exit 0 in 1389 s; FEAT-75 **MERGE** with the app suite (`night_shift_app_suite.sh`) rc=0 in every step.
