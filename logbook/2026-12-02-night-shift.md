---
title: "Night Shift 2026-12-02: 1 merged (BUG-165), 2 held, 1 question, 7 skipped; all six answered tickets acted on"
type: process
date: 2026-12-02
status: complete
phase: "night-shift"
subsystem: tooling
files_changed:
  - docs/night-shift/2026-12-02.md
---

# Night Shift 2026-12-02

Report: [docs/night-shift/2026-12-02.md](../docs/night-shift/2026-12-02.md).

- Delta of 11 Items, six of them answered tickets (TKT-114 to TKT-119), each acted on through its parent.
- Merged: BUG-165 (TKT-116 option 1, the one-rung re-aim walk test re-pinned at the 5200 default with a 0.02 tolerance). Its first gate run held at (g) because the owner-none re-rating rode only on the branch; the same rating was written on `main`, `main` merged into the branch, and the re-gate said MERGE.
- Held: BUG-150 (TKT-115 option 2 applied, 0 findings open) on two timing-sensitive tests outside the change, red while the night's own unit tests loaded the box; BUG-153 (TKT-114's 300 mm cap built) on three test-strength findings the cap exposed in older tests (TKT-120).
- Map only: BUG-166 (TKT-117, firmware: frozen-path, re-rated bench-hand), BUG-170 (TKT-118: a new Sitting section for more Columns Attempts), IDEA-32 (TKT-119's question answered in the report from the 2026-12-01 ladder work; skip moved to sitting), FEAT-74 (P7 is the Sitting), BUG-160 (skip note rewritten for the aim learner).
- Lesson for the protocol's runner: run no scoped unit tests while a gate suite is running; the gate's wall-clock tests flake under that load.
- Nightly: CLAIMED GREEN 12493/12541 passed, 0 failed, 0 errored, 2 xfailed, 46 skipped 2026-12-02T02:04:01+11:00.
- Cost: 8 Sonnet agents; the session ran on the Claude subscription (opus) after the API credit ran out; wall clock 02:46 to 04:25.

**Verification.** 2026-12-02, `night_shift_gate.py --base origin/main --branch <branch>` (suite `./run_tests.sh --full` in the gate's worktree): BUG-165 at eb9d40c9 **MERGE**, suite exit 0 in 1363 s (collected 12542 base and tip); BUG-165 at 9124b117 HOLD [g] only, suite exit 0 in 1378 s; BUG-150 at 70108c43 HOLD [a], suite exit 1 in 1890 s (2 failed, 12469 passed).
