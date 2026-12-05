---
title: "Night Shift 2026-12-05: 0 merged, 1 held (BUG-173, TKT-123 built), 0 new questions, 4 skipped"
type: process
date: 2026-12-05
status: complete
phase: "night-shift"
subsystem: tooling
files_changed:
  - docs/night-shift/2026-12-05.md
---

# Night Shift 2026-12-05

Report: [docs/night-shift/2026-12-05.md](../docs/night-shift/2026-12-05.md).

- Delta of 5 Items: 1 answered (TKT-123), 3 changed by the 2026-12-04 Sitting sheet (FEAT-72, FEAT-76, IDEA-16), 1 new (FEAT-77).
- Held: BUG-173, resumed on TKT-123 option 1. Main was merged into the held branch, where the Item's frontmatter and `docs/project-map.md` conflicted. The Item kept the branch's closure and main's Progress line, and the page was regenerated. `reference_loss.py` now takes its edge per bit (`logbook/2026-12-05-reference-loss-per-bit-edge.md`). The re-audit left 0 findings open. The gate held the branch at (c) only, so it waits on its Sitting.
- Skipped: 4 Items, all `sitting`. FEAT-72, FEAT-76 and IDEA-16 are on the 2026-12-04-robot Sitting sheet. FEAT-77's code merged 2026-12-04, and its A/B is flight-only.
- The API run ended on its first turn (credit balance), so the whole night ran on the Claude subscription (opus).
- Nightly: CLAIMED GREEN 12571/12617 passed, 0 failed, 0 errored, 1 xfailed, 45 skipped 2026-12-05T02:02:01+11:00.
- Cost: 1 Sonnet audit agent. Wall clock 02:46 to 03:18.

**Verification.** 2026-12-05, `night_shift_gate.py --base origin/main --branch night-shift/2026-12-04-BUG-173` (suite `./run_tests.sh --full` in the gate's worktree): at aa9752c5 **HOLD** (c), suite exit 0 in 1367 s, 12617 tests collected at the base and 12621 at the tip.
