---
title: "Night Shift 2026-12-04: 1 merged (IDEA-33), 1 held (BUG-173), 1 question, 16 skipped"
type: process
date: 2026-12-04
status: complete
phase: "night-shift"
subsystem: tooling
files_changed:
  - docs/night-shift/2026-12-04.md
---

# Night Shift 2026-12-04

Report: [docs/night-shift/2026-12-04.md](../docs/night-shift/2026-12-04.md).

- Delta of 19 Items: 5 new, 10 changed by the 2026-12-03 day work, 2 answered (TKT-121, TKT-122), 1 carried (BUG-173), plus IDEA-33 reached through TKT-122.
- Merged: IDEA-33, from TKT-122 option 1. Main was merged into the held branch, where the Item's frontmatter and two generated pages conflicted. The Item kept the branch's closure and both body sections. Both audit fixes are in `mapkit/sheet.py`: the rule reads each action, and a tee path cannot start with a dash.
- Held: BUG-173, from TKT-121 option 1. A Hand SPINOUT_DETECTED is now a reference loss in `reference_loss.py`. The audit left one behaviour-affecting finding open (the edge is taken on the OR of the bits), so TKT-123 asks about the per-bit fix. The branch also waits on its Sitting.
- Skipped: 16 Items, 14 waiting on a Sitting. BUG-79 is the owner's Session's; BUG-74 waits on input shaping (IDEA-27).
- The API run ended on its first turn (credit balance), so the whole night ran on the Claude subscription (opus).
- Nightly: CLAIMED GREEN 12559/12605 passed, 0 failed, 0 errored, 1 xfailed, 45 skipped 2026-12-04T02:01:01+11:00.
- Cost: 2 Sonnet audit agents. Wall clock 02:46 to 03:52.

**Verification.** 2026-12-04, `night_shift_gate.py --base origin/main --branch night-shift/2026-12-03-IDEA-33` (suite `./run_tests.sh --full` in the gate's worktree): at 6f169b34 **MERGE**, suite exit 0 in 1400 s, 12605 tests collected at the base and 12607 at the tip. Also 2026-12-04, `night_shift_gate.py ... --branch night-shift/2026-12-04-BUG-173`: at ab568e34 **HOLD** (b, c, g), suite exit 0 in 2707 s. And 2026-12-04, `night_shift_app_suite.sh --app <app-clone> --mapkit .` on the IDEA-33 branch: exit 0.
