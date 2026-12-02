---
title: "Night Shift 2026-12-03: 1 merged (BUG-153), 1 held (IDEA-33), 2 questions, 11 skipped"
type: process
date: 2026-12-03
status: complete
phase: "night-shift"
subsystem: tooling
files_changed:
  - docs/night-shift/2026-12-03.md
---

# Night Shift 2026-12-03

Report: [docs/night-shift/2026-12-03.md](../docs/night-shift/2026-12-03.md).

- Delta of 14 Items. Ten were changed by the 2026-12-02 Sitting's write-backs, three were new (BUG-173, BUG-174, IDEA-33), and one was answered (TKT-120).
- Merged: BUG-153, from TKT-120 option 1. The three test fixes went onto the held branch after merging `main` into it. The Item's frontmatter conflicted (owners and updated) and was resolved by hand before the gate. The re-audit's one finding was refuted on reading: accepted rows between the wild row and the alternating rows empty the run.
- Held: IDEA-33. `mapkit sheet check` now requires a launch step's tee to append. The audit left 2 behaviour-affecting findings open, so the branch was not gated (TKT-122). The app suite passed against the branch.
- Questioned: BUG-173 (TKT-121), whether a Hand SPINOUT_DETECTED should force a Homing. `is_homed` is one flag, so a Homing covers all seven axes.
- Skipped: 11 Items, all waiting on a Sitting. BUG-111's 500 Hz replay needs captures that are only in the live checkout.
- The IDEA-33 scoped tests and the app suite ran while the BUG-153 gate suite was running, which goes against the 2026-12-02 lesson. The gate passed regardless.
- Nightly: CLAIMED GREEN 12509/12558 passed, 0 failed, 0 errored, 2 xfailed, 47 skipped 2026-12-03T02:02:27+11:00.
- Cost: 2 Sonnet audit agents. The session ran on the Claude subscription (opus) after the API credit ran out. Wall clock 02:46 to 03:22.

**Verification.** 2026-12-03, `night_shift_gate.py --base origin/main --branch night-shift/2026-11-29-BUG-153` (suite `./run_tests.sh --full` in the gate's worktree): at 9481cbb9 **MERGE**, suite exit 0 in 1412 s, 12558 tests collected at the base and 12565 at the tip. Also 2026-12-03, `night_shift_app_suite.sh --app <app-clone> --mapkit .` on the IDEA-33 branch: exit 0.
