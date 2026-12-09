---
title: "Night Shift 2026-12-10: BUG-200 merged; BUG-195 (BUS_OFF latch) and BUG-196 (Guard-only resume) held for the owner"
type: process
date: 2026-12-10
status: complete
phase: "Night Shift"
files_changed:
  - docs/night-shift/2026-12-10.md
---

# Night Shift 2026-12-10

**What.** The unattended run walked a delta of 24 Items: 3 built, 21 skipped with reasons written to the Items.
- Merged: BUG-200, the nightly's uptime-dependent skill node test (test only).
- Held: BUG-195 (the owner's TKT-124 option A, a BUS_OFF Fault latched until the core bus is quiet 5 s) at (b) 2 behaviour
  findings and (g) the owner re-rating; BUG-196 (no Guard-only resume onto Idle Legs) at (g) only. Both suites passed.
  Tickets TKT-127 and TKT-126 ask the owner.
- Nightly: CLAIMED GREEN 12958/13011 passed, 0 failed, 0 errored, 1 xfailed, 52 skipped 2026-12-10T02:02:58+11:00.
- Cost: 3 build units (2 Sonnet, 1 Opus), 4 Sonnet audits, 7 gate runs (3 killed by the session's background time limit while
  queued on the shared test lock). Wall clock 02:46 to 06:20. Report: `docs/night-shift/2026-12-10.md`.

**Lesson.** A gate started in the background is killed at 65 minutes, and three gates queued on one lock exceed that; start
each gate only when the lock is free, with the longest limit. A unit's own scoped tests run outside the lock and loaded the box
enough to fail the wall-clock serial test `test_solver_worker_lateness` in one gate run (p99 6.3 ms against 5 ms).

## Verification

Gate verdicts recorded 2026-12-10 by `tools/night_shift_gate.py` (each runs `./run_tests.sh --full` on the tip): BUG-200 tip
a8222bbb **MERGE** (suite exit 0 in 1571 s, 13012 collected); BUG-196 tip 8a2c15ff **HOLD** (suite exit 0, 13015 collected);
BUG-195 tip def21cad **HOLD** (suite exit 0 in 3061 s, 13037 collected).
