---
title: "Night Shift 2026-12-11: BUG-196 and BUG-195 merged on the owner's answers; the nightly's avoid-word fixed"
type: process
date: 2026-12-11
status: complete
phase: "Night Shift"
files_changed:
  - docs/night-shift/2026-12-11.md
  - logbook/2026-12-11-offline-fixes-after-the-adaptive-tilt-sitting.md
---

# Night Shift 2026-12-11

**What.** The unattended run walked a delta of 9 Items: 2 answered tickets acted on, 7 skipped with reasons on the Items.
- Merged: BUG-196 (no Guard-only resume onto Idle Legs; TKT-126 merge as is) and BUG-195 (BUS_OFF Fault latched until
  the core bus is quiet 5 s; TKT-127 read as option A, both audit fixes applied: the window restarts at the Fault, and
  every clear is routed while only the exit waits).
- Nightly: CLAIMED RED 13215/13265 passed, 1 failed, 0 errored, 1 xfailed, 48 skipped 2026-12-11T02:01:58+11:00. The one
  failure was an unquoted avoid-word in a logbook entry, backticked on main (5f5e6e43) before either gate ran.
- Cost: 1 Opus build, 2 Sonnet audits, 1 Sonnet fixer, 2 gate runs. Wall clock 02:46 to 03:55.
  Report: `docs/night-shift/2026-12-11.md`.

## Verification

Gate verdicts recorded 2026-12-11 by `tools/night_shift_gate.py` (each runs `./run_tests.sh --full` on the tip):
BUG-196 tip 5fb6a076 **MERGE** (suite exit 0 in 1519 s, 13269 collected against 13265); BUG-195 tip 01680b52 **MERGE**
(suite exit 0 in 1520 s, 13302 collected against 13269).
