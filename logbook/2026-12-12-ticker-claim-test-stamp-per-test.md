---
title: "Ticker claim tests make their status stamp per test, not at import: the 2026-12-12 nightly RED"
type: bugfix
date: 2026-12-12
status: complete
phase: "tooling"
subsystem: tooling
files_changed:
  - tests/sim/test_pull_status.py
---

# Ticker claim tests: the status stamp is made per test

**What and why.** The 2026-12-12 nightly was RED on one test, `tests/sim/test_pull_status.py::test_dead_claim_is_taken_over_and_read_once`. Its second ticker check read `STALE` where `LOWERED` was expected. The claim tests' status stamp `_CLAIM_TS` was made once, at import. The 02:00 nightly collected the file at about 02:04, so the stamp was yesterday 20:04 (now minus 6 h; the 02:00 slot was still inside its 30 min grace). The test ran at 02:44, after the grace had closed, and the ticker correctly called a status from before today's 02:00 slot STALE. This was a test bug, not a ticker bug. It recurs on any night the file is collected before 02:30 and run after it.

**Fix.** `_claim_ts()` is now called inside each test, and `_claim()` takes the stamp as a parameter. The slot it keeps the stamp after is now today's 02:00 as soon as that time has passed, not only once its grace is over. A stamp made inside the grace window therefore stays current after the window closes.

**Verification.**
- 2026-12-12, a one-off uncommitted probe. It wrote the claim the way the test does and drove `tools/nightly_ticker.sh check` twice with the fake clock `NIGHTLY_TICKER_NOW`:
  - Stamp made at 02:04, read at 02:44: the old stamp gives `CLAIMED, STALE` (the nightly's failure, reproduced), the new one `CLAIMED, LOWERED`.
  - Made 02:29:50, read 02:30:10: old `STALE`, new `LOWERED`.
  - Made and read at 01:00, 02:00:30, 02:10, 05:00 and 14:00: both give `CLAIMED, LOWERED`.
- 2026-12-12, scoped tier 2 (a test file; `grep -rn test_pull_status` finds only itself and a path list in `tools/night_shift_landed.py`): `python -m pytest -q tests/sim/test_pull_status.py` gave **9 passed**.
