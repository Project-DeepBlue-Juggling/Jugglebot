---
title: "Night Shift 2026-12-16: BUG-223 resumed on TKT-132 (exemption tests added, held only for its Sitting); BUG-213, FEAT-87 and FEAT-88 skipped for Sittings; three answered tickets already carried out by a day Session"
type: process
date: 2026-12-16
status: complete
phase: "Night Shift"
files_changed:
  - docs/night-shift/2026-12-16.md
---

# Night Shift 2026-12-16

**What.** The unattended run walked a delta of 7 Items. Report: `docs/night-shift/2026-12-16.md`.
- Held (resumed): BUG-223 on `night-shift/2026-12-15-BUG-223`. The owner's answer in TKT-132 (A) was carried out: two tests pin the saturated-seam-Knot and declared-release-step exemptions, each confirmed to fail with its guard removed. No product change. Audit 0 findings open; the gate held it only at (c), so it now waits on its Sitting.
- Skipped for Sittings: BUG-213 (FW 58 built and flashed; re-rated owner hands), FEAT-87 (built and gated offline; skip moved from owner-session to sitting), FEAT-88 (on main, unflown; rated).
- TKT-129, TKT-130 and TKT-131 were answered; a day Session had already carried out each answer (FEAT-81 and IDEA-36 closed, BUG-213 built).
- Nightly: CLAIMED GREEN 13714/13771 passed, 0 failed, 0 errored, 1 xfailed, 56 skipped 2026-12-16T02:00:58+11:00.
- Cost: 2 units (1 Sonnet work unit, 1 Sonnet audit), 1 gate run. Wall clock 02:47 to 03:24.

## Verification

The gate, `tools/night_shift_gate.py`, ran its own `./run_tests.sh --full` on 2026-12-16. BUG-223 got HOLD on a0792080, for (c) only. The suite exited 0 in 1573 s, and it collected 13771 tests on the base and 13780 on the tip. Every map write passed `python -m mapkit check` before its commit.
