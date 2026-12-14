---
title: "Night Shift 2026-12-15: BUG-224 (sim gate at the launch release shape) and BUG-225 (a lost Ball with no Fit is booked) merged; BUG-230 (Catch verdict ignores the previous Ball's SEATED tail) and BUG-223 (tilted Splice seam Hand rate) held for Sittings; three owner questions"
type: process
date: 2026-12-15
status: complete
phase: "Night Shift"
files_changed:
  - docs/night-shift/2026-12-15.md
---

# Night Shift 2026-12-15

**What.** The unattended run walked a delta of 24 Items. Report: `docs/night-shift/2026-12-15.md`.
- Merged through the gate: BUG-224 (the skill-stack sim gate plans the launch file's continuous release; one parser for the release shape) and BUG-225 (a Ball whose row the release-evidence rule dropped is booked as a Throw and a drop when its Catch reads the Cup EMPTY; accounting only).
- Held: BUG-230 (on a release-anchored Catch window, SEATED samples vote only from 0.10 s before the Landing; I-CATCH-8 amended, 2 audit findings open, needs a Sitting) and BUG-223 (a tilted Splice seam takes the Hand rate the joined Knots are smooth against; unflown, needs a Sitting). Both have a `## Sitting` section naming their branch.
- Questions filed: TKT-129 (FEAT-81, can-bridge reboot without a flash), TKT-130 (BUG-213, ending a stuck Activate), TKT-131 (IDEA-36, the glossary term Partner point), TKT-132 (BUG-223's open audit finding). TKT-128's answer (C) moved IDEA-35 to backlog.
- BUG-226's three Hand ODrive-state claims were checked against the FW 56 source (Findings on the Item); every fix is firmware.
- Nightly: CLAIMED GREEN 13647/13710 passed, 0 failed, 0 errored, 1 xfailed, 62 skipped 2026-12-15T02:03:08+11:00.
- Cost: 9 units (5 work: 3 Sonnet, 2 Opus; 4 Sonnet audits), 8 gate runs started, 4 verdicts. Wall clock 02:46 to 05:46.
- Process lesson: a gate run's lock wait counts toward the caller's background time limit; two gates were stopped and re-run. Gates now run one after another.

## Verification

Every merge was decided by `tools/night_shift_gate.py` on its own `./run_tests.sh --full` run (2026-12-15): BUG-225 MERGE on 7947496a (suite exit 0 in 3059 s including the lock wait; collected 13713 base, 13714 tip); BUG-224 MERGE on 5b7febf5 (suite exit 0 in 1586 s; collected 13714 base, 13719 tip); BUG-230 HOLD on 5e8b1968 (suite exit 0 in 1614 s; (b), (c), (f)); BUG-223 HOLD on 2a06b9e8 (suite exit 0 in 1598 s; (b), (c)). The map writes passed `python -m mapkit check` before each commit.
