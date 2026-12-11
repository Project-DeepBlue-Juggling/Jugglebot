---
title: "Night Shift 2026-12-12: nothing merged; BUG-212's offline resting-Ball check inconclusive and moved to a Sitting; IDEA-35 asked as TKT-128"
type: process
date: 2026-12-12
status: complete
phase: "Night Shift"
files_changed:
  - docs/night-shift/2026-12-12.md
---

# Night Shift 2026-12-12

**What.** The unattended run walked a delta of 12 Items and skipped all 12, with the reason written on each Item. Nothing was merged and no new branch was held.
- BUG-212: one Sonnet unit checked the Cup seat constant against a Ball at rest in the Cup in the bags of 2026-12-10 and 2026-12-11. The result is inconclusive against the pre-registered line.
  - A Hand-riding marker sits at (1.0, 1.8) mm, 5.65 mm from the study's centre and 22.3 mm from the configured (8, 23). It is not known whether the marker is the Ball.
  - The findings and a hand-placed-Ball `## Sitting` section are on the Item, re-rated `hardware: robot`. No code or config changed.
- IDEA-35: the code reading shows the firmware takes a depth per frame, but the host reads one depth from config at import. Options A, B and C are on the Item, with C recommended, and the question is asked in TKT-128.
- Nightly: CLAIMED RED 13288/13343 passed, 1 failed, 0 errored, 1 xfailed, 53 skipped 2026-12-12T02:04:20+11:00.
  - The one failure, `test_pull_status::test_dead_claim_is_taken_over_and_read_once`, is BUG-191: a never-list test, left for a day Session.
- Cost: 1 Sonnet unit, no gate runs. Wall clock 02:53 to 03:40. Report: `docs/night-shift/2026-12-12.md`.

## Verification

No code was changed, so no gate ran. The map writes passed `python -m mapkit check` (run 2026-12-12: `map-write check: clean`) before each commit. The skip batch was written by `python -m mapkit item skip --batch ... --commit` (2026-12-12: 12 of 12 Items changed).
