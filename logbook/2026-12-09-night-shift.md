---
title: "Night Shift 2026-12-09: no Item started (the run began at 09:15, after the 06:00 deadline); 22 delta Items unfinished; the answers on BUG-195 and BUG-198 wait; BUG-200 filed from the nightly"
type: process
date: 2026-12-09
status: complete
phase: "Night Shift"
files_changed:
  - docs/night-shift/2026-12-09.md
---

# Night Shift 2026-12-09

Report: [docs/night-shift/2026-12-09.md](../docs/night-shift/2026-12-09.md).

- **Counts.** Merged 0; held 0 tonight plus 10 carried; question tickets 0; skipped 0; unfinished 22 (the whole delta); 183 Items unchanged and not re-examined.
- **Why nothing was worked.** The box booted at 08:57 and this run began at 09:15, after the 06:00 deadline. Every delta Item is under Unfinished, so the next night carries it (the same handling as 2026-11-30).
- **Answers waiting.** TKT-124 (BUG-195: latch the BUS_OFF Fault on the host, 5 s quiet window) and TKT-125 (BUG-198: read the bags, then bias the Hop target outward by 15 mm) were answered and not acted on. Both parents carry.
- **Left from 2026-12-08.** BUG-192's branch has a gate MERGE on tip 7c479e95, but that run hit the usage limit before merging it. It is outside the delta, so a day Session merges it or the Sunday full walk finds it. BUG-196's saved branch holds no work on the bug.
- **Nightly.** `CLAIMED RED 12954/13008 passed, 1 failed, 0 errored, 1 xfailed, 52 skipped 2026-12-09T08:58:17+11:00`. The failing test in `tests/ros/test_skill_node.py` fixes a release at 100.4 s of monotonic time, and the nightly began 65 s after boot. With simulated uptimes it failed at 90 s and below and passed at 105 s and above. Filed as BUG-200.
- **Cost.** No units, no gate runs. API until the credit balance ran out, then the Claude subscription (opus).

## Verification

Named tests for this docs-only commit: (2026-12-09, `tools/night_shift_nonet.sh python -m pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_night_shift_report.py tests/sim/test_no_legacy_item_ids.py -q -p no:cacheprovider`): **69 passed in 3.20 s**. The report checker (`mapkit.night_shift_report.report_errors`) returned no errors.
