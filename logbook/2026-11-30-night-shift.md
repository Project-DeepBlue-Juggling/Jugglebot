---
title: "Night Shift 2026-11-30: no Item started (the run began at 09:18, after the 06:00 deadline); 36 delta Items carried; TKT-105, TKT-109 and TKT-112 answered and waiting"
type: process
date: 2026-11-30
status: complete
phase: "Night Shift"
files_changed:
  - docs/night-shift/2026-11-30.md
---

# Night Shift 2026-11-30

Report: [docs/night-shift/2026-11-30.md](../docs/night-shift/2026-11-30.md).

- **Counts.** Merged 0; held 0 tonight plus 7 carried; question tickets 0; skipped 0; unfinished 36 (the whole delta); 149 Items unchanged and not re-examined.
- **Why nothing was worked.** The 02:46 run ended `UNGATED_HOLD` without reaching Claude. This run began at 09:18, after the 06:00 deadline, so no Item was started. Every delta Item is under Unfinished, so the next night carries it.
- **Answers still waiting.** TKT-105 (BUG-149), TKT-109 (BUG-146) and TKT-112 (BUG-150) were each answered option 1 and not acted on. BUG-146 and BUG-150 carry to the next night. BUG-149 is outside the delta and a question ticket is never carried, so it needs a Session. The other ten answered tickets were already acted on, or their parents are complete.
- **Nightly.** `CLAIMED GREEN 12042/12091 passed, 0 failed, 0 errored, 2 xfailed, 47 skipped 2026-11-30T02:00:57+11:00`.
- **Cost.** No units, no gate runs. API until the credit balance ran out, then the Claude subscription (opus).

## Verification

Named tests for this docs-only commit: (2026-11-30, `tools/night_shift_nonet.sh python -m pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_night_shift_report.py -q -p no:cacheprovider`): **47 passed in 1.48 s**. The report checker (`mapkit.night_shift_report.report_errors`) returned no errors.
