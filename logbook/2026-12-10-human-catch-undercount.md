---
title: "A SEATED sample in a NOT LIVE Cup window now counts as a human Catch (BUG-205)"
type: bugfix
date: 2026-12-10
status: complete
phase: "Sitting 2026-12-09 debrief, branch offline/hc-land-2026-12-10"
related_issues: [BUG-205, BUG-183]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - tests/motion/test_skills_executor_human_catch.py
  - map/bug-the-human-catch-result-undercounts-catches-whose-cup-window.md
  - logbook/2026-12-10-human-catch-undercount.md
  - logbook/INDEX.md
---

# A SEATED sample in a NOT LIVE window counts as a human Catch (BUG-205)

**What.** In the executor's Catch verdict, `human_caught` was incremented only when the Cup evidence window was
`live` (coverage >= `MISSED_CATCH_MIN_VALID_FRAC` and max gap <= `MISSED_CATCH_MAX_GAP_S`). The Sitting of
2026-12-09 had 16 Throws whose window was NOT LIVE (host-side receive jitter, gap over 50 ms) yet held 2-41 SEATED
samples, so the human_catch result read NOT_CONFIRMED for real Catches. Now any SEATED sample in a human Catch window
counts, whatever `live` says; a new counter `human_caught_not_live` and a suffix on the CATCH-EVIDENCE-ABSTAIN line
("counted as a human Catch ... not live") keep those windows visible to the debrief.
`skill_node` reads `human_caught` for the per-Throw outcome, so CAUGHT follows with no change there.

**Unchanged on purpose.** `live`, `MISSED_CATCH_MIN_VALID_FRAC`, `MISSED_CATCH_MAX_GAP_S` and every guard. `live`
still gates the MISSED (EMPTY) verdict (BUG-183's concern: a gappy EMPTY window must not call a miss) and Feed
counting (`_report_feed`). A NOT LIVE window with 0 SEATED still abstains. The row is still dropped without a
verdict (the Schedule is untouched).

**Physics.** Bookkeeping only: nothing on the command path, feedforward or timing changes. The outcome feeds the
human Catch policy's TO_HOLDING (both CAUGHT and NOT_CONFIRMED go there), so the robot does the same thing.

**Verification.** 2026-12-10, `pytest tests/motion/test_skills_executor_human_catch.py -q`: 4 new BUG-205 tests
(gap 60 ms + 3 SEATED counts; 0 SEATED abstains; live unchanged; Feed with a gap abstains) failed before the fix and
pass after (20/20). Full gate runs at the orchestrator.
