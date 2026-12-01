---
title: "The one-rung re-aim walk test is re-pinned at the 5200 launch default with a 0.02 tolerance (BUG-165, TKT-116 option 1)"
type: bugfix
date: 2026-12-02
status: complete
phase: "Night Shift 2026-12-02"
related_issues: [BUG-165]
subsystem: [skill-stack]
files_changed:
  - tests/motion/test_skills_nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - logbook/INDEX.md
  - map/bug-the-quick-one-rung-catch-re-aim-estimate-disagrees-with-the.md
  - docs/project-map.md
---

# One-rung re-aim walk, re-pinned at the 5200 default

**What.** `test_worst_rung_walk_equals_the_full_walk_on_the_probe_cases` had been moved to explicit 8000 limits (P4) when the launch Leg acceleration became 5200, so it no longer covered the live default. At 5200 the Columns Apex 0.80, Sep. 100 case reads -0.288 with the one-rung walk against -0.302 with the full walk. The test now runs both probe cases at `nm.default_limits()` with `abs=0.02`, asserts that default's Leg acceleration is the generated launch constant (5200 today) so a limit change shows up there, and keeps the two P4 rows as a second pass at 0.01.

**Why.** Owner answer TKT-116 (2026-12-01), option 1: keep the one-rung walk (`AIM_FULL_WALK` stays False). Both walks read below zero and the figure is display-only, so the 0.014 gap changes no verdict. The `AIM_FULL_WALK` comment in `nominate.py` records the numbers and the decision; no code change.

**Verification.** 2026-12-02, `night_shift_nonet.sh python -m pytest tests/motion/test_skills_nominate.py -q -p no:cacheprovider`: **49 passed in 708 s**. `tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py` the same way: **20 passed**. With the live-default tolerance temporarily 0.01 the test fails (`-k probe_cases`: 1 failed, obtained -0.2882 against expected -0.3024 +- 0.01), so it now covers the case that motivated the Item; the 0.02 value was restored.
