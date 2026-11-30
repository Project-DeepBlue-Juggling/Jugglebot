---
title: "Sitting time ledger: tools/sitting_times.py measures each flown step against the launch logs, so Item minutes estimates correct themselves from flown data"
type: feature
date: 2026-11-29
status: complete
phase: "Sitting tooling"
related_entries:
  - 2026-11-28-sitting-debrief-evening.md
files_changed:
  - tools/sitting_times.py
  - tests/sim/test_sitting_times.py
  - tests/sim/test_sitting_debrief_protocol.py
  - docs/sitting-times.csv
  - docs/agents/map-writes.md
  - .claude/commands/sitting-debrief.md
  - .claude/commands/sitting-sheet.md
  - .gitignore
  - logbook/INDEX.md
subsystem: [tooling, sitting]
tags: [sitting, estimates, ledger]
---

# Sitting time ledger

**What and why.** Each hardware Item's `## Sitting` section carries a hand-written `minutes:` that ran high and was never compared with reality: on 2026-11-28 the two flown Items were estimated at 20 + 20 minutes and their 6 + 10 Columns Attempts took 4.9 and 6.3 minutes. `tools/sitting_times.py record <sheet>` now measures every flown `run` step of a closed sheet from the launch logs (Attempt start and end lines, the debrief's section 1.A greps) and appends one row per served Item to `docs/sitting-times.csv`; a re-record replaces that sheet's rows. `estimate --pattern/--attempts`, `--item` and `--sheet` and `report` read it back. The debrief runs `record` and pastes `report` into its entry under `## Estimates`; the sheet skill's publish message carries the `estimate --sheet` line; `docs/agents/map-writes.md` tells writers of `minutes:` to take it from `estimate`.

**Decisions.**
- Ledger at `docs/sitting-times.csv`: `mkdocs build --strict` only checks Markdown links and `tests/sim/test_docs_links.py` scans only `docs/**/*.md`, so a CSV there upsets nothing. `*.csv` is gitignored, so `.gitignore` gained one `!docs/sitting-times.csv` exception.
- Attempt to step assignment: an Attempt belongs to the first flown run step whose `saved_at` (a minute, so up to +59 s) is at or after the Attempt's END, since notes cannot be saved before the Attempts finish; the predecessor check uses the nearest lower step only (2026-11-28 step 1's comments were saved at 19:55). An Attempt ending within 20 s of that bound, one after every bound, or one that starts before the preceding step was saved makes `record` exit non-zero and write nothing (`--accept-borderline` overrides the first). A step with no Attempts is measured from `saved_at` differences (coarse, marked `saved_at`, never used for a per-Attempt rate). A step serving k Items writes k rows with `step_items` = k; Item totals share the step 1/k.
- The estimated column is the Item's `minutes:` read from the git revision that added the sheet (working tree when that fails): the Items' sections have been rewritten since (BUG-160 reads 90 now, 20 then).
- Data-based figures cover Attempt flying time only, not setup or other `do:` steps; the tool says so on every figure.

**Seeded.** `python tools/sitting_times.py record 2026-11-28-robot` (2026-11-29): 16 Attempts found between 19:40:53 and 19:53:15, six on step 7 (4.92 min), ten on step 9 (6.33 min), launch overhead 3.25 min, Columns median 0.72 min/Attempt, measured/estimated 0.31 over the two Items. 2026-11-27 was NOT recorded: `record` refused it, an Attempt ending 13:57:59 sits 1 s inside step 15's `saved_at` bound and may belong to step 16 (a sheet of 41 steps over five launches; `--accept-borderline` would take it, deliberately not done unattended).

## Estimates

Seeded ledger (`python tools/sitting_times.py report`, 2026-11-29): Pattern columns, 2 steps, 16 Attempts, median 0.72 min/Attempt, median ratio 0.31; overall 12 of 40 estimated minutes; launch overhead median 3.2 min over 1 launch.

**Verification.** 2026-11-29, `flock /tmp/jugglebot-tests.lock python -m pytest tests/sim/test_sitting_times.py tests/sim/test_sitting_debrief_protocol.py tests/sim/test_sitting_sections.py tests/sim/test_night_shift_landed.py tests/sim/test_night_shift_gate.py tests/sim/test_docs_links.py tests/sim/test_mapkit*.py tests/sim/test_map_items.py tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_no_legacy_item_ids.py -q`: 641 passed in 286.17 s (no live Sitting; `live_session` returned 1).
