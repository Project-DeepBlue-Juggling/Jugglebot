---
title: "Sitting time ledger hardened: record never loses a sheet over step-level ambiguity; the sheet estimate is hand-written x the median wall/hand-written ratio, back-tested over eight Sittings"
type: bugfix
date: 2026-11-30
status: complete
phase: "Sitting tooling"
related_entries:
  - 2026-11-29-sitting-time-ledger.md
  - 2026-11-30-sitting-debrief.md
files_changed:
  - tools/sitting_times.py
  - tests/sim/test_sitting_times.py
  - docs/sitting-times.csv
  - docs/agents/map-writes.md
  - .claude/commands/sitting-debrief.md
  - .claude/commands/sitting-sheet.md
subsystem: [tooling, sitting]
tags: [sitting, estimates, ledger]
---

# Sitting time ledger hardened

**What and why.** `record 2026-11-30-robot` exited 1 and wrote nothing: one Attempt ended 19:59:52, 8 s inside step 19's minute-resolution `saved_at` bound, and the tool refused the whole sheet (38 goals, 3 launches). 2026-11-27 had been lost the same way. The owner wants the Sitting totals to converge on reality, not per-step precision, so a refusal over one step is the defect. Same class: a start line with no end (2026-11-18 launch 3) raised, a run step with no `saved_at` raised, an Attempt after every bound raised, and `human_catch` goals (`... ACCEPTED: human_catch started:`) were not seen at all.

**Fix.** Ledger schema 2 (a `kind` column; schema-1 rows are upgraded on read). `record` always writes a `sheet` row (wall time, launches flown and planned, Attempts, flying minutes, hand-written total), one `launch` row per log (a launch with no Attempts included) and one `pattern` row per Pattern (Attempts, flying, minutes per Attempt with reloads). Step rows are best effort with a `confidence`: a step whose title or `pattern:` command names another Pattern never takes an Attempt; a `ros2 param set` line the step's commands name dates the step (an Attempt that started before step 20's 19:59:12 gravity line cannot be step 20's); the window runs from the predecessor's save to its own; degree settings in the start line break ties (`angle 90 deg` settles step 22 against 23). An Attempt no step admits is reported off-sheet (the 20:04:14 Columns Attempt after step 21). Refusals remain only for a missing or open sheet and no launch log, each saying what to do. `--accept-borderline` still parses and does nothing.

**The estimate.** Back-testing each recorded sheet on the sheets before it, hand-written x the median wall/hand-written ratio gave a median |error| of 16 % (per sheet: +24, +16, +38, -4, +12, -4, +129 %). Per launch scored 28 %, a ratio of sums 20 %, per run step 133 %. The raw hand-written figures ran +95 % to +452 %. 2026-11-30 is the miss: its Items' `minutes:` were 4 to 5 times what it flew, and only the per-launch figure (51 min against 53) saw that. `estimate --sheet` prints that figure as a cross-check and a note when the two differ by more than 1.5x. For 2026-11-30 from the other seven sheets it gives 122 min, against 79 from the old per-Item model, 295 hand-written and 53.4 measured.

**Seeded.** The eight closed robot sheets from 2026-11-18 to 2026-11-30 are recorded (the bench-hand sheets have no launch logs). 2026-11-30 has one off-sheet Attempt and two at medium confidence; 2026-11-27 has one at low confidence (its 1 s boundary tie).

**Verification.** 2026-11-30, `flock /tmp/jugglebot-tests.lock python -m pytest tests/sim/test_sitting_times.py tests/sim/test_sitting_debrief_protocol.py tests/sim/test_map_items.py tests/sim/test_docs_links.py tests/sim/test_night_shift_gate.py tests/sim/test_night_shift_protocol.py tests/sim/test_night_shift_landed.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_logbook_front_matter.py -q`: 367 passed, 1 failed in 396 s. The failure, `test_map_items.py::test_item_bodies_are_readable`, is in map/ Item bodies the debrief commit fff7b796 wrote (Progress lines over 400 characters); this change touches no map/ file. `tests/sim/test_logbook_index.py` is not run: `logbook/INDEX.md` gains this entry's row at the integrating `python -m mapkit gen`.
