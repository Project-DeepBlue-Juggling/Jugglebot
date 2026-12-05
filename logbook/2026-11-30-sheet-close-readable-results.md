---
title: "mapkit: sheet close writes readable Sitting results; item set-status and item new refuse over-cap notes and paragraphs"
type: bugfix
date: 2026-11-30
status: complete
phase: "Sitting debrief"
related_plan: ""
related_issues: []
files_changed:
  - mapkit/sitting.py
  - mapkit/items.py
  - mapkit/itemcli.py
  - mapkit/tickets.py
  - tests/sim/test_sitting_sections.py
  - tests/sim/test_mapkit_sheet.py
  - tests/sim/test_mapkit_itemcli.py
  - logbook/2026-11-30-sheet-close-readable-results.md
subsystem: [mapkit]
tags: [sheet-close, readability]
---

# sheet close writes readable results

**What.** `mapkit sheet close` wrote one `- notes:` line of owner note plus evidence, past the map's
500-character block cap, so main failed `test_item_bodies_are_readable` until the 2026-11-30 debrief
hand-split it (cf17fce2). `sitting.append_sitting_result` now keeps a note of up to 440 characters on
one line and otherwise writes `- notes (split into bullets):` with indented bullets of at most 400,
cut at sentence boundaries (packed), an over-long sentence at a clause then word boundary, no text lost.
`parse_sitting_results` already read that form; the round-trip is tested.

**Why the CLI let it through.** The commit path runs `checks.check_readability` via
`_check_before_commit`; `--no-commit` never reaches it, so a long note was written and only the test
noticed. New `items.over_cap_refusals` is called by `set_status` (Progress line over 400: refused with
length, cap and "split it into two notes"), `new_item` (any paragraph or list item over 500: "break the
paragraph") and `tickets.resolve` (the Answer), all before anything is written.

**Verification.** 2026-12-01, `pytest tests/sim/test_mapkit*.py tests/sim/test_map_items.py
tests/sim/test_sitting_*.py -q`: 418 passed in 111.81 s.
