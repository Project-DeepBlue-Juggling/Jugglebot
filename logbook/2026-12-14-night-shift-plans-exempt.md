---
title: "Night Shift landed-check exempts the owner's plan documents (plans/active/*.md) after a docs-only push latched three nights"
type: bugfix
date: 2026-12-14
status: complete
phase: "Night Shift upkeep"
files_changed:
  - tools/night_shift_landed.py
  - tests/sim/test_night_shift_landed.py
---

# Night Shift landed-check exempts plans/active/*.md

## What happened

On 2026-12-12 at 03:14 the owner pushed a docs-only commit (`f80d07cc`,
`plans/active/emitter-process.md`) to `main` while the Night Shift was running. The
landed-check (`tools/night_shift_landed.py`) saw a commit with a non-exempt path and no
MERGE record, ended the night `UNGATED_MERGE` and wrote the latch
`temp/reports/night-shift/ungated.hold` in the Night Shift clone. The runner's step 6a
then ended every later night `UNGATED_HOLD` before Claude ran (2026-12-13, 2026-12-14).
No work was merged or lost; it was a false alarm.

## Change

- `EXEMPT` gains `plans/active/*.md` (owner decision, 2026-12-14). Plan documents are
  documentation the owner pushes by hand at any hour. `*` crosses `/` in this matcher,
  so a `.md` in a subdirectory of `plans/active/` is exempt too; a non-`.md` file there
  and the parked and archived boards (other than their generated INDEX) are not.
- The pin in `tests/sim/test_night_shift_landed.py::test_exempt_is_pinned` follows, with
  three membership asserts.
- The owner reviewed the flagged commit and the latch file was deleted on 2026-12-14
  (the runner's own clearing instruction).

## Verification

2026-12-14, `pytest tests/sim/test_night_shift_landed.py -q`: result in the commit
message. The full gate (`./run_tests.sh --full -q`) ran on the landing tip that carries
this change; its result is in `logbook/2026-12-14-sitting-debrief.md`.
