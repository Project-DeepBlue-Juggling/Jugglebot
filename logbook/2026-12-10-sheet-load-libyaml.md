---
title: "mapkit: Sitting sheets parse through libyaml, so the map app's sheet check, Runbook and sheet list run about 7 to 12 times faster"
type: optimization
date: 2026-12-10
status: complete
phase: map-app
subsystem: mapkit
related_items: [BUG-206]
files_changed:
  - mapkit/sheet.py
---

# mapkit: Sitting sheets parse through libyaml

## What and why

Follow-up to BUG-206 (`logbook/2026-12-10-sheet-step-reopen-flicker.md`), at the owner's request.
`mapkit.sheet.load_sheet` parsed with the pure-Python `yaml.safe_load`. The live sheet check, the
Runbook (`sitting.collect` -> `_open_sheets`) and the sheet list each parse every sheet file on every
read, so on the loaded Jetson each of them took seconds, held the map app's store lock and made a
Sitting sheet save wait behind them. `load_sheet` now uses libyaml's `CSafeLoader` when PyYAML has it
(falling back to `SafeLoader`), the same choice `mapkit.frontmatter` made for Items.

Equivalence: all 53 files under `map/sheets/` (sheets and results) parse to identical objects (`==`
and `repr`) under both loaders, in both the project venv (PyYAML 6.0.2) and the map app's venv
(6.0.3): pure Python 4.7 s, libyaml 0.34 s (2026-12-10). The debrief's `sheet derive` input loader
(`sheet.py`, the `derived` file) is left as is: it runs once per debrief.

Measured on the Jetson under load (2026-12-10, sheet `2026-12-09-robot-2`), before -> after:
`check_sheet(live=True)` 10.98 s -> 1.57 s; `sitting.collect` (the Runbook) 10.09 s -> 1.24 s;
`list_sheets` 5.57 s -> 0.47 s.

## Verification

- Tier 1 (readers include `tools/night_shift_gate.py` and `tools/night_shift_candidate.sh`): default gate
  (2026-12-10, `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q`): **RESULT: PASS**, parallel 954 s
  rc=0, serial 37 s rc=0, total 991 s.
- Scoped first (2026-12-10, `pytest tests/sim/test_mapkit_sheet.py tests/sim/test_sitting_sections.py
  tests/sim/test_sitting_debrief_protocol.py`): **162 passed**.
- The map app imports this mapkit (2026-12-10, in `~/map-live/jugglebot-map`:
  `MAPKIT_SRC=<this tree> pytest -q`): **148 passed**.
