---
title: "GUI records and total drop count blank for a Sitting: the GUI process kept a stale records.py parser (BUG-177)"
type: bugfix
date: 2026-12-03
status: complete
phase: "Sitting follow-up"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/gui/gui_server.py
  - tests/ros/test_gui_records_api.py
---

# GUI records and total drop count

## What changed

Root cause: `ros_ws/gui/gui_server.py` loads `records.py` by path once at start and the process lives for days (started 2026-11-23 16:02; `jugglebot-gui` is not restarted by the auto-pull). That copy predated commit 83864d2d (2026-11-27), which added the `columns_rotating` Pattern. The ledger gained a `columns_rotating` scores table on 2026-11-30, so the stale parser raised `scores for unknown Pattern 'columns_rotating'` (line 623) and `GET /api/records` answered 500; the panel showed no records and no total drop count (both come from the one `to_json`). The data was intact: current main parses both `docs/records.md` and `temp/runtime/records.md`.

Fix (the class: a long-lived process holding a stale parser): `current_records()` re-executes `records.py` when its mtime changes, so a parser edit is live on the next request with no restart. `records_payload` uses it.

## Verification

- 2026-12-03, `pytest tests/ros/test_gui_records_api.py tests/ros/test_runtime_writes_untracked.py -q`: 25 passed in 5.73 s.
- 2026-12-03, `pytest tests/ros/test_gui_records_api.py::test_a_parser_edit_is_live_without_a_gui_restart -q` with the `gui_server.py` hunk reverted: 1 failed (AttributeError: no `current_records`); with it: 1 passed.
- Live GUI before the fix, `curl localhost:8081/api/records`: 500 with the error above.

The running GUI process still holds the old parser: restart the GUI user unit once to pick this up (no colcon build; the file is served from the checkout).
