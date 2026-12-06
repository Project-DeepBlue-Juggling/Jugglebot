---
id: BUG-191
kind: bug
title: The ticker claim test computes its stamp at collection, so a nightly that collects before 02:30 and runs it after reads STALE
status: inbox
created: '2026-12-07'
updated: '2026-12-06T15:55:46Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: tests-tooling
blocked_by: []
links: []
filed_by: claude
night_skip: frozen-path
night_skip_on: '2026-12-07'
night_skip_note: The fix is in tests/sim/test_pull_status.py, a Night Shift never-list path; a day Session fixes it.
---

The 2026-12-07 nightly went RED on `tests/sim/test_pull_status.py::test_dead_claim_is_taken_over_and_read_once`. The second `_check` returned `STALE 2026-12-06T09:18:44+00:00 handled 2026-12-07T02:31:59+11:00 ...` where `LOWERED ` was expected.

## Cause (read from the code)
- `_CLAIM_TS = _claim_ts()` is evaluated once, at import (collection), around 02:18 local. Before 02:30 the fixture still takes the previous day's 02:00 slot (its 30 min grace), so the stamp was now minus 6 h, 20:18 local on 2026-12-06.
- The test ran at 02:31:59, after the ticker's own grace had moved its latest slot to 2026-12-07 02:00. The stamp was older than that slot, so the ticker read it STALE.
- BUG-100's fix (2026-11-24) covers a run that both collects and runs between 02:30 and 08:00. It does not cover a nightly that collects before 02:30 and reaches this test after.

## Wanted
- Compute the stamp when the test runs, or take today's 02:00 slot plus one minute as soon as it is past 02:01, so the stamp is current on both sides of 02:30.

## Note
- `tests/sim/test_pull_status.py` is on the Night Shift never-list, so a day Session fixes it.
