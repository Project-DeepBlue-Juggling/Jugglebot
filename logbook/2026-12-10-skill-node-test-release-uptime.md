---
title: "A skill node test no longer fixes its release at 100.4 s of uptime"
type: bugfix
date: 2026-12-10
status: complete
phase: "test hygiene"
related_issues: []
files_changed:
  - tests/ros/test_skill_node.py
  - logbook/2026-12-10-skill-node-test-release-uptime.md
  - logbook/INDEX.md
---

# A skill node test no longer fixes its release at 100.4 s of uptime

**What.** The 2026-12-09 nightly went RED on
`test_stop_keeps_ticking_until_a_pending_flight_finalises_then_appends_its_row` (`pend.best_landing` was None); the box had
booted about 65 s before the run. The `_response()` fixture's literal `t_event_mono = 100.4` is a THROW's release, so on a box
up for less than that the release is still in the future and `flight_in_progress` correctly serves no landing. Test-only fix:
the test now passes `t_event_mono=time.perf_counter() - 5.0` (the release already happened, on the node's own clock). No node
code, no threshold.

**Audit of the class.** The whole file (470 tests) was run at a simulated 20 s uptime: this was the only failure. Every other
test that uses `_response()` either overrides the stamps or never reads the release against the live clock.

## Verification

Probe: a throwaway plugin (`/tmp/probe_up/uptime_shift.py`, not committed) subtracting an offset from `time.monotonic` and
`time.perf_counter` so they read 20 s at start.
- Before the fix (2026-12-10, `pytest tests/ros/test_skill_node.py -q -n0 -p uptime_shift`, uptime 20 s): 1 failed, 469 passed
  in 457 s (the named test, `assert pend.best_landing is not None`).
- After the fix (2026-12-10, same command, uptime 20 s): **470 passed in 658 s**.
- Normal clock (2026-12-10, `pytest tests/ros/test_skill_node.py -q -p no:cacheprovider`, under the Night Shift wrapper): **470 passed in 456 s**.
