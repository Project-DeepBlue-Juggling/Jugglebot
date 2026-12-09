---
id: BUG-200
kind: bug
title: A skill node test fixes its release at 100.4 s of uptime, so a nightly that runs just after a boot goes RED
status: complete
created: '2026-12-09'
updated: '2026-12-09T16:38:10Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: tests-tooling
blocked_by: []
links:
- logbook/2026-12-07-tests-depend-on-uptime.md
- logbook/2026-12-10-skill-node-test-release-uptime.md
filed_by: claude
---

The 2026-12-09 nightly went RED on `tests/ros/test_skill_node.py::test_stop_keeps_ticking_until_a_pending_flight_finalises_then_appends_its_row`: `pend.best_landing` was None. The box booted at 08:57:12 and the nightly started at 08:58:17.

## Mechanism
- The `_response()` fixture fixes `t_event_mono` at 100.4 s. A THROW's release is its event, so `skill_node` announces the release at 100.4 s on the monotonic clock.
- On a box up for less than that, the release is still in the future. `flight_in_progress` then correctly serves no landing.
- Test only: the live node gets a real release time. Same class as `logbook/2026-12-07-tests-depend-on-uptime.md`.

## Reproduction (2026-12-09)
- The test was run alone with `time.perf_counter` and `time.monotonic` shifted to a chosen uptime at start.
- It failed at 20, 45, 48, 60, 70 and 90 s, and passed at 105, 150, 300, 600 and 5000 s. It also passed unshifted at 1159 s.

## Wanted
- Make the release time in this test relative to the current clock, or freeze the clock it is compared with.
- Check the other tests in the file that use `_response()` at a simulated uptime of 20 s. The whole file was not checked.
