---
id: BUG-164
kind: bug
title: 'Stream forwarder test test_newest_only_drain_counts_drop fails under load: two frames forwarded where one is expected'
status: complete
created: '2026-11-29'
updated: '2026-11-30T15:59:14Z'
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
- logbook/2026-12-01-stream-forwarder-drop-test-sigstop-race.md
filed_by: claude
---

`tests/teensy_link/test_stream_forwarder.py::test_newest_only_drain_counts_drop` failed once in the default gate on 2026-11-29 (load average 19 to 23, xdist): `assert len(frames) == 1` saw 2 frames.

## Findings

- The test stops the forwarder with SIGSTOP, publishes two commands, sleeps 0.1 s so both reach the SUB queue, then resumes it and expects one forwarded frame and one counted drop.
- Under load the second command may not have reached the queue within the 0.1 s, so the forwarder drains one, forwards it, then forwards the other. Hypothesis, not tested.
- Run alone the file passed 17 of 17 five times in a row the same afternoon.
- Seen in the gate run for BUG-75's fence (logbook/2026-11-29-second-reaim-window-fence.md), which does not touch `teensy_link/`.

## Open questions

Whether the forwarder can really forward both frames when both are queued (a product defect), or only the test's 0.1 s wait is too short under load.
