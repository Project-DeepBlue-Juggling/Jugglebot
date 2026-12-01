---
title: "Stream forwarder drop test: SIGSTOP freezes the ZMQ I/O thread too, so the round repeats until both frames wait together (BUG-164)"
type: bugfix
date: 2026-12-01
status: complete
phase: "night-shift"
subsystem: tests
files_changed:
  - tests/teensy_link/test_stream_forwarder.py
---

# Stream forwarder drop test races its own SIGSTOP (BUG-164)

**What and why.** `test_newest_only_drain_counts_drop` stopped the forwarder child with SIGSTOP, published two commands, slept 0.1 s "so both reach the SUB queue", resumed it and expected one forwarded frame and one counted drop. It saw two frames once in the default gate at load average 19 to 23. SIGSTOP freezes every thread of the child, ZMQ's I/O thread included, so nothing is queued while it is stopped: the pair waits in the kernel's TCP buffer and the sleep buys nothing. After SIGCONT the I/O thread hands the frames over while the main loop may already be draining (`_recv_one` with NOBLOCK), so under load the loop can forward the older frame before the newer one is queued. Two frames out in order with no drop is legitimate forwarder behaviour, so this is a test race, not a product defect. The test now repeats the round (at most 5, fresh sequence numbers and values each time) until the counted outcome appears, and asserts in every round that the newest frame went out last. The drop assertions are unchanged.

**Verification.**
- Not reproduced unplanted: 2026-12-01, the old test run 15 times (`night_shift_nonet.sh python -m pytest -q -x tests/teensy_link/test_stream_forwarder.py::test_newest_only_drain_counts_drop`) at load average 2.8: **15 passed**.
- 2026-12-01, `night_shift_nonet.sh python -m pytest -q tests/teensy_link/test_stream_forwarder.py::test_newest_only_drain_counts_drop` with a plant forcing the two-frame outcome (SIGCONT and 0.3 s between the two publishes): the old test **1 failed** (no drop counted; `wait_stats` timed out), the new test with the plant in round 0 only **1 passed** (round 1 counted the drop). Plant removed.
- 2026-12-01, `night_shift_nonet.sh python -m pytest -q tests/teensy_link/test_stream_forwarder.py`: **17 passed in 4.85 s**; the fixed test alone 8 times (`night_shift_nonet.sh python -m pytest -q tests/teensy_link/test_stream_forwarder.py::test_newest_only_drain_counts_drop`, same day): **8 of 8 passed**.
