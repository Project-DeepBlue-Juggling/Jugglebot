---
title: "The trapped-marker WARN test no longer reads wall-clock staleness (BUG-192)"
type: bugfix
date: 2026-12-08
status: complete
phase: "test hygiene"
related_issues: []
files_changed:
  - tests/ros/test_ball_tracker_trapped_warn.py
  - logbook/2026-12-08-trapped-warn-test-wall-clock.md
  - logbook/INDEX.md
  - map/bug-the-trapped-marker-warn-test-reads-wall-clock-staleness-so-a.md
  - docs/project-map.md
---

# The trapped-marker WARN test no longer reads wall-clock staleness (BUG-192)

**What.** The 2026-12-07 nightly logged 1 under-the-Hand WARN where `test_warns_and_throttles_to_one_hertz` asserts 3. The Tracker
node's pose and Hand staleness checks read `time.monotonic()` (`ball_tracker_node.py`, `trapped_ball.HAND_STALE_S`/`POSE_STALE_S`), but
the test sets the pose and Hand once and then feeds 750 Mocap frames; on a loaded box the feed outlasted the stale limit and the
detector idled after its first WARN.

**Confirmed** (2026-12-08, throwaway probe): the old test logic with the node's `time` replaced by a clock advancing 10 ms per call
yields 1 WARN, not 3. Hypothesis holds; the node is correct (a stale input must silence the detector), so no production change.

**Fix (test only).** An autouse fixture swaps the node module's `time` for a clock that moves only when a test moves it; the two
tests that backdated by 5 s now backdate that clock. New `test_stale_inputs_silence_then_refreshed_inputs_warn_again` jumps the clock far past the
stale limit (silence), refreshes the inputs, and still gets 3 WARNs. All six original tests and the 3-WARN / 1 Hz assertion are kept.

**Verification.** (2026-12-08, `night_shift_nonet.sh python -m pytest -q -p no:cacheprovider tests/ros/test_ball_tracker_trapped_warn.py`:
7 passed in 0.74 s.)
