---
title: "ODrive charts draw the replay span's Throw/Catch markers beyond the playhead (BUG-150)"
type: bugfix
date: 2026-11-28
status: complete
phase: "night-shift"
subsystem: gui
files_changed:
  - ros_ws/gui/js/telemetry-charts.js
  - ros_ws/gui/js/event-store.js
  - ros_ws/gui/js/imu-charts.js
  - tests/ros/js/span_events_harness.js
  - tests/ros/test_gui_span_events.py
---

**What / why.** In replay the event store's rings hold only the past (events arrive as the playhead advances and a backward seek trims them). The IMU charts opted in to a separate span list (`setSpanEvents`, read straight from the recording) so their Throw/Catch markers show on both sides of the playhead; the ODrive charts were deliberately excluded (`spanMarkerCharts` WeakSet), so their markers vanished for every event not yet reached. The store query itself (`getEventsInRange`) has no "now" clamp; the cull was the missing opt-in. `eventsForChart` now always passes `{span: true}`, so hit-testing and painting on every chart (ODrive and IMU) use one query path; the WeakSet is gone. Zoom and scroll are untouched.

**Left open (superseded 2026-11-29, see below).** The span list is only filled when an IMU capture is selected (`imu-charts.js` `syncSpanMarkers`), so with no capture selected the ODrive charts still show only the past. In live mode a marker beyond the chart's right edge (xMax = now) is simply off-screen, not culled. Scanning the span independent of the IMU selection is a separate change. In replay the ODrive window is anchored to the playhead (`getViewAnchor`, `telemetry-charts.js`), so future markers show only once the x range extends past the playhead (pan/zoom or a paused window), and the traces have no data there; how it looks needs the owner's eyes.

**Verification.** 2026-11-28, `tests/ros/test_gui_span_events.py` with the old `telemetry-charts.js` restored: 1 failed, 7 passed (the source scan pinning that every chart queries with `span: true`); with the fix: (2026-11-28, `tools/night_shift_nonet.sh python -m pytest tests/ros/test_gui_span_events.py -q`: 8 passed) and (2026-11-28, `tools/night_shift_nonet.sh python -m pytest tests/ros/test_gui_*.py -q`: 708 passed, 1 skipped in 619 s).

**2026-11-29 (owner answer TKT-108).** The owner answered the residual above: with no IMU capture selected the ODrive charts must still show every marker in the visible window. `imu-charts.js` `syncSpanMarkers` now scans the whole replay range (`replayRange`) when no capture is selected, and the selected capture's span when one is; the scan is keyed so a seek changes nothing and leaving replay clears it. The "left open" residual (span list filled only with a capture selected) is removed; live mode is unchanged (a marker right of xMax = now is off-screen, not culled). A whole-recording scan reads only `/balls` through lite chunk loads, as before. Tests: a source scan of `syncSpanMarkers` and a harness case (the span list returns a Throw later than the playhead that the ring lacks; it does not drive `syncSpanMarkers`, so the fallback itself is pinned only by the source scan) in `tests/ros/test_gui_span_events.py`; the scan test failed with the old `imu-charts.js` restored (2026-11-29, `tools/night_shift_nonet.sh pytest -q tests/ros/test_gui_span_events.py`: 1 failed, 9 passed). How it looks on the charts needs the owner's eyes. Verification: 2026-11-29, `tools/night_shift_nonet.sh pytest -q tests/ros/test_gui_span_events.py`: 10 passed in 3.23 s; the wider `tests/ros/test_gui_*.py` run was still pending when the unit was closed (not restarted, per the coordinator), so it is unverified here.

**2026-12-01 (owner answer TKT-112, the audit's two fixes).** (1) The whole-recording fallback stays pinned by a source scan, which now also checks its own key (`'\u0000recording:' + t0 + ':' + t1`) and says why it is a source scan: the fallback hangs on the capture selection, which needs a page. (2) A replay state that arrives before the replay source is set used to leave the span markers empty until a selection change, because `onReplayState` returns early on an unchanged range; a `spanAwaitSource` flag now retries the scan at the next replay state, only for that case (a failed read still waits for the next selection, so a broken recording is not rescanned on every state). Verification: 2026-12-01, `night_shift_nonet.sh python -m pytest tests/ros/test_gui_span_events.py -q`: 11 passed in 0.79 s; with the change stashed, 10 passed (the new retry test absent, so the old source fails it by construction: its asserted strings are not in the old file).
