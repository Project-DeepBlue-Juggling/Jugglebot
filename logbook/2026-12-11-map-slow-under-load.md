---
title: "Map app: the Runbook is cached and built off the store lock, and an index rebuild re-parses only changed files, so the map loads on a loaded Jetson; the Robot GUI's Map-tab probe and quick-capture timeouts are raised to 15 s and 30 s"
type: bugfix
date: 2026-12-11
status: complete
phase: "map-app"
subsystem: map-app
files_changed:
  - "jugglebot-map: server/nightshift.py"
  - "jugglebot-map: server/app.py"
  - "jugglebot-map: server/store.py"
  - "jugglebot-map: tests/test_read_latency.py"
  - ros_ws/gui/js/app-tabs.js
  - ros_ws/gui/js/quick-capture.js
  - tests/ros/test_gui_quick_capture.py
---

# Map slow under load: Runbook off the store lock, incremental rebuild, longer GUI timeouts

**What the owner saw (2026-12-10 ~23:25).** The Robot GUI's Map tab opened but showed no content. The GUI (`:8081`) and the map (`:8765`) are on the same IP address, just different ports. That is by design (two services; the map runs at Nice 10 from its own clone) and was not the fault.

**Cause.** The box was at load average ~25 from other sessions. At Nice 10, `/runbook` took about a minute to build, because it parses every Item twice (mapkit `collect` + `render_runbook`, 2.5 s on an idle box). It built **under the store lock**, so every other request queued behind it, `/health` included. The owner's own page loads took 56 s and 84 s (server log), against 3 to 8 s earlier that day. A load of the map in its own tab stalled the same way, so the fault was not specific to the GUI. The GUI made it worse with a 3 s Map-tab probe ("Map unreachable"). Quick capture works end to end (driven against a scratch copy of the server with a local stand-in origin: the Item was written, committed and pushed). On the loaded box, though, its POST answered in 10 to 98 s, past the GUI's 8 s timeout, so a filing that landed was reported as "No answer from the map server".

**Fix.** In jugglebot-map: `RunbookCache` (`server/nightshift.py`) builds the Runbook off the store lock, one build at a time, reused while the store's index object and the `map/sheets/` file stamps are unchanged. `Store._parse` caches each parsed Item and plan by (mtime_ns, size), so a rebuild after a pull re-parses only the changed files; the server's own writes drop their entry. In Jugglebot: the probe timeout goes from 3 s to 15 s (a down service still fails at once, because the connection is refused) and the filing timeout from 8 s to 30 s.

**Not done.** The service's Nice 10 is unchanged: it is what keeps ROS first on this box.

**Verification (2026-12-11).**
- `MAPKIT_SRC=~/Desktop/Jugglebot python -m pytest -q` in jugglebot-map: **152 passed**. The new `tests/test_read_latency.py` fails on the old server: reads waited 20 s behind a held Runbook build.
- Measured on the real map data, idle box, Nice 10: `/runbook` 2.50 s → 0.013 s when cached; index rebuild after one file change 0.40 s → 0.038 s.
- `python -m pytest -q tests/ros/test_gui_app_tabs.py tests/ros/test_gui_quick_capture.py`: **30 passed**. These are the only readers of the two JS files (`grep -rln "app-tabs.js\|quick-capture.js" tests ros_ws tools docs`).
