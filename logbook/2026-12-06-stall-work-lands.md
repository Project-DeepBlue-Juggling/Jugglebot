---
title: "The stall work lands on main: FW 56 / PROTOCOL 15, stream forwarder on by default, frames stay 3 / 3 Knots, two log text fixes"
type: feature
date: 2026-12-06
status: complete
phase: "stream delivery contract, PS7"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - ros_ws/src/jugglebot/jugglebot/cover_text.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - tests/ros/test_launch_nodes.py
  - tests/ros/test_cover_text.py
  - tests/ros/test_teensy_bridge_node_bridge_diag.py
  - plans/active/stream-delivery-contract.md
  - logbook/2026-12-06-stall-work-lands.md
  - logbook/INDEX.md
---

# The stall work lands on main

**What landed.** Branch `offline/stall-fw56-int-r3` (can-bridge FW 56 / PROTOCOL 15, the stream forwarder
process with the hold, configurable Setpoint frame depth) merged with `origin/main`, as `offline/stall-fw56-land`.
**Why.** Sitting 2026-12-06 flew it on the robot: 571 Throws in 28 Attempts, no end caused by a delivery
delay, forwarder loop gap 17.8 ms at most, 29 bridge-node stalls of up to 68 ms ridden
(`logbook/2026-12-06-sitting-debrief.md`).

**Default flip (owner, 2026-12-06).** `stream_forwarder` defaults to true in `jugglebot_launch.py`;
`stream_forwarder:=false` is the in-process path. The node parameter default, the bench launch
(`teensy_bridge_launch.py`), `stream_forwarder_fault_injection` and `bench_stream_probe` stay off. A
forwarder that cannot start stops the bridge node with an error line (no silent fallback); one that dies while
armed is logged and the firmware cover STOP then the stale-setpoint E-stop are the safe state. Frames stay 3 / 3
Knots: at 7 / 4 human Catch plans 12 of 17 lobs level against 16, so the deeper frame waits until that is fixed.

**Two text fixes.** The emitter wake-gap WARN now quotes the Hand and Leg covers for the configured frame
depth (70 / 80 ms at 3, 170 / 180 at 7; `jugglebot/cover_text.py`, pinned to `gap_monitor.covers_ms`). The STOP
WARN's downlink summary printed the `setpoints_lost` gauge as "lost +N (total M)", which went negative
("lost +-4") while the true loss was 0; it now reads "unacknowledged now M (change +N)". The episode
summary line ("lost %d") reads the same gauge and was left alone.

**Plan text.** Phase S7 records Sitting S2 as flown and passed, the 150 Attempts changed to 150 Throws, the
unmeasured "emitter tick CPU" criterion, and open question 5 carries the measured 0.226 rev Hand step against
the 0.0689 rev envelope (owner decision pending).

**Stays unshown on hardware.** The deeper frame's tentative Knots were never needed in flight, no hold formed,
no staleness E-stop, no mid-stroke STOP on the robot. Those rest on the bench Sittings of 2026-12-05.

Verification: full gate (2026-12-06, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, at d0ecbdcf): 12895 passed, 1 failed, 53 skipped, 1 xfailed, then 18 serial passed. The one failure was `tests/sim/test_glossary_avoid_words.py` on a word in `logbook/2026-12-06-sitting-debrief.md`, an entry already on `main`; it was fixed on `main` and merged in, and after that (2026-12-06, `pytest tests/sim/test_glossary_avoid_words.py tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_plans_index.py -q`) all passed. An independent audit of the three landing commits found nothing on the Setpoint path; its follow-ups are in the last commit.
