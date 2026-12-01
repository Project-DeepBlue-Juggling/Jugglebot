---
title: "bridge_tick_profile probe: the 10 Hz /link_status callback is not what stalls the bridge's setpoint thread; merging the default-group timers per rate cut stalls >= 20 ms from 56 to 10 offline"
type: optimization
date: 2026-12-01
status: complete
phase: "Sitting debrief offline work"
related_plan: stream-delivery-contract.md
related_issues: [BUG-58, FEAT-72]
files_changed:
  - tools/probes/bridge_tick_profile.py
  - tools/probes/README.md
  - tests/sim/test_bridge_tick_profile.py
  - logbook/2026-12-01-bridge-status-callback-not-the-stall.md
subsystem: [can-bridge, tooling]
tags: [bug-58, feat-72, gil, bridge-stall, executor]
---

**What.** `tools/probes/bridge_tick_profile.py` builds the real `TeensyBridgeNode` under real Foxy rclpy on domain 142 (localhost only), against the tests' FakeTeensy, with no setpoint output. It times every timer callback. A setpoint-shaped thread (1 ms waits) logs its loop gaps. Prototype arms are monkeypatched in the probe only; no production code changed.

**Cost per callback** (CPU ms, median / max, 300 direct calls, idle box): `_publish_link_status` 0.77 / 1.27 (about 110 KeyValue builds 0.5, publish 0.25, all helpers 0.13); `_version_check_poll` 0.78 / 1.70; `_publish_udp_diag` 0.39 / 0.58; `_publish_robot_state` 0.005 / 1.12; every other callback 0.22 or less.

Spinning 30 s, the callbacks took 1.3 s of CPU and the executor's wait-set rebuilds 7.2 s (about 1,400 rebuilds per second).

**The callback is not the stall.** At load 40-45 (36 CPU burners, gc_freeze on), 4 rounds of 30 s: base 80 stalls >= 20 ms and 28 >= 30 ms; with `_publish_link_status` a no-op, 81 and 25. With every timer callback a no-op (2 rounds), 19 against 41, max still 37 ms. At load about 8, the no-op cut the tick-locked 4-8 ms gaps from about 300 to 150 per 40 s and left the 8 ms ones alone.

**GC.** Without gc_freeze (the launch default), a generation-2 collection held the GIL for 58 ms inside the 10 Hz callback, once per 30 s run, and the thread stalled 57-61 ms. With gc_freeze it never appeared.

**Arms** (4 interleaved rounds of 30 s, load 40-50, gc_freeze; stalls >= 20 ms / >= 30 ms / worst max ms / wait-set rebuilds per second):
- base: 56 / 10 / 45.8 / about 1,100
- `merge100`, the four 100 Hz drains on one timer: 46 / 10 / 44.4 / about 620
- `mergerate`, every default-group timer merged per period in today's order: 10 / 0 / 28.8 / about 245
- `single`, SingleThreadedExecutor: 611 / 432 / 74.0 / about 370
- base with `--switch-ms 1`: 71 / 15 / 76.9 / about 980

Only `mergerate` helps. The 1 ms switch interval did not help the real node here, unlike the synthetic harness of 2026-11-30.

**Verification.**
- (2026-12-01, `python tools/probes/bridge_tick_profile.py spin --arm <arm> --secs 30 --gc-freeze --load 36`, Foxy and the main checkout's install sourced, the five arms interleaved per round) the arms table above.
- (2026-12-01, `python -m pytest -q tests/sim/test_bridge_tick_profile.py tests/sim/test_logbook_front_matter.py tests/sim/test_glossary_avoid_words.py tests/sim/test_docs_links.py`) 26 passed in 12.56 s.
- Not run: `test_logbook_index.py` (the main checkout regenerates the index).
