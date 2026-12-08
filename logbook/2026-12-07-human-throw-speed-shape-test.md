---
title: "A human Throw must rise at 2500 mm/s or more and move sideways at 1500 mm/s or less (BUG-199)"
type: feature
date: 2026-12-07
status: complete
phase: "Human Throw detection, Sitting 2026-12-07"
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/tracking/human_throw_event.py
  - ros_ws/src/jugglebot/jugglebot/tracking/flight_fit.py
  - ros_ws/src/jugglebot/jugglebot/tracking/matcher.py
  - ros_ws/src/jugglebot/jugglebot/ball_tracker_node.py
  - tests/tracking/test_human_throw_event.py
  - tests/ros/test_ball_tracker_human_event.py
  - map/bug-human-throw-detection-passes-phantom-static-markers-into.md
  - logbook/2026-12-07-human-throw-speed-shape-test.md
  - logbook/INDEX.md
---

# Human Throw shape test (BUG-199)

**Why.** On 2026-12-07 three tracks (ids 509, 513, 514: 4.4 to 5.0 m/s, 2.7 to 2.9 m/s sideways, landing 2 to 3 m
behind the Platform) passed the 500 mm/s start-speed rule and reached /human_throws; a running goal would have claimed
them. Across 47 real lobs in three bags every lob rises at 3160 mm/s or more and moves sideways at 1076 mm/s or less.

**What.** `HumanThrowEventConfig` (`human_throw_event.py`, next to D1) gains `min_start_vz_mm_s = 2500` and
`max_start_horizontal_mm_s = 1500`, node parameters `human_throw_min_start_vz_mm_s` and
`human_throw_max_start_horizontal_mm_s`. The existing speed rule is unchanged and runs first. A rejection logs
`HUMAN-THROW-REJECTED id N seq S: rule min_start_vz|max_start_horizontal: ... mm/s ... (other component ...)`.
`FlightFit.start_velocity_mm_s` (vector) is set beside `start_speed_mm_s` in `matcher.py` (promotion state for flight 0,
Kalman velocity at the first admitted sample for a later flight); an unknown vector rejects like an unknown speed.
Not added (not approved): the exclusion-cell list and the landing-radius rule.

**Instant.** The detector evaluates the tracker's start state at promotion. The unit report read the first /balls
state, which is that same state: on launch 2 the 18 rejected tracks' logged start speeds equal the report's `sp` to the
mm/s (max difference 0.0). So the report's margins hold at the detector's instant: smallest real-lob vz 3160 mm/s
(limit 2500), largest real-lob horizontal 1076 mm/s (limit 1500), 47/47 kept.

**Control implications.** Detection only; it can only withhold a human Throw event, so it cannot add motion. The
risk is a real lob rejected (a missed Catch), pinned by the margins above and the Sitting on BUG-199.

**Verification.** 2026-12-07, `pytest tests/tracking tests/ros/test_ball_tracker_human_event.py -q`: 133 passed (iteration run).
Gate: see the commit message and the hand-off report.
