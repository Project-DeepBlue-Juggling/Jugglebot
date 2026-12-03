---
title: "Human-Throw detection gets a height floor (BUG-175): a first sample below z 150 mm never starts a human_throw track"
type: bugfix
date: 2026-12-03
status: complete
phase: "BUG-175 human-Throw height floor"
subsystem: tracking
tags:
  - tracking
  - human-catch
  - config
related_issues:
  - BUG-175
files_changed:
  - config/hardware_config.yaml
  - config/generated/hardware_config.py
  - config/generated/hardware_config.h
  - ros_ws/src/jugglebot/jugglebot/hardware_config.py
  - ros_ws/src/jugglebot/CatchingCone_code/hardware_config.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/hardware_config.h
  - ros_ws/src/jugglebot/Teensy_code_platform/hardware_config.h
  - ros_ws/src/jugglebot/jugglebot/tracking/matcher.py
  - ros_ws/src/jugglebot/jugglebot/ball_tracker_node.py
  - tests/tracking/test_matcher.py
  - tests/ros/test_ball_tracker_frame_stamp.py
  - tests/ros/test_ball_tracker_gate.py
  - logbook/INDEX.md
---

# Human-Throw height floor (BUG-175)

**What.** `TRACKING_HUMAN_THROW_MIN_START_Z_MM = 150.0` (YAML `tracking.human_throw_min_start_z_mm`, beside the BUG-92 exclusion box). `BallTracker._detect_parabolic` does not open a track for a marker whose FIRST sample has z below it; same place and same rule as the box, Mocap (world) frame, read once at node start. A bare `BallTracker()` has no floor (opt-in like the box); the node wires it from config and prints it in the startup line.

**Why there and not elsewhere.** `matcher.py` documents "no height floor" for the ANNOUNCED path on purpose (Ball in the Cup at 717-742 mm at the throw instant). The human-Throw detector is a separate path that announced Balls, Catch confirmation, trapped-Ball detection and Ball Butler Feeds never enter, so a floor there cannot blind them. Placing it in the emitter instead would still create, publish and GUI-show the phantom Ball and let it suppress a real track through `_is_near_existing_ball`; placing it in the matcher's general association would break the Cup and Platform. The floor reads the first sample only, so a started flight is never cut when it descends through it.

**Value, from data.** Replay of `/mocap_data` through the real tracker with human detection on (probe `tools/probes/human_throw_bench.py` loaders, 2026-12-03). 2026-12-02 goal window (log 22:47-22:49): 84 slow tracks, 52 of them first seen at z -75..+10; none between 10 and 300 mm. Detected real lobs there start at z 1035-1352. 2026-09-15 floor marker: z 95. 2026-11-02 human bags (robot moved aside): 92 detected lobs, lowest starts 187, 197, 223, 235, 239, 256, 270 mm (7 below the owner's 300), the rest 415+. 150 keeps every detected lob (margin 37 mm to the lowest) and removes every observed low track (margin 55 mm over the 95 marker, 140 over the 12-02 tracks). The owner's 300 is also enough for 12-02 but costs those 7 lobs. Frame: robot Base nodes z = 0 in the Robot frame, whose origin is z +3 mm in the Mocap world; Platform at Stow about 580 mm, Active pose about 750 mm, Cup 830 mm.

**Does it un-stick the goal?** No, not by itself. The 65 s wait was the goal's 10-Throw budget with no real Throw in the window (ids 222 then 327): the 105 slow tracks were already rejected by the 500 mm/s gate and never counted. The floor stops 52 of the 84 slow tracks becoming `human_throw` Balls at all (GUI phantoms, `HUMAN-THROW-REJECTED` noise). The other 32 are static markers above the floor: 20 at (834, -190, 622) mm and 12 on Ball Butler frame cells at z 1729-2312 that sit outside the BUG-92 box (x < -1028 or z > 1901). Widening that box is a threshold change and is left to the owner.

**Verification.** 2026-12-03, `pytest tests/tracking tests/ros/test_ball_tracker_frame_stamp.py tests/ros/test_ball_tracker_gate.py tests/ros/test_ball_tracker_plumb_gravity.py -q`: 168 passed. New: `tests/tracking/test_matcher.py::TestHumanThrowHeightFloor` (resting ball below the floor starts no track; control without floor does; same marker above does; lowest bag lob z 187 and a 700 mm lob detected; a running track dipping through the floor is kept; an announced Ball released at z 200 still confirms), the wiring test in `test_ball_tracker_frame_stamp.py` and the bare-default pin in `test_ball_tracker_gate.py`. The other Tracker consumers are pinned by the unchanged announced, FlightFit and trapped-ball tests in `tests/tracking/`.
