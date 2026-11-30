---
title: "BUG-160: Ball Butler's online aim learner - one capped offset per target (g 0.3, cap 40 mm) learned Feed by Feed from the Tracker's Fit; it replaces the 2026-10-09 table (now launch default false), the announced landing stays the uncorrected target"
type: bugfix
date: 2026-11-30
status: complete
phase: "BUG-160 (offline work after the Sitting of 2026-11-30)"
subsystem: [ball-butler, ros]
related_items: [BUG-160]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/bb_aim_learner.py
  - ros_ws/src/jugglebot/jugglebot/ball_butler_node.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - tests/ros/test_bb_aim_learner.py
  - tests/ros/test_ball_butler_node.py
  - tests/ros/test_perception_console_lines.py
  - tests/ros/test_launch_nodes.py
  - tests/ros/test_skill_node.py
  - ros_ws/docs/choreography.md
tags: [feed, aim, learner]
---

# BUG-160: Ball Butler's online aim learner

**What.** Ball Butler's Feed error is a drifting range error along the throw line (launch means -18..+17 mm), and the 2026-10-09 affine table now adds about 30 mm of shortfall (pooled median |dx| 23.9 mm with it, 10.5 mm without). New pure module `jugglebot/bb_aim_learner.py`: one offset `c` per target key (BB-local mm), command at `target + c`, after landing `r = Fit landing (at the announced plane) - announced landing`, `c <- clip(c - 0.3 r, 40 mm)`. Gates NO_FIT / FIT_POOR (< 20 samples, spread of the last 8 > 15 mm, last sample > 0.15 s before landing) / OUTLIER (|r| > 60 mm) leave `c` bit for bit. State in `temp/runtime/bb_aim/bb_aim_state.json` (atomic write, stale after 12 h, a malformed file starts at zero).

`ball_butler_node`: `bb/throw_at_target` applies the learner in place of the table; real throws register a pending Feed keyed by the announcement's throw_time; a `balls` subscription latches the converged Fit (source `ball_butler`, throw_time within 1 ms, IN_FLIGHT, before landing - 20 ms) and a 5 Hz timer finalises at landing + 0.5 s (NO_FIT at + 5 s). Latched `bb/aim_learner_status`; `skill_node` WARNs when it reads ON with a non-zero `columns_feed_bb_bias_mm`. Launch: `bb_aim_learner` (default true, the off switch); `apply_aim_correction` default now false; both on logs an ERROR and runs the learner alone. Accuracy-calibration throws neither apply nor learn; `aim_only` applies `c` but learns nothing.

**Why this design.** The design unit's replay (153 Feeds, 11-27..11-30): from zero at g 0.3 the 2026-11-30 20:26 launch goes from 19.1 to 8.8 mm, inside 10 mm from about Feed 4. Design report and prototype: the 2026-11-30 offline scratch (`report-bb-learner-design.md`, `bb_aim_learner_proto.py`).

**Safety.** `clip_to_cap` is the single cap enforcement point and `correction()` applies it on every read, so a hand-edited, NaN or over-cap stored value never reaches the command. The announcement keeps the uncorrected target (the Catch is planned on it, pinned in `test_the_fed_catch_is_planned_on_the_announced_landing`). A throw the solver refuses for the shifted target is refused before any goal or announcement and learns nothing. With the learner off the command path is the pre-learner code path.

**Not yet flown.** BUG-160's flown pass is judged from Feed 4 on; expect about 6-9 mm median |dx|. The cap (40 mm) is the main session's decision for the owner's review.

## Verification

- 2026-11-30, `python -m pytest tests/ros/test_bb_aim_learner.py -q`: 47 passed (stage 1).
- 2026-12-01, `python -m pytest -q tests/ros/test_bb_aim_learner.py tests/ros/test_ball_butler_node.py tests/ros/test_perception_console_lines.py tests/ros/test_launch_nodes.py` plus every tests/ros file that reads `jugglebot_launch.py` (launch_priority, launch_console, runtime_writes_untracked, teensy_bridge_node_shutdown_stow, rosbridge_websocket_lean, stream_tuning, dds_shm, bridge_launch_sigterm, choreography_map, teensy_bridge_node_install_skew): 350 passed after regenerating `ros_ws/docs/choreography.md` (`python tools/gen_choreography_map.py`; the node graph gained `balls` -> ball_butler_node and `bb/aim_learner_status`).
- 2026-12-01, `python -m pytest -q tests/ros/test_skill_node.py -k "aim_learner or bb_bias or columns_feed or columns_bb_announcement or fed_catch or subscri or announcement or latched or robot_frame"`: 43 passed. The full file was not run here (the shared test lock was held by the main session's gate); the full gate is the main session's.
