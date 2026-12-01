---
title: "Record each Attempt: a GUI toggle that records every Attempt on the Wave camera from its motion start to 2 s after its end, with a node-side policy, a motion_start event on skills/attempt and an EDGE-mode guard"
type: feature
date: 2026-12-01
status: complete
phase: "Wave camera"
subsystem: [gui, ros-nodes, wave-camera]
tags: [wave-camera, record-each-attempt, skills-attempt]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/can/camera_auto_record.py
  - ros_ws/src/jugglebot/jugglebot/can/wave_camera.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - ros_ws/gui/js/camera-panel.js
  - ros_ws/gui/js/main.js
  - ros_ws/gui/js/state-minimap.js
  - ros_ws/gui/js/replay/policy.js
  - ros_ws/gui/js/replay/allowlist.js
  - ros_ws/gui/replay/schema.py
  - ros_ws/docs/choreography.md
  - ros_ws/gui/index.html
  - ros_ws/gui/css/camera-panel.css
  - ros_ws/docs/wave_camera_can_adapter.md
  - tests/ros/test_camera_auto_record.py
  - tests/ros/test_teensy_bridge_node_wave.py
  - tests/ros/test_skill_node.py
  - tests/ros/test_gui_record_panel.py
  - tests/ros/js/record_panel_harness.js
  - logbook/2026-12-01-record-each-attempt.md
---

# Record each Attempt

**What.** The owner asked for a GUI toggle that, when ticked, records each Attempt on the Wave camera from the moment Jugglebot movement starts until 2 s after the Attempt ends. The full contract is in `ros_ws/docs/wave_camera_can_adapter.md` § 8.1.

- **Motion start.** `juggle_start` is the wrong signal: `_juggle_goal` publishes it after `_start_pattern` returns, and the pre-level move (`_prelevel`, a `trajectory/go_to_pose`) has already run inside that goal callback. `skill_node` now publishes `motion_start` (fields `pattern`, `via`) on `skills/attempt` once per accepted goal, just before its first motion request: the pre-level move, or else the first `install_segment` (e.g. `columns_1ball`, which does not pre-level). A refusal that comes after the goal moved carries `moved='1'`. The `_juggle_execute` outer guard now publishes `juggle_end` with outcome `ERROR`, so every accepted goal ends.
- **Policy** `jugglebot/can/camera_auto_record.py` (pure Python), hosted by `teensy_bridge_node`, which owns the camera intents. The node subscribes to `skills/attempt` and runs START/STOP on its own worker thread through the same `_wave_record` path as the REC/STOP buttons. `skill_node` only publishes, so the camera cannot delay motion. Rules: a refusal before motion records nothing; a second goal's refusal while one runs ends nothing; a motion start inside the 2 s tail extends the take; a manual take is never stopped by auto; unticking does not cut a take; an unavailable camera is skipped with one WARN line; a take with no end is stopped at 600 s.
- **Ownership (owner, 2026-12-01).** The adapter is going EDGE-only, where every stop is a toggle pulse, so a stop for a take that already ended would turn the camera back on. Auto keeps ownership only while the adapter still reports the take auto started (its `cmd_seq`, the ack's `recording_seq`). Ownership drops silently, with nothing more sent for that Attempt, on (a) a manual REC or STOP through the record services from any client, or (b) a STOP or AUTO_STOP event, a START for another `recording_seq`, or a heartbeat no longer RECORDING or echoing another `cmd_seq`. The worker re-checks immediately before it sends the tail's stop. The camera's own REC button is not detectable host-side; the adapter firmware handles that side.
- **CLIP_MISSING guard.** An auto START acked `CLIP_MISSING` lets the take finish, then turns auto-record OFF with a WARN. A start with no clip line is a failed take whatever the cause. Today's Sitting bag `2026-12-01_20-38-26` shows the FW 1 case: the adapter needs LVL, the Wave boots to EDGE, every take is inverted. The adapter firmware is now EDGE-only (FW 2, the same day), so the WARN and the `evaluate_ack` CLIP_MISSING message say: check the Wave is on and its GPI is EDGE (its boot default); FW 1 needs LVL, so reflash an adapter that reports FW 1.
- **Interfaces.** `camera/auto_record_attempts` (SetBool) and `camera/auto_record` (DiagnosticStatus, 1 Hz and on change, bagged). The toggle is OFF at launch, and `record_each_attempt:=true` turns it on. The GUI checkbox in `#camera-panel` shows the node's report, never the last click.

**Control-system check.** Nothing on the motion path changes behaviour. The skill tick and the goal callback each gain one lock acquire and one non-blocking `publish` per Attempt, placed before the request is sent. No new wait, and no change to timing, feedforward or the segment requests.

**Verification.** Gate (`flock /tmp/jugglebot-tests.lock ./run_tests.sh -q`, run 2026-12-01 22:20 in the worktree): **RESULT: PASS**, parallel 877 s and serial 35 s, 912 s in all. The progress lines count 12,467 passed, 55 skipped, 2 xfailed and 0 failed. Scoped: `pytest tests/ros/test_camera_auto_record.py` (32 pass), with the node-wiring tests in `test_teensy_bridge_node_wave.py` (four of them pin that a take ended outside auto gets no stop at the Attempt's end), the `motion_start` tests in `test_skill_node.py`, and the checkbox tests in `test_gui_record_panel.py`.

**Hardware.** 2026-12-01, a short robot Sitting with the camera on, after adapter FW 2 (EDGE-only, `logbook/2026-12-01-wave-camera-edge-mode-firmware.md`) was flashed: the owner reports that all of this behaviour works as expected. That includes each Attempt recorded from motion start to 2 s after its end, and the manual-stop handling.
