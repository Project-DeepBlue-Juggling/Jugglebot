---
title: "Ball Butler auto-calibration (FEAT-88): the orchestrator calibrates BB once per BB boot with no click, as soon as BB is Idle, mocap is ready and no goal runs; Homing no longer calibrates BB. Switch bb_auto_calibrate, default on. Unflown."
type: feature
date: 2026-12-15
status: complete
phase: "Ball Butler calibration"
related_issues: [FEAT-88]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/bb_auto_calibrate.py
  - ros_ws/src/jugglebot/jugglebot/orchestrator_node.py
  - ros_ws/src/jugglebot/jugglebot/state_machine.py
  - ros_ws/src/jugglebot/jugglebot/ball_butler_node.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/mocap_status.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - ros_ws/docs/choreography.md
  - tests/ros/test_bb_auto_calibrate.py
  - tests/ros/test_orchestrator_node.py
  - tests/ros/test_state_machine.py
  - tests/ros/test_ball_butler_node.py
  - tests/ros/test_mocap_status.py
---

# Ball Butler auto-calibration on every BB boot

**What.** Owner decisions of 2026-12-14: calibrate BB once per BB boot, start at once (no countdown), any robot state but never during a goal, default on. The decision lives in the pure `jugglebot/bb_auto_calibrate.py`; `orchestrator_node` feeds it each tick and calls `bb/calibrate` itself, outside its operation slots, so no refusal or failure can reach `ctx.operation_result` or FAULT the robot. HomingHandler now goes `home -> IDLE`; the `bb_calibrate` request, its QTM-race carve-out, `_is_qtm_refusal` and `ctx.bb_calibration_skipped` are gone. The GUI Calibrate button (straight to the bridge's `bb/calibrate`) is unchanged. Off switch: launch argument `bb_auto_calibrate:=false` (orchestrator parameter of the same name).

**Boot signal.** A boot is the first connected `bb/heartbeat` of the launch (BB powered before the launch counts, per the owner) or a heartbeat in `BOOT` after any other state or after the heartbeat was lost. `BOOT` is the firmware's homing state, entered at every power-up, every FW-update reboot and every reset from `ERROR` (`StateMachine::reset`), and each of those re-homes the yaw axis, which is what makes a calibration stale. Ruled out: the `connected` rising edge alone (a link flicker or bridge restart with BB still Idle would sweep for nothing, and a reboot inside the stale window would be missed); the STATUS frame's `bb_uptime_s` reset (1 Hz, FW 10 only, and it adds nothing `BOOT` does not already show). Note that `bb/reset` from ERROR therefore also triggers one sweep.

**Goal busy.** Waits while the heartbeat is lost or not Idle (a Throw, a Feed, `CALIBRATING`, `ERROR`), while a juggle goal runs (`skills/attempt` `juggle_start`..`juggle_end`, which skill_node publishes for every goal source; the names are pinned to skill_node's constants), while a BB accuracy-calibration session runs (new latched `bb/accuracy_calibration_active` Bool from ball_butler_node, the one new topic), while the robot is in FAULT, while `bb/calibrate` is not advertised and while `mocap/status` is not ready (the shared `mocap_status.evaluate`).

**Retries.** A refusal (`success=False`, nothing swept) retries when ready, at least 10 s apart, at most 3 per boot, then one WARN to click Calibrate. An accepted call consumes the boot: a failed sweep (`bb/calibration_attempt`), no answer in 30 s, or no `CALIBRATING` heartbeat within 5 s of acceptance each give one WARN and nothing fires until the next boot. A sweep seen from elsewhere (the button) also consumes the boot. So at most one commanded sweep per boot.

**Verification.** Scoped while iterating (2026-12-15, `pytest tests/ros/test_bb_auto_calibrate.py tests/ros/test_orchestrator_node.py tests/ros/test_state_machine.py tests/ros/test_ball_butler_node.py tests/ros/test_mocap_status.py -q`): all pass. Gate (2026-12-15, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, from the scratch worktree): **PASS**, parallel 13654 passed / 67 skipped / 1 xfailed, serial 18 passed, total 1160 s.

**Unflown.** FEAT-88's `## Sitting` section holds the fly check.
