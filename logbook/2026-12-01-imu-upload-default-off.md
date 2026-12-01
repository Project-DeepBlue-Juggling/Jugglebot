---
title: "Platform IMU upload after each Attempt is OFF by default"
type: feature
date: 2026-12-01
status: complete
phase: "Platform IMU"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/docs/platform_imu_protocol.md
  - tests/ros/test_teensy_bridge_node_platform_imu.py
subsystem: [ros, tracking]
---

# Platform IMU upload after each Attempt is OFF by default

**What.** The owner asked for the IMU uploads to be off by default (2026-12-01). The `teensy_bridge_node` parameter `imu_upload_after_attempt` now defaults to `False` (it was `True`). With the toggle off the ring is never frozen at an Attempt's end and the gate refuses nothing, so Attempts can follow each other without waiting 20 to 50 s for an upload. The GUI checkbox "Upload IMU data after each Attempt" still turns it on for the life of the node (not persisted), and `ros2 run`/launch can pass `imu_upload_after_attempt:=true` as a node parameter. The `PlatformImuService` library default is unchanged; the node sets it from the parameter at start.

**Why.** The owner's ask; the per-Attempt upload wait is only worth paying in a Sitting that wants the IMU data.

**Control-system check.** No motion path changes. The only behavioural effect is that, by default, no upload runs between Attempts, so the upload gate never refuses a motion-starting command.

**Verification.** 2026-12-01, `pytest -q -n 4 tests/ros/test_teensy_bridge_node_platform_imu.py tests/ros/test_teensy_bridge_node_imu_trigger.py tests/ros/test_platform_imu_gate.py tests/ros/test_gui_imu_upload_panel.py tests/teensy_link/test_platform_imu.py`: **274 passed**. `test_status_topic_publishes_progress_fields` now pins the OFF default (status reports `upload_after_attempt` = 0 and `attempt_ended` returns False); the two upload tests turn the toggle on explicitly. Gate: see the commit message.
