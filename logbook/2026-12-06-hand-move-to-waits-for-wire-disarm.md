---
title: "/hand_move_to waits (bounded, 1 s) for the wire to read disarmed before it sends HAND_MOVE_TO, and refuses without sending on a timeout (BUG-180)"
type: bugfix
date: 2026-12-06
status: complete
phase: "BUG-180 (hand_move_to after a disarm)"
subsystem: can-bridge
files_changed:
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - tests/ros/test_teensy_bridge_node_hand_jam.py
---

# /hand_move_to waits for the wire to read disarmed

**What was wrong.** The FEAT-73 bench Sitting debrief of 2026-12-05 found that `/hand_move_to` checks only the host flag (`_mpc_active`). A disarm is staged until the next 10 Hz heartbeat, and the firmware rejects HAND_MOVE_TO while its Setpoint output is active. So a move sent within about 100 ms of a disarm could come back `ERR_REJECTED`. The arm, park and clear paths already wait for the wire through `_wait_wire_disarmed`.

**What changed.** `_svc_hand_move_to` now calls `_wait_wire_disarmed(1.0)` after its existing refusals and before the RPC. If the T2J heartbeat still reads armed after 1 s, the call is refused and nothing is sent. It is never retried. Nothing else changes: the move's target, speed and current limit are as before, and the wait only delays an operator bench call that already blocks until the move ends. The diagnosis is still `hypothesis` on hardware: whether the race is gone is a bench-hand check (the Item's `## Sitting` section).

## Verification

- 2026-12-06, `tools/night_shift_nonet.sh python -m pytest tests/ros/test_teensy_bridge_node_hand_jam.py -q`: **15 passed** (two new tests: the move goes out only after the heartbeat flips to disarmed; a wire that stays armed is refused after the 1 s bound with nothing sent). Without the node change, both new tests fail (`-k wire`: 2 failed).
