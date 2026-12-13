---
title: "A fast service reply lost in Foxy call_async blocked the skill tick for 2 s and ended a Columns Attempt (BUG-221): race-free call helper, schedule-bounded non-terminal bump wait, timeout trace"
type: bugfix
date: 2026-12-13
status: complete
phase: "Offline after the Sitting of 2026-12-13"
related_issues: [BUG-221]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/ros/test_skill_node_service_reply_race.py
---

## What and why

Two Columns Attempts ended `WINDOW_TOO_SHORT` after the tick thread sat the full `_SERVICE_WAIT_S` (2.0 s) in `_wait_future` on a bump the server had refused in about 6 ms, under `_tick_lock`; the next CATCH then dispatched after its Landing. Foxy `rclpy.Client.call_async` sends the request and only then stores its future in `_pending_requests`, unlocked; the executor thread drops a reply whose sequence is not registered yet (`executors.py:362-371`, bare `pass`). **The lost-reply mechanism is probable, not proven on the robot**: both losses were the fastest kind of reply, but nothing recorded the client-side receive. The new trace decides it at the third occurrence.

Changes (`skill_node.py`):
- `_call_service(cli, req)` replaces `call_async` on every service client (install/check/bump, hold, bb throw, go_to_pose, the Feed request, lane recovery, bb cancel). The client's `_pending_requests` becomes an `_EarlyReplyDict`: a reply that finds no future parks one, registration adopts it. Feature-detected (real Foxy-shaped `Client`, `rclpy_send_request`, the attribute names verified against `/opt/ros/foxy/.../client.py`); anything else falls back to plain `call_async`.
- `_bumper` waits at most `t_catch - BUMP_FREEZE_LEAD_S - now` (capped by the existing `_SERVICE_WAIT_S`), and a timeout is a non-terminal `BUMP-DECLINED SERVICE_TIMEOUT`, logged once with the wait time. No limit, margin or guard changed.
- Instrumentation: a timed-out wait logs request id and send / registration / receive stamps; an absorbed early reply logs the same stamps.

## Verification

- 2026-12-13, `pytest tests/ros/test_skill_node_service_reply_race.py -q`: 6 passed (includes a control showing plain `call_async` drops the early reply, and the bump-bound / non-terminal test).
- 2026-12-13, all `tests/ros` files that import `skill_node` (`grep -rl "skill_node\|_call_service" tests/ros/*.py`, 43 files, `-n 4`): result in the commit message and the hand-off report.
- Not run: the full gate (owner runs it). Unflown on hardware.
