---
title: "skill_node no longer deadlocks on its own reload lock when the Robot frame goes unsettled between human Catch lobs (BUG-201)"
type: bugfix
date: 2026-12-09
status: complete
phase: "Sitting 2026-12-09 debrief, held branch offline/fixes-2026-12-07-hop"
related_issues: [BUG-201, BUG-197]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/ros/test_skill_node_human_catch.py
  - logbook/2026-12-09-human-catch-reload-lock-deadlock.md
  - logbook/INDEX.md
---

# skill_node no longer deadlocks on its own reload lock (BUG-201)

**What happened.** At the Sitting of 2026-12-09, skill_node hung twice during a `human_catch` goal. The first
hang was in launch 1 at 19:28:55, HOLDING after a Catch. The second was in launch 2 at 19:41:23, RETURNING after
the REST retired. Both times it stopped catching and stopped answering `ros2 param get/set` and the action
cancel. Mocap reported `robot_frame_settled=0` 0.08 s and 0.57 s after each hang's last skill_node line. That
was the only unsettled report inside a human Catch between-executors window in either launch, and five unsettled
reports during Columns did no harm.

**Cause.**
- BUG-197's fix (7ddf372a, this branch) runs `_hc_machine_end` inside `_hc_service`'s `with self._reload_lock`.
- `_hc_machine_end` built its own `_observations(now)`. That reads
  `robot_frame_settled=(self._robot_frame_settled or self._attempt_running())`, and `_attempt_running` takes
  `_reload_lock`.
- `threading.Lock` is not reentrant, so the tick thread blocked forever while holding `_tick_lock` and
  `_reload_lock`.
- The 25 ms tick timer is reentrant, so each later tick parked one more thread of the 5-thread executor. Within
  about 100 ms no subscription, parameter service or action cancel could run.
- The `or` short-circuits, so the deadlock needed an unsettled frame. That is why it never showed in the BUG-197
  tests or the offline gate.

**Fix.** `_hc_service` takes the `_observations(now)` snapshot before it takes `_reload_lock`, and passes it to
`_hc_machine_end(ctx, now, obs)`. The predicates, their order and their words are unchanged.

**Control-path check.** The snapshot comes about 0.1 ms earlier in the same tick. Its inputs are subscription
caches written on other threads, so they were never atomic with the lock anyway. While an executor is live the
snapshot goes unused; it costs a few attribute reads per tick against the 25 ms budget. Nothing on the Leg or Hand
command path, planning, feedforward or Segment timing changes.

**Tests.** Three new tests in `tests/ros/test_skill_node_human_catch.py` unsettle the frame through
`_on_mocap_status` and tick once in a daemon thread joined for 2 s, so a regression fails instead of hanging the
worker:
- `test_an_unsettled_robot_frame_while_waiting_does_not_deadlock_the_tick`
- `..._while_holding_...` (the state of launch 1)
- `..._while_returning_...` (the state of launch 2, after the REST retired)

Each asserts that the tick returns, both locks are free and the goal has not ended. All three fail on 93c53c5d with
`AssertionError: the tick deadlocked` and pass with the fix.

**Verification.**
- 2026-12-09, `python -m pytest tests/ros/test_skill_node_human_catch.py tests/ros/test_skill_node_robot_frame.py -q -p no:xdist`:
  **75 passed**. The 3 new tests failed with the fix stashed.
- 2026-12-09, `flock /tmp/jugglebot-tests.lock ./run_tests.sh` on this change over 93c53c5d: **parallel 13067 passed,
  60 skipped, 1 xfailed in 990.59 s; serial 9 passed; RESULT PASS** (total 1038 s).
