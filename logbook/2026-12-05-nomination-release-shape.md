---
title: "skill_node's nomination plans with trajectory_node's release shape: the release_acc_step value rides trajectory/status, is latched once per goal, and every install or check request asserts it, refused RELEASE_ACC_STEP by name before any solve (FEAT-77)"
type: feature
date: 2026-12-05
status: complete
phase: "FEAT-77 (release shape A/B)"
subsystem: motion
related_entries:
  - 2026-12-04-release-shape-parameter.md
files_changed:
  - ros_ws/src/jugglebot_interfaces/srv/InstallSegment.srv
  - ros_ws/src/jugglebot_interfaces/msg/TrajectoryStatus.msg
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/ros/conftest.py
  - tests/ros/test_install_segment.py
  - tests/ros/test_skill_node_check.py
  - tests/ros/test_skill_node_nominate.py
  - tests/motion/test_skills_nominate.py
---

# Nomination plans with the release shape trajectory_node uses

**What was wrong.** The 2026-12-04 entry made the release shape an operator parameter on `trajectory_node` (`release_acc_step`) but left skill_node's offline nomination, and its Columns first-cycle check, on the module default (the step). Probed 2026-12-05 (a one-off call of `nominate.walk_schedule` at `default_limits()`, two runs, entries `hop` and `t0`, identical results): Columns 125 mm / Dwell 0.27 / Apex 1.15 is admitted with the step and refused `HAND_LIMIT_ACC` with the continuous shape (4658.11 against 4500 rev/s^2); Apex 0.95 is admitted with both. In the continuous arm a goal nominated as the step was then refused by the planner at install, with nothing to explain it.

**What changed.** `trajectory_node` stays the one source of the shape. It publishes it on `trajectory/status` (`release_acc_step`, `'true'` / `'false'`, `''` = absent). skill_node reads it once per goal, inside `_start_pattern`'s start lock (`_release_acc_step_goal`), and `_release_acc_step()` returns that latch while a goal starts or runs, else the live status value. `NominationConfig.release_acc_step` (default `None` = the module default, part of the cache key) and the first-cycle check plan with it. `_segment_request` asserts it on every install and check (`InstallSegment.release_acc_step`), and `trajectory_node.release_acc_step_refusal` refuses a mismatch with code `RELEASE_ACC_STEP` before any solve, naming the parameter and both values. A nomination off the default says `continuous release (release_acc_step=false)`. **Needs** `colcon build --packages-select jugglebot_interfaces jugglebot`.

## Discussion

**Failure modes the design prevents.** (1) The nomination accepts a goal that the planner then refuses mid-Attempt: it now plans with the latched shape. (2) The nomination and the installs disagree silently because the value moved between them: the latch is per goal, and the request carries it. (3) A switch lands between skill_node's read and trajectory_node's solve: the solve compares against the same `seg_cfg` snapshot it plans with, so it plans the asserted shape or refuses by name. (4) The operator forgets a second parameter: there is no second parameter.

**Ruled out.** (a) A skill_node copy with a mismatch refusal, the `planner_mode` pattern. In that pattern the request selects the planner. For the shape, `trajectory_node` must keep owning the value, because its mid-goal fence (`_hold_change_blocker`) and the BUG-57 top-stop reasoning behind `RELEASE_SHAPE_MIXED` are written against its parameter. Two parameters also mean two commands per switch, and a forgotten one is a refusal at every Attempt. (b) A `GetParameters` call on `/trajectory_node` at goal accept needs no interface change for the read, but it puts a blocking round trip and a service-discovery timeout on the accept path, and it still leaves the read-to-solve window open. A `/parameter_events` watcher on its own is asynchronous: an install can be solved before the event is handled, which is failure mode 2. A reply field naming the solved shape is after the fact: the segment may already be streaming, the lesson of `TILT_NOT_HONOURED`. **Chosen (c):** the status field follows the `_live_limits` precedent (skill_node already judges nominations by the leg limits it reads off `trajectory/status`), costs no blocking call, and reads `''` as the module default when trajectory_node is down. The request assertion closes every remaining window. The fields are strings because a bool cannot say "absent". Two fields are added to the interfaces, so both packages must be rebuilt. With a stale interfaces build, both nodes skip the fields (`hasattr`) and behave as on 2026-12-04, gap included.

**Walk-through.** *Attempt start:* the operator sets `release_acc_step false` between Attempts (the fence passes because nothing streams). The next status (5 Hz) carries `'false'`, and the goal's start lock reads it. The nomination, the first-cycle check and every request use `False`, and each request passes the node's check. If the goal arrives within one status period of the set, the latch is still `'true'`, so the first request (the first Segment's check or install, before any motion) is refused `RELEASE_ACC_STEP`, and the next Attempt latches correctly. *Switch mid-Sitting during an Attempt:* refused by the node while a plan streams or a solve is in flight. In a pause where nothing streams (a Feed wait), the switch applies, the status moves, and the latch does not. The next request is refused by name and the Attempt ends on that code. `RELEASE_SHAPE_MIXED` is untouched and still guards any splice. A switch that lands after the node's snapshot but before `_solves_in_flight` rises is planned with the snapshot, which is the asserted shape, and the next request is refused. *Default:* every request asserts `'true'`, the node holds `True`, and plans are unchanged. The one difference on the wire is the asserted field.

**Open (not this change).** `pre_release_hold_s` has the same gap: nomination plans with the `SegmentConfig` default hold whatever `trajectory_node` holds. It is 0 by default and FEAT-77 keeps it at 0.

**Residuals (audit, 2026-12-05).** (1) Staleness: the goal's latch can be up to one status period (0.2 s) behind a `ros2 param set`, and an empty or stale status (no status yet, an old publisher, trajectory_node gone) now logs ONE warning at the goal-start latch and per `skills/nominate` call (`_warn_if_release_shape_unconfirmed`, same `_TRAJ_STATUS_STALE_S` as the node's other status checks), naming the assumed value; it is warned, not refused. The first request's `RELEASE_ACC_STEP` refusal stays the enforcement. (2) `KIND_BUMP` requests carry no assertion; they are covered by the node's mid-goal parameter fence and `RELEASE_SHAPE_MIXED`.

## Verification

- Scoped (2026-12-05, `pytest -q -x tests/ros/test_skill_node_check.py tests/ros/test_skill_node_nominate.py`, after the audit fixes): **100 passed in 51.26 s**.
- Gate before the audit fixes (2026-12-05, `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q`): `Summary [gate]: parallel 884s (rc=0) | serial 43s (rc=0) | total 927s`, `RESULT: PASS`.
- Gate after the audit fixes (2026-12-05, `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q`): `Summary [gate]: parallel 1003s (rc=0) | serial 60s (rc=0) | total 1063s`, `RESULT: PASS`.
