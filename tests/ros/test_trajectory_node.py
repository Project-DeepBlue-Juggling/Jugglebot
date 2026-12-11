"""trajectory_node tests (Phase 1) — seeding, mode gating, services, cadence.

ROS 2 is mocked by ``tests/ros/conftest.py``. These tests drive the node's
callbacks and the emitter directly (``start_emitter=False``) for logic, and spin a
real emitter thread with an injected capturing PUB (no ZMQ bind) for the cadence
assertion. The emitter's frames are fed to a REAL ``SetpointPump`` to re-assert the
production-in-the-loop invariant at the node boundary.
"""

from __future__ import annotations

import time

import numpy as np
import pytest

import jugglebot.hardware_config as hw
from jugglebot.motion.skills import executor as sk_exec_mod
import types

from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from jugglebot_interfaces.msg import (
    DynamicTargetCommand,
    MotorStateSingle,
    PlatformPoseCommand,
    RobotState,
    TrajectoryStatus,
)
from jugglebot_interfaces.srv import GoToPose, SetTrajectoryLimits, TimedTarget

from jugglebot.trajectory_node import TrajectoryNode
from jugglebot.motion import levelling
from jugglebot.motion.ik_solver import (
    quat_to_rot_matrix,
    rot_matrix_to_rotvec,
)
from jugglebot.motion.trajectory import feasibility as feas
from jugglebot.motion.trajectory import planner
from jugglebot.motion.trajectory import HoldPlan
from jugglebot.motion.trajectory import TrajectoryInfeasible
from jugglebot.motion.trajectory.plan import TrajectoryPlan
from jugglebot.motion.trajectory.segment import QuinticSegment
from teensy_link.setpoint_pump import SetpointPump

_ACTIVATE_REV = list(hw.JB_OP_ACTIVATE_POSITION_REVS)


def _go_to_pose_req(x=0.0, y=0.0, z=170.0, duration_s=0.0, lean_gain=0.0):
    req = GoToPose.Request()
    req.pose = Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion())
    req.duration_s = duration_s
    req.lean_gain = lean_gain
    return req


class _CapturePub:
    """Fake SetpointCommandPub: records sent frames + send timestamps (no ZMQ)."""

    def __init__(self):
        self.frames = []
        self.times = []
        self.closed = False

    def send(self, msg):
        self.frames.append(msg)
        self.times.append(time.perf_counter())

    def close(self):
        self.closed = True


def _robot_state(pos_rev=None, is_homed=True):
    # is_homed=True by default: these tests model a homed, ACTIVE robot. The
    # seed gate (ARMING_CONTRACT A5) refuses to seed while is_homed is False —
    # covered explicitly by the seed-gate tests below.
    pos_rev = pos_rev if pos_rev is not None else _ACTIVATE_REV
    rs = RobotState()
    rs.motor_states = [MotorStateSingle(pos_estimate=float(pos_rev[i]))
                       for i in range(6)] + [MotorStateSingle()]
    rs.is_homed = bool(is_homed)
    return rs


def _node(**kw):
    return TrajectoryNode(start_emitter=False, **kw)


# ── Construction defaults ─────────────────────────────────────

def test_starts_not_streaming_not_seeded():
    node = _node()
    assert node._streaming is False
    assert node._seeded is False
    assert node._active_plan is None


def test_the_pre_release_hold_is_a_parameter_defaulting_to_the_planner_constant():
    """``pre_release_hold_s`` (R4, 2026-09-29) reaches the SegmentConfig every
    install_segment plans with; default 0 since 2026-10-31 (the A/B arm is ``:=0.1``)."""
    from jugglebot.motion import unified_cycle as uc
    node = _node()
    assert node._params['pre_release_hold_s'] == uc.PRE_RELEASE_HOLD_S
    assert node._segment_cfg.pre_release_hold_s == uc.PRE_RELEASE_HOLD_S == 0.0


def test_the_pre_release_hold_override_to_int_zero_turns_it_off(monkeypatch):
    """A launch override ``pre_release_hold_s:=0`` arrives as an INT 0; the
    node floats it, and the segments it plans carry no hold."""
    orig = TrajectoryNode.declare_parameter

    def _declare(self, name, default_value):
        if name == 'pre_release_hold_s':
            default_value = 0
        return orig(self, name, default_value)

    monkeypatch.setattr(TrajectoryNode, 'declare_parameter', _declare)
    node = _node()
    assert node._segment_cfg.pre_release_hold_s == 0.0
    assert isinstance(node._segment_cfg.pre_release_hold_s, float)


def test_the_pre_release_hold_can_be_set_live_between_attempts():
    """The diagnostic sitting A/Bs the hold without a relaunch:
    ``ros2 param set /trajectory_node pre_release_hold_s 0.0`` must reach the
    SegmentConfig the NEXT install plans with (each release records the hold it
    was planned with on its ReleaseMark, so a plan already streaming is
    untouched), and an out-of-range value is REFUSED with the old one kept."""
    from tests.ros.conftest import _MockParameter
    from jugglebot.motion import unified_cycle as uc
    node = _node()
    res = node.set_parameters([_MockParameter(0, name='pre_release_hold_s')])
    assert res[0].successful
    assert node._segment_cfg.pre_release_hold_s == 0.0
    assert isinstance(node._segment_cfg.pre_release_hold_s, float)
    res = node.set_parameters([_MockParameter(0.5, name='pre_release_hold_s')])
    assert not res[0].successful
    assert node._segment_cfg.pre_release_hold_s == 0.0
    res = node.set_parameters([_MockParameter(uc.PRE_RELEASE_HOLD_S,
                                              name='pre_release_hold_s')])
    assert res[0].successful
    assert node._segment_cfg.pre_release_hold_s == uc.PRE_RELEASE_HOLD_S


def test_hold_set_live_keeps_planner_mode_and_logs_one_info_line():
    """The ladder (0.100 -> 0.075 -> 0.050 -> 0) rebuilds ONLY the hold; the
    launch log carries one INFO line in the startup 'segment config:' format."""
    from tests.ros.conftest import _MockParameter
    node = _node()
    mode = node._segment_cfg.planner_mode
    post = node._segment_cfg.post_release_hold_s
    from unittest.mock import MagicMock
    log = MagicMock()
    node.get_logger = lambda: log
    res = node.set_parameters([_MockParameter(0.075, name='pre_release_hold_s')])
    assert res[0].successful
    assert node._segment_cfg.pre_release_hold_s == 0.075
    assert node._segment_cfg.planner_mode == mode
    assert node._segment_cfg.post_release_hold_s == post
    lines = [c[0][0] for c in log.info.call_args_list
             if 'segment config: pre_release_hold_s=0.075' in c[0][0]]
    assert len(lines) == 1


def test_hold_set_live_refused_while_a_solve_is_in_flight():
    from tests.ros.conftest import _MockParameter
    node = _node()
    before = node._segment_cfg.pre_release_hold_s
    node._solves_in_flight = 1
    res = node.set_parameters([_MockParameter(0.05, name='pre_release_hold_s')])
    assert not res[0].successful
    assert 'solve is in flight' in res[0].reason
    assert node._segment_cfg.pre_release_hold_s == before
    # Re-setting the value already in force is not a change.
    assert node.set_parameters(
        [_MockParameter(before, name='pre_release_hold_s')])[0].successful
    node._solves_in_flight = 0
    assert node.set_parameters(
        [_MockParameter(0.05, name='pre_release_hold_s')])[0].successful
    assert node._segment_cfg.pre_release_hold_s == 0.05


def test_hold_set_live_refused_while_a_cycle_plan_is_streaming():
    import time as _t
    from types import SimpleNamespace
    from jugglebot.trajectory_node import CyclePlan
    from tests.ros.conftest import _MockParameter
    node = _node()
    before = node._segment_cfg.pre_release_hold_s
    plan = CyclePlan.__new__(CyclePlan)
    plan.total_duration = 5.0
    node._active_plan = plan
    node._plan_t0 = _t.perf_counter()
    res = node.set_parameters([_MockParameter(0.1, name='pre_release_hold_s')])
    assert not res[0].successful
    assert 'goal is active' in res[0].reason
    assert node._segment_cfg.pre_release_hold_s == before
    node._plan_t0 = _t.perf_counter() - 10.0   # plan has run out: between goals
    assert node.set_parameters(
        [_MockParameter(0.1, name='pre_release_hold_s')])[0].successful
    assert node._segment_cfg.pre_release_hold_s == 0.1


def test_the_release_shape_is_a_parameter_defaulting_to_the_stepped_release():
    """``release_acc_step`` (C-HAND-5 A/B, 2026-12-04) reaches the
    SegmentConfig every install plans with; default = the module constant
    (the stepped release, production since 2026-11-02)."""
    from jugglebot.motion import unified_cycle as uc
    node = _node()
    assert node._params['release_acc_step'] is uc.RELEASE_ACC_STEP is True
    assert node._segment_cfg.release_acc_step is True


def test_the_release_shape_launch_string_override_is_parsed(monkeypatch):
    orig = TrajectoryNode.declare_parameter

    def _declare(self, name, default_value):
        if name == 'release_acc_step':
            default_value = 'false'
        return orig(self, name, default_value)

    monkeypatch.setattr(TrajectoryNode, 'declare_parameter', _declare)
    assert _node()._segment_cfg.release_acc_step is False


def test_the_release_shape_round_trips_live_between_goals():
    """``ros2 param set /trajectory_node release_acc_step false`` reaches the
    NEXT install's SegmentConfig and back; a non-bool is refused, old kept;
    the other knobs are untouched."""
    from tests.ros.conftest import _MockParameter
    node = _node()
    hold, mode = node._segment_cfg.pre_release_hold_s, node._segment_cfg.planner_mode
    assert node.set_parameters(
        [_MockParameter(False, name='release_acc_step')])[0].successful
    assert node._segment_cfg.release_acc_step is False
    res = node.set_parameters([_MockParameter(0.5, name='release_acc_step')])
    assert not res[0].successful
    assert node._segment_cfg.release_acc_step is False
    assert node.set_parameters(
        [_MockParameter(True, name='release_acc_step')])[0].successful
    assert node._segment_cfg.release_acc_step is True
    assert node._segment_cfg.pre_release_hold_s == hold
    assert node._segment_cfg.planner_mode == mode


def test_the_release_shape_change_is_refused_while_a_goal_is_live():
    """C-HAND-5's latch, the node half: no change while a solve is in flight
    or a cycle plan still streams (the hold's own fence)."""
    import time as _t
    from jugglebot.trajectory_node import CyclePlan
    from tests.ros.conftest import _MockParameter
    node = _node()
    node._solves_in_flight = 1
    res = node.set_parameters([_MockParameter(False, name='release_acc_step')])
    assert not res[0].successful and 'solve is in flight' in res[0].reason
    assert node._segment_cfg.release_acc_step is True
    # Re-setting the value in force is not a change.
    assert node.set_parameters(
        [_MockParameter(True, name='release_acc_step')])[0].successful
    node._solves_in_flight = 0
    plan = CyclePlan.__new__(CyclePlan)
    plan.total_duration = 5.0
    node._active_plan = plan
    node._plan_t0 = _t.perf_counter()
    res = node.set_parameters([_MockParameter(False, name='release_acc_step')])
    assert not res[0].successful and 'goal is active' in res[0].reason
    assert node._segment_cfg.release_acc_step is True
    node._plan_t0 = _t.perf_counter() - 10.0   # plan has run out: between goals
    assert node.set_parameters(
        [_MockParameter(False, name='release_acc_step')])[0].successful
    assert node._segment_cfg.release_acc_step is False


def test_hold_set_live_out_of_range_and_non_number_refused():
    from tests.ros.conftest import _MockParameter
    node = _node()
    before = node._segment_cfg.pre_release_hold_s
    for bad in (-0.01, 0.26, 'x'):
        res = node.set_parameters([_MockParameter(bad, name='pre_release_hold_s')])
        assert not res[0].successful
        assert node._segment_cfg.pre_release_hold_s == before


# ── Seeding + mode gating ─────────────────────────────────────

def test_mode_then_telemetry_seeds_hold_at_measured_pose():
    node = _node()
    node._on_control_mode(String(data='STANDBY'))   # streaming on, no telem yet
    assert node._streaming is True
    assert node._seeded is False                     # can't seed without telemetry
    node._on_robot_state(_robot_state())             # first telem → seed
    assert node._seeded is True
    assert node._active_plan is not None and node._active_plan.kind == 'hold'
    # Seeded pose ≈ neutral active pose (measured == activate revs).
    pose, _, _ = node._active_plan.state_at(0.0)
    assert np.allclose(pose[:3], [0.0, 0.0, 170.0], atol=1e-2)


def test_telemetry_before_mode_seeds_on_mode_entry():
    node = _node()
    node._on_robot_state(_robot_state())             # telem cached, not streaming
    assert node._seeded is False
    node._on_control_mode(String(data='STANDBY'))    # entry seeds from cached telem
    assert node._seeded is True and node._streaming is True


def test_leaving_stream_mode_stops_and_requires_reseed():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    assert node._seeded and node._streaming
    node._on_control_mode(String(data='DISABLED'))   # non-streaming mode
    assert node._streaming is False
    assert node._seeded is False                      # forces re-seed on re-entry


def test_stale_telemetry_defers_seed_until_fresh_robot_state():
    """Mode entry with STALE telemetry must NOT seed/stream — a stale measured pose
    could place the first u0 outside the pump/firmware gates. The seed is deferred
    until the next (inherently fresh) robot_state arrives."""
    node = _node()
    # Cache a pose but stamp it older than robot_state_stale_s (stale).
    node._latest_pos_rev = _ACTIVATE_REV
    node._robot_state_mono = time.perf_counter() - (node._robot_state_stale_s + 5.0)
    node._on_control_mode(String(data='STANDBY'))
    assert node._streaming is True
    assert node._seeded is False               # stale ⇒ deferred, not seeded
    assert node._active_plan is None
    # A fresh robot_state arrives → seeds now.
    node._on_robot_state(_robot_state())
    assert node._seeded is True
    assert node._active_plan is not None and node._active_plan.kind == 'hold'


# ── Emitted frames are pump-acceptable at the node boundary ───

def test_emit_once_produces_pump_accepted_frames():
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    # Wire the pub manually (emitter thread not started).
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    pump = SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV,
                        max_step_rev=hw.JB_OP_MAX_POSITION_STEP_REV)
    t = time.perf_counter()
    for _ in range(50):
        node._emit_once(t)
        t += 0.025
    assert len(pub.frames) == 50
    for i, frame in enumerate(pub.frames):
        sp, reason = pump.build(frame, t_origin_us=i * 25000)
        assert reason is None, f"emitted frame {i} pump-rejected: {reason}"


def test_emit_once_noop_when_not_streaming():
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._emit_once(time.perf_counter())        # not seeded/streaming
    assert pub.frames == []


# ── Services (Trigger) ────────────────────────────────────────

def test_hold_rejected_when_not_seeded():
    node = _node()
    resp = node._svc_hold(Trigger.Request(), Trigger.Response())
    assert resp.success is False
    assert 'seed' in resp.message.lower()


def test_go_home_rejected_when_not_seeded():
    node = _node()
    resp = node._svc_go_home(Trigger.Request(), Trigger.Response())
    assert resp.success is False


def test_go_home_from_neutral_is_accepted_noop():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    resp = node._svc_go_home(Trigger.Request(), Trigger.Response())
    assert resp.success is True
    # Installed a return-to-neutral plan; ends at rest at neutral.
    pose, twist, _ = node._active_plan.state_at(node._active_plan.total_duration)
    assert np.allclose(pose, [0, 0, 170, 0, 0, 0], atol=1e-2)
    assert np.allclose(twist, 0.0, atol=1e-9)


def test_hold_installs_holdplan_when_at_rest():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    resp = node._svc_hold(Trigger.Request(), Trigger.Response())
    assert resp.success is True
    assert node._active_plan.kind == 'hold'


# ── go_to_pose (Phase 2) ──────────────────────────────────────

def _traj_mode_node():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='TRAJECTORY'))
    return node


def test_go_to_pose_accepts_feasible_move_in_trajectory_mode():
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is True
    assert resp.code == feas.OK
    assert resp.planned_duration_s == pytest.approx(2.0)
    # A move plan was installed (not a hold).
    assert node._active_plan.kind == 'move'
    pose, twist, _ = node._active_plan.state_at(node._active_plan.total_duration)
    assert np.allclose(pose[:3], [0, 0, 190], atol=1e-2)
    assert np.allclose(twist, 0.0, atol=1e-9)


def test_go_to_pose_minimal_feasible_when_duration_zero():
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=0.0),
                                GoToPose.Response())
    assert resp.accepted is True
    assert resp.planned_duration_s > 0.0


def test_go_to_pose_rejected_wrong_mode():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))   # streaming, but not TRAJECTORY
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == feas.WRONG_MODE
    assert 'TRAJECTORY' in resp.message
    # No move installed — the seeded hold stays put.
    assert node._active_plan.kind == 'hold'


def test_go_to_pose_rejected_when_not_seeded():
    node = _node()
    node._current_mode = 'TRAJECTORY'   # mode set but never seeded
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == feas.STALE_STATE


def test_go_to_pose_too_fast_rejected_with_min_duration():
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(x=20.0, y=20.0, z=185.0,
                                                duration_s=0.05),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == feas.TOO_FAST
    assert resp.min_duration_s > 0.05
    assert node._active_plan.kind == 'hold'   # unchanged


def test_go_to_pose_out_of_workspace_rejected():
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(z=500.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == feas.WORKSPACE


# ── go_to_pose audit fixes (2026-07-07) ───────────────────────

def test_go_to_pose_rejected_when_telemetry_stale():
    """Move planning needs a fresh seed: if robot_state has gone stale after
    seeding, reject STALE_STATE rather than plan on a possibly-mismatched pose."""
    node = _traj_mode_node()
    assert node._seeded and node._current_mode == 'TRAJECTORY'
    # Age the telemetry past the staleness window (keeps _seeded True).
    node._robot_state_mono = time.perf_counter() - (node._robot_state_stale_s + 5.0)
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == feas.STALE_STATE
    assert 'stale' in resp.message.lower()
    assert node._active_plan.kind == 'hold'          # seeded hold untouched


def test_go_to_pose_rejected_when_move_in_flight_busy():
    """Phase-2 BUSY restriction: a go_to_pose during an in-flight move is rejected
    (moves accepted only from a hold), and the active move is left untouched."""
    node = _traj_mode_node()
    first = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                 GoToPose.Response())
    assert first.accepted and node._active_plan.kind == 'move'
    # Pin the move as in-flight (well within its 2 s duration).
    node._plan_t0 = time.perf_counter() - 0.5
    in_flight_plan = node._active_plan
    resp = node._svc_go_to_pose(_go_to_pose_req(z=185.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == 'BUSY'
    assert 'in flight' in resp.message.lower()
    assert node._active_plan is in_flight_plan       # active move untouched


def test_go_to_pose_rejected_non_finite_duration():
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=float('nan')),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == feas.TOO_FAST
    assert 'non-finite' in resp.message.lower()
    assert node._active_plan.kind == 'hold'


def test_go_to_pose_rejected_when_commanded_state_moved_during_planning(monkeypatch):
    """Install-continuity guard: build_move seeds at service entry but the gate
    takes ~1.5 s while the OLD plan streams. Simulate the commanded state drifting
    during planning (monkeypatch build_move to install a moved hold before
    returning) → STALE_STATE reject, and the drifted plan is NOT overwritten."""
    node = _traj_mode_node()
    real_build_move = planner.build_move

    def latency_build_move(state0, target, dur, limits, geom, *, shaper=None,
                           **kwargs):
        plan, report = real_build_move(state0, target, dur, limits, geom,
                                       shaper=shaper, **kwargs)
        # Simulate ~1.5 s of streaming: the commanded pose drifts 10 mm in z
        # (≈0.13 rev/leg, well past the ~0.06 rev continuity bound).
        moved = np.asarray(node._current_state()[0], dtype=float).copy()
        moved[2] += 10.0
        node._install(HoldPlan(moved))
        return plan, report

    monkeypatch.setattr(planner, 'build_move', latency_build_move)
    seeded_hold = node._active_plan                  # hold at the ~170 mm seed
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == feas.STALE_STATE
    assert 'moved during planning' in resp.message.lower()
    # The move (target z=190) was NOT installed — the drifted hold (seed z≈170 + 10)
    # the latency stub set is what remains active.
    assert node._active_plan is not seeded_hold
    assert node._active_plan.kind == 'hold'
    assert node._active_plan.final_pose[2] == pytest.approx(180.0, abs=1e-2)


def test_standby_exit_mid_move_installs_profiled_stop():
    """Leaving TRAJECTORY for STANDBY while a move is in flight installs a profiled
    C2 decel-to-rest (the move is silenced), and streaming continues."""
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted and node._active_plan.kind == 'move'
    move_target_z = float(node._active_plan.final_pose[2])
    assert move_target_z == pytest.approx(190.0, abs=1e-2)
    # Place us in the DECEL half of the move (nonzero leg velocity, but a stop from
    # here satisfies the gate — verified empirically 2026-07-07).
    node._plan_t0 = time.perf_counter() - 1.5
    _, mid_twist, _ = node._current_state()
    assert not np.allclose(mid_twist, 0.0)           # genuinely moving
    node._on_control_mode(String(data='STANDBY'))
    # Streaming continues, mode switched, and a profiled stop replaced the move.
    assert node._streaming is True and node._seeded is True
    assert node._current_mode == 'STANDBY'
    stop = node._active_plan
    p_end, v_end, a_end = stop.state_at(stop.total_duration)
    assert np.allclose(v_end, 0.0, atol=1e-9)        # decel-to-REST
    assert np.allclose(a_end, 0.0, atol=1e-9)
    assert p_end[2] < move_target_z - 1.0            # stopped short of the target


# ── set_limits (Phase 2) ──────────────────────────────────────

def test_set_limits_updates_sitting_limits():
    node = _node()
    req = SetTrajectoryLimits.Request()
    req.leg_vel_limit_mmps = 150.0
    req.leg_acc_limit_mmps2 = 0.0        # keep current
    req.leg_jerk_limit_mmps3 = 0.0
    resp = node._svc_set_limits(req, SetTrajectoryLimits.Response())
    assert resp.success is True
    assert node._limits.leg_vel_mmps == pytest.approx(150.0)
    assert resp.applied_vel_limit_mmps == pytest.approx(150.0)
    # acc/jerk unchanged (0 => keep).
    assert node._limits.leg_acc_mmps2 == pytest.approx(hw.JB_TRAJ_LEG_ACC_LIMIT_MMPS2)


def test_set_limits_clamps_to_ceiling():
    node = _node()
    req = SetTrajectoryLimits.Request()
    req.leg_vel_limit_mmps = 10_000.0    # absurd — must clamp to the YAML ceiling
    req.leg_acc_limit_mmps2 = 0.0
    req.leg_jerk_limit_mmps3 = 0.0
    resp = node._svc_set_limits(req, SetTrajectoryLimits.Response())
    assert resp.applied_vel_limit_mmps == pytest.approx(hw.JB_TRAJ_LEG_VEL_CEILING_MMPS)
    assert node._limits.leg_vel_mmps == pytest.approx(hw.JB_TRAJ_LEG_VEL_CEILING_MMPS)


def test_set_limits_then_move_uses_new_limit():
    node = _traj_mode_node()
    # Tighten the jerk ceiling hard, then a move must stretch longer to comply.
    req = SetTrajectoryLimits.Request()
    req.leg_vel_limit_mmps = 0.0
    req.leg_acc_limit_mmps2 = 0.0
    req.leg_jerk_limit_mmps3 = 2000.0
    node._svc_set_limits(req, SetTrajectoryLimits.Response())
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=0.0),
                                GoToPose.Response())
    assert resp.accepted is True
    rep = feas.validate(node._active_plan, node._limits, node._geom)
    assert rep.peak_leg_jerk_mmps3 <= 2000.0


# ── Lean shaping (Phase 4) ────────────────────────────────────

def _diag_kv(node):
    """Publish status and return the trajectory/diagnostics KeyValues as a dict."""
    node._publish_status()
    diag = node.diagnostics_pub.published[-1]
    return {kv.key: kv.value for kv in diag.values}


def test_go_to_pose_explicit_zero_lean_gain_forces_lean_off():
    """An EXPLICIT lean_gain=0.0 forces lean OFF — an unshaped move installs.
    (Since 2026-07-17 the srv FIELD default is -1.0 = defer-to-config, so 0.0
    is the deliberate A/B-baseline arm, no longer the default-constructed value —
    the _go_to_pose_req helper passes 0.0 explicitly.)"""
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(x=25.0, z=185.0, duration_s=0.0),
                                GoToPose.Response())
    assert resp.accepted is True
    assert node._lean_gain_active == 0.0
    # Plain (unshaped) TrajectoryPlan, not a _ShapedPlan.
    from jugglebot.motion.trajectory.shaping import _ShapedPlan
    assert not isinstance(node._active_plan, _ShapedPlan)


def test_default_constructed_request_defers_to_shipped_lean_gain():
    """A default-constructed request (srv field default -1.0, mirrored by the
    conftest mock) defers to the SHIPPED config gain — lean is ON by default
    since 2026-07-17. This is the choreography-level tripwire: it fails if the
    conftest mock's default drifts from -1.0 OR the shipped config gain is
    turned off; the sibling shipped-defaults test regex-pins the srv file
    itself, so the pair jointly closes the drift loop in both directions."""
    node = _traj_mode_node()
    req = GoToPose.Request()
    req.pose = _go_to_pose_req(x=25.0, z=185.0).pose   # pose only; lean_gain untouched
    assert req.lean_gain == pytest.approx(-1.0)        # the mock mirrors the srv default
    resp = node._svc_go_to_pose(req, GoToPose.Response())
    assert resp.accepted is True
    assert node._lean_gain_active == pytest.approx(hw.JB_TRAJ_LEAN_GAIN)
    from jugglebot.motion.trajectory.shaping import _ShapedPlan
    assert isinstance(node._active_plan, _ShapedPlan)


def test_shipped_trajectory_defaults_are_the_r5_working_point():
    """Tripwire: sitting limits (600, 5200, 200000) and lean_gain 0.6.
    Acceleration 8000 -> 5200 (owner decision 2026-11-29, BUG-78: a Catch re-aim
    at about 5230 mm/s^2 lifted Leg 1 off its Base joint on
    2026-11-28). The two-ball-oval P4 working point (2026-11-03,
    plans/active/two-ball-oval.md P4, 600 / 8000 / 200000) SUPERSEDES the R5 point
    (350, 5000, 200000). The R5 working point (2026-10-05) SUPERSEDED the R2/R3 point (300, 5000,
    150000; owner decision 2026-09-16, "300/5000/150000 are safe enough"),
    which itself superseded the S4 point (1000, 5000, 30000) of 2026-07-17.
    350/5000/200000 is what the R5 columns geometry was swept at (2026-10-04)
    and flown at through sittings 3 and 4; the Admissible box (retired
    2026-11-06) carried the limits it was swept under, so a launch default
    below them refused every pattern until the operator ramped by hand, and R5
    sitting 5 lost three launches to exactly that (logbook 2026-10-05).
    lean_gain 0.6
    is unchanged from the S4 closure (bags 2026-07-16_21-58-59 / _22-06-30; see
    logbook 2026-07-17 S4-closure entry). Deliberately changing the working
    point means updating this test and the YAML comment
    — that is the logged act. Also pins the GoToPose.srv FIELD default at
    -1.0 (defer-to-config): without it the YAML gain is unreachable by
    default-constructed requests (the 2026-07-17 lesson)."""
    assert hw.JB_TRAJ_LEG_VEL_LIMIT_MMPS == pytest.approx(600.0)
    assert hw.JB_TRAJ_LEG_ACC_LIMIT_MMPS2 == pytest.approx(5200.0)
    assert hw.JB_TRAJ_LEG_JERK_LIMIT_MMPS3 == pytest.approx(200000.0)
    assert hw.JB_TRAJ_LEAN_GAIN == pytest.approx(0.6)
    import re
    from pathlib import Path
    srv = (Path(__file__).resolve().parents[2]
           / 'ros_ws/src/jugglebot_interfaces/srv/GoToPose.srv').read_text()
    assert re.search(r'^float64\s+lean_gain\s+-1\.0\b', srv, re.M), (
        'GoToPose.srv lean_gain field default must be -1.0 (defer-to-config) — '
        'an undefaulted float64 reads 0.0 and silently forces lean OFF')


def test_shipped_retime_model_is_off_until_tracking_envelope_closed():
    """Tripwire: JB_TRAJ_RETIME_MODEL SHIPS FALSE (2026-07-17 evening, bag
    2026-07-17_19-32-03). The model's honest durations on lean traverses exceed
    the velocity loop's TRACKING envelope (x-traverse deviation 0.45 -> 0.73 rev,
    above the ~0.6 in-move ABORT line) — the legacy loop's overshoot was
    accidentally load-bearing there. Re-enable ONLY with accel FF landed (see
    plans/parked/accel-ff-inertia.md Verification) or a tracking-aware duration
    floor, and re-run the 19-32-03 A/B as the acceptance test — see
    logbook/2026-07-17-retime-model-tracking-envelope.md. Deliberately flipping
    the default means updating this test; that is the logged act."""
    assert hw.JB_TRAJ_RETIME_MODEL is False


def test_go_to_pose_per_call_lean_override_installs_shaped_plan():
    """lean_gain=0.3 overrides the config default and installs a shaped move."""
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(
        _go_to_pose_req(x=25.0, y=-15.0, z=185.0, duration_s=0.0, lean_gain=0.3),
        GoToPose.Response())
    assert resp.accepted is True
    assert node._lean_gain_active == pytest.approx(0.3)
    from jugglebot.motion.trajectory.shaping import _ShapedPlan
    assert isinstance(node._active_plan, _ShapedPlan)
    assert 'lean_gain=0.30' in resp.message


def test_go_to_pose_negative_lean_gain_uses_config_default():
    """A negative override defers to JB_TRAJ_LEAN_GAIN (ships 0.6 since 2026-07-17;
    this test pins the defer MECHANISM with a simulated config value)."""
    node = _traj_mode_node()
    node._config_lean_gain = 0.25            # simulate a ramped config default
    resp = node._svc_go_to_pose(
        _go_to_pose_req(x=25.0, z=185.0, duration_s=0.0, lean_gain=-1.0),
        GoToPose.Response())
    assert resp.accepted is True
    assert node._lean_gain_active == pytest.approx(0.25)


def test_lean_gain_over_one_is_clamped():
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(
        _go_to_pose_req(x=10.0, z=180.0, duration_s=0.0, lean_gain=5.0),
        GoToPose.Response())
    assert resp.accepted is True
    assert node._lean_gain_active == pytest.approx(1.0)


def test_diagnostics_publishes_realized_peaks_limits_and_lean_gain():
    node = _traj_mode_node()
    node._pub = _CapturePub()
    node._svc_go_to_pose(_go_to_pose_req(x=20.0, z=185.0, duration_s=1.0),
                         GoToPose.Response())
    # Emit a few frames so realized peaks accumulate off the active move.
    t0 = node._plan_t0
    for k in range(6):
        node._emit_once(t0 + k * 0.025)
    kv = _diag_kv(node)
    for key in ('peak_leg_vel_mmps', 'realized_peak_leg_vel_mmps',
                'realized_peak_leg_acc_mmps2', 'realized_peak_leg_jerk_mmps3',
                'limit_leg_vel_mmps', 'limit_leg_acc_mmps2', 'limit_leg_jerk_mmps3',
                'lean_gain', 'move_seq'):
        assert key in kv, f"missing diagnostics key {key}"
    # Limits reflect the node's current sitting limits.
    assert float(kv['limit_leg_vel_mmps']) == pytest.approx(node._limits.leg_vel_mmps)
    # Realized vel peak is nonzero mid-move (the platform is translating).
    assert float(kv['realized_peak_leg_vel_mmps']) > 0.0


def test_realized_peaks_reset_on_new_install():
    node = _traj_mode_node()
    node._pub = _CapturePub()
    node._svc_go_to_pose(_go_to_pose_req(x=20.0, z=185.0, duration_s=1.0),
                         GoToPose.Response())
    for k in range(6):
        node._emit_once(node._plan_t0 + k * 0.025)
    assert node._run_peak_vel_mmps > 0.0
    # A fresh install (e.g. a hold) resets the realized window.
    node._install(node._active_plan)     # re-install clears the peaks
    assert node._run_peak_vel_mmps == 0.0
    assert node._prev_frame_leg_acc is None


def test_move_seq_increments_per_accepted_move_for_diagnose_segmentation():
    """Each accepted go_to_pose bumps move_seq (published on diagnostics) so the
    /diagnose summariser can split back-to-back moves — plan_kind stays 'move'
    across a completed move's terminal hold, so move_seq is the only boundary."""
    node = _traj_mode_node()
    node._pub = _CapturePub()
    assert node._move_seq == 0
    node._svc_go_to_pose(_go_to_pose_req(x=20.0, z=185.0, duration_s=1.0),
                         GoToPose.Response())
    assert node._move_seq == 1
    assert _diag_kv(node)['move_seq'] == '1'
    # Let the first move finish so the BUSY guard admits the next one (the battery
    # fires moves back-to-back from the settled hold, never issuing trajectory/hold).
    node._plan_t0 = time.perf_counter() - 5.0
    # A second move (no intervening hold) increments again — the battery case.
    resp2 = node._svc_go_to_pose(_go_to_pose_req(x=-20.0, z=185.0, duration_s=1.0),
                                 GoToPose.Response())
    assert resp2.accepted is True
    assert node._move_seq == 2
    assert _diag_kv(node)['move_seq'] == '2'


# ── Audit fixes (2026-07-08): move_seq per non-follower install ────────────────

def test_go_home_bumps_move_seq_into_its_own_diagnose_row():
    """A go_home installs a kind=='move' plan that RESETS the realized peaks under
    the same plan_kind — so without a move_seq bump the /diagnose summariser's
    last-sample-wins would report go_home's near-zero peaks as the preceding move's.
    The bump makes go_home its own row, preserving the move's true realized peaks."""
    node = _traj_mode_node()
    node._pub = _CapturePub()
    node._svc_go_to_pose(_go_to_pose_req(x=20.0, z=185.0, duration_s=1.0),
                         GoToPose.Response())
    move_seq = node._move_seq
    for k in range(8):
        node._emit_once(node._plan_t0 + k * 0.025)
    move_realized_vel = node._run_peak_vel_mmps
    assert move_realized_vel > 0.0
    # Finish the move, then go_home (a non-follower install).
    node._plan_t0 = time.perf_counter() - 5.0
    assert node._svc_go_home(Trigger.Request(), Trigger.Response()).success is True
    assert node._move_seq == move_seq + 1        # go_home is its OWN summariser row
    assert node._run_peak_vel_mmps == 0.0        # its install reset the realized window


def test_follower_installs_do_not_bump_move_seq():
    """A SpaceMouse stream's per-tick follow installs must NOT bump move_seq — the
    whole stream is ONE /diagnose window. Only non-follower installs start a new row.
    """
    node = _follower_node()
    seq0 = node._move_seq                         # seed hold does not bump
    t = time.perf_counter()
    for k in range(5):
        node._on_platform_pose(_platform_pose(x=5.0 + k, z=176.0,
                                              publisher='SPACEMOUSE'))
        tgt, _ = node._follower_target
        node._follower_target = (tgt, t)          # fresh on the synthetic clock
        assert node._follower_tick(t) is True
        t += 0.025
    assert node._move_seq == seq0                 # no bump across the follow stream


def test_track_realized_peaks_skips_frame_from_superseded_plan():
    """The emit thread can sample a frame from the OLD plan, then a service-thread
    install resets the accumulators before _track_realized_peaks runs. The stale
    frame must NOT contaminate the new move's realized window — the tracker skips
    accumulation when its sampled plan is no longer the active plan."""
    node = _traj_mode_node()
    node._pub = _CapturePub()
    node._svc_go_to_pose(_go_to_pose_req(x=20.0, z=185.0, duration_s=1.0),
                         GoToPose.Response())
    old_plan = node._active_plan
    node._emit_once(node._plan_t0 + 0.1)          # a real mid-move frame accumulates
    frame_old = node._pub.frames[-1]
    assert node._run_peak_vel_mmps > 0.0
    # An install swaps the active plan and resets the realized window.
    node._install(HoldPlan(old_plan.state_at(0.1)[0]))
    assert node._run_peak_vel_mmps == 0.0
    # The late OLD-plan frame is ignored (active_plan changed since it was sampled).
    node._track_realized_peaks(frame_old, old_plan)
    assert node._run_peak_vel_mmps == 0.0
    assert node._prev_frame_leg_acc is None
    # A frame tagged with the CURRENT active plan IS accumulated (the identity gate
    # admits it).
    node._track_realized_peaks(frame_old, node._active_plan)
    assert node._run_peak_vel_mmps > 0.0


# ── Status is the typed TrajectoryStatus ──────────────────────

def test_status_publishes_typed_trajectory_status():
    node = _traj_mode_node()
    # The publisher is a mock recording published messages.
    node._publish_status()
    published = node.status_pub.published[-1]
    assert isinstance(published, TrajectoryStatus)
    assert published.streaming is True
    assert published.mode == 'TRAJECTORY'
    assert published.plan_kind == 'hold'


def test_status_carries_the_live_sitting_limits_and_follows_set_limits():
    """trajectory/status publishes the LIVE sitting limits (2026-08-14), and a
    set_limits ramp is visible on the very next publish — this is the wire the
    toss sequencer's closed-form reach bound rides, so the pre-throw
    displacement verdict moves in lockstep with the feasibility gate instead of
    judging against a stale module copy of the YAML default (a ramp-DOWN
    otherwise passes a goal the planner refuses at t_release, mid-flight)."""
    node = _traj_mode_node()
    node._publish_status()
    first = node.status_pub.published[-1]
    assert first.leg_vel_limit_mmps == pytest.approx(hw.JB_TRAJ_LEG_VEL_LIMIT_MMPS)
    assert first.leg_acc_limit_mmps2 == pytest.approx(hw.JB_TRAJ_LEG_ACC_LIMIT_MMPS2)
    assert first.leg_jerk_limit_mmps3 == pytest.approx(
        hw.JB_TRAJ_LEG_JERK_LIMIT_MMPS3)
    req = SetTrajectoryLimits.Request()
    req.leg_vel_limit_mmps = 0.0         # keep
    req.leg_acc_limit_mmps2 = 0.0        # keep
    req.leg_jerk_limit_mmps3 = 15000.0   # cautious-session ramp-down
    node._svc_set_limits(req, SetTrajectoryLimits.Response())
    node._publish_status()
    ramped = node.status_pub.published[-1]
    assert ramped.leg_jerk_limit_mmps3 == pytest.approx(15000.0)
    assert ramped.leg_vel_limit_mmps == pytest.approx(hw.JB_TRAJ_LEG_VEL_LIMIT_MMPS)


# ── C-LEVEL-1 observability: gravity_correction_loaded ────────
# The correction is per-process, in-memory, delivered by a VOLATILE topic with
# one latched push per orchestrator boot and no re-request path — so a relaunch
# empties it while the Teensy-persisted RobotState.levelling_complete still reads
# True. This flag is the only observation of the node that APPLIES it, and the
# toss's REJECTED_NOT_LEVELLED gate consumes it.

def test_status_reports_no_correction_until_an_offset_arrives():
    node = _traj_mode_node()
    node._publish_status()
    assert node.status_pub.published[-1].gravity_correction_loaded is False
    node._on_gravity_offset(Float64MultiArray(data=[0.013592347421588673,
                                                   0.001207157476773584]))
    node._publish_status()
    assert node.status_pub.published[-1].gravity_correction_loaded is True


def test_zero_offset_counts_as_loaded_even_though_the_correction_is_identity():
    """A genuinely level machine measures a ZERO tilt, whose correction IS the
    identity. Reading "loaded" off `R != I` would refuse that machine forever —
    the flag records that a measurement was taken and pushed, not that it was
    large. This is the case a naive non-identity check gets wrong."""
    node = _traj_mode_node()
    node._on_gravity_offset(Float64MultiArray(data=[0.0, 0.0]))
    node._publish_status()
    assert node.status_pub.published[-1].gravity_correction_loaded is True
    assert np.allclose(node._gravity_correction, np.eye(3))


@pytest.mark.parametrize('data', [
    [0.05],                              # short — cannot be decoded at all
    [float('nan'), 0.0],                 # NaN tilt_x
    [0.0, float('nan')],                 # NaN tilt_y
    [float('inf'), 0.0],                 # inf tilt_x
])
def test_malformed_offset_does_not_count_as_loaded(data):
    """A message the node could not decode did not tell it where level is; the
    stored correction is untouched, so the flag must stay False rather than
    affirm a frame that was never set.

    The NON-FINITE rows matter as much as the short one and are easy to miss:
    ``levelling.correction_from_offset`` does no finiteness validation, so a
    NaN offset would be negated straight into the stored rotation. The flag
    would then read True, the toss would pass CHECKING, and the NaN would only
    surface downstream as a POSITIONING feasibility rejection — AFTER the goal
    has claimed the platform. The contract wants that failure loud and early,
    as REJECTED_NOT_LEVELLED."""
    node = _traj_mode_node()
    node._on_gravity_offset(Float64MultiArray(data=data))
    node._publish_status()
    assert node.status_pub.published[-1].gravity_correction_loaded is False
    assert np.all(np.isfinite(node._gravity_correction))
    assert np.allclose(node._gravity_correction, np.eye(3))


def test_a_restarted_node_reports_no_correction_although_the_teensy_flag_persists():
    """THE RESTART CASE. Node A holds a correction; the `colcon build` +
    relaunch this contract's own deployment mandates replaces it with node B.
    Nothing republishes (/gravity_offset is VOLATILE, its startup push is
    latched per orchestrator boot) and RobotState.levelling_complete is
    unaffected — it lives on the Teensy. B must therefore report False: the gate
    that consumes this has to refuse the state, not inherit A's answer."""
    node_a = _traj_mode_node()
    node_a._on_gravity_offset(Float64MultiArray(data=[0.05, -0.03]))
    node_a._publish_status()
    assert node_a.status_pub.published[-1].gravity_correction_loaded is True

    node_b = _traj_mode_node()                     # the post-relaunch process
    node_b._on_robot_state(_robot_state())         # levelling_complete lives here,
    node_b._publish_status()                       #   and says nothing about B
    assert node_b.status_pub.published[-1].gravity_correction_loaded is False
    assert np.allclose(node_b._gravity_correction, np.eye(3))


# ── level_trim_deg (A3, 2026-10-04) ────────────────────────────
# A small, bounded operator trim added to the raw /gravity_offset reading at
# the same point and in the same convention as the offset itself (same
# contract-observability discipline as the block above: the arithmetic and
# validation are tested in isolation in tests/motion/test_levelling.py; these
# pin the NODE's wiring of it — parameter default, startup seeding, live
# re-derivation off the stashed raw reading, and the "refused -> use 0, not
# the old value" policy).

def test_level_trim_defaults_to_zero_and_is_a_noop():
    node = _node()
    assert node._level_trim_deg == (0.0, 0.0)
    assert node._gravity_offset == (0.0, 0.0)
    assert np.array_equal(node._gravity_correction, np.eye(3))


def test_level_trim_zero_leaves_the_gravity_offset_bit_identical():
    """The acceptance bar from A3's spec: a trim of 0 must not perturb the
    commanded attitude at all — checked bit-for-bit against a correction built
    with no trim machinery in the loop whatsoever."""
    node = _traj_mode_node()
    node._on_gravity_offset(Float64MultiArray(data=[0.013592347421588673,
                                                      0.001207157476773584]))
    assert node._gravity_offset == (0.013592347421588673,
                                     0.001207157476773584)
    assert np.array_equal(
        node._gravity_correction,
        levelling.correction_from_offset(0.013592347421588673,
                                          0.001207157476773584))


def test_level_trim_launch_override_is_added_before_the_sign_flip(monkeypatch):
    """A launch override ``level_trim_deg:=[0.3, -0.2]`` must land in the
    EFFECTIVE offset the very first time a /gravity_offset arrives — same
    convention as the raw reading, added before correction_from_offset's
    negation (motion/levelling.offset_with_trim)."""
    orig = TrajectoryNode.declare_parameter

    def _declare(self, name, default_value):
        if name == 'level_trim_deg':
            default_value = [0.3, -0.2]
        return orig(self, name, default_value)

    monkeypatch.setattr(TrajectoryNode, 'declare_parameter', _declare)
    node = _node()
    assert node._level_trim_deg == (0.3, -0.2)
    node._on_gravity_offset(Float64MultiArray(data=[0.01, -0.02]))
    expected_x, expected_y = levelling.offset_with_trim(0.01, -0.02, 0.3, -0.2)
    assert node._gravity_offset == (expected_x, expected_y)
    assert np.array_equal(
        node._gravity_correction,
        levelling.correction_from_offset(expected_x, expected_y))


def test_level_trim_set_live_reapplies_to_the_last_raw_reading():
    """``ros2 param set /trajectory_node level_trim_deg [...]`` must take
    effect immediately against whatever /gravity_offset last delivered —
    /gravity_offset itself is a one-shot latched publish, so a trim set after
    it cannot wait for a fresh message that may never come."""
    from tests.ros.conftest import _MockParameter
    node = _traj_mode_node()
    node._on_gravity_offset(Float64MultiArray(data=[0.01, -0.02]))
    assert node._gravity_offset == (0.01, -0.02)

    res = node.set_parameters(
        [_MockParameter([0.5, -0.5], name='level_trim_deg')])
    assert res[0].successful
    assert node._level_trim_deg == (0.5, -0.5)
    expected_x, expected_y = levelling.offset_with_trim(0.01, -0.02, 0.5, -0.5)
    assert node._gravity_offset == (expected_x, expected_y)
    assert np.array_equal(
        node._gravity_correction,
        levelling.correction_from_offset(expected_x, expected_y))


def test_level_trim_out_of_range_is_refused_and_uses_zero_not_the_old_value():
    """Unlike ``pre_release_hold_s`` (REFUSED -> old value kept), an
    out-of-range ``level_trim_deg`` is REFUSED -> (0.0, 0.0) is used — there is
    no "last-good trim" to prefer over no trim. The rclpy-layer result still
    reports success: the node always accepts the parameter SET, it is what it
    DOES with the value that is gated."""
    from tests.ros.conftest import _MockParameter
    node = _traj_mode_node()
    node._on_gravity_offset(Float64MultiArray(data=[0.01, -0.02]))

    res = node.set_parameters(
        [_MockParameter([0.5, -0.5], name='level_trim_deg')])
    assert res[0].successful
    assert node._level_trim_deg == (0.5, -0.5)

    res = node.set_parameters(
        [_MockParameter([2.0, 0.0], name='level_trim_deg')])   # past +/-1 deg
    assert res[0].successful
    assert node._level_trim_deg == (0.0, 0.0)
    assert node._gravity_offset == (0.01, -0.02)                # raw, untrimmed
    assert np.array_equal(
        node._gravity_correction,
        levelling.correction_from_offset(0.01, -0.02))


def test_level_trim_set_live_does_not_disturb_pre_release_hold_s():
    """The shared ``_on_set_parameters`` callback handles two unrelated
    parameters; setting one must not touch the other's state."""
    from tests.ros.conftest import _MockParameter
    from jugglebot.motion import unified_cycle as uc
    node = _node()
    res = node.set_parameters(
        [_MockParameter([0.4, 0.4], name='level_trim_deg')])
    assert res[0].successful
    assert node._segment_cfg.pre_release_hold_s == uc.PRE_RELEASE_HOLD_S


# ── leg_torques_diagnostic (gravity FF observability) ─────────
# trajectory_node republishes each emitted frame's torque_Nm on the SAME topic
# (leg_torques_diagnostic, Float64MultiArray, 6 leg values, TRUE Nm, extension-
# positive) that motion_bridge_node used on the MPC path before that node was
# removed (2026-09-01) — so the rosbag record list / GUI / consumers see the
# same data shape they always did. The 40 Hz
# emitter only STASHES the vector; _publish_status (5 Hz) does the ROS publish.

def test_publish_status_publishes_leg_torques_diagnostic():
    """After a seed + at least one emitted frame, _publish_status publishes the
    latest frame's torque_Nm on leg_torques_diagnostic. With the shipped gravity
    FF enabled the six values are nonzero and physically small at the active pose."""
    node = _traj_mode_node()
    node._pub = _CapturePub()
    node._emit_once(node._plan_t0)                    # stashes the frame's torque_Nm
    assert node._last_torque_Nm is not None
    node._publish_status()
    pub = node.leg_torques_pub
    assert len(pub.published) == 1
    msg = pub.published[-1]
    assert isinstance(msg, Float64MultiArray)
    assert len(msg.data) == 6
    # Same topic AND same data as the last emitted frame (produced-agnostic parity).
    assert np.allclose(msg.data, node._last_torque_Nm)
    assert np.allclose(msg.data, node._pub.frames[-1]['torque_Nm'])
    # Shipped gravity FF: nonzero, physically small at the active pose. NOTE the
    # empirically-measured band at [0,0,170] is 0.01253-0.03941 Nm (asymmetric —
    # the six legs do NOT share the vertical gravity load equally at home); the
    # bounds bracket that with margin. (Slightly wider low end than the MPC-path
    # band documented in tests/motion/test_leg_torque_ff.py (0.013-0.041) — leg 3's
    # analytic value at [0,0,170] is 0.01253, just under 0.013.)
    assert all(v != 0.0 for v in msg.data)
    assert np.all(np.abs(msg.data) >= 0.012)
    assert np.all(np.abs(msg.data) <= 0.045)


def test_publish_status_no_torques_when_not_streaming():
    """Never seeded / not streaming ⇒ _publish_status publishes nothing on
    leg_torques_diagnostic (there is no stream to sample)."""
    node = _node()
    assert node._streaming is False and node._seeded is False
    node._publish_status()
    assert node.leg_torques_pub.published == []


def test_publish_status_no_torques_before_first_frame():
    """Seeded + streaming but no emitter frame yet ⇒ nothing published: the stash
    is None until frame 1, so no torque leaks before the wire carries one."""
    node = _traj_mode_node()                          # seeded + streaming
    assert node._last_torque_Nm is None               # no _emit_once yet
    node._publish_status()
    assert node.leg_torques_pub.published == []


def test_publish_status_stops_torques_after_leaving_stream():
    """Once streaming stops, nothing republishes: the streaming gate closes AND
    the stash itself is dropped (audit 2026-07-16 — a surviving stash could leak
    the previous stream's torque in the re-entry window, see the next test)."""
    node = _traj_mode_node()
    node._pub = _CapturePub()
    node._emit_once(node._plan_t0)
    node._publish_status()
    assert len(node.leg_torques_pub.published) == 1
    node._on_control_mode(String(data='DISABLED'))    # leave the streaming set
    assert node._last_torque_Nm is None               # stash dropped with the stream
    node._publish_status()
    assert len(node.leg_torques_pub.published) == 1    # no new torque message


def test_no_stale_torque_republish_in_stream_reentry_window():
    """Audit 2026-07-16: leave the stream, re-enter and RESEED, but no new frame
    has shipped yet — a 5 Hz status tick in that window must NOT republish the
    previous stream's last torque vector."""
    node = _traj_mode_node()
    node._pub = _CapturePub()
    node._emit_once(node._plan_t0)
    node._publish_status()
    assert len(node.leg_torques_pub.published) == 1
    node._on_control_mode(String(data='DISABLED'))    # leave the streaming set
    node._on_robot_state(_robot_state())              # fresh telemetry
    node._on_control_mode(String(data='TRAJECTORY'))  # re-enter: reseeds
    assert node._streaming is True and node._seeded is True
    node._publish_status()                            # tick BEFORE the first new frame
    assert len(node.leg_torques_pub.published) == 1    # nothing stale republished
    node._emit_once(node._plan_t0)                    # first frame of the new stream
    node._publish_status()
    assert len(node.leg_torques_pub.published) == 2    # now it flows again


def test_emitter_hot_path_only_stashes_does_not_publish_torques():
    """The 40 Hz emitter must add no publisher call to the hot path — it only
    STASHES the torque vector; the ROS publish is the 5 Hz _publish_status's job."""
    node = _traj_mode_node()
    node._pub = _CapturePub()
    for k in range(5):
        node._emit_once(node._plan_t0 + k * 0.025)
    assert node._last_torque_Nm is not None            # stash updated by the emitter
    assert node.leg_torques_pub.published == []         # but emitter published nothing


# ── SpaceMouse follower (Phase 3) ─────────────────────────────

def _platform_pose(x=0.0, y=0.0, z=170.0, publisher='SPACEMOUSE'):
    msg = PlatformPoseCommand()
    msg.pose_stamped = PoseStamped()
    msg.pose_stamped.pose = Pose(position=Point(x=x, y=y, z=z),
                                 orientation=Quaternion())
    msg.publisher = publisher
    return msg


def _follower_node():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    return node


def test_platform_pose_ignored_outside_follower_mode():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))    # not a follower mode
    node._on_platform_pose(_platform_pose(x=10.0, publisher='SPACEMOUSE'))
    assert node._follower_target is None             # target not stored


def test_platform_pose_ignored_when_publisher_mismatches_mode():
    node = _follower_node()                           # SPACEMOUSE mode
    node._on_platform_pose(_platform_pose(x=10.0, publisher='GUI'))
    assert node._follower_target is None              # publisher != active mode


def test_platform_pose_stored_in_follower_mode():
    node = _follower_node()
    node._on_platform_pose(_platform_pose(x=12.0, y=5.0, z=178.0,
                                          publisher='SPACEMOUSE'))
    assert node._follower_target is not None
    target, _mono = node._follower_target
    assert np.allclose(target[:3], [12.0, 5.0, 178.0], atol=1e-6)


def test_follower_tick_installs_move_toward_target():
    node = _follower_node()
    assert node._active_plan.kind == 'hold'
    node._on_platform_pose(_platform_pose(x=15.0, y=0.0, z=178.0,
                                          publisher='SPACEMOUSE'))
    installed = node._follower_tick(time.perf_counter())
    assert installed is True
    assert node._active_plan.kind == 'move'


def test_follower_tick_deadbands_repeat_target():
    node = _follower_node()
    node._on_platform_pose(_platform_pose(x=15.0, z=178.0, publisher='SPACEMOUSE'))
    assert node._follower_tick(time.perf_counter()) is True
    # Same target again (within deadband) → no reinstall.
    node._on_platform_pose(_platform_pose(x=15.0, z=178.0, publisher='SPACEMOUSE'))
    assert node._follower_tick(time.perf_counter()) is False


def test_follower_input_loss_installs_graceful_stop():
    node = _follower_node()
    # A target arrives, we plan a move, then the stream goes silent.
    node._on_platform_pose(_platform_pose(x=15.0, z=178.0, publisher='SPACEMOUSE'))
    node._follower_tick(time.perf_counter())
    # Age the target past the input-loss window and pin the move as in-flight.
    target, _ = node._follower_target
    node._follower_target = (target,
                             time.perf_counter() - (node._follower_input_loss_s + 1.0))
    node._plan_t0 = time.perf_counter() - 0.05     # mid-move (moving seed)
    installed = node._follower_tick(time.perf_counter())
    assert installed is True
    assert node._follower_input_lost is True
    # The installed stop ends at rest (a graceful decel).
    stop = node._active_plan
    _, v_end, a_end = stop.state_at(stop.total_duration)
    assert np.allclose(v_end, 0.0, atol=1e-9)
    assert np.allclose(a_end, 0.0, atol=1e-9)
    # A second tick under continued loss does NOT reinstall (stop fires once).
    assert node._follower_tick(time.perf_counter()) is False


def test_follower_emits_pump_accepted_frames_over_a_stream():
    """End-to-end at the node boundary: a moving SPACEMOUSE target stream produces
    only pump-accepted frames (the production-in-the-loop invariant)."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    pump = SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV,
                        max_step_rev=hw.JB_OP_MAX_POSITION_STEP_REV)
    t = time.perf_counter()
    for k in range(60):
        # Gentle moving target within the workspace.
        node._on_platform_pose(_platform_pose(
            x=10.0 * np.sin(k * 0.1), y=6.0 * np.cos(k * 0.1), z=176.0,
            publisher='SPACEMOUSE'))
        # Restamp the just-stored target on the SYNTHETIC clock: _on_platform_pose
        # stamps with real perf_counter, but this loop advances `t` synthetically, so
        # without this the target reads as stale within ~16 ticks (t outruns the real
        # stamp by > follower_input_loss_s) and the stream would exercise the
        # input-loss STOP path instead of the follow path under test.
        tgt, _ = node._follower_target
        node._follower_target = (tgt, t)
        node._emit_once(t)
        # Pin the fix: the stream stays on the FOLLOW path (a move), never a stop.
        assert node._active_plan.kind == 'move', \
            f"tick {k}: expected a follow move, got {node._active_plan.kind}"
        t += 0.025
    assert len(pub.frames) == 60
    for i, frame in enumerate(pub.frames):
        sp, reason = pump.build(frame, t_origin_us=i * 25000)
        assert reason is None, f"emitted frame {i} pump-rejected: {reason}"


def test_gravity_offset_composed_into_follower_target():
    node = _follower_node()
    # Apply a levelling correction, then a zero-tilt target must come out tilted.
    node._on_gravity_offset(Float64MultiArray(data=[0.05, -0.03]))
    node._on_platform_pose(_platform_pose(x=0.0, z=170.0, publisher='SPACEMOUSE'))
    target, _ = node._follower_target
    # Correction is -[tilt_x, tilt_y] → target rotvec ≈ [-0.05, 0.03, 0].
    assert np.allclose(target[3:6], [-0.05, 0.03, 0.0], atol=1e-3)


def test_follower_mode_entry_resets_stale_target():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    # Enter SPACEMOUSE → follower target cleared (nothing stale carried in).
    node._on_control_mode(String(data='SPACEMOUSE'))
    assert node._follower_target is None
    assert node._follower_input_lost is False


# ── SpaceMouse follower audit fixes (2026-07-08) ──────────────

def test_no_input_loss_within_grace_after_follower_entry():
    """Input loss must NOT be declared instantly on follower-mode entry: a None
    target within the grace window (since entry) is the pre-first-frame period, not a
    dead SpaceMouse node. Early ticks with no target yet → no stop, no latch."""
    node = _follower_node()                    # enters SPACEMOUSE, records entry mono
    assert node._follower_target is None
    plan_before = node._active_plan
    installed = node._follower_tick(time.perf_counter())   # immediately after entry
    assert installed is False
    assert node._follower_input_lost is False
    assert node._pending_stop is False
    assert node._active_plan is plan_before    # seeded hold untouched
    # Past the grace window with STILL no target → input loss finally fires.
    node._follower_entry_mono = (
        time.perf_counter() - (node._follower_input_loss_s + 1.0))
    assert node._follower_tick(time.perf_counter()) is True
    assert node._follower_input_lost is True


def test_follower_install_dropped_when_mode_left_follower_set():
    """TOCTOU: a follow plan built during a tick's ~4-7 ms gate must NOT clobber a
    stop a concurrent mode-exit installed. _install(require_follower_mode=True)
    re-checks the mode under _plan_lock and drops the plan once the mode has left the
    follower set."""
    node = _follower_node()
    follow_plan, _ = planner.build_follow(
        node._current_state(), np.array([15.0, 0.0, 178.0, 0.0, 0.0, 0.0]),
        node._limits, node._geom, hw.JB_TRAJ_SPACEMOUSE_HORIZON_S)
    node._on_control_mode(String(data='STANDBY'))   # mode leaves the follower set
    surviving = node._active_plan
    assert node._install(follow_plan, require_follower_mode=True) is False
    assert node._active_plan is surviving            # not clobbered by the stale plan
    # Without the guard the same plan WOULD install (control).
    assert node._install(follow_plan) is True
    assert node._active_plan is follow_plan


def test_install_with_explicit_t0_sets_plan_time_origin():
    """Per-replan t0: the follower installs with t0 = its seed-sample time so the
    plan's origin matches the state it was seeded from (no v·Δt rewind). _install with
    an explicit t0 uses it verbatim; state_at(0) is exactly the seed pose (C2 origin)."""
    node = _follower_node()
    seed = node._current_state()
    plan, _ = planner.build_follow(
        seed, np.array([12.0, 0.0, 176.0, 0.0, 0.0, 0.0]),
        node._limits, node._geom, hw.JB_TRAJ_SPACEMOUSE_HORIZON_S)
    t0 = time.perf_counter() - 0.01
    assert node._install(plan, t0=t0) is True
    assert node._plan_t0 == t0
    pose0, _, _ = plan.state_at(0.0)
    assert np.allclose(pose0, seed[0], atol=1e-9)


def _boundary_plan(x0):
    """A plan whose t=0 state is at (x0, 0, 170) moving OUTWARD at 40 mm/s — the live
    commanded state a graceful stop is seeded from. At x0≈245 (2 mm inside max +x ≈
    247) build_graceful_stop raises WORKSPACE; well inside it converges."""
    p0 = np.array([x0, 0.0, 170.0, 0.0, 0.0, 0.0])
    v0 = np.array([40.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    seg = QuinticSegment(p0=p0, v0=v0, a0=np.zeros(6),
                         p1=p0, v1=np.zeros(6), a1=np.zeros(6), duration=1.0)
    return TrajectoryPlan(segments=(seg,), final_pose=p0)


def test_pending_stop_on_infeasible_stop_then_retry_converges():
    """Near-boundary outward seed: the input-loss stop build RAISES, so the node sets
    _pending_stop (move keeps running, no failure latch) rather than dropping the stop;
    _emit_once retries from the decaying live state and converges once the state is
    safely stoppable, installing the stop and clearing the flag."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    # Pin the GENTLE limits this scenario's boundary geometry was designed around:
    # at the 2026-07-17 shipped working point (1000/5000/30000) a stop from 2 mm
    # inside the edge is FEASIBLE (the hotter jerk/acc halt within the margin), so
    # the infeasible-raise path under test never engages. The test exercises the
    # pending-stop RETRY mechanism, not the shipped limits.
    node._limits = node._limits.with_sitting_limits(
        leg_vel_mmps=100.0, leg_acc_mmps2=400.0, leg_jerk_mmps3=8000.0)
    node._install(_boundary_plan(245.0))       # ~2 mm inside +x edge, moving outward
    # Drive the input-loss path (stale target): the stop is wanted but build raises.
    node._follower_target = (
        node._neutral_pose.copy(),
        time.perf_counter() - (node._follower_input_loss_s + 1.0))
    assert node._follower_tick(time.perf_counter()) is False
    assert node._pending_stop is True
    assert node._active_plan.kind == 'move'    # move keeps running (gated), not dropped
    assert node._follower_input_lost is False  # NOT latched on the failed build
    # Velocity "decays" into the safe region → the _emit_once retry converges.
    node._install(_boundary_plan(100.0))       # well inside; a stop is feasible here
    node._emit_once(time.perf_counter())
    assert node._pending_stop is False         # retry converged, flag cleared
    stop = node._active_plan
    _, v_end, a_end = stop.state_at(stop.total_duration)
    assert np.allclose(v_end, 0.0, atol=1e-9)  # a real decel-to-rest
    assert np.allclose(a_end, 0.0, atol=1e-9)


# ── Publish-first emitter + chase-follower escalation (chase-clamp rewrite) ────

def _corrupt_pose_beyond_bound(geom, delta_mm):
    """A level +x pose whose MAX leg extension is ``delta_mm`` past the hard bound
    (delta > 0 = corrupt/out-of-stroke; delta < 0 = in-band). Bisected on x."""
    from jugglebot.motion.trajectory.feasibility import _workspace_limits
    from jugglebot.motion.ik_solver import pose_to_leg_lengths
    wl = _workspace_limits(geom)
    target = wl.leg_hard_max_mm + delta_mm

    def ext_max(x):
        return float(np.max(pose_to_leg_lengths(
            np.array([x, 0.0, 170.0]), np.eye(3), geom)))

    lo, hi = 200.0, 300.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if ext_max(mid) < target:
            lo = mid
        else:
            hi = mid
    return np.array([hi, 0.0, 170.0, 0.0, 0.0, 0.0])


def test_publish_precedes_planning_within_a_tick():
    """C3 publish-first: within one _emit_once the knot is PUBLISHED before the
    follower replan runs. Proven by ordering the pub.send / follower.follow calls —
    a slow or raising replan can never delay this tick's knot."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    node._on_platform_pose(_platform_pose(x=15.0, z=178.0, publisher='SPACEMOUSE'))
    events = []
    real_send, real_follow = pub.send, node._follower.follow
    pub.send = lambda m: (events.append('publish'), real_send(m))[1]
    node._follower.follow = lambda *a, **k: (events.append('follow'),
                                             real_follow(*a, **k))[1]
    t = time.perf_counter()
    node._follower_target = (node._follower_target[0], t)
    node._emit_once(t)
    assert events == ['publish', 'follow'], events


def test_publish_first_emits_frame_even_when_follower_raises():
    """C3: a follower tick that RAISES must not block this tick's knot — publish
    happens first, and the raise is contained (never kills the stream)."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    node._on_platform_pose(_platform_pose(x=15.0, z=178.0, publisher='SPACEMOUSE'))

    def boom(*a, **kw):
        raise RuntimeError('follower boom')

    node._follower.follow = boom
    t = time.perf_counter()
    node._follower_target = (node._follower_target[0], t)
    node._emit_once(t)                       # must not raise
    assert len(pub.frames) == 1              # the knot went out despite the raise


def test_frame_sampled_from_prior_tick_plan_install():
    """C3: the follower install lands AFTER this tick's publish, so it is the NEXT
    tick that samples it. Tick 0 publishes the pre-existing hold and installs the
    move; the move is active only from tick 1 on."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    assert node._active_plan.kind == 'hold'
    node._on_platform_pose(_platform_pose(x=20.0, z=185.0, publisher='SPACEMOUSE'))
    t = time.perf_counter()
    node._follower_target = (node._follower_target[0], t)
    node._emit_once(t)                       # publishes the HOLD, then installs a move
    assert node._active_plan.kind == 'move'  # install happened post-publish
    assert len(pub.frames) == 1


def test_pending_stop_retry_passes_bounded_max_iters():
    """A4: the node's post-publish graceful-stop retry passes a bounded max_iters so
    the follow block stays far under the ~117 ms decay→sprint threshold."""
    from jugglebot.trajectory_node import _STOP_RETRY_ITERS
    node = _follower_node()
    node._pub = _CapturePub()
    node._install(_boundary_plan(245.0))       # near-boundary outward: stop build raises
    node._pending_stop = True
    captured = {}
    real = planner.build_graceful_stop

    def spy(*a, **kw):
        captured['max_iters'] = kw.get('max_iters')
        return real(*a, **kw)

    planner.build_graceful_stop = spy
    try:
        node._emit_once(time.perf_counter())   # post-publish retry runs
    finally:
        planner.build_graceful_stop = real
    assert captured.get('max_iters') == _STOP_RETRY_ITERS


def test_escalation_installs_graceful_stop_under_live_stream():
    """A3: sustained follower rejects (escalate=True) under a LIVE 40 Hz fresh-target
    stream latch a graceful stop that actually INSTALLS (not merely the flag firing).
    A stoppable moving seed → the pending-stop retry installs a decel-to-rest."""
    from jugglebot.motion.trajectory.follower import FollowResult
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    node._install(_boundary_plan(100.0))       # moving, well inside → stoppable
    node._follower.follow = lambda *a, **kw: FollowResult(
        plan=None, rejection='forced sustained reject', alpha=0.0, escalate=True)
    real_install = node._install
    recorded = []

    def spy_install(plan, **kw):
        ok = real_install(plan, **kw)
        if ok:
            recorded.append(plan)
        return ok

    node._install = spy_install
    t = time.perf_counter()
    for k in range(5):
        node._follower_target = (node._neutral_pose.copy(), t + k * 0.025)
        node._emit_once(t + k * 0.025)
    assert node._escalation_stop is True            # latched under the stream
    assert len(recorded) >= 1                        # a stop actually installed
    stop = node._active_plan
    _, v_end, a_end = stop.state_at(stop.total_duration)
    assert np.allclose(v_end, 0.0, atol=1e-9)        # a real decel-to-rest
    assert np.allclose(a_end, 0.0, atol=1e-9)


def test_corrupt_seed_backstop_holds_under_live_stream():
    """A3 backstop: a seed 0.3 mm BEYOND the hard bound can never be stopped in place
    (build_graceful_stop raises WORKSPACE every tick). Under a live fresh-target
    stream the follower escalates, the retry keeps failing, and after
    _ESCALATE_HOLD_TICKS the node installs a HoldPlan at the last emitted pose
    DIRECTLY — a loud terminal action, never a silent keep-last forever."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='SPACEMOUSE'))
    corrupt = _corrupt_pose_beyond_bound(node._geom, 0.3)
    node._install(HoldPlan(corrupt))
    original = node._active_plan
    t = time.perf_counter()
    for k in range(40):                              # > escalate (12) + backstop (12)
        node._follower_target = (node._neutral_pose.copy(), t + k * 0.025)
        node._emit_once(t + k * 0.025)
    assert node._escalation_stop is True             # latched
    assert node._active_plan.kind == 'hold'          # the backstop hold
    assert node._active_plan is not original         # a NEW plan installed (backstop)


def test_escalation_recovery_clears_pending_stop():
    """F1: on the escalation-RECOVERY tick, a fresh follow plan installs and clears
    BOTH the escalation latch AND the pending stop. During an escalation episode the
    fresh-target clear inside _follower_tick is gated off _escalation_stop, so it is
    SKIPPED on the recovery tick; without also clearing _pending_stop when the fresh
    plan installs, it leaks True and the NEXT tick's post-publish retry installs a
    spurious graceful stop over the just-recovered tracking plan — a stop-stutter in
    exactly the near-boundary accept-then-reject regime the rewrite targets."""
    from jugglebot.motion.trajectory.follower import FollowResult
    node = _follower_node()
    node._install(_boundary_plan(100.0))             # a moving, stoppable/trackable seed
    # A real, installable follow plan stands in for the recovered tracking move; the
    # follow() returns it while the escalation latch is (still) set.
    recovered, report = planner.build_follow(
        node._current_state(), np.array([100.0, 0.0, 176.0, 0.0, 0.0, 0.0]),
        node._limits, node._geom, hw.JB_TRAJ_SPACEMOUSE_HORIZON_S)
    node._follower.follow = lambda *a, **kw: FollowResult(
        plan=recovered, report=report, alpha=0.5)
    # Simulate a latched escalation episode still pending (12 prior rejects, stop
    # requested but not yet converged).
    node._escalation_stop = True
    node._pending_stop = True
    t = time.perf_counter()
    node._follower_target = (np.array([100.0, 0.0, 176.0, 0.0, 0.0, 0.0]), t)
    assert node._follower_tick(t) is True
    assert node._active_plan is recovered             # the fresh plan installed
    assert node._escalation_stop is False             # recovery cleared the latch
    assert node._pending_stop is False                # ... and the leaked pending stop


def test_escalation_does_not_latch_after_mode_left_follower():
    """F2: an in-flight follower escalation completing AFTER a concurrent mode-exit
    must NOT re-latch _escalation_stop into the new (non-follower) mode. _on_control_
    mode clears the latches atomically with its _current_mode write under _plan_lock;
    _enter_escalation_stop re-checks the mode under the same lock and refuses once we
    have left. Without it the stale follow plan is dropped by the TOCTOU install guard
    (so _clear_escalation_stop never runs), and the leaked latch reads escalation_stop
    =1 in STANDBY with no active escalation, driving a redundant stop + 'move silenced'."""
    node = _follower_node()                           # SPACEMOUSE
    node._on_control_mode(String(data='STANDBY'))     # leave the follower set
    assert node._current_mode == 'STANDBY'
    assert node._escalation_stop is False and node._pending_stop is False
    # The stale in-flight escalation's follow() returns escalate=True and calls
    # _enter_escalation_stop AFTER the mode exit — it must refuse to latch.
    node._enter_escalation_stop('stale in-flight escalation after mode exit')
    assert node._escalation_stop is False             # refused (mode re-check under lock)
    assert node._pending_stop is False


def test_diagnostics_publish_chase_and_escalation_fields():
    """The chase-follower diagnostics ride the existing DiagnosticStatus KeyValue
    pattern (no new .msg): last chase alpha, consecutive rejects, escalation latch,
    and the post-publish follow-block cost."""
    node = _follower_node()
    node._pub = _CapturePub()
    node._on_platform_pose(_platform_pose(x=15.0, z=178.0, publisher='SPACEMOUSE'))
    tgt, _ = node._follower_target
    node._follower_target = (tgt, time.perf_counter())
    node._emit_once(time.perf_counter())
    kv = _diag_kv(node)
    for key in ('chase_alpha', 'consecutive_rejects', 'escalation_stop',
                'follow_block_max_ms'):
        assert key in kv, f"missing diagnostics key {key}"
    assert kv['escalation_stop'] in ('0', '1')
    assert 0.0 <= float(kv['chase_alpha']) <= 1.0


def test_hold_rejected_in_follower_mode():
    """A hold in a follower mode is a mode confusion (the input stream supersedes it
    within one tick) — reject loudly and tell the operator to exit the mode."""
    node = _follower_node()
    resp = node._svc_hold(Trigger.Request(), Trigger.Response())
    assert resp.success is False
    assert 'supersede' in resp.message.lower()


def test_go_home_rejected_in_follower_mode():
    node = _follower_node()
    resp = node._svc_go_home(Trigger.Request(), Trigger.Response())
    assert resp.success is False
    assert 'supersede' in resp.message.lower()


# ── Emitter cadence (real thread, injected fake PUB) ──────────

def test_emitter_cadence_40hz():
    pub = _CapturePub()
    node = TrajectoryNode(start_emitter=True, command_pub_factory=lambda: pub)
    try:
        node._on_robot_state(_robot_state())
        node._on_control_mode(String(data='STANDBY'))
        time.sleep(1.0)
    finally:
        node.on_shutdown()
    n = len(pub.frames)
    # 40 Hz over ~1 s → allow generous scheduler slack on the non-RT Jetson.
    assert 34 <= n <= 46, f"expected ~40 frames, got {n}"
    # Max inter-frame gap well under the 250 ms staleness E-STOP (10× margin).
    gaps = np.diff(pub.times)
    if len(gaps):
        assert np.max(gaps) < 0.1, f"max emitter gap {np.max(gaps)*1e3:.1f} ms"
    assert pub.closed is True    # PUB closed on shutdown


# ── Emitter overrun: no knot published ahead of its stamp (BUG-110) ──

class _FakeEmitClock:
    """Fake ``perf_counter`` plus a fake ``_emit_stop`` for ``_emitter_loop``.

    ``wait(dt)`` advances the clock by ``dt``; the wait whose index is
    ``late_wait`` overshoots by ``late_s`` (a late wake: the scheduler handed the
    thread back ``late_s`` after its deadline). ``stop_on_wait`` sets the stop
    flag inside that wait (a shutdown arriving mid-wait)."""

    def __init__(self, t0, late_wait=None, late_s=0.0, stop_on_wait=None):
        self.t = float(t0)
        self.waits = 0
        self.late_wait, self.late_s = late_wait, float(late_s)
        self.stop_on_wait = stop_on_wait
        self._set = False

    def perf_counter(self):
        return self.t

    def is_set(self):
        return self._set

    def set(self):
        self._set = True

    def wait(self, dt):
        self.t += max(float(dt), 0.0)
        if self.waits == self.late_wait:
            self.t += self.late_s
        if self.waits == self.stop_on_wait:
            self._set = True
        self.waits += 1
        return self._set


def _run_fake_emitter_loop(monkeypatch, clock, n_emits=10):
    """Run the REAL ``_emitter_loop`` on the fake clock; ``_emit_once`` is a
    recorder of ``(t_k, publish instant)``. Returns the records and the PUB."""
    import jugglebot.trajectory_node as tn
    monkeypatch.setattr(tn, 'time', types.SimpleNamespace(
        perf_counter=clock.perf_counter))
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._emit_stop = clock
    records = []

    def _record(t_k, wake=None):
        records.append((t_k, clock.t))
        if len(records) >= n_emits:
            clock.set()

    node._emit_once = _record
    node._emitter_loop()
    return records, pub


@pytest.mark.parametrize('late_s', [0.010, 0.035, 0.060, 0.110])
def test_emitter_never_publishes_a_knot_before_its_stamp_minus_lead(
        monkeypatch, late_s):
    """BUG-110: after a late tick the overrun branch snapped ``next_deadline``
    to the next grid knot and emitted it AT ONCE, up to 25 ms before its
    stamp; the bridge's newest-only drain then forwarded that not-yet-due
    frame and discarded the due one (2026-11-18: 3 Attempt-ending STOPs).
    Invariant: a knot ``t_k`` (stamp ``t_k + L``) is published no earlier than
    ``stamp - L = t_k``, for every lateness, and the grid stays phase-locked."""
    period = hw.JB_TRAJ_KNOT_DT_S
    lead = float(sk_exec_mod.EMIT_LEAD_KNOTS) * period
    t0 = 40000 * period                         # an exact grid instant
    clock = _FakeEmitClock(t0, late_wait=2, late_s=late_s)
    records, pub = _run_fake_emitter_loop(monkeypatch, clock)
    assert len(records) == 10
    for t_k, t_pub in records:
        stamp = t_k + lead
        assert t_pub >= stamp - lead - 1e-9, (
            f"knot t_k={t_k - t0:+.3f} s published at {t_pub - t0:+.3f} s, "
            f"{(stamp - lead - t_pub) * 1e3:.1f} ms ahead of stamp - lead "
            f"(late tick {late_s * 1e3:.0f} ms)")
        k = (t_k - t0) / period
        assert abs(k - round(k)) < 1e-6         # on the absolute grid
    ks = [round((t_k - t0) / period) for t_k, _ in records]
    assert ks == sorted(set(ks))                # strictly increasing, no repeat
    assert pub.closed is True


def test_emitter_overrun_wait_is_interrupted_by_stop(monkeypatch):
    """A stop arriving during the post-overrun wait ends the loop without
    emitting the snapped knot, and the PUB still closes."""
    period = hw.JB_TRAJ_KNOT_DT_S
    t0 = 40000 * period
    # Wait 2 overshoots by 35 ms (tick 3 published at +110 ms); the next
    # wait is the post-overrun one, and the stop lands inside it.
    clock = _FakeEmitClock(t0, late_wait=2, late_s=0.035, stop_on_wait=3)
    records, pub = _run_fake_emitter_loop(monkeypatch, clock)
    assert [round((t_k - t0) / period) for t_k, _ in records] == [0, 1, 2, 3]
    assert pub.closed is True


# ══════════════════════════════════════════════════════════════
# Phase 5 — timed targets + catch path
# ══════════════════════════════════════════════════════════════


def _mk_ros_time(sec_float):
    """builtin_interfaces/Time-like (sec/nanosec) for a float second value."""
    s = int(sec_float)
    return types.SimpleNamespace(sec=s, nanosec=int(round((sec_float - s) * 1e9)))


def _timed_req(node, x=0.0, y=0.0, z=170.0, lead_s=3.0,
               vx=0.0, vy=0.0, vz=0.0, hold_after=True):
    """A TimedTarget request arriving lead_s seconds after service receipt.

    lead_time_s is RELATIVE (the node anchors the absolute arrival at handler
    entry on perf_counter), so no ROS↔perf offset pinning is needed; ``node``
    is kept in the signature for call-site uniformity with the other builders."""
    req = TimedTarget.Request()
    req.pose = Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion())
    req.velocity_mm_s = Vector3(x=vx, y=vy, z=vz)
    req.lead_time_s = float(lead_s)
    req.hold_after = hold_after
    return req


# ── timed_target service ──────────────────────────────────────

def test_timed_target_accepts_generous_lead():
    node = _traj_mode_node()
    resp = node._svc_timed_target(_timed_req(node, z=185.0, lead_s=3.0),
                                  TimedTarget.Response())
    assert resp.accepted is True
    assert resp.code == feas.OK
    assert resp.planned_duration_s == pytest.approx(3.0, abs=0.05)
    assert node._active_plan.kind == 'move'
    # Arrival pose is hit at the reach end.
    p_arr = node._active_plan.state_at(node._active_plan.total_duration)[0]
    assert np.allclose(p_arr[:3], [0, 0, 185], atol=1e-2)


def test_timed_target_wrong_mode_rejected():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))    # streaming, not TRAJECTORY
    resp = node._svc_timed_target(_timed_req(node, z=185.0), TimedTarget.Response())
    assert resp.accepted is False
    assert resp.code == feas.WRONG_MODE
    assert node._active_plan.kind == 'hold'


def test_timed_target_not_seeded_rejected():
    node = _node()
    node._current_mode = 'TRAJECTORY'    # mode set, never seeded
    resp = node._svc_timed_target(_timed_req(node, z=185.0), TimedTarget.Response())
    assert resp.accepted is False
    assert resp.code == feas.STALE_STATE


def test_timed_target_too_tight_lead_rejected_with_min_duration():
    node = _traj_mode_node()
    resp = node._svc_timed_target(
        _timed_req(node, x=20.0, y=20.0, z=185.0, lead_s=0.05),
        TimedTarget.Response())
    assert resp.accepted is False
    assert resp.code == feas.TOO_FAST
    assert resp.min_duration_s > 0.05
    assert node._active_plan.kind == 'hold'      # unchanged


def test_timed_target_non_finite_lead_rejected():
    """NaN/±inf lead_time_s is the one value class the planner's lead floor/ceiling
    comparisons cannot catch (NaN compares False against both bounds) — the handler
    rejects it loudly UNREACHABLE before any arrival is computed."""
    node = _traj_mode_node()
    for bad in (float('nan'), float('inf'), float('-inf')):
        resp = node._svc_timed_target(_timed_req(node, z=185.0, lead_s=bad),
                                      TimedTarget.Response())
        assert resp.accepted is False, f"lead {bad} must be rejected"
        assert resp.code == feas.UNREACHABLE
    assert node._active_plan.kind == 'hold'      # unchanged


def test_timed_target_non_positive_lead_rejected_too_fast():
    """A zero/negative relative lead flows into the single feasibility gate
    (build_timed's lead floor) and is loudly rejected TOO_FAST with the achievable
    min_duration_s — never planned, never silently late."""
    node = _traj_mode_node()
    for bad in (0.0, -1.0):
        resp = node._svc_timed_target(_timed_req(node, z=185.0, lead_s=bad),
                                      TimedTarget.Response())
        assert resp.accepted is False, f"lead {bad} must be rejected"
        assert resp.code == feas.TOO_FAST
        assert resp.min_duration_s > 0.0
    assert node._active_plan.kind == 'hold'      # unchanged


def test_timed_target_nonzero_velocity_ends_at_rest():
    node = _traj_mode_node()
    resp = node._svc_timed_target(
        _timed_req(node, x=12.0, z=178.0, lead_s=2.5, vx=15.0),
        TimedTarget.Response())
    assert resp.accepted is True
    _, v_end, a_end = node._active_plan.state_at(node._active_plan.total_duration)
    assert np.allclose(v_end, 0.0, atol=1e-9)
    assert np.allclose(a_end, 0.0, atol=1e-9)


def test_timed_target_hold_after_false_returns_to_neutral():
    node = _traj_mode_node()
    resp = node._svc_timed_target(
        _timed_req(node, x=12.0, z=185.0, lead_s=3.0, hold_after=False),
        TimedTarget.Response())
    assert resp.accepted is True
    p_end = node._active_plan.state_at(node._active_plan.total_duration)[0]
    assert np.allclose(p_end, node._neutral_pose, atol=1e-2)


# ── Mid-plan supersede (no BUSY for timed targets) ────────────

def test_timed_target_supersedes_in_flight_plan_c2():
    """A timed target is accepted while a move is in flight (NO BUSY restriction) and
    the replan is C2 — the new plan's t=0 state equals the live commanded state."""
    node = _traj_mode_node()
    # First timed target — a move now in flight.
    assert node._svc_timed_target(_timed_req(node, x=15.0, z=185.0, lead_s=3.0),
                                  TimedTarget.Response()).accepted is True
    assert node._active_move_in_flight() is True
    first_plan = node._active_plan
    live_before = node._current_state()
    # Second timed target mid-flight — must be accepted (supersede), not BUSY.
    resp = node._svc_timed_target(_timed_req(node, x=-10.0, z=178.0, lead_s=3.0),
                                  TimedTarget.Response())
    assert resp.accepted is True
    assert node._active_plan is not first_plan
    # C2: the new plan starts at (≈) the state the platform was commanded to.
    p0 = node._active_plan.state_at(0.0)[0]
    assert np.allclose(p0, live_before[0], atol=0.5)


def test_go_to_pose_still_busy_mid_move():
    """go_to_pose keeps its Phase-2 BUSY guard (it uses the ~377 ms analytic gate for
    shaped plans); only the fast-gated timed path lifts BUSY. Documents the
    deliberate asymmetry."""
    node = _traj_mode_node()
    node._svc_timed_target(_timed_req(node, x=15.0, z=185.0, lead_s=3.0),
                           TimedTarget.Response())
    assert node._active_move_in_flight() is True
    resp = node._svc_go_to_pose(_go_to_pose_req(z=180.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == 'BUSY'


# ── target_feedback publication ───────────────────────────────

def test_timed_target_publishes_accept_feedback():
    node = _traj_mode_node()
    node._svc_timed_target(_timed_req(node, z=185.0, lead_s=3.0),
                           TimedTarget.Response())
    fbs = node.target_feedback_pub.published
    assert len(fbs) >= 1
    assert fbs[-1].accepted is True
    assert fbs[-1].source == 'timed'


def test_timed_target_publishes_reject_feedback():
    node = _traj_mode_node()
    node._svc_timed_target(_timed_req(node, x=20.0, y=20.0, z=185.0, lead_s=0.05),
                           TimedTarget.Response())
    fbs = node.target_feedback_pub.published
    assert fbs[-1].accepted is False
    assert fbs[-1].code == feas.TOO_FAST


def test_timed_target_excessive_lead_rejected_no_crash():
    """A lead well over max_timed_lead_s (e.g. an absolute timestamp mistakenly
    pasted into the relative lead_time_s) is loudly rejected via the service —
    never a crash / MemoryError — and the plan is unchanged."""
    node = _traj_mode_node()
    committed = node._active_plan
    resp = node._svc_timed_target(_timed_req(node, z=185.0, lead_s=61.0),
                                  TimedTarget.Response())
    assert resp.accepted is False
    assert resp.code == feas.TOO_FAST
    assert node._active_plan is committed


def test_go_to_pose_records_predicted_peaks_after_the_install_clears_them():
    """`_install` clears `_last_peak_*`, so the write must come AFTER it.

    The ordering is load-bearing in both directions and each half fails silently
    on its own: written before the install, the accepted move's peaks are erased
    and `/trajectory/diagnostics` reports 0.0 for a real move; never cleared, a
    report-LESS install (hold / go_home / graceful stop / guard descent) leaves
    the superseded plan's peaks published under an already-advanced `move_seq`,
    which is the bench observation behind `tests/hardware/mvp_bench_runbook.md`
    open item 7.
    """
    node = _traj_mode_node()
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is True
    # Non-zero proves the write survived `_install`'s clear; matching the
    # re-gated plan proves it is THIS plan's report and not a leftover. The
    # tolerance is loose because `go_to_pose` is lean-SHAPED: `build_move`
    # returns the retiming path's report, whose sampling grid differs from a
    # fresh `validate_follow` by ~3e-4 relative. (`timed_target` below has no
    # shaper, so it matches exactly — hence the two different tolerances.)
    rep = feas.validate_follow(node._active_plan, node._limits, node._geom)
    assert node._last_peak_vel_mmps > 0.0
    assert node._last_peak_vel_mmps == pytest.approx(rep.peak_leg_vel_mmps,
                                                     rel=1e-3)
    assert node._last_peak_acc_mmps2 == pytest.approx(rep.peak_leg_acc_mmps2,
                                                      rel=1e-3)
    assert node._last_peak_jerk_mmps3 == pytest.approx(rep.peak_leg_jerk_mmps3,
                                                       rel=1e-2)


def test_a_report_less_install_clears_the_predicted_peaks():
    """A hold carries no `FeasibilityReport`, so it must publish 0.0, not the
    previous plan's numbers under a NEW `move_seq` — a diagnostic that silently
    attributes one plan's peaks to another sent the 2026-07-25 investigation
    chasing a "stale or cached" field that was neither."""
    node = _traj_mode_node()
    assert node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response()).accepted is True
    assert node._last_peak_vel_mmps > 0.0
    seq_before = node._move_seq

    assert node._svc_hold(Trigger.Request(), Trigger.Response()).success is True
    assert node._move_seq > seq_before, 'the hold must bump move_seq'
    assert node._last_peak_vel_mmps == 0.0
    assert node._last_peak_acc_mmps2 == 0.0
    assert node._last_peak_jerk_mmps3 == 0.0


def test_timed_target_records_predicted_peaks():
    """An accepted timed install records the accepting report's PREDICTED leg peaks into
    _last_peak_* (as go_to_pose does), so /diagnose per-move rows carry the right
    predicted peaks — the report is no longer discarded."""
    node = _traj_mode_node()
    resp = node._svc_timed_target(_timed_req(node, x=12.0, z=185.0, lead_s=3.0),
                                  TimedTarget.Response())
    assert resp.accepted is True
    rep = feas.validate_follow(node._active_plan, node._limits, node._geom)
    assert node._last_peak_vel_mmps == pytest.approx(rep.peak_leg_vel_mmps)
    assert node._last_peak_acc_mmps2 == pytest.approx(rep.peak_leg_acc_mmps2)
    assert node._last_peak_jerk_mmps3 == pytest.approx(rep.peak_leg_jerk_mmps3)
    assert node._last_peak_vel_mmps > 0.0


# ── clock conversion (retained plumbing — no production consumer since the
# timed_target service moved to a relative lead_time_s; kept as the single
# crossing point for any future ROS-clock-timed surface) ──────

def test_ros_time_to_perf_uses_offset():
    node = _node()
    node._ros_to_perf_offset = 100.0
    perf = node._ros_time_to_perf(_mk_ros_time(5.25))
    assert perf == pytest.approx(105.25)


# ── Production-in-the-loop at the node: timed frames pump-accepted ──

def test_timed_target_emitted_frames_pump_accepted():
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='TRAJECTORY'))
    node._svc_timed_target(_timed_req(node, x=12.0, z=182.0, lead_s=2.5, vx=15.0),
                           TimedTarget.Response())
    pump = SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV,
                        max_step_rev=hw.JB_OP_MAX_POSITION_STEP_REV)
    t0 = node._plan_t0
    plan = node._active_plan
    n = int(plan.total_duration / 0.025) + 8
    for i in range(n):
        frame = node._emitter.frame(plan, i * 0.025, i)
        sp, reason = pump.build(frame, t_origin_us=i * 25000)
        assert reason is None, f"pump rejected timed node frame {i}: {reason}"
    assert pump.frames_rejected == 0


# ══════════════════════════════════════════════════════════════════
# FIX 1 — Teensy guard-latch freeze (subscribe /link_status; on a latched guard,
# walk u0 down to measured via a gate-validated PROFILED DESCENT + freeze target
# advancement; on clear, reseed + resume; a latch outside streaming is a no-op).
# See the 2026-07-10 runaway: an INSTANT reseed to measured was a >0.3 rev u0 jump
# the pump's step gate rejected, so the collapse never reached the Teensy.
# ══════════════════════════════════════════════════════════════════

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue


def _link_status(fault_state='NONE', mpc_active='1'):
    """Build a /link_status DiagnosticStatus with the fields FIX 1 reads."""
    msg = DiagnosticStatus()
    msg.values = [KeyValue(key='fault_state', value=fault_state),
                  KeyValue(key='mpc_active', value=mpc_active)]
    return msg


def _install_far_command(node, dz_mm=40.0):
    """Simulate the runaway: install a commanded hold ``dz_mm`` above the measured
    encoder (z+40 mm ≈ 0.53 rev/leg > the 0.3 rev pump step gate), so an instant
    reseed to measured would be a jump the pump REJECTS but a profiled descent walks
    down through the gate. Returns the far commanded pose."""
    far = node._active_plan.state_at(0.0)[0].copy()
    far[2] += dz_mm
    node._install(planner.build_hold((far, np.zeros(6), np.zeros(6)),
                                     node._limits, node._geom))
    return far


def test_guard_latch_installs_profiled_descent_to_measured():
    node = _follower_node()                       # SPACEMOUSE, seeded at activate
    # The measured pose moves, THEN the guard latches → the descent walks the command
    # down to the NEW measured pose (not the stale pre-latch command). A profiled
    # descent (a MOVE ending at rest), NOT the old instant hold.
    moved = [r + 0.15 for r in _ACTIVATE_REV]
    node._on_robot_state(_robot_state(moved))
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    assert node._active_plan.kind == 'move'       # a profiled descent, not an instant hold
    fp, ftw, _ = node._active_plan.state_at(node._active_plan.total_duration)
    fp_rev = node._pose_to_motor_rev(fp)
    assert np.allclose(fp_rev, moved, atol=1e-2)  # descent ends AT measured
    assert np.allclose(ftw, 0.0, atol=1e-9)       # at rest


def test_guard_latch_descent_knots_all_pump_accepted_then_holds_at_measured():
    """Production-in-the-loop: on a runaway-sized divergence the latch installs a
    profiled descent whose EVERY emitted knot passes a REAL SetpointPump (primed with
    the far command), it is never superseded while frozen, and it terminally holds AT
    the measured encoder, at rest."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())              # measured = activate (z≈170)
    node._on_control_mode(String(data='SPACEMOUSE'))   # follower, seeded hold
    _install_far_command(node, dz_mm=40.0)             # command ran to z≈210
    pump = SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV,
                        max_step_rev=hw.JB_OP_MAX_POSITION_STEP_REV)
    # Prime the pump with the pre-latch (runaway) command so _prev_pos == far: an
    # instant reseed to measured now would be a ≈0.53 rev jump the pump REJECTS.
    t_far = node._plan_t0
    node._emit_once(t_far)
    _sp, reason = pump.build(pub.frames[-1], t_origin_us=0)
    assert reason is None
    far_prev = list(pump._prev_pos)
    assert max(abs(far_prev[i] - _ACTIVATE_REV[i]) for i in range(6)) > 0.3

    # Latch: the guard installs a PROFILED DESCENT, not an instant hold.
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    assert node._active_plan.kind == 'move'
    descent_plan = node._active_plan
    t0 = node._plan_t0
    n = int(descent_plan.total_duration / 0.025) + 40
    for k in range(1, n + 1):
        # A live SpaceMouse target it must IGNORE while frozen (no supersede).
        node._follower_target = (np.array([50.0, 0.0, 210.0, 0.0, 0.0, 0.0]),
                                 time.perf_counter())
        node._emit_once(t0 + k * 0.025)
        _sp, reason = pump.build(pub.frames[-1], t_origin_us=k * 25000)
        assert reason is None, f"descent knot {k} pump-rejected: {reason}"
    assert node._active_plan is descent_plan          # never superseded while frozen
    # Converged: the last accepted u0 sits on the measured encoder, at rest.
    assert np.allclose(pump._prev_pos, _ACTIVATE_REV, atol=2e-2)
    fp, ftw, _ = descent_plan.state_at(descent_plan.total_duration)
    assert np.allclose(fp[:3], [0.0, 0.0, 170.0], atol=0.5)
    assert np.allclose(ftw, 0.0, atol=1e-9)


def test_guard_latch_descent_falls_back_to_stop_then_descent(monkeypatch):
    """Edge (a): a near-boundary outward-moving commanded seed makes the DIRECT
    descent overshoot the workspace, so build_follow raises. The handler decels in
    place (build_graceful_stop) THEN descends from rest, concatenated into one C2
    plan that still ends at measured, at rest."""
    node = _follower_node()
    far = _install_far_command(node, dz_mm=40.0)
    # Put the command MID-MOVE (a moving seed) so the in-place decel yields real
    # segments and the concatenation is non-trivial (stop segs + descent segs).
    mv, _rep = planner.build_move((far, np.zeros(6), np.zeros(6)),
                                  node._neutral_pose.copy(), 2.0,
                                  node._limits, node._geom)
    node._install(mv, t0=time.perf_counter() - 0.4)    # 0.4 s into a 2 s move → moving
    real_build_follow = planner.build_follow
    calls = {'n': 0}

    def fake_build_follow(*args, **kw):
        calls['n'] += 1
        if calls['n'] == 1:                            # the direct (moving-seed) descent
            raise TrajectoryInfeasible(feas.WORKSPACE, ['overshoot leaves workspace'])
        return real_build_follow(*args, **kw)          # the from-rest descent

    monkeypatch.setattr(planner, 'build_follow', fake_build_follow)
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    assert node._active_plan.kind == 'move'
    assert len(node._active_plan.segments) >= 2         # stop segs + descent segs
    assert calls['n'] == 2                              # direct rejected → rest-descent built
    fp, ftw, _ = node._active_plan.state_at(node._active_plan.total_duration)
    assert np.allclose(node._pose_to_motor_rev(fp), _ACTIVATE_REV, atol=1e-2)
    assert np.allclose(ftw, 0.0, atol=1e-9)


def test_guard_latch_freezes_in_place_when_descent_gate_rejected(monkeypatch):
    """Edge (a) final fallback: the descent is gate-rejected even after an in-place
    decel → freeze u0 in place (hold at the last emitted pose) so it stops running
    away. u0 stays diverged, so /recover cannot converge (the manual dance is then
    required) — the deliberately-safe non-recovery."""
    node = _follower_node()
    far = _install_far_command(node, dz_mm=40.0)
    node._last_pose = far.copy()                        # the last emitted (known-good) pose

    def _raise(*a, **k):
        raise TrajectoryInfeasible(feas.WORKSPACE, ['rejected'])

    monkeypatch.setattr(planner, 'build_follow', _raise)
    monkeypatch.setattr(planner, 'build_graceful_stop', _raise)
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    assert node._active_plan.kind == 'hold'             # froze in place (never advanced)
    assert np.allclose(node._active_plan.state_at(0.0)[0], far, atol=1e-9)


def test_guard_latch_drops_fresh_spacemouse_target():
    node = _follower_node()
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    node._on_platform_pose(_platform_pose(x=30.0, z=190.0, publisher='SPACEMOUSE'))
    assert node._follower_target is None          # dropped (never stored) while frozen


def test_guard_latch_emit_streams_descent_without_supersede():
    """While frozen the emitter keeps PUBLISHING (no SETPOINT_STALE) and plays out the
    installed descent — u0 ADVANCES down toward measured — but a fresh follower target
    must NOT supersede the descent (which would re-diverge u0 on the next clear)."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())               # measured = activate
    node._on_control_mode(String(data='SPACEMOUSE'))
    _install_far_command(node, dz_mm=40.0)             # command ran to z≈210
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    descent_plan = node._active_plan
    assert descent_plan.kind == 'move'                 # a descent, playing out
    t0 = node._plan_t0
    u0_first = None
    for k in range(5):
        # Inject a fresh follower target directly (bypassing the frozen intake): it
        # must NOT be chased while frozen.
        node._follower_target = (np.array([50.0, 0.0, 210.0, 0.0, 0.0, 0.0]),
                                 time.perf_counter())
        node._emit_once(t0 + k * 0.025)
        if u0_first is None:
            u0_first = np.asarray(pub.frames[-1]['motor_rev'], dtype=float)
    assert node._active_plan is descent_plan           # follower never superseded it
    assert len(pub.frames) == 5                         # stream never stopped
    # u0 is DESCENDING (advancing along the plan), not frozen in place.
    u0_last = np.asarray(pub.frames[-1]['motor_rev'], dtype=float)
    assert not np.allclose(u0_last, u0_first, atol=1e-4)


def test_guard_clear_reseeds_and_resumes_targets():
    node = _follower_node()                            # command ≈ measured (converged)
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    # Guard clears (fault_state back to NONE) while still streaming. The descent has
    # converged (command within the pump gate of measured) → clean instant hold reseed.
    node._on_link_status(_link_status('NONE'))
    assert node._guard_frozen is False
    assert node._active_plan.kind == 'hold'            # zero-step reseed at measured
    # Target acceptance resumes: a fresh target installs a follower move again.
    node._on_platform_pose(_platform_pose(x=15.0, z=178.0, publisher='SPACEMOUSE'))
    assert node._follower_target is not None
    assert node._follower_tick(time.perf_counter()) is True
    assert node._active_plan.kind == 'move'


def test_guard_clear_mid_descent_does_not_jump_u0():
    """A bare /clear_errors MID-descent (u0 still > the pump gate from measured) must
    NOT instant-reseed — that would jump u0 across the gate. The profiled descent is
    left in flight to finish (it terminally holds at measured)."""
    node = _follower_node()
    _install_far_command(node, dz_mm=40.0)             # command ≈0.53 rev from measured
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    descent_plan = node._active_plan
    assert descent_plan.kind == 'move'
    # Clear arrives immediately — the descent has NOT converged yet. No instant reseed.
    node._on_link_status(_link_status('NONE'))
    assert node._guard_frozen is False
    assert node._active_plan is descent_plan           # NOT replaced by an instant hold
    assert node._active_plan.kind == 'move'


def test_guard_latch_outside_streaming_is_noop():
    node = _node()
    node._on_robot_state(_robot_state())           # telemetry cached, NOT streaming
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is False             # no-op: nothing to freeze
    assert node._active_plan is None               # nothing seeded/installed


def test_leaving_stream_mode_clears_guard_freeze():
    node = _follower_node()
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    node._on_control_mode(String(data='DISABLED'))  # leave the streaming set
    assert node._guard_frozen is False
    assert node._streaming is False


def test_go_to_pose_rejected_while_guard_latched():
    node = _traj_mode_node()                        # TRAJECTORY, seeded
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    resp = node._svc_go_to_pose(_go_to_pose_req(x=10.0, z=180.0),
                                GoToPose.Response())
    assert resp.accepted is False
    assert resp.code == 'GUARD_LATCHED'
    assert 'guard' in resp.message.lower()


def test_go_home_rejected_while_guard_latched():
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    node._on_link_status(_link_status('MAX_DEVIATION'))
    resp = node._svc_go_home(Trigger.Request(), Trigger.Response())
    assert resp.success is False
    assert 'guard' in resp.message.lower()


def test_reseed_from_measured_installs_profiled_descent():
    """/recover step 1: reseed_from_measured installs the gate-validated PROFILED
    descent onto measured (NOT an instant hold — that would jump u0 across the pump
    gate mid-descent). The descent ends at the measured encoder, at rest."""
    node = _follower_node()
    _install_far_command(node, dz_mm=40.0)             # command far from the encoder
    resp = node._svc_reseed_from_measured(Trigger.Request(), Trigger.Response())
    assert resp.success is True
    assert 'descent' in resp.message.lower()
    assert node._active_plan.kind == 'move'            # a descent, not an instant hold
    fp, ftw, _ = node._active_plan.state_at(node._active_plan.total_duration)
    assert np.allclose(node._pose_to_motor_rev(fp), _ACTIVATE_REV, atol=1e-2)
    assert np.allclose(ftw, 0.0, atol=1e-9)


def test_reseed_from_measured_rejected_when_not_streaming():
    node = _node()
    node._on_robot_state(_robot_state())            # telemetry, but not streaming
    resp = node._svc_reseed_from_measured(Trigger.Request(), Trigger.Response())
    assert resp.success is False
    assert node._active_plan is None


def test_reseed_re_samples_live_encoder_each_install():
    """Drift-resample (2026-07-11 clear-errors jolt): each reseed_from_measured targets
    the CURRENT encoder, not a cached install-time snapshot. The leg drifts ~0.1 rev
    during guard suppression (the ODrive closing its frozen lead offset — the Event-1
    −0.102 rev plateau), so a re-install (the bridge's bounded re-descend) must chase
    the new measured pose, or u0 lands off the live encoder and the clear still jolts."""
    node = _follower_node()                            # seeded at _ACTIVATE_REV
    _install_far_command(node, dz_mm=40.0)             # command far above the encoder
    # First reseed → descent onto the current (activate) encoder.
    node._svc_reseed_from_measured(Trigger.Request(), Trigger.Response())
    fp, _tw, _ = node._active_plan.state_at(node._active_plan.total_duration)
    assert np.allclose(node._pose_to_motor_rev(fp), _ACTIVATE_REV, atol=1e-2)
    # The leg drifts +0.1 rev during suppression → fresh telemetry reports the new pose.
    drifted = [r + 0.1 for r in _ACTIVATE_REV]
    node._on_robot_state(_robot_state(drifted))
    # Re-install → the descent now targets the DRIFTED encoder (re-sampled, not cached).
    node._svc_reseed_from_measured(Trigger.Request(), Trigger.Response())
    fp2, tw2, _ = node._active_plan.state_at(node._active_plan.total_duration)
    assert np.allclose(node._pose_to_motor_rev(fp2), drifted, atol=1e-2)
    assert np.allclose(tw2, 0.0, atol=1e-9)


def test_guard_clear_edge_reseed_re_samples_drifted_encoder():
    """The guard-CLEAR-edge instant reseed (the /recover happy path) must also snap the
    hold to the LIVE (drifted) encoder, not the install-time pose. After the descent
    converged onto the encoder, a small further drift within the pump step gate must be
    picked up so the resumed hold sits exactly where the leg rests (zero re-enable step)."""
    node = _follower_node()
    node._on_link_status(_link_status('MAX_DEVIATION'))   # latch → descent installed
    # The descent converged; the leg then settles a hair further, still within the gate.
    settled = [r + 0.02 for r in _ACTIVATE_REV]
    node._on_robot_state(_robot_state(settled))
    node._on_link_status(_link_status('NONE'))            # clear edge → instant reseed
    assert node._guard_frozen is False
    assert node._active_plan.kind == 'hold'               # zero-step reseed at measured
    fp, _tw, _ = node._active_plan.state_at(0.0)
    assert np.allclose(node._pose_to_motor_rev(fp), settled, atol=1e-2)  # the DRIFTED pose


def test_guard_latch_freezes_at_last_pose_when_telemetry_stale():
    """If measured telemetry is stale when the guard latches, the reseed-to-measured
    can't run — but u0 must still STOP advancing: fall back to holding the last
    emitted pose (never let a diverged move run on)."""
    node = _follower_node()
    node._robot_state_mono = time.perf_counter() - (node._robot_state_stale_s + 5.0)
    node._on_link_status(_link_status('MAX_DEVIATION'))
    assert node._guard_frozen is True
    assert node._active_plan.kind == 'hold'      # froze at last pose (did not advance)


# ── ARMING_CONTRACT A5: seed gating + the loud disarmed wire ───

def test_seed_deferred_until_homed():
    """No seeding before homing completes: mid-homing the legs sit at arbitrary
    index-search extensions below the workspace hard margin, so every attempt
    failed the gate at the 100 Hz telemetry rate (4091 ERROR lines in 41 s on
    2026-07-15, burying the real fault under spam)."""
    node = _node()
    node._on_robot_state(_robot_state(is_homed=False))
    node._on_control_mode(String(data='STANDBY'))
    assert node._streaming is True
    assert node._seeded is False                 # gate held
    node._on_robot_state(_robot_state(is_homed=False))
    assert node._seeded is False                 # still held, no spam-y attempts
    node._on_robot_state(_robot_state(is_homed=True))
    assert node._seeded is True                  # seeds on the first homed frame


def test_accept_while_disarmed_is_loud():
    """An accepted move on a disarmed wire executes into a dropped stream (the
    2026-07-15 silent no-op battery: two moves 'accepted', realized peaks on
    /trajectory/diagnostics, zero motion, setpoints_sent frozen at 0). The
    accept response must carry the wire state so a harness prints it."""
    node = _traj_mode_node()
    node._on_link_status(_link_status(mpc_active='0'))
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is True
    assert 'wire DISARMED' in resp.message


def test_accept_while_armed_has_no_disarmed_marker():
    node = _traj_mode_node()
    node._on_link_status(_link_status(mpc_active='1'))
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is True
    assert 'DISARMED' not in resp.message


# ── The 7th-channel (hand) emitter step backstop (Phase 2, unified planner) ──
#
# The leg backstop's twin: its bound comes from the SAME chain as the pump's
# hand step gate (hand_vel_limit_rps × knot_dt = 5.0 rev at the shipped
# config), exactly as the leg backstop reuses the leg pump gate's
# max_step_rev. A hand-carrying plan whose consecutive frames jump the hand
# past that bound must freeze to a hold BEFORE the wire, and a hand-less
# frame clears the hand prior (the pump's hand-absent-gap rule, mirrored).


class _HandHoldPlan:
    """A hold plan that also carries a hand track (the CyclePlan surface).

    ``hand_fn(t) -> (rev, rev_s)`` lets a test script an arbitrary — even
    discontinuous — hand trajectory against a well-behaved leg channel, so the
    hand backstop can be driven without a leg violation muddying attribution.
    (``HoldPlan`` is a factory function returning a ``__slots__`` plan, so this
    delegates rather than subclassing.)
    """

    kind = 'move'

    def __init__(self, pose, hand_fn):
        self._base = HoldPlan(pose)
        self._hand_fn = hand_fn
        self.total_duration = self._base.total_duration
        self.final_pose = self._base.final_pose

    def state_at(self, t: float):
        return self._base.state_at(t)

    def hand_at(self, t: float):
        return self._hand_fn(float(t))


def _seeded_stream_node():
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    return node, pub


def test_hand_backstop_bound_derives_from_the_pump_gate_chain():
    from teensy_link.setpoint_pump import DEFAULT_MAX_STEP_HAND_REV
    node = _node()
    assert (node._limits.hand_vel_limit_rps * node._limits.knot_dt_s
            == pytest.approx(DEFAULT_MAX_STEP_HAND_REV))


def test_hand_step_backstop_freezes_to_hold():
    node, pub = _seeded_stream_node()
    dt = node._limits.knot_dt_s
    bound = node._limits.hand_vel_limit_rps * dt
    lead = float(sk_exec_mod.EMIT_LEAD_KNOTS) * dt
    # Hand steps by 1.5× the bound between two frames ONE Knot apart (the
    # bound is per elapsed Knot since 2026-12-06); legs hold still.
    split = 1.5 * dt + lead                            # between the two taus
    hand_fn = lambda t: (0.0, 0.0) if t < split else (1.5 * bound, 0.0)
    with node._plan_lock:
        node._active_plan = _HandHoldPlan(node._last_pose.copy(), hand_fn)
        node._plan_t0 = time.perf_counter()
    t0 = node._plan_t0
    node._emit_once(t0 + dt)                           # hand = 0: streams
    assert len(pub.frames) == 1 and 'hand_rev' in pub.frames[0]
    node._emit_once(t0 + 2 * dt)                       # hand jumps 1.5×bound
    assert len(pub.frames) == 1                        # frame NOT sent
    assert 'hand step' in node._last_rejection
    assert node._active_plan.kind == 'hold'            # froze to a HoldPlan
    # The installed hold carries no hand track, so the recovery stream is
    # hand-less by construction and re-streams within one knot.
    node._emit_once(t0 + 3 * dt)
    assert len(pub.frames) == 2
    assert 'hand_rev' not in pub.frames[-1]


def test_hand_step_within_bound_streams_and_tracks_prior():
    node, pub = _seeded_stream_node()
    bound = node._limits.hand_vel_limit_rps * node._limits.knot_dt_s
    hand_fn = lambda t: (0.5 * bound * t / 0.025, 0.5 * bound / 0.025)
    with node._plan_lock:
        node._active_plan = _HandHoldPlan(node._last_pose.copy(), hand_fn)
        node._plan_t0 = time.perf_counter()
    t0 = node._plan_t0
    for k in range(4):                                 # ½-bound steps: all pass
        node._emit_once(t0 + k * 0.025)
    assert len(pub.frames) == 4
    assert node._last_hand_rev == pytest.approx(pub.frames[-1]['hand_rev'])


def test_hand_prior_clears_on_handless_frame():
    node, pub = _seeded_stream_node()
    with node._plan_lock:
        node._active_plan = _HandHoldPlan(node._last_pose.copy(),
                                          lambda t: (3.0, 0.0))
        node._plan_t0 = time.perf_counter()
    node._emit_once(node._plan_t0)
    assert node._last_hand_rev == pytest.approx(3.0)
    with node._plan_lock:                              # legacy plan: no hand
        node._active_plan = HoldPlan(node._last_pose.copy())
        node._plan_t0 = time.perf_counter()
    node._emit_once(node._plan_t0 + 0.025)
    assert node._last_hand_rev is None                 # gap cleared the prior


# ── The step backstops' time base: Knots elapsed since the last SHIPPED frame
# (2026-12-06 Event B, logbook/2026-12-06-emitter-backstop-time-base.md) ──────
#
# Both backstops compare this frame with the last frame SHIPPED, which is two
# or more Knots back after an overrun skip-forward or a freeze tick. Their
# one-Knot bounds are scaled by the elapsed Knots (`_emit_step_knots`), capped
# at the frame depth minus 1 (`_emit_step_cap`); the velocity limits themselves do not change.
# Event B: a Throw release at about 116 rev/s across one skipped tick moved
# the Hand 5.780 rev between shipped frames and tripped the 5.000 rev bound.

_EVENT_B_HAND_RPS = 116.0


def test_the_step_backstop_cap_is_the_frame_depth_minus_one():
    """Owner decision 2026-12-06: past depth - 1 Knots the firmware's cover
    has lapsed and it has stopped the lane, so the host need not tolerate more."""
    assert _tn._emit_step_cap(3) == 2
    assert _tn._emit_step_cap(7) == 6
    assert _tn._emit_step_cap(1) == 1                  # never below 1
    dt = 0.025
    assert _tn._emit_step_knots(60.0, 10.0, dt, _tn._emit_step_cap(7)) == 6
    assert _tn._emit_step_knots(60.0, 10.0, dt, _tn._emit_step_cap(3)) == 2
    node = _node()                                     # the node uses its own depth
    depth = node._emitter.frame_knots
    assert depth == hw.JB_TRAJ_FRAME_KNOTS             # 3 shipped, 7 in the depth tier
    assert _tn._emit_step_cap(depth) == hw.JB_TRAJ_FRAME_KNOTS - 1
    if hw.JB_TRAJ_FRAME_KNOTS == 3:
        assert _tn._emit_step_cap(depth) == 2          # the shipped value, literally


def test_emit_step_knots_counts_grid_knots_with_floor_and_cap():
    dt = 0.025
    cap = 2
    k = lambda t, last, dt_, max_knots=cap: _tn._emit_step_knots(
        t, last, dt_, max_knots)
    assert k(10.0, None, dt) == 1                      # no prior: one Knot
    assert k(10.0, 10.0, dt) == 1                      # same knot (direct caller)
    assert k(10.0, 10.05, dt) == 1                     # backward: floored at 1
    assert k(10.025, 10.0, dt) == 1
    assert k(10.05, 10.0, dt) == 2                     # one skipped tick
    assert k(10.075, 10.0, dt) == 2                     # capped
    assert k(60.0, 10.0, dt) == 2                      # a long pause stays capped
    assert k(10.05, 10.0, dt, max_knots=4) == 2
    # Accumulated float noise on an hours-old perf_counter grid (the loop's
    # `next_deadline += period`) still reads as the exact Knot count.
    t = 36000.0
    for _ in range(4000):
        t += dt
    assert k(t + 2 * dt, t, dt) == 2
    assert k(t + dt * (1 + 1e-6), t, dt) == 1


def _hand_ramp_node(hand_fn):
    """A seeded streaming node on a legs-still plan with a scripted Hand.

    Returns ``(node, pub, t0, dt, lead)``; emit at ``t0 + k*dt`` (grid knots of
    the plan clock), whose frame samples plan time ``k*dt + lead``.
    """
    node, pub = _seeded_stream_node()
    dt = node._limits.knot_dt_s
    lead = float(sk_exec_mod.EMIT_LEAD_KNOTS) * dt
    with node._plan_lock:
        node._active_plan = _HandHoldPlan(node._last_pose.copy(), hand_fn)
        node._plan_t0 = time.perf_counter()
    return node, pub, node._plan_t0, dt, lead


def test_a_skipped_tick_mid_throw_does_not_trip_the_hand_backstop():
    """Event B reproduced: tick k ships, k+1 is skipped, k+2 is 2 Knots on."""
    node, pub, t0, dt, _ = _hand_ramp_node(
        lambda t: (1.0 + _EVENT_B_HAND_RPS * t, _EVENT_B_HAND_RPS))
    one_knot = node._limits.hand_vel_limit_rps * dt    # 5.0 rev, unchanged
    node._emit_once(t0 + dt)                           # tick k
    node._emit_once(t0 + 3 * dt)                       # tick k+2 (k+1 skipped)
    assert len(pub.frames) == 2                        # both shipped, no freeze
    step = pub.frames[1]['hand_rev'] - pub.frames[0]['hand_rev']
    assert step == pytest.approx(_EVENT_B_HAND_RPS * 2 * dt)    # 5.8 rev
    assert step > one_knot                             # the old bound tripped here
    assert node._active_plan.kind != 'hold'
    # ...and the next on-time tick is judged against one Knot again.
    node._emit_once(t0 + 4 * dt)
    assert len(pub.frames) == 3


@pytest.mark.parametrize('knots, jump_rev', [(1, 2.5), (2, 4.5)])
def test_a_hand_discontinuity_above_the_scaled_bound_still_trips(knots, jump_rev):
    """A real plan step on top of the 116 rev/s stroke: 2.9 + 2.5 = 5.4 rev in
    one Knot (> 5.0) and 5.8 + 4.5 = 10.3 rev across a skipped tick (> 10.0)."""
    node, pub, t0, dt, lead = _hand_ramp_node(lambda t: (0.0, 0.0))
    split = (1 + knots - 0.5) * dt + lead              # between the two taus
    hand_fn = lambda t: (1.0 + _EVENT_B_HAND_RPS * t
                         + (jump_rev if t >= split else 0.0),
                         _EVENT_B_HAND_RPS)
    node._active_plan._hand_fn = hand_fn
    node._emit_once(t0 + dt)
    assert len(pub.frames) == 1
    node._emit_once(t0 + (1 + knots) * dt)
    assert len(pub.frames) == 1                        # NOT sent
    assert 'hand step' in node._last_rejection
    assert f'({knots} knot)' in node._last_rejection
    assert node._active_plan.kind == 'hold'


def _pause_knots(node):
    """``(cap, pause)``: the node's step cap (frame depth - 1) and a pause of
    2 cap + 1 Knots, past the cap at any depth (5 Knots at the shipped depth 3,
    13 at depth 7)."""
    cap = _tn._emit_step_cap(node._emitter.frame_knots)
    return cap, 2 * cap + 1


def test_a_long_pause_keeps_the_hand_backstop_at_its_cap():
    """2 cap + 1 Knots between shipped frames at 116 rev/s (2.9 rev a Knot) is
    5.8 cap + 2.9 rev, over the capped bound of 5.0 cap rev at any cap: a pause
    never disables the check.  At depth 3: 5 Knots, 14.5 rev over 10.0 rev."""
    node, pub, t0, dt, _ = _hand_ramp_node(
        lambda t: (1.0 + _EVENT_B_HAND_RPS * t, _EVENT_B_HAND_RPS))
    cap, pause = _pause_knots(node)
    node._emit_once(t0 + dt)
    node._emit_once(t0 + (1 + pause) * dt)
    assert len(pub.frames) == 1
    assert f'({cap} knot)' in node._last_rejection
    assert node._active_plan.kind == 'hold'


def _leg_prior_case(knots, offset_rev):
    """Ship one still-Leg frame, then move that frame's Leg 0 prior back by
    ``offset_rev`` (as if the prior frame were that far behind) and emit the
    same still plan ``knots`` Knots later. Returns ``(node, pub)``."""
    node, pub = _seeded_stream_node()
    dt = node._limits.knot_dt_s
    t1 = node._plan_t0 + dt
    node._emit_once(t1)
    assert len(pub.frames) == 1
    prior = node._last_motor_rev.copy()
    prior[0] -= offset_rev
    node._last_motor_rev = prior
    node._emit_once(t1 + knots * dt)
    return node, pub


def test_leg_backstop_scales_with_the_knots_since_the_last_shipped_frame():
    # 0.5 rev in 2 Knots is 10 rev/s, under the 12 rev/s Leg limit: ships
    # (the one-Knot 0.3 rev bound tripped on it before 2026-12-06).
    node, pub = _leg_prior_case(2, 0.5)
    assert 0.5 > node._limits.max_step_rev
    assert len(pub.frames) == 2
    assert 'emitter step' not in (node._last_rejection or '')


@pytest.mark.parametrize('knots, offset_rev', [(1, 0.35), (2, 0.65)])
def test_leg_discontinuity_above_the_scaled_bound_still_trips(knots, offset_rev):
    """Above 0.3 rev in one Knot and above 0.6 rev in two (both under every
    cap: the cap is at least 2 at any shipped depth)."""
    node, pub = _leg_prior_case(knots, offset_rev)
    assert len(pub.frames) == 1                        # NOT sent
    assert node._last_rejection.startswith('emitter step')
    assert f'({knots} knot)' in node._last_rejection
    assert node._active_plan.kind == 'hold'


def test_leg_discontinuity_after_a_long_pause_trips_at_the_capped_bound():
    """After a pause of 2 cap + 1 Knots, (cap + 1) x 0.3 rev trips the capped
    bound of cap x 0.3 rev though it is well under the 12 rev/s Leg limit
    over the pause.  At depth 3: 0.9 rev after 5 Knots (7.2 rev/s) over the
    capped 0.6 rev."""
    probe, _ = _seeded_stream_node()
    cap, pause = _pause_knots(probe)
    one_knot = probe._limits.max_step_rev
    offset = (cap + 1) * one_knot
    assert offset / pause < one_knot                   # a speed under the limit
    node, pub = _leg_prior_case(pause, offset)
    assert len(pub.frames) == 1                        # NOT sent
    assert node._last_rejection.startswith('emitter step')
    assert f'({cap} knot)' in node._last_rejection
    assert node._active_plan.kind == 'hold'


def test_the_last_shipped_stamp_is_written_only_with_the_priors_and_resets_clear_them():
    """Why `_last_ship_t_k` needs no reset of its own (audit 2026-12-06): it is
    read only while a prior exists, so the invariant is that the stamp is
    written together with the priors and every reset nulls the priors."""
    import inspect
    import re
    # The emit-thread state moved into `EmitterCore` (Phase E1a, 2026-12-11).
    from jugglebot.motion.trajectory.emitter_core import EmitterCore
    src = inspect.getsource(EmitterCore)
    writes = [m.start() for m in re.finditer(r'self\.last_ship_t_k = (?!None)', src)]
    assert len(writes) == 1                            # one writer: the ship site
    ship = src[writes[0] - 200:writes[0]]
    assert 'self.last_motor_rev = motor_rev' in ship
    assert 'self.last_hand_rev = ' in ship
    # Behaviour: a ship sets all three; a reset leaves a stale stamp but no
    # priors, so the first frame after it runs no step check and ships.
    node, pub = _seeded_stream_node()
    dt = node._limits.knot_dt_s
    t1 = node._plan_t0 + dt
    node._emit_once(t1)
    assert node._last_motor_rev is not None and node._last_ship_t_k == t1
    node._freeze_in_place()
    assert node._last_motor_rev is None and node._last_hand_rev is None
    stale = node._last_ship_t_k
    node._last_pose = node._last_pose + 0.0
    with node._plan_lock:
        node._plan_t0 = t1 + dt
    node._emit_once(t1 + 2 * dt)                       # frame ships, no check
    assert len(pub.frames) == 2
    assert node._last_ship_t_k == t1 + 2 * dt != stale


# ── `_commanded_hand_state` sources (2)/(3) report REST, not telemetry noise
# (R4 sitting-1 follow-up, unit C-exec, 2026-09-28) ─────────────────────────
#
# Sources 2 (`_last_hand_rev`, the last rev the emitter actually put on the
# wire with no active plan) and 3 (the measured axis-6 position) both describe
# a hand NOTHING is moving — the streamed lane is the only hand master, so
# with no hand-bearing plan installed the hand is at rest by definition, and
# pairing either with the telemetry's own `vel_estimate` seeds a fresh window
# with noise dressed up as a boundary condition. Fact 6 (2026-09-27 sitting,
# bag `2026-09-27_22-37-26`): a parked hand's `vel_estimate` read -0.0435
# rev/s and made a fresh REST dive below the parked start at t = 0.006 s ->
# `HAND_STROKE` — a REST the machine could plan cleanly from a truthful zero.

def test_commanded_hand_state_from_the_measured_axis_ignores_telemetry_noise():
    node = _node()
    node._on_robot_state(_robot_state())    # source (3): no plan, no _last_hand_rev
    assert node._last_hand_rev is None
    node._latest_hand_vel_rps = -0.0435     # telemetry noise on a hand at rest
    rev, vel = node._commanded_hand_state()
    assert rev == pytest.approx(0.0)        # this file's `_robot_state` hand rev
    assert vel == 0.0


def test_commanded_hand_state_from_the_last_emitted_rev_ignores_telemetry_noise():
    node = _node()
    node._on_robot_state(_robot_state())
    node._last_hand_rev = 1.2345            # source (2): last rev the emitter sent
    node._latest_hand_vel_rps = -0.0435
    rev, vel = node._commanded_hand_state()
    assert rev == pytest.approx(1.2345)
    assert vel == 0.0


def test_commanded_hand_state_from_the_active_plan_is_unaffected():
    """Source (1) is exact at every instant it describes, moving or not — the
    fix touches sources (2)/(3) only, never a hand-carrying plan's own
    ``hand_at``."""
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='STANDBY'))
    with node._plan_lock:
        node._active_plan = _HandHoldPlan(node._last_pose.copy(),
                                          lambda t: (2.0, 0.75))
        node._plan_t0 = time.perf_counter()
    rev, vel = node._commanded_hand_state(at_mono=node._plan_t0)
    assert rev == pytest.approx(2.0)
    assert vel == pytest.approx(0.75)


# ── Planner warm-up (one-shot at node start) ──────────────────
#
# `_warm_planner_once` exists so the FIRST `trajectory/plan_cycle` of a process
# is not the one that pays the one-off cost — the failure it guards is the
# 2026-09-06 bench event, where the session's first two solves measured
# 2158.89 / 2021.16 ms and the can-bridge's 250 ms setpoint watchdog latched
# SETPOINT_STALE twice. What these tests pin is the SHAPE of the warm-up (it runs,
# once, off a timer, installing nothing, never raising), not its cost.
#
# THE COST ITSELF DOES NOT SUPPORT THE HYPOTHESIS, and that is recorded here so
# a future reader does not re-derive it: measured 2026-09-06 on this Jetson
# (`/tmp/probe_warmup.py`, fresh child process per measurement, 3+3 runs,
# sitting limits 250/3000/150000, the same 1.4 s SETTLE), the first solve in a
# COLD process took 182.9-184.7 ms against a 178.6-178.8 ms second solve — a
# ~5 ms penalty, ~3 %. So the cold path costs ~5 ms and cannot be the 2 s; the
# probe's own contention sweep (~2.2 s at 2-way CPU oversubscription) still can.
# The warm-up stays because it is ~185 ms spent at start-up where nothing is
# armed, i.e. insurance at a price worth paying, not because it explains the
# event.


class _RecLogger:
    """A logger that records (level, message) so a test can assert level/count."""

    def __init__(self):
        self.records = []

    def info(self, msg, **kw): self.records.append(('info', msg))
    def warning(self, msg, **kw): self.records.append(('warning', msg))
    def warn(self, msg, **kw): self.records.append(('warning', msg))
    def error(self, msg, **kw): self.records.append(('error', msg))
    def debug(self, msg, **kw): self.records.append(('debug', msg))
    def fatal(self, msg, **kw): self.records.append(('fatal', msg))


class _RecTimer:
    def __init__(self):
        self.cancels = 0

    def cancel(self):
        self.cancels += 1


def _capture_timers(monkeypatch):
    """Record every ``create_timer(period, cb)`` the node makes at construction."""
    made = []

    def _create_timer(self, period, cb, *a, **kw):
        made.append((float(period), cb, _RecTimer()))
        return made[-1][2]

    monkeypatch.setattr(TrajectoryNode, 'create_timer', _create_timer,
                        raising=False)
    return made


def _warmup_entry(made):
    from jugglebot import trajectory_node as tn
    hits = [(p, cb, t) for (p, cb, t) in made
            if getattr(cb, '__func__', None) is tn.TrajectoryNode._warm_planner_once]
    assert len(hits) == 1, 'exactly one warm-up timer, got %d' % (len(hits),)
    return hits[0]


def test_warmup_is_a_one_shot_timer_created_at_node_start(monkeypatch):
    """The hook is a TIMER, not an __init__ call: only a SPINNING node pays."""
    from jugglebot import trajectory_node as tn
    made = _capture_timers(monkeypatch)
    node = _node()
    period, _cb, timer = _warmup_entry(made)
    assert period == pytest.approx(tn._PLANNER_WARMUP_DELAY_S)
    assert node._warmup_timer is timer
    assert timer.cancels == 0            # construction alone must not solve


def test_warmup_runs_exactly_once_and_cancels_its_own_timer(monkeypatch):
    """One solve per process. The timer is cancelled BEFORE the solve, so an
    exception cannot leave a multi-second solve re-firing every tick."""
    from jugglebot import trajectory_node as tn
    made = _capture_timers(monkeypatch)
    node = _node()
    _period, _cb, timer = _warmup_entry(made)
    calls = []
    monkeypatch.setattr(tn.uc, 'plan_cycle',
                        lambda *a, **kw: calls.append(a) or (None, None))
    node._warm_planner_once()
    assert len(calls) == 1 and timer.cancels == 1
    assert node._warmup_timer is None
    # A second tick (a timer that fired before the cancel took) must not
    # re-cancel a timer it no longer owns, and must not raise.
    node._warm_planner_once()
    assert timer.cancels == 1

    # The synthetic window is a 1.4 s SETTLE from a REST state — a kind with no
    # throw, no catch and no ball in the air, so nothing false is asserted about
    # a machine that is standing still.
    kind, goals, state, limits, geom = calls[0]
    assert kind == tn.uc.SETTLE
    assert goals.period_s == pytest.approx(tn._PLANNER_WARMUP_PERIOD_S)
    assert goals.banking_enabled is True
    assert goals.settle_site_mm[2] == pytest.approx(tn.uc.SETTLE_CUP_Z_MM)
    assert state.post_release is False
    assert np.allclose(state.pose_vel, 0.0) and np.allclose(state.pose_accel, 0.0)
    # The node's OWN limits and geometry — so the warm pass walks the gate
    # branches the live solve will, not a default set.
    assert limits is node._limits and geom is node._geom


def test_warmup_solves_the_real_planner_and_installs_nothing():
    """The REAL solve, on the shipped config: it must succeed (an INFO line, not
    the WARN), and it must leave the node's command state untouched."""
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='TRAJECTORY'))
    before_plan, before_t0 = node._active_plan, node._plan_t0
    node._logger = _RecLogger()

    elapsed = node._warm_planner_once()

    assert elapsed > 0.0
    levels = [lvl for lvl, _m in node._logger.records]
    assert 'warning' not in levels, node._logger.records
    assert any(lvl == 'info' and 'warm-up' in msg
               for lvl, msg in node._logger.records), node._logger.records
    # Nothing installed: the seeded hold is the SAME object at the SAME origin,
    # no cycle record, no replan budget spent, no rejection recorded.
    assert node._active_plan is before_plan and node._plan_t0 == before_t0
    assert node._cycle is None and node._cycle_replans == 0
    assert node._last_rejection == ''


def test_warmup_failure_is_warned_not_raised(monkeypatch):
    """A warm-up that cannot run must never stop the node — it costs the first
    cycle its margin, which is exactly the pre-warm-up behaviour."""
    from jugglebot import trajectory_node as tn

    def _boom(*a, **kw):
        raise RuntimeError('solver exploded')

    monkeypatch.setattr(tn.uc, 'plan_cycle', _boom)
    node = _node()
    node._logger = _RecLogger()

    elapsed = node._warm_planner_once()          # must NOT raise

    assert elapsed >= 0.0
    warns = [m for lvl, m in node._logger.records if lvl == 'warning']
    assert len(warns) == 1 and 'solver exploded' in warns[0]
    assert node._active_plan is None             # still nothing installed


# ── Unit C2 (2026-10-13): lane-latch / auto-recovery refusals ─────────────────
# The firmware group holds a LATCHED streamed lane (sched_hold_latched=1) or the
# bridge is running /recover_lane (lane_recovery=in_progress): every advancing
# command is refused, the installed descent is never frozen, a hold is refused
# ONLY while in progress, and reseed_from_measured is always open.

def _lane_status(latched='0', recovery='idle', stage=''):
    msg = _link_status('NONE')
    msg.values += [KeyValue(key='sched_hold_latched', value=latched),
                   KeyValue(key='lane_recovery', value=recovery),
                   KeyValue(key='lane_recovery_stage', value=stage)]
    return msg


def _lane_node(**status):
    node = _node()
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='TRAJECTORY'))
    node._on_link_status(_lane_status(**status))
    return node


def _lane_calls(node):
    from jugglebot_interfaces.srv import InstallSegment
    return {
        'go_home': lambda: node._svc_go_home(Trigger.Request(),
                                             Trigger.Response()),
        'go_to_pose': lambda: node._svc_go_to_pose(
            _go_to_pose_req(z=190.0, duration_s=2.0), GoToPose.Response()),
        'timed_target': lambda: node._svc_timed_target(
            _timed_req(node, z=185.0), TimedTarget.Response()),
        'install_segment': lambda: node._svc_install_segment(
            InstallSegment.Request(), InstallSegment.Response()),
    }


def _refused_text(resp):
    assert not (getattr(resp, 'accepted', False) or getattr(resp, 'success', False))
    return resp.message


@pytest.mark.parametrize('name', ['go_home', 'go_to_pose', 'timed_target',
                                  'install_segment'])
def test_lane_latched_refuses_every_advancing_service(name):
    node = _lane_node(latched='1')
    msg = _refused_text(_lane_calls(node)[name]())
    assert 'latched streamed lane' in msg and 'auto-recovery pending' in msg
    assert 'lane_recovery=failed' in msg


@pytest.mark.parametrize('name', ['go_home', 'go_to_pose', 'timed_target',
                                  'install_segment'])
def test_lane_recovery_in_progress_refuses_with_the_stage(name):
    node = _lane_node(latched='1', recovery='in_progress', stage='converge')
    msg = _refused_text(_lane_calls(node)[name]())
    assert 'lane recovery in progress (stage converge)' in msg


def test_a_clear_lane_does_not_refuse_go_home():
    node = _lane_node(latched='0')
    assert node._lane_frozen is False
    assert 'lane' not in node._svc_go_home(Trigger.Request(),
                                           Trigger.Response()).message


def test_hold_is_refused_only_while_recovery_is_in_progress():
    latched = _lane_node(latched='1')
    resp = latched._svc_hold(Trigger.Request(), Trigger.Response())
    assert 'lane recovery' not in resp.message          # T1's hold stays open
    busy = _lane_node(latched='1', recovery='in_progress', stage='rest')
    resp = busy._svc_hold(Trigger.Request(), Trigger.Response())
    assert resp.success is False
    assert 'lane recovery in progress (stage rest)' in resp.message


def test_reseed_from_measured_is_allowed_during_a_lane_recovery():
    node = _lane_node(latched='1', recovery='in_progress', stage='converge')
    resp = node._svc_reseed_from_measured(Trigger.Request(), Trigger.Response())
    assert 'lane recovery' not in resp.message


def test_lane_frozen_drops_the_follower_target():
    node = _follower_node()
    node._on_link_status(_lane_status(latched='1'))
    node._on_platform_pose(_platform_pose(x=10.0, publisher='SPACEMOUSE'))
    assert node._follower_target is None                # intake dropped


def test_lane_state_follows_the_keys():
    node = _lane_node(latched='1', recovery='failed')
    assert node._lane_frozen is True                    # latched, not recovering
    node._on_link_status(_lane_status(latched='0', recovery='done'))
    assert node._lane_frozen is False


# ── BUG-130 / C-LEVEL-1.A: trajectory/levelled_activate_targets (E9) ──────────
#
# The six Leg targets of the Levelled Active pose: the IK of
# _corrected_neutral_pose() in the emitter's motor_rev convention. Refused (never
# clipped, never the constant) when nothing is loaded or a Leg leaves the
# can-bridge ACTIVATE_TO band.

import math as _math
import re as _re
from pathlib import Path as _Path

from jugglebot import trajectory_node as _tn
from jugglebot.motion.ik_solver import pose_to_leg_lengths, rotvec_to_rot_matrix
from jugglebot.motion.trajectory import KnotEmitter
from jugglebot_interfaces.srv import LevelledActivateTargets

# The BUG-130 effective offset (raw /gravity_offset + level_trim, rad), the one the
# 2026-11-25 IK probe used: (-0.044, +0.574) deg.
_BUG130_OFFSET = (_math.radians(-0.044), _math.radians(0.574))


def _levelled_targets(node):
    return node._svc_levelled_activate_targets(
        LevelledActivateTargets.Request(), LevelledActivateTargets.Response())


def _independent_ik_revs(offset):
    """The corrected neutral's Leg revs, built here from the levelling module and
    the IK directly (not through the node)."""
    neutral = np.array([0.0, 0.0, hw.JB_OP_DEFAULT_ACTIVE_Z_MM, 0.0, 0.0, 0.0])
    corr = levelling.correction_for_pose(offset, None, neutral)
    pose = levelling.correct_pose(neutral, corr)
    ext = pose_to_leg_lengths(np.asarray(pose[:3]),
                              rotvec_to_rot_matrix(np.asarray(pose[3:6])),
                              _tn.StewartGeometry())
    return ext * np.asarray(hw.GEOM_MM_TO_REV), pose


def test_levelled_activate_band_matches_the_firmware():
    from teensy_link import rpc_args
    cfg = (_Path(__file__).resolve().parents[2]
           / 'ros_ws/src/jugglebot/Teensy_code_canbridge/canbridge_config.h').read_text()
    m = _re.search(r'ACTIVATE_TO_BAND_REV\s*=\s*([0-9.]+)f', cfg)
    assert m
    assert _tn.ACTIVATE_TO_BAND_REV == rpc_args.ACTIVATE_TO_BAND_REV == float(m.group(1))


def test_levelled_activate_targets_refused_when_no_correction_is_loaded():
    node = _node()
    resp = _levelled_targets(node)
    assert resp.success is False
    assert 'no levelling correction' in resp.message
    assert list(resp.leg_targets_rev) == []


def test_levelled_activate_targets_are_the_ik_of_the_corrected_neutral():
    node = _node()
    node._on_gravity_offset(Float64MultiArray(data=list(_BUG130_OFFSET)))
    resp = _levelled_targets(node)
    assert resp.success is True, resp.message
    got = np.asarray(resp.leg_targets_rev)
    want, pose = _independent_ik_revs(node._gravity_offset)
    assert np.allclose(got, want, atol=1e-9)
    # ...the emitter's own chain: a hold at that pose emits exactly these revs.
    frame = KnotEmitter(node._geom).frame(HoldPlan(pose), 0.0, 0)
    assert np.allclose(got, frame['motor_rev'], atol=1e-9)
    # The 2026-11-25 probe's per-Leg deltas, worst Leg 4... about 0.0265 rev.
    delta = got - np.asarray(hw.JB_OP_ACTIVATE_POSITION_REVS)
    assert np.allclose(delta, [-0.0248, -0.0042, -0.0001, +0.0265, +0.0247, -0.0225],
                       atol=6e-4)
    assert 'Leg 3' in resp.message


def test_levelled_activate_targets_at_a_zero_offset_are_the_constants():
    """A genuinely level machine is levelled (identity correction), and its
    Levelled Active pose is exactly the constant one."""
    node = _node()
    node._on_gravity_offset(Float64MultiArray(data=[0.0, 0.0]))
    resp = _levelled_targets(node)
    assert resp.success is True
    assert np.allclose(resp.leg_targets_rev, hw.JB_OP_ACTIVATE_POSITION_REVS, atol=1e-6)


def test_levelled_activate_targets_refuse_out_of_band_naming_leg_and_size():
    """The band can bind (a large raw offset plus the trim ceiling): a clear
    refusal naming the Leg and the size, never a clipped or constant fallback."""
    node = _node()
    node._on_gravity_offset(Float64MultiArray(
        data=[_math.radians(1.8), _math.radians(1.8)]))
    want, _ = _independent_ik_revs(node._gravity_offset)
    delta = want - np.asarray(hw.JB_OP_ACTIVATE_POSITION_REVS)
    over = [i for i in range(6) if abs(delta[i]) > _tn.ACTIVATE_TO_BAND_REV]
    assert over, 'fixture must exceed the band on some Leg'
    resp = _levelled_targets(node)
    assert resp.success is False
    assert list(resp.leg_targets_rev) == []
    for i in over:
        assert f'Leg {i} {delta[i]:+.4f} rev' in resp.message
    for i in set(range(6)) - set(over):
        assert f'Leg {i} ' not in resp.message
    assert 'level' in resp.message


def test_band_refusal_helper_names_non_finite_and_wrong_count():
    consts = list(hw.JB_OP_ACTIVATE_POSITION_REVS)
    assert _tn.levelled_activate_band_refusal(consts) is None
    edge = list(consts)
    edge[2] += _tn.ACTIVATE_TO_BAND_REV - 1e-9      # inside, at the edge
    assert _tn.levelled_activate_band_refusal(edge) is None
    bad = list(consts)
    bad[5] = float('nan')
    assert 'Leg 5' in _tn.levelled_activate_band_refusal(bad)
    assert 'expected 6' in _tn.levelled_activate_band_refusal(consts[:5])


@pytest.mark.parametrize('levelled', [True, False])
def test_after_a_levelled_rise_the_hold_is_level_and_go_home_is_a_no_op(levelled):
    """The previous unit's walk, pinned: seed after the rise = the measured
    levelled pose, the STANDBY hold emits it, and the first go_home moves each
    Leg by about 0. The False case is the pre-BUG-130 constant rise: the same
    go_home then moves a Leg by about 0.027 rev, which is what this fixes."""
    pub = _CapturePub()
    node = _node(command_pub_factory=lambda: pub)
    node._pub = pub
    node._on_gravity_offset(Float64MultiArray(data=list(_BUG130_OFFSET)))
    targets = np.asarray(_levelled_targets(node).leg_targets_rev)
    rise_end = targets if levelled else np.asarray(_ACTIVATE_REV)
    node._on_robot_state(_robot_state(pos_rev=list(rise_end)))
    node._on_control_mode(String(data='STANDBY'))
    assert node._seeded is True
    node._emit_once(time.perf_counter())
    emitted = np.asarray(pub.frames[-1]['motor_rev'])
    assert np.allclose(emitted, rise_end, atol=1e-6)     # u0 == measured (bumpless arm)
    assert node._svc_go_home(Trigger.Request(), Trigger.Response()).success is True
    plan = node._active_plan
    moved = max(float(np.max(np.abs(node._pose_to_motor_rev(plan.state_at(t)[0])
                                    - rise_end)))
                for t in np.linspace(0.0, plan.total_duration, 41))
    if levelled:
        assert moved < 1e-5, moved
    else:
        assert 0.02 < moved < 0.03, moved


def test_a_segment_refusal_log_line_names_the_live_release_shape(monkeypatch):
    """FEAT-77: the refusal's DEBUG line carries ``release_acc_step=<bool>``
    (log line only: skill_node parses the returned message)."""
    node = _node()
    lines = []
    monkeypatch.setattr(
        node, 'get_logger',
        lambda: types.SimpleNamespace(debug=lines.append))
    for shape in (True, False):
        node._segment_cfg = node._segment_cfg._replace(release_acc_step=shape) \
            if hasattr(node._segment_cfg, '_replace') else \
            __import__('dataclasses').replace(
                node._segment_cfg, release_acc_step=shape)
        resp = types.SimpleNamespace()
        node._reject_segment(resp, 'LIMIT_ACC', 'boom', time.perf_counter())
        assert resp.message == 'boom'          # returned text unchanged
        assert lines[-1].endswith('release_acc_step=%s' % shape)
