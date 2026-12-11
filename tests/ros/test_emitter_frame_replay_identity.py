"""Frame-replay identity of the emit path (emitter-process.md Phase E1, characterisation).

Pins TODAY's Setpoint frame stream, byte for byte, before the emit logic is extracted into a
pure ``EmitterCore`` (Phase E1): the extraction must not change one byte of what the wire
carries for the same installs and the same tick timing.

How it drives the code. The REAL ``TrajectoryNode._emitter_loop`` runs on an injected
``perf_counter`` (no wall-clock sleep): the stop event's ``wait`` advances the fake clock to
the loop's next grid instant and, on the way, runs every scripted action due in that window at
its own instant, i.e. the installs happen on "another thread" while the emitter sleeps, exactly
where the service threads land them on the robot. The PUB is a capture sink built by the node's
own ``command_pub_factory``: it packs each frame with the wire's own serialiser
(``motion.ipc._pack``, msgpack + ndarray handler, what ``SetpointCommandPub.send`` puts on
:5557) and may stall the tick by a scripted time after a given frame, which makes the loop
overrun. Only the loop, the PUB factory and the node's public service/callback surface are
touched, so the test survives the move of the emit body into ``EmitterCore``.

Plans are built by the node's own builders: ``_svc_install_segment`` (real in-process segment
solver), ``_svc_hold`` / ``_install_graceful_stop`` (the wire-horizon stop path),
``_on_control_mode`` (the stream edge and the reseed). The step-backstop scenario installs a
displaced hold by direct ``_active_plan`` assignment, the one path that bypasses the gate (the
freeze exists for exactly that).

Golden: ``tests/ros/emitter_frame_replay_golden.json`` holds, per scenario, one row per
published frame: ``seq``, ``knot_epoch_us`` (the stamp) and the SHA-256 of the exact packed
bytes. It is keyed to the configured emit lead, frame depth and committed depth, and to this
box's numeric stack (aarch64, the pinned venv, one BLAS thread, which ``_run`` pins): a deliberate change of the frame stream, or a
dependency bump that moves the solver's floats, needs a regeneration, never an edit:

    JUGGLEBOT_REGEN_EMIT_GOLDEN=1 pytest tests/ros/test_emitter_frame_replay_identity.py

then review the diff of the JSON (which scenarios moved, from which frame) in the commit.

Scenarios: a platform-moving REST to its rest terminal; a THROW with a CATCH spliced into it
mid-play; a fresh THROW installed while a REST still streams (StreamHandoff); a hold at the
wire horizon (StreamHandoff from the stop path); a graceful stop mid-REST; a Leg step-backstop
freeze (BUG-184 path, scaled bound) and its recovery; an overrun under the skip rule and under
the catch-up rule (``emit_catch_up``); the stream off/on edge with its reseed.
"""
from __future__ import annotations

import threadpoolctl
import hashlib
import json
import os

import numpy as np
import pytest

from std_msgs.msg import String

import jugglebot.hardware_config as hw
from jugglebot import trajectory_node as tn
from jugglebot.motion import ipc
from jugglebot.motion.skills import schedule as sk_sched
from jugglebot.motion.skills import solver_worker as sw
from jugglebot.motion.trajectory import HoldPlan
from jugglebot_interfaces.srv import InstallSegment
from std_srvs.srv import Trigger
from tests.ros.test_install_segment import (
    _SESSION_ACC, _SESSION_JERK, _SESSION_VEL, _catch_req, _rest_req,
    _robot_state, _throw_req)

DT = float(hw.JB_TRAJ_KNOT_DT_S)
K0 = 40_000                                   # first grid index: the clock starts ON it
T_START = K0 * DT
GOLDEN = os.path.join(os.path.dirname(__file__), 'emitter_frame_replay_golden.json')
REGEN = os.environ.get('JUGGLEBOT_REGEN_EMIT_GOLDEN') == '1'


def _config():
    return {'dt': DT, 'emit_lead_knots': int(sk_sched.EMIT_LEAD_KNOTS),
            'frame_knots': int(hw.JB_TRAJ_FRAME_KNOTS),
            'committed_knots': int(hw.JB_TRAJ_COMMITTED_KNOTS)}


class _Clock:
    def __init__(self, t):
        self.t = t

    def __call__(self):
        return self.t


class _Stop:
    """``threading.Event`` stand-in: ``wait`` advances the clock and runs due actions."""

    def __init__(self, clock, actions, t_end):
        self.clock, self._set = clock, False
        self.actions = sorted(actions, key=lambda a: a[0])
        self.t_end = t_end

    def is_set(self):
        return self._set or self.clock.t >= self.t_end

    def set(self):
        self._set = True

    def clear(self):
        self._set = False

    def wait(self, dt):
        assert dt > 0
        target = self.clock.t + dt
        while self.actions and self.actions[0][0] <= target:
            at, fn = self.actions.pop(0)
            self.clock.t = max(self.clock.t, at)
            fn()
        self.clock.t = max(self.clock.t, target)
        return self.is_set()


class _CapturePub:
    """The :5557 PUB stand-in: the exact wire bytes, then an optional scripted stall."""

    def __init__(self, clock, stalls):
        self.clock, self.stalls, self.rows = clock, dict(stalls), []

    def send(self, frame):
        topic, body = ipc._pack(ipc.TOPIC_SETPOINT_CMD, frame)
        self.rows.append({'seq': int(frame['seq']),
                          'knot_epoch_us': int(frame['knot_epoch_us']),
                          'sha256': hashlib.sha256(topic + b'|' + body).hexdigest()})
        self.clock.t += self.stalls.get(len(self.rows) - 1, 0.0)

    def close(self):
        pass


def _seeded_node(clock, pub, catch_up=False):
    """A TRAJECTORY-mode node at sitting limits, seeded at the Active pose, ROS offset 0."""
    from jugglebot_interfaces.srv import SetTrajectoryLimits
    node = tn.TrajectoryNode(start_emitter=False, command_pub_factory=lambda: pub,
                             segment_solver=sw.InProcessSegmentSolver())
    node._ros_to_perf_offset = 0.0
    node._tick_ins = None                       # instruments read /proc: not part of the frame
    node._emit_catch_up = bool(catch_up)
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data='TRAJECTORY'))
    req = SetTrajectoryLimits.Request()
    req.leg_vel_limit_mmps = _SESSION_VEL
    req.leg_acc_limit_mmps2 = _SESSION_ACC
    req.leg_jerk_limit_mmps3 = _SESSION_JERK
    node._svc_set_limits(req, SetTrajectoryLimits.Response())
    assert node._seeded
    return node


def _segment(node, clock, req, expect=True):
    node._on_robot_state(_robot_state())        # robot_state arrives at 100 Hz on the graph
    resp = node._svc_install_segment(req, InstallSegment.Response())
    if expect is not None:
        assert bool(resp.accepted) is expect, resp.message
    return resp


def _run(build, t_end_s, *, stalls=(), catch_up=False):
    """Run the real loop from T_START to ``T_START + t_end_s``; return the published rows."""
    clock = _Clock(T_START)
    pub = _CapturePub(clock, stalls)
    real = tn.time.perf_counter
    tn.time.perf_counter = clock
    try:
        # One BLAS thread: the solver's floats, and so the frame bytes, differ between one
        # OpenBLAS thread and several. run_tests.sh exports OPENBLAS_NUM_THREADS=1, a bare
        # pytest does not; pinning here makes the golden the same under both.
        with threadpoolctl.threadpool_limits(limits=1):
            node = _seeded_node(clock, pub, catch_up=catch_up)
            actions = [(T_START + at, (lambda fn=fn: fn(node, clock))) for at, fn in build()]
            node._emit_stop = _Stop(clock, actions, T_START + t_end_s)
            node._emitter_loop()
        assert not node._emit_stop.actions, 'a scripted action never ran'
    finally:
        tn.time.perf_counter = real
    return node, pub.rows


# ── scenarios: [(seconds after T_START, fn(node, clock))] ────────────────────

def _moving_rest(t_s, x_mm=40.0, z_mm=750.0, t_event=0.6):
    def fn(node, clock):
        req = _rest_req(clock.t + t_event)
        req.rest_site_mm = [x_mm, 0.0, z_mm]
        _segment(node, clock, req)
    return (t_s, fn)


def _sc_rest():
    return [_moving_rest(0.0105)]


def _sc_throw_catch_splice():
    def throw(node, clock):
        _segment(node, clock, _throw_req(clock.t + 0.6))

    def catch(node, clock):
        resp = _segment(node, clock, _catch_req(clock.t + 0.75))
        assert resp.splice_k > 0, 'expected a Splice, got a fresh origin'
    return [(0.0105, throw), (0.4135, catch)]


def _sc_handoff_fresh_throw():
    def throw(node, clock):
        req = _throw_req(clock.t + 0.6)
        req.site_mm = [30.0, 0.0, 860.0]
        req.target_mm = [30.0, 0.0, 860.0]
        _segment(node, clock, req)
        assert node._handoff is not None, 'the fresh THROW did not arm a StreamHandoff'
    return [_moving_rest(0.0105, t_event=0.7), (0.5135, throw)]


def _sc_hold_at_wire_horizon():
    def hold(node, clock):
        resp = node._svc_hold(Trigger.Request(), Trigger.Response())
        assert resp.success, resp.message
        assert node._handoff is not None, 'the hold was not installed at the wire horizon'
    return [_moving_rest(0.0105, t_event=0.9), (0.4385, hold)]


def _sc_graceful_stop():
    def stop(node, clock):
        node._install_graceful_stop('frame-replay test')
    return [_moving_rest(0.0105, t_event=0.9), (0.4635, stop)]


def _sc_step_backstop():
    def displace(node, clock):
        pose = np.asarray(node._last_pose, dtype=float).copy()
        pose[2] += 30.0                         # mm: past the one-Knot Leg step bound
        with node._plan_lock:
            node._active_plan = HoldPlan(pose)
            node._plan_t0 = clock.t
    return [(0.2135, displace)]


def _sc_hand_step_backstop():
    from tests.ros.test_trajectory_node import _HandHoldPlan

    def hand_track(node, clock):
        pose = np.asarray(node._last_pose, dtype=float).copy()
        jump = 1.5 * node._limits.hand_vel_limit_rps * node._limits.knot_dt_s
        with node._plan_lock:                   # a Hand track that jumps 1.5 bounds at 0.2 s
            node._active_plan = _HandHoldPlan(
                pose, lambda t: (1.0 if t < 0.2 else 1.0 + jump, 0.0))
            node._plan_t0 = clock.t
    return [(0.1135, hand_track)]


def _sc_stream_edge():
    def off(node, clock):
        node._on_control_mode(String(data='IDLE'))

    def on(node, clock):
        node._on_robot_state(_robot_state())
        node._on_control_mode(String(data='TRAJECTORY'))
    return [_moving_rest(0.0105, t_event=0.9), (0.3135, off), (0.5385, on)]


#: name -> (actions builder, run length s, {frame index: stall s}, emit_catch_up)
SCENARIOS = {
    'rest_to_terminal': (_sc_rest, 1.6, {}, False),
    'throw_then_strict_splice': (_sc_throw_catch_splice, 1.8, {}, False),
    'handoff_fresh_throw_on_rest': (_sc_handoff_fresh_throw, 1.8, {}, False),
    'hold_at_wire_horizon': (_sc_hold_at_wire_horizon, 1.2, {}, False),
    'graceful_stop_mid_rest': (_sc_graceful_stop, 1.4, {}, False),
    'step_backstop_freeze': (_sc_step_backstop, 0.5, {}, False),
    'hand_step_backstop_freeze': (_sc_hand_step_backstop, 0.6, {}, False),
    'overrun_skip_rule': (_sc_rest, 1.0, {12: 0.045, 20: 0.060, 26: 0.120}, False),
    'overrun_catch_up_rule': (_sc_rest, 1.0, {12: 0.045, 20: 0.060, 26: 0.120}, True),
    'stream_off_on_edge': (_sc_stream_edge, 1.0, {}, False),
}


def _load_golden():
    if not os.path.exists(GOLDEN):
        return None
    with open(GOLDEN) as f:
        return json.load(f)


@pytest.fixture(scope='module')
def golden():
    g = _load_golden()
    if REGEN:
        g = {'config': _config(), 'scenarios': {}}
        yield g
        with open(GOLDEN, 'w') as f:            # one frame per line: reviewable diffs
            f.write('{"config": %s,\n "scenarios": {\n' % json.dumps(g['config'], sort_keys=True))
            names = sorted(g['scenarios'])
            for j, name in enumerate(names):
                rows = ',\n'.join('  ' + json.dumps(r, sort_keys=True)
                                   for r in g['scenarios'][name])
                f.write('%s: [\n%s\n ]%s\n' % (json.dumps(name), rows,
                                                ',' if j < len(names) - 1 else ''))
            f.write('}}\n')
        return
    assert g is not None, ('no golden recording: run with JUGGLEBOT_REGEN_EMIT_GOLDEN=1 '
                           '(see the module docstring)')
    assert g['config'] == _config(), (
        'the golden was recorded at %r, this run is %r: regenerate deliberately'
        % (g['config'], _config()))
    yield g


@pytest.mark.parametrize('name', sorted(SCENARIOS))
def test_the_frame_stream_is_byte_identical_to_the_golden(name, golden):
    build, t_end, stalls, catch_up = SCENARIOS[name]
    _node, rows = _run(build, t_end, stalls=stalls, catch_up=catch_up)
    assert rows, 'no frame was published'
    if REGEN:
        golden['scenarios'][name] = rows
        return
    want = golden['scenarios'][name]
    for i, (got, exp) in enumerate(zip(rows, want)):
        assert got == exp, ('%s: frame %d differs (first difference)\n got %r\nwant %r'
                            % (name, i, got, exp))
    assert len(rows) == len(want), ('%s: %d frames published, golden has %d'
                                    % (name, len(rows), len(want)))


def test_the_scenarios_exercise_the_paths_they_name():
    """Guards the golden against a scenario that silently stopped exercising its path (a
    refused install would still produce a valid, boring stream)."""
    stalls = SCENARIOS['overrun_skip_rule'][2]
    node, rows = _run(_sc_step_backstop, 0.5)
    assert 'froze to hold' in (node._last_rejection or '')
    ks = [round(r['knot_epoch_us'] / (DT * 1e6)) for r in rows]
    assert any(b - a == 2 for a, b in zip(ks, ks[1:])), 'the backstop tick shipped a frame'
    node, rows = _run(_sc_hand_step_backstop, 0.6)
    assert 'emitter hand step' in (node._last_rejection or '')
    _n, skip = _run(_sc_rest, 1.0, stalls=stalls, catch_up=False)
    node_cu, cu = _run(_sc_rest, 1.0, stalls=stalls, catch_up=True)
    assert node_cu._emit_catch_ups == 3
    ks_skip = [round(r['knot_epoch_us'] / (DT * 1e6)) for r in skip]
    ks_cu = [round(r['knot_epoch_us'] / (DT * 1e6)) for r in cu]
    assert ks_skip != ks_cu
    assert all(b > a for a, b in zip(ks_cu, ks_cu[1:]))
    _n, edge = _run(_sc_stream_edge, 1.0)
    ks = [round(r['knot_epoch_us'] / (DT * 1e6)) for r in edge]
    assert max(b - a for a, b in zip(ks, ks[1:])) >= 8, 'the stream never went off'
