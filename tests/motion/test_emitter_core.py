"""The pure emit core (`motion/trajectory/emitter_core.py`, `stream_view.py`; Phase E1a of
plans/active/emitter-process.md, 2026-12-11).

No ROS mock at all: `EmitterCore` is driven with an injected clock, a fake view port and a
recording publish sink. The frame-stream identity of the node that wraps it is pinned by
tests/ros/test_emitter_frame_replay_identity.py; this file pins the pure modules' own
contracts: the import graph (no rclpy / zmq), the install swap's handoff rule, and
I-EMIT-4 (stamps strictly increase on the grid, no not-yet-due frame) under injected
overruns with the catch-up rule off and on."""

from __future__ import annotations

import os
import random
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from jugglebot.motion.trajectory import emitter_core as ec
from jugglebot.motion.trajectory import stream_view as sv
from jugglebot.motion.trajectory.stream_handoff import StreamHandoff

REPO = Path(__file__).resolve().parents[2]
PKG = REPO / 'ros_ws' / 'src' / 'jugglebot'
DT = 0.025


def test_pure_modules_import_without_rclpy_and_name_no_ros_zmq_or_logging():
    """No rclpy (and not the node) in `sys.modules` after importing both modules, and neither
    module's own imports name rclpy, zmq or logging. (zmq itself is in `sys.modules` through
    the `motion.trajectory` PACKAGE `__init__`, which imports `emitter` -> `motion.ipc`; that is
    older than these modules and not theirs to change.)"""
    import ast
    code = ("import sys; import jugglebot.motion.trajectory.emitter_core, "
            "jugglebot.motion.trajectory.stream_view; "
            "bad=[k for k in sys.modules if k.split('.')[0] in "
            "('rclpy','rosidl_runtime_py') or k == 'jugglebot.trajectory_node']; "
            "print('BAD', bad) if bad else print('CLEAN')")
    env = dict(os.environ, PYTHONPATH=str(PKG))
    out = subprocess.run([sys.executable, '-c', code], env=env, capture_output=True,
                         text=True, timeout=120, cwd='/')
    assert out.stdout.strip() == 'CLEAN', out.stdout + out.stderr
    for mod in (ec, sv):
        tree = ast.parse(Path(mod.__file__).read_text())
        roots = set()
        for n in ast.walk(tree):
            if isinstance(n, ast.Import):
                roots.update(a.name.split('.')[0] for a in n.names)
            elif isinstance(n, ast.ImportFrom) and n.level == 0:
                roots.add((n.module or '').split('.')[0])
        assert not roots & {'rclpy', 'zmq', 'logging', 'rosidl_runtime_py'}, (mod, roots)


# ── stream_view ─────────────────────────────────────────────────────────────

def test_wire_plan_follows_the_handoff_only_while_bound_to_the_head():
    src, head, other = object(), object(), object()
    h = StreamHandoff(src, 1.0, head, 2.0)
    assert sv.wire_plan(sv.StreamView(head, 2.0, h)) == (h, 2.0)
    assert sv.wire_plan(sv.StreamView(other, 2.0, h)) == (other, 2.0)   # identity bind
    assert sv.wire_plan(sv.StreamView(head, 2.0, None)) == (head, 2.0)


def test_apply_arms_a_handoff_iff_the_origin_is_still_ahead():
    run = SimpleNamespace(hand_at=None)
    new = SimpleNamespace(hand_at=None)
    view = sv.StreamView(run, 10.0, None)
    ahead, ok = sv.apply(view, sv.Install(new, 12.0, True), 11.0)
    assert ok and ahead.active_plan is new and ahead.plan_t0 == 12.0
    assert isinstance(ahead.handoff, StreamHandoff) and ahead.handoff.source is run
    for inst, t_now in ((sv.Install(new, 12.0, True), 12.0),     # origin == now
                        (sv.Install(new, 12.0, True), 13.0),     # origin passed
                        (sv.Install(new, 12.0, False), 11.0)):   # not asked for
        got, _ = sv.apply(view, inst, t_now)
        assert got.handoff is None and got.active_plan is new
    # no running plan or origin: nothing to hand off from
    assert sv.apply(sv.StreamView(None, None, None),
                    sv.Install(new, 12.0, True), 11.0)[0].handoff is None


# ── EmitterCore, injected everything ────────────────────────────────────────

class _Emitter:
    frame_knots = 3

    def __init__(self):
        self.motor = np.zeros(6)

    def frame(self, plan, tau, seq, knot_epoch_us=None):
        return {'seq': seq, 'knot_epoch_us': knot_epoch_us, 'motor_rev': self.motor,
                'pose_6dof': np.zeros(6), 'torque_Nm': np.zeros(6), 'tau': tau}


class _Port:
    def __init__(self):
        self.plan = object()
        self.claims, self.freezes, self.released = [], [], []

    def claim(self, t_k):
        self.claims.append(t_k)
        return self.plan, self.plan, 0.0, 'idle'

    def release_handoff_if(self, plan):
        self.released.append(plan)

    def freeze(self, pose, t_k, reason):
        self.freezes.append((t_k, reason))


def _core(clock=None, emitter=None, port=None):
    sent = []
    limits = SimpleNamespace(knot_dt_s=DT, max_step_rev=0.06, hand_vel_limit_rps=200.0)
    core = ec.EmitterCore(emitter or _Emitter(), lambda: limits, port or _Port(),
                          sent.append, lambda t: int(round(t * 1e6)), 0,
                          clock or (lambda: 0.0), np.zeros(6))
    return core, sent


def test_tick_publishes_one_frame_and_advances_the_state():
    core, sent = _core()
    r = core.tick(1.0, wake=1.001)
    assert r.sent and r.rejection is None and len(sent) == 1
    assert sent[0]['seq'] == 0 and sent[0]['knot_epoch_us'] == 1_000_000
    assert core.seq == 1 and core.last_ship_t_k == 1.0 and core.last_emit_mono == 1.001
    core.tick(1.025, wake=1.040)
    assert core.seq == 2 and core.max_emit_gap_s == pytest.approx(0.039)


def test_tick_not_streaming_sends_nothing_and_keeps_state():
    port = _Port()
    port.claim = lambda t_k: None
    core, sent = _core(port=port)
    r = core.tick(1.0)
    assert not r.sent and not sent and core.seq == 0 and core.last_ship_t_k is None


def test_step_backstop_freezes_and_ships_nothing():
    em, port = _Emitter(), _Port()
    core, sent = _core(emitter=em, port=port)
    assert core.tick(1.0).sent
    em.motor = np.full(6, 0.5)                    # far past max_step_rev x 1 knot
    r = core.tick(1.025)
    assert not r.sent and r.rejection.startswith('emitter step')
    assert port.freezes == [(1.025, r.rejection)] and len(sent) == 1 and core.seq == 1
    # the next tick is 2 Knots after the last shipped one: bound doubles, still tripped
    em.motor = np.full(6, 0.1)
    assert core.tick(1.050).sent                  # 0.1 <= 0.06 x 2 (cap 2 at depth 3)


@pytest.mark.parametrize('catch_up', [False, True])
def test_stamps_increase_on_the_grid_and_no_frame_is_early_under_overruns(catch_up):
    """I-EMIT-4 on the pure pieces: the loop's rule (`next_deadline`) with scripted
    overruns of 0..9 Knots; every frame is sent at or after its own grid instant."""
    rng = random.Random(7)
    clock = [40_000 * DT + 0.0011]
    core, sent = _core(clock=lambda: clock[0])
    k0 = ec._ceil_to_grid(clock[0], DT)
    clock[0] = k0                                  # first deadline: wait for it
    nd, ticks = k0, []
    for _ in range(400):
        t_k = nd
        assert clock[0] >= t_k - 1e-9              # never a not-yet-due frame
        ticks.append(t_k)
        core.tick(t_k, wake=clock[0])
        clock[0] += rng.choice((0.002, 0.002, 0.002, 0.03, 0.06, 0.1, 0.23))
        nd += DT
        nd, action = core.next_deadline(nd, clock[0], DT, catch_up)
        if action == 'sleep':
            clock[0] = nd
        elif action == 'skip_wait':
            clock[0] = max(clock[0], nd)
        else:
            assert action == 'run_now' and catch_up and nd <= clock[0] + 1e-9
    assert all(b > a for a, b in zip(ticks, ticks[1:]))
    assert all(abs(t / DT - round(t / DT)) < 1e-6 for t in ticks)       # on the grid
    stamps = [f['knot_epoch_us'] for f in sent]
    assert all(b > a for a, b in zip(stamps, stamps[1:]))
    if catch_up:
        # at most one overdue frame per overrun: never an older instant than the floor
        assert len(ticks) == 400 and ticks[-1] <= clock[0] + 1e-9


def test_next_deadline_matches_the_documented_three_branches():
    core, _ = _core(clock=lambda: 5.0 * DT + 0.003)
    nd = 10 * DT
    assert core.next_deadline(nd, nd - 0.01, DT, False) == (nd, 'sleep')
    assert core.next_deadline(nd, nd - 0.01, DT, True) == (nd, 'sleep')
    d, a = core.next_deadline(nd, nd + 0.06, DT, True)
    assert a == 'run_now' and d == pytest.approx(12 * DT)      # floor(10.0 + 2.4 knots)
    d, a = core.next_deadline(nd, nd + 0.06, DT, False)
    assert a == 'skip_wait' and d == pytest.approx(6 * DT)     # ceil of the injected clock
