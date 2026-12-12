"""I-ACT-1 at its one enforcement point, ``teensy_bridge_node._run_activate``
(BUG-174, owner decision 2026-12-12): the Leg current check fails the activate
by name, over the rise and a hold at rest at the Active pose. The pure rule is
``test_activate_current_check.py``; the FAULT hold is
``test_state_machine.py::TestActivateCurrentHold``.

The rule's hold is shortened here (monkeypatched module constants) so the
tests run in well under a second; the numbers themselves are pinned in
``test_activate_current_check.py::test_the_owner_numbers_are_module_constants``.
"""

from __future__ import annotations

import time

import jugglebot.hardware_config as hw
import jugglebot.teensy_bridge_node as tbn
from jugglebot import activate_current_check as icc

from teensy_link import RpcMethod, RpcStatus, Diagnostic
from teensy_link.activate import AxisStatus as ActivateAxisStatus

from tests.ros._bridge_harness import _build_paired_node, _teardown

IDLE, CLOSED_LOOP = 1, 8
LEGS = list(range(6))
TGT = [float(t) for t in hw.JB_OP_ACTIVATE_POSITION_REVS]


def _short_hold(monkeypatch, hold=0.15):
    monkeypatch.setattr(icc, 'IQ_HOLD_S', hold)
    monkeypatch.setattr(icc, 'HOLD_OBSERVE_S', hold)
    monkeypatch.setattr(icc, 'HOLD_OBSERVE_MAX_S', 2 * hold)


def _run(node, monkeypatch, status_frames, iq_fn):
    """_run_activate(six Legs) against scripted per-poll Leg statuses and a
    per-poll |Iq| function of elapsed time."""
    seq = list(status_frames)
    calls = {'iq': 0}

    def status(axes):
        if axes == [tbn._HAND_AXIS]:
            return {}
        return seq.pop(0) if len(seq) > 1 else seq[0]
    t0 = time.monotonic()

    def iq(now):
        calls['iq'] += 1
        return iq_fn(now - t0)
    monkeypatch.setattr(node, '_activate_axis_status', status)
    monkeypatch.setattr(node, '_activate_leg_iq_abs', iq)
    ok, msg = node._run_activate(LEGS, poll_dt=0.005)
    return ok, msg, calls['iq'], time.monotonic() - t0


def _at_pose():
    return {a: ActivateAxisStatus(axis_state=CLOSED_LOOP, pos_rev=TGT[a], vel_rps=0.0)
            for a in LEGS}


def _even(_t):
    return {i: 1.5 for i in LEGS}


def _leg0_clamped(_t):
    return {0: 20.0, 1: 1.0, 2: 1.2, 3: 0.8, 4: 1.0, 5: 0.9}


def _node_with_activate_ok():
    teensy, client, node = _build_paired_node()
    teensy.on_rpc(int(RpcMethod.ACTIVATE), lambda r, a: (int(RpcStatus.OK), b""))
    return teensy, client, node


def test_trip_at_the_active_pose_fails_the_activate_by_name(monkeypatch):
    """Mutation: the check not run after arrival -> activate passes."""
    _short_hold(monkeypatch)
    teensy, client, node = _node_with_activate_ok()
    try:
        ok, msg, _, _ = _run(node, monkeypatch, [_at_pose()], _leg0_clamped)
        assert ok is False
        assert icc.TRIP_TAG in msg
        assert 'Leg 0 draws 20.0 A against a median of 1.0 A' in msg
        assert 'encoder offset calibration' in msg
        assert 'FAULT exit lowers the Platform to Stow' in msg
    finally:
        _teardown(teensy, client, node)


def test_trip_during_the_rise_is_named_with_the_ladder_return(monkeypatch):
    """2026-12-11: Leg 0 never reaches the pose, the can-bridge's ladder timeout
    returns the Platform to Stow; the message carries both the check's reason
    and the firmware outcome (the host cannot abort the ladder itself)."""
    _short_hold(monkeypatch)
    teensy, client, node = _node_with_activate_ok()
    try:
        def short(p0):
            d = _at_pose()
            d[0] = ActivateAxisStatus(axis_state=CLOSED_LOOP, pos_rev=p0, vel_rps=0.0)
            return d
        rise = [short(TGT[0] - 0.06)] * 80              # stuck 60 mrev short
        ret = [{a: ActivateAxisStatus(axis_state=CLOSED_LOOP, pos_rev=p, vel_rps=-1.0)
                for a in LEGS} for p in (1.5, 0.8, 0.02)]
        idle = {a: ActivateAxisStatus(axis_state=IDLE, pos_rev=0.0, vel_rps=0.0)
                for a in LEGS}
        ok, msg, _, _ = _run(node, monkeypatch, rise + ret + [idle], _leg0_clamped)
        assert ok is False
        assert icc.TRIP_TAG in msg and 'Leg 0 draws 20.0 A' in msg
        assert 'the can-bridge ended the ladder' in msg and 'RETURNED' in msg
    finally:
        _teardown(teensy, client, node)


def test_even_load_passes_after_watching_the_hold(monkeypatch):
    """Mutation: the hold window skipped -> fewer polls than the window needs."""
    _short_hold(monkeypatch)
    teensy, client, node = _node_with_activate_ok()
    try:
        ok, msg, n_iq, dt = _run(node, monkeypatch, [_at_pose()], _even)
        assert ok is True, msg
        assert dt >= icc.HOLD_OBSERVE_S and n_iq > 5
        assert 'could not read' not in msg
    finally:
        _teardown(teensy, client, node)


def test_a_late_arrival_watches_the_hold_without_a_deadline_error(monkeypatch):
    """Audit 2026-12-12: an Activate arriving near the monitor's deadline ran
    its hold window under the hard-deadline guard, logged "hard deadline
    exceeded" and cut the window short, then returned success. Here the
    monitor's deadline reads as long past once every Leg has arrived.
    Mutation: the guard not skipped after arrival -> the error is logged and
    the window is cut."""
    _short_hold(monkeypatch)

    class _LateMon(tbn.ActivateMonitor):
        @property
        def deadline_s(self):
            d = tbn.ActivateMonitor.deadline_s.fget(self)
            return d - 100.0 if (d is not None and self.done) else d
    monkeypatch.setattr(tbn, 'ActivateMonitor', _LateMon)
    teensy, client, node = _node_with_activate_ok()
    errors = []
    real = node.get_logger()

    class _Log:
        def __getattr__(self, name):
            return getattr(real, name)

        def error(self, msg, *a, **kw):
            errors.append(str(msg))
            return real.error(msg, *a, **kw)
    monkeypatch.setattr(node, 'get_logger', lambda: _Log())
    try:
        ok, msg, n_iq, dt = _run(node, monkeypatch, [_at_pose()], _even)
        assert ok is True, msg
        assert not any('hard deadline exceeded' in e for e in errors), errors
        assert dt >= icc.HOLD_OBSERVE_S and n_iq > 5
    finally:
        _teardown(teensy, client, node)


def test_unknown_current_passes_but_says_so(monkeypatch):
    """Unknown |Iq| never trips by itself and is never reported as a clean pass."""
    _short_hold(monkeypatch)
    teensy, client, node = _node_with_activate_ok()
    try:
        ok, msg, _, _ = _run(node, monkeypatch, [_at_pose()],
                             lambda t: {i: None for i in LEGS})
        assert ok is True
        assert 'Leg current check could not read all six Legs' in msg
    finally:
        _teardown(teensy, client, node)


def test_single_leg_bench_activate_is_not_checked(monkeypatch):
    teensy, client, node = _node_with_activate_ok()
    try:
        monkeypatch.setattr(node, '_activate_axis_status', lambda axes: (
            {} if axes == [tbn._HAND_AXIS] else
            {0: ActivateAxisStatus(axis_state=CLOSED_LOOP, pos_rev=TGT[0], vel_rps=0.0)}))

        def boom(now):
            raise AssertionError('the check read |Iq| on a one-Leg activate')
        monkeypatch.setattr(node, '_activate_leg_iq_abs', boom)
        ok, msg = node._run_activate([0], poll_dt=0.005)
        assert ok is True, msg
    finally:
        _teardown(teensy, client, node)


def test_leg_iq_source_reads_fresh_diagnostics_only():
    teensy, client, node = _build_paired_node()
    try:
        now = time.monotonic()
        with node._lock:
            node._latest_diag = {i: Diagnostic(axis_id=i, axis_state=CLOSED_LOOP,
                                               iq_measured=-2.5 - i) for i in LEGS}
            node._latest_diag_mono = {i: now for i in LEGS}
            node._latest_diag_mono[1] = now - 2 * tbn._ACTIVATE_IQ_FRESH_S  # stale
            node._latest_diag[2] = Diagnostic(axis_id=2, flags=tbn._DIAG_FLAG_HB_STALE,
                                              iq_measured=3.0)
            del node._latest_diag[5]                                         # missing
        out = node._activate_leg_iq_abs(now)
        assert out[0] == 2.5 and out[3] == 5.5 and out[4] == 6.5
        assert out[1] is None and out[2] is None and out[5] is None
    finally:
        _teardown(teensy, client, node)
