"""I-WIRE-8's exact apply-time check (Phase E1b, ``plans/active/emitter-process.md``
§ 3.3): a STRICT install is re-checked, under the ``_plan_lock`` the emitter
claims its ticks under, against the emitter's ACTUAL last claimed tick.

The gap it closes (reproduced on the pre-E1b code by a probe, 2026-12-12): the
reply-transit guard (``_reply_outran_wire``) reads the wall clock OUTSIDE the
lock, and ``_install`` takes the lock later. A stall between them of more than
one Knot lets the emitter claim more ticks from the running record; the late
swap then rewrote committed Knots those frames already carried. Probe recipe,
the Splice scenario below (a CATCH spliced into a rebased REST, install 6 ms
before a tick, solve 0.3 Knot under the budget, k_s = 30): stalls of 0-40 ms
kept every committed Knot; a 60 ms stall (3 ticks claimed) rewrote u2 of the
frame stamped 31.3 ms before the seam (``hand_next2_vel_rps`` by 0.197 rev/s),
a 90 ms stall (4 ticks) by 0.867 rev/s. With the check both are refused
``SPLICE_TOO_LATE`` and the running record plays on.

The stall is injected exactly where it happens on the robot: a wrapper of
``_reply_outran_wire`` that, after the guard passed, drives the REAL emitter
(``_emit_once``) through every grid tick the stall spans (clock frozen per
tick), then hands the later clock to the rest of the install path.

Contract checked on every scenario (``_assert_committed_knots_kept``): each
frame published before, during and after the install, re-sampled at its own
stamp from the view the wire plays afterwards, carries the same committed
Knots (u0..u(C-1)); later frames are sampled from that same view, so two
published frames never disagree on a committed Knot.
"""
from __future__ import annotations

import contextlib
import math
import time

import numpy as np
import pytest

from std_srvs.srv import Trigger

from jugglebot_interfaces.srv import GoToPose, InstallSegment
import jugglebot.hardware_config as hw
from jugglebot import trajectory_node as tn
from jugglebot.motion.skills import executor as sk_exec
from jugglebot.motion.skills import schedule as sk_sched
from jugglebot.motion.trajectory import feasibility as feas
from jugglebot.motion.trajectory import stream_view as sv
from tests.ros.test_install_segment import (
    _SAMPLE_KEYS_SKIP, _bump_node_and_record, _bump_req, _capture_tick_frames,
    _catch_req, _perf_node, _record_unchanged, _refresh, _rest_req,
    _throw_req)
from tests.ros.test_stop_at_wire_horizon import _streaming_rest_at_phase
from tests.ros.test_trajectory_node import (
    _follower_node, _go_to_pose_req, _platform_pose, _traj_mode_node)

DT = float(hw.JB_TRAJ_KNOT_DT_S)
L = int(sk_sched.EMIT_LEAD_KNOTS)
C = int(sk_sched.COMMITTED_KNOTS)
#: A frame of tick t_k commits Knots up to t_k + (L + C - 1)*dt.
REACH_S = (L + C - 1) * DT


class _Clock:
    """``time.perf_counter`` stand-in: ``queue`` values first, then ``t``."""

    def __init__(self, t):
        self.t = t
        self.queue = []

    def __call__(self):
        if self.queue:
            return self.queue.pop(0)
        return self.t


@contextlib.contextmanager
def _clocked(t):
    real = time.perf_counter
    clk = _Clock(t)
    time.perf_counter = clk
    try:
        yield clk
    finally:
        time.perf_counter = real


def _ticks_through(t_from, t_to):
    """Grid ticks in ``[t_from, t_to]`` (both grid instants)."""
    k0, k1 = int(round(t_from / DT)), int(round(t_to / DT))
    return [k * DT for k in range(k0, k1 + 1)]


# ── Scenarios: a STRICT install request, its streaming record on the wire ────

def _splice(clk):
    """A CATCH spliced into a REBASED (off-grid) REST: the probe's scenario."""
    node = _perf_node()
    at = (math.ceil(clk.t / DT) + 0.25) * DT
    clk.t = at
    clk.queue = [at, at]
    clk.t = at + 0.2                          # a slow solve: REBASED origin
    r1 = node._svc_install_segment(_rest_req(at + 3.0, rest_z=800.0),
                                   InstallSegment.Response())
    assert r1.accepted and 'REBASED' in r1.message, r1.message
    t0 = node._cycle[2]
    tick_n = math.ceil((t0 + 0.65) / DT) * DT
    t_inst = tick_n - 0.006
    now = t_inst - (sk_sched.SOLVE_BUDGET_KNOTS - 0.3) * DT
    pub = _capture_tick_frames(
        node, _ticks_through(math.ceil(t0 / DT) * DT - 2 * DT,
                             math.floor(t_inst / DT) * DT))
    clk.t = now
    _refresh(node)
    clk.queue = [now, now]
    clk.t = t_inst
    return node, pub, _catch_req(t0 + 2.2)


def _rest_then(clk, rest_s, before_end_s, rest_z):
    node = _perf_node()
    at = clk.t
    r1 = node._svc_install_segment(_rest_req(at + rest_s, rest_z=rest_z),
                                   InstallSegment.Response())
    assert r1.accepted, r1.message
    t2 = r1.t0_mono + r1.duration_s - before_end_s
    last = math.floor(t2 / DT) * DT
    pub = _capture_tick_frames(node, _ticks_through(last - 6 * DT, last))
    clk.t = t2
    _refresh(node)
    return node, pub, t2


def _fresh_throw(clk):
    """A reserved-lead fresh THROW while the previous REST still streams
    (handoff at its origin)."""
    node, pub, t2 = _rest_then(clk, 1.0, 0.2, 850.0)
    return node, pub, _throw_req(t2 + 0.6)


def _band_rest(clk):
    """A BUG-95 band REST: fresh, anchored at the running REST's end (handoff)."""
    node, pub, t2 = _rest_then(clk, 3.2, 0.4, 850.0)
    return node, pub, _rest_req(t2 + 3.2, rest_z=800.0)


def _fresh_rest(clk):
    """A fresh REST after the running record ended: no handoff (FORCE)."""
    node, pub, t2 = _rest_then(clk, 1.0, -0.5, 750.0)
    return node, pub, _rest_req(t2 + 1.5, rest_z=800.0)


STRICT = {'splice': (_splice, sk_exec.SPLICE_TOO_LATE),
          'fresh_throw': (_fresh_throw, sk_exec.ORIGIN_TOO_LATE),
          'band_rest': (_band_rest, sk_exec.ORIGIN_TOO_LATE)}


# ── The stall and the contract ───────────────────────────────────────────────

def _stall_after_transit(node, clk, mode):
    """Stall the install thread between the transit guard and ``_install``.

    ``mode``: ``'past'`` -- the emitter claims every grid tick up to the FIRST
    one whose committed Knots reach past the seam; ``'last_ok'`` -- up to the
    LAST one whose committed Knots end at or before it; ``('claim', f)`` --
    write the claim ``f(seam)`` directly (off-grid boundary probes); ``'far'``
    -- claim one second ahead (a stall no seam survives). Returns a log with
    the seam and the frames the stall published."""
    orig = node._reply_outran_wire
    log = {'seam': None, 'frames': []}

    def wrapped(new_record, result, kind, fresh, *a, **kw):
        out = orig(new_record, result, kind, fresh, *a, **kw)
        if out:
            return out
        seam = (float(new_record.t0_s)
                + (0 if fresh else int(result.splice_k)) * DT)
        log['seam'] = seam
        if isinstance(mode, tuple):
            node._emit_claimed_t_k = mode[1](seam)
            return out
        if mode == 'far':
            node._emit_claimed_t_k = clk.t + 1.0
            return out
        k = (seam - REACH_S) / DT
        if mode == 'past':
            t_end = (math.floor(k + 1e-9) + 1) * DT
        else:
            t_end = math.floor(k + 1e-9) * DT
        first = node._emit_claimed_t_k + DT
        if t_end >= first - 1e-9:
            log['frames'] = _capture_tick_frames(node,
                                                 _ticks_through(first, t_end))
        clk.queue = []
        clk.t = max(clk.t, t_end) + 0.001
        return out

    node._reply_outran_wire = wrapped
    return log


def _post_ticks(node, n=4):
    t = node._emit_claimed_t_k
    frames = _capture_tick_frames(node, _ticks_through(t + DT, t + n * DT))
    assert len(frames) == n, node._last_rejection    # no backstop freeze
    return frames


def _assert_committed_knots_kept(node, frames):
    """Every published frame's committed Knots equal the wire view re-sampled
    at the same stamp (only u0..u(C-1) are committed; deep rows past C are
    revisable by design)."""
    plan, pt0 = node._stream_plan_locked()
    n_deep = max(C - 3, 0)
    for T, frame in frames:
        again = node._emitter.frame(plan, T - pt0, 0, knot_epoch_us=0)
        for key, was in frame.items():
            if key in _SAMPLE_KEYS_SKIP or key not in again:
                continue
            if isinstance(was, bool) or not isinstance(
                    was, (np.ndarray, float, int)):
                continue
            a, b = np.asarray(was, float), np.asarray(again[key], float)
            if 'deep' in key:
                a, b = a[:n_deep], b[:n_deep]
            np.testing.assert_allclose(
                b, a, atol=1e-12, rtol=1e-12,
                err_msg='%s of the frame stamped %.4f was rewritten' % (key, T))


def _spy(node):
    calls = []
    real = node._seam_clears_wire_locked

    def spy(seam_t):
        out = real(seam_t)
        calls.append((seam_t, out))
        return out
    node._seam_clears_wire_locked = spy
    return calls


# ── (1) the stall is refused, for every STRICT kind ──────────────────────────

@pytest.mark.parametrize('kind', sorted(STRICT))
def test_a_strict_install_stalled_past_its_seam_is_refused_and_keeps_the_wire(
        kind):
    build, code = STRICT[kind]
    with _clocked(time.perf_counter()) as clk:
        node, pub, req = build(clk)
        before, cycle = node._active_plan, node._cycle
        log = _stall_after_transit(node, clk, 'past')
        resp = node._svc_install_segment(req, InstallSegment.Response())
        assert log['frames'], 'the stall claimed no tick'
        post = _post_ticks(node)
    assert resp.accepted is False
    assert resp.code == code, (resp.code, resp.message)
    assert 'install flight outran the wire' in resp.message
    assert node._active_plan is before and node._cycle is cycle
    # the last claimed frame reaches past the seam, by less than one Knot
    reach = node._emit_claimed_t_k - 4 * DT + REACH_S - log['seam']
    assert 0.0 < reach <= DT + 1e-9
    _assert_committed_knots_kept(node, pub + log['frames'] + post)


# ── (2) the boundary ─────────────────────────────────────────────────────────

@pytest.mark.parametrize('kind', sorted(STRICT))
def test_a_strict_install_stalled_to_the_last_clearing_tick_still_installs(
        kind):
    """A stall of one Knot or more that still leaves the seam at or past the
    claimed frame's committed reach is accepted, and keeps every Knot."""
    build, _code = STRICT[kind]
    with _clocked(time.perf_counter()) as clk:
        node, pub, req = build(clk)
        log = _stall_after_transit(node, clk, 'last_ok')
        resp = node._svc_install_segment(req, InstallSegment.Response())
        post = _post_ticks(node)
    assert resp.accepted is True, resp.message
    _assert_committed_knots_kept(node, pub + log['frames'] + post)


@pytest.mark.parametrize('shift_knots,accepted', [(0, True), (1, False)])
def test_a_seam_exactly_on_the_bound_passes_and_one_knot_earlier_is_refused(
        shift_knots, accepted):
    """Off-grid seam, claim written at the exact bound ``seam - (L+C-1)*dt``
    (passes: strict ``<``) and one Knot later (refused)."""
    with _clocked(time.perf_counter()) as clk:
        node, _pub, req = _splice(clk)
        _stall_after_transit(
            node, clk, ('claim', lambda s: s - REACH_S + shift_knots * DT))
        resp = node._svc_install_segment(req, InstallSegment.Response())
    assert resp.accepted is accepted, resp.message
    if not accepted:
        assert resp.code == sk_exec.SPLICE_TOO_LATE


def test_the_pure_check_is_strict_less_than_on_continuous_time():
    t = 1234.5 * DT
    end = t + REACH_S
    assert sv.committed_end_t(None, L, C, DT) is None
    assert sv.committed_end_t(t, L, C, DT) == pytest.approx(end)
    assert sv.seam_clears_wire(0.0, None, L, C, DT)           # nothing claimed
    assert sv.seam_clears_wire(end, t, L, C, DT)               # on the bound
    assert sv.seam_clears_wire(end + 1e-6, t, L, C, DT)
    assert not sv.seam_clears_wire(end - 1e-6, t, L, C, DT)
    assert not sv.seam_clears_wire(end - DT, t, L, C, DT)      # one Knot early


def test_a_wire_horizon_stop_seam_lands_on_the_bound_and_passes():
    """The stop's seam ``h`` (``_wire_horizon``: ``t_next + (W - 2)*dt``) is
    exactly the bound of its claim, for many claims (float sums differ in the
    last bit, hence ``SEAM_EPS_S``); one tick more and it would not pass --
    the stop's own ``unsampled`` CAS re-seeds it then."""
    node, _plan, _pt0, last_tick = _streaming_rest_at_phase(0.5)
    for j in range(200):
        node._emit_claimed_t_k = last_tick + j * DT
        with _clocked(node._emit_claimed_t_k + 0.3 * DT):
            _t_next, h = node._wire_horizon()
        with node._plan_lock:
            assert node._seam_clears_wire_locked(h), j
        node._emit_claimed_t_k += DT
        with node._plan_lock:
            assert not node._seam_clears_wire_locked(h), j


def test_the_bump_ands_the_exact_check_at_the_swap():
    """The bump's wall-clock ``k_wire`` test implies the exact check whenever
    the claim is not ahead of the wall clock; a claim that IS (an early-woken
    tick) is refused by the AND, non-terminal, record untouched."""
    with _clocked(time.perf_counter()) as clk:
        node, rec, t_land = _bump_node_and_record(clk.t)
        _refresh(node)
        node._emit_claimed_t_k = clk.t + 1.0
        resp = node._svc_install_segment(_bump_req(t_land, clk.t),
                                         InstallSegment.Response())
    assert not resp.accepted and resp.code == sk_exec.SPLICE_TOO_LATE
    assert 'committed Knots' in resp.message
    assert resp.terminal is False
    _record_unchanged(node, rec)


# ── (3) every FORCE install still applies under the same stall ───────────────

def test_a_fresh_rest_without_a_handoff_is_force_under_the_stall():
    with _clocked(time.perf_counter()) as clk:
        node, _pub, req = _fresh_rest(clk)
        calls = _spy(node)
        log = _stall_after_transit(node, clk, 'far')
        resp = node._svc_install_segment(req, InstallSegment.Response())
    assert log["seam"] is not None, (resp.code, resp.message)
    assert resp.accepted is True, resp.message
    assert node._handoff is None and calls == []


def _claim_far_ahead(node):
    node._emit_claimed_t_k = time.perf_counter() + 1.0


def test_operator_moves_are_force_under_the_stall():
    node = _traj_mode_node()
    calls = _spy(node)
    _claim_far_ahead(node)
    resp = node._svc_go_to_pose(_go_to_pose_req(z=190.0, duration_s=2.0),
                                GoToPose.Response())
    assert resp.accepted is True and resp.code == feas.OK
    node2 = _traj_mode_node()
    calls2 = _spy(node2)
    _claim_far_ahead(node2)
    assert node2._svc_go_home(Trigger.Request(), Trigger.Response()).success
    assert calls == [] and calls2 == []


def test_the_follower_is_force_under_the_stall():
    node = _follower_node()
    calls = _spy(node)
    _claim_far_ahead(node)
    node._on_platform_pose(_platform_pose(x=15.0, y=0.0, z=178.0,
                                          publisher='SPACEMOUSE'))
    assert node._follower_tick(time.perf_counter()) is True
    assert node._active_plan.kind == 'move' and calls == []


def test_a_guard_descent_and_a_lane_latched_hold_are_force_under_the_stall():
    node, _plan, _pt0, last_tick = _streaming_rest_at_phase(0.5)
    calls = _spy(node)
    node._lane_latched = True
    node._emit_claimed_t_k = last_tick + 40 * DT
    with _clocked(last_tick + 0.4 * DT) as clk:
        assert node._svc_hold(Trigger.Request(), Trigger.Response()).success
        assert node._plan_t0 == clk.t and node._handoff is None
    node, _plan, _pt0, last_tick = _streaming_rest_at_phase(0.5)
    calls2 = _spy(node)
    node._emit_claimed_t_k = last_tick + 40 * DT
    with _clocked(last_tick + 0.4 * DT):
        from tests.ros.test_install_segment import _robot_state
        node._on_robot_state(_robot_state())
        assert node._install_guard_descent() is True
    assert calls == [] and calls2 == []


def test_a_wire_horizon_stops_last_attempt_installs_even_when_every_attempt_races(
        monkeypatch):
    """The unconditional last attempt of a stop stays FORCE: a tick claims
    during EVERY build, the first attempts are refused by ``unsampled`` and
    the last installs anyway (a refused stop is worse than a one-Knot
    mismatch)."""
    node, _plan, _pt0, last_tick = _streaming_rest_at_phase(0.5)
    calls = _spy(node)
    real_build = tn.planner.build_hold
    builds = []

    def racing_build(seed, *a, **kw):
        builds.append(seed)
        node._emit_claimed_t_k += DT
        return real_build(seed, *a, **kw)
    monkeypatch.setattr(tn.planner, 'build_hold', racing_build)
    before = node._active_plan
    with _clocked(last_tick + 0.4 * DT):
        assert node._svc_hold(Trigger.Request(), Trigger.Response()).success
    assert len(builds) == tn._WIRE_SEED_ATTEMPTS
    assert node._active_plan is not before and calls == []


# ── (4) no stall: unchanged outcomes ─────────────────────────────────────────

@pytest.mark.parametrize('kind', sorted(STRICT))
def test_without_a_stall_every_strict_install_is_checked_and_accepted(kind):
    build, _code = STRICT[kind]
    with _clocked(time.perf_counter()) as clk:
        node, pub, req = build(clk)
        calls = _spy(node)
        resp = node._svc_install_segment(req, InstallSegment.Response())
        post = _post_ticks(node)
    assert resp.accepted is True, resp.message
    assert len(calls) == 1 and calls[0][1] is True
    _assert_committed_knots_kept(node, pub + post)

