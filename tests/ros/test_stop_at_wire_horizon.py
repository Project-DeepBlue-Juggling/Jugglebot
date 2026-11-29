"""I-INSTALL-1 seed-at-the-wire-horizon (emit-lead P3, 2026-11-25).

A hold or graceful stop used to be seeded from the stream at ``now`` with its
origin at install, while the 40 Hz emitter had already sent frames up to the
wire horizon that it cannot recall. The running record played on to the first
new stamp and the stop arrived seeded from an earlier instant: a promotion
step of the jerk difference over ``(0, dt]`` at emit lead 0 and ``(dt, 2dt]``
at lead 1. ``TrajectoryNode._install_stop_at_wire_horizon`` now seeds the stop
with the stream's state AT the first unsampled stamp ``h`` and installs it
there, so the record plays exactly to ``h``.

Every test drives the REAL emitter (``_emit_once``) tick by tick on a frozen
clock, requests the stop at a seeded random tick phase on a platform-moving
REST and during a THROW's Hand stroke, and measures the promotion step the
firmware sees: the new frame's ``(u0, v0)`` against the previous frame's
``(u1, v1)`` for the same knot. The "today" twin clears the emitter claim
(``_emit_claimed_t_k = None``), which is the helper's no-tick-sampled branch:
the pre-P3 seed-at-now code verbatim. Each switch test therefore pins (a) zero
step, which fails on the pre-P3 code (measured before the change: 0.003-0.05
mm / 0.4-6.7 mm/s at lead 0, 0.05-0.47 mm / 5.7-27 mm/s at lead 1 on these
scenarios), and (b) that the stop's first frame is SHIFT knots (COMMITTED_KNOTS - 2) after
the seed-at-now twin's: the committed-horizon seed of 2026-11-29 (I-WIRE-8). The excluded sites (a guard
descent, a hold while a lane latch is known) are pinned unchanged.

Runs at emit lead 0 per commit and at lead 1 in the nightly tier
(``tests/motion/test_emit_lead_one_tier.py``).
"""
from __future__ import annotations

import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

from std_srvs.srv import Trigger

import jugglebot.hardware_config as hw
from jugglebot import trajectory_node as tn
from jugglebot.motion.skills import schedule as sk_sched
from tests.ros.test_install_segment import (
    InstallSegment, _frozen_perf, _perf_node, _rest_req, _robot_state,
    _throw_req)

DT = float(hw.JB_TRAJ_KNOT_DT_S)
LEAD = float(sk_sched.EMIT_LEAD_KNOTS) * DT
#: Knots a stop begins LATER than the seed-at-now twin: the stop is seeded at
#: the COMMITTED horizon ``t_next + (WIRE_READ_KNOTS - 2)*dt`` (I-WIRE-8: the
#: firmware accepts a late successor unconditionally inside the playing frame's
#: committed cover, so no install may rewrite a committed Knot of a published
#: frame), i.e. ``(WIRE_READ_KNOTS - 2) - EMIT_LEAD_KNOTS = COMMITTED_KNOTS - 2``
#: knots after the emit-lead wire horizon (1 at C=3, owner decision 2026-11-29).
SHIFT = int(sk_sched.WIRE_READ_KNOTS) - 2 - int(sk_sched.EMIT_LEAD_KNOTS)
#: Exact switch: the residue is the IK chain's float noise (measured <= 4e-8
#: mm and <= 6e-7 mm/s); the pre-P3 step on these scenarios is >= 1e-3 mm/s
#: even at a 0.95 tick phase.
POS_TOL_MM = 1e-6
VEL_TOL_MM_S = 1e-4
_RNG = 20261125
#: Fraction of the record at which the stop lands: platform and Hand both
#: moving on both scenarios at both leads (probe 2026-11-25: legs 32-72 mm/s,
#: Hand 4-38 rev/s on the THROW).
_FRAC = 0.3


def _scenario(kind):
    """A seeded TRAJECTORY node streaming a platform-moving record:
    ``'rest'`` -- a REST that walks the cup 40 mm in x; ``'throw'`` -- a
    fresh THROW from a site 30 mm off, so the Hand strokes while the legs
    move. Returns ``(node, t0, duration)``."""
    node = _perf_node()
    with _frozen_perf() as at:
        if kind == 'rest':
            req = _rest_req(at + 0.6)
            req.rest_site_mm = [40.0, 0.0, 750.0]
        else:
            req = _throw_req(at + 0.6)
            req.site_mm = [30.0, 0.0, 860.0]
            req.target_mm = [30.0, 0.0, 860.0]
        resp = node._svc_install_segment(req, InstallSegment.Response())
    assert resp.accepted is True, resp.message
    return node, float(resp.t0_mono), float(resp.duration_s)


def _drive(node, t0, duration, request, *, phase, overdue=False,
           today=False, deferred=False, after=8):
    """Emit ticks across ``t0 + _FRAC*duration``; call ``request(node)`` at
    ``tick + phase*dt`` after the request tick has emitted, or, ``overdue``,
    at ``tick + phase*4 ms`` BEFORE that tick runs (an emitter that woke
    late). ``deferred``: the ticks after the request run their post-publish
    planning at ``tick + phase*dt`` (where the emitter thread really is).
    ``today``: the seed-at-now twin (``_wire_horizon`` reports no sampled
    tick, the helper's pre-P3 branch). Returns ``(frames, i_req)``:
    ``[(T, frame)]`` as published and the index of the first frame built
    after the request."""
    if today:
        node._wire_horizon = lambda: None
    cap = SimpleNamespace(frames=[])
    cap.send = cap.frames.append
    cap.close = lambda: None
    node._pub = cap
    k_req = int(math.floor((t0 + _FRAC * duration) / DT))
    k0 = k_req - 4
    real = time.perf_counter
    out, i_req = [], None
    try:
        for k in range(k0, k_req + after):
            tick = k * DT
            if k == k_req and overdue:
                time.perf_counter = lambda: tick + phase * 0.004
                request(node)
                i_req = len(out)
            late = phase * DT if (deferred and i_req is not None) else 0.0
            time.perf_counter = lambda tick=tick, late=late: tick + late
            node._emit_once(tick)
            out.append((tick + LEAD, dict(cap.frames[-1])))
            if k == k_req and not overdue:
                time.perf_counter = lambda: tick + phase * DT
                request(node)
                i_req = len(out)
    finally:
        time.perf_counter = real
    return out, i_req


def _steps(frames):
    """Max promotion step over consecutive frames: ``(u0, v0)`` of frame i+1
    against ``(u1, v1)`` of frame i (legs, mm and mm/s)."""
    dp = dv = 0.0
    for (_ta, fa), (_tb, fb) in zip(frames, frames[1:]):
        dp = max(dp, float(np.max(np.abs(np.asarray(fb['ext_mm'])
                                         - np.asarray(fa['cmd_next_mm'])))))
        dv = max(dv, float(np.max(np.abs(np.asarray(fb['vel_mm_s'])
                                         - np.asarray(fa['vel_next_mm_s'])))))
    return dp, dv


def _first_departure(frames):
    """Index of the first frame whose u1 differs from the previous frame's u2
    -- the first frame not built from the record that was streaming."""
    for i in range(1, len(frames)):
        d = np.max(np.abs(np.asarray(frames[i][1]['cmd_next_mm'])
                          - np.asarray(frames[i - 1][1]['cmd_next2_mm'])))
        if d > 1e-6:
            return i
    return None


def _first_stop_frame(frames, node):
    """Index of the first frame that samples the installed stop (stamp >= its
    origin ``_plan_t0``). `_first_departure` cannot see it: a stop that starts
    on the exact commanded state (position, velocity AND acceleration) departs
    the record only at jerk order, below its 1e-6 mm threshold for several
    knots."""
    for i, (stamp, _f) in enumerate(frames):
        if stamp >= node._plan_t0 - 1e-9:
            return i
    return None


def _first_handless(frames):
    for i, (_t, f) in enumerate(frames):
        if f.get('hand_rev') is None:
            return i
    return None


def _hold(node):
    assert node._svc_hold(Trigger.Request(), Trigger.Response()).success


def _graceful(node):
    node._install_graceful_stop('test')


def _pending(node):
    """The deferred stop: flagged now, installed by the NEXT tick's
    post-publish ``_retry_pending_stop`` on the emitter thread."""
    node._request_pending_stop('test')


def _input_loss(node):
    """The follower's input-loss stop: a follower mode with no target past
    the input-loss window, installed by the next tick's ``_follower_tick``.
    The mode is set directly (a mode CHANGE would install the graceful stop
    of ``_on_control_mode`` instead, which `_graceful` covers)."""
    node._current_mode = 'SPACEMOUSE'
    node._follower_target = None
    node._follower_input_lost = False
    node._follower_entry_mono = time.perf_counter() - 10.0


_SITES = {'hold': _hold, 'graceful': _graceful, 'pending': _pending,
          'input_loss': _input_loss}
#: Sites installed on the emitter thread one tick after the request.
_DEFERRED = {'pending', 'input_loss'}


def _phases(n):
    return [float(p) for p in np.random.default_rng(_RNG).uniform(0.05, 0.95, n)]


@pytest.mark.parametrize('kind', ['rest', 'throw'])
@pytest.mark.parametrize('site', sorted(_SITES))
def test_a_stop_switches_on_the_exact_commanded_state_at_any_tick_phase(
        kind, site):
    """Zero promotion step at the switch for every converted site, at seeded
    random tick phases, on a moving REST and during a Hand stroke -- and the
    stop's first frame is SHIFT knots after the seed-at-now twin's (the
    first Hand-less frame stays the twin's tick, see below): the stop is seeded at the committed horizon, one Knot
    later than the emit-lead wire horizon at C=3 (I-WIRE-8), so it never
    rewrites a committed Knot. Re-pinned 2026-11-29 from 'same tick'."""
    for phase in _phases(2):
        twin_node, t0, T = _scenario(kind)
        deferred = site in _DEFERRED
        twin, i_twin = _drive(twin_node, t0, T, _SITES[site], phase=phase,
                              today=True, deferred=deferred)
        node, t0, T = _scenario(kind)
        frames, i_req = _drive(node, t0, T, _SITES[site], phase=phase,
                               deferred=deferred)
        i_first = i_req + (1 if site in _DEFERRED else 0)
        assert _first_departure(twin) == i_first
        assert _first_stop_frame(frames, node) == i_first + SHIFT, (
            'stop not at the committed horizon')
        # The HAS_HAND flag follows the HEAD plan (the stop), not the wire's
        # source: the first Hand-less frame is the same tick as the twin's, so
        # the Hand's continuation from the last hand-bearing frame is
        # unchanged by the later leg seed.
        assert _first_handless(frames) == _first_handless(twin)
        dp, dv = _steps(frames)
        assert dp <= POS_TOL_MM and dv <= VEL_TOL_MM_S, (
            f'{site}/{kind} phase {phase:.2f}: step {dp:.3g} mm, '
            f'{dv:.3g} mm/s (seed-at-now twin: {_steps(twin)})')


@pytest.mark.parametrize('site', ['hold', 'graceful'])
def test_a_stop_requested_before_an_overdue_tick_runs_starts_on_that_tick(
        site):
    """An emitter tick that woke late (its grid instant has passed, it has
    not sampled yet) is the first unsampled tick: the stop is seeded at the
    committed horizon counted from ITS stamp (SHIFT knots after it, I-WIRE-8)
    and the frame SHIFT ticks later carries the stop's knot 0; the seed-at-now
    twin's first stop frame is that overdue tick. Re-pinned 2026-11-29 from
    'the same tick' (the committed-horizon seed)."""
    phase = _phases(1)[0]
    twin_node, t0, T = _scenario('rest')
    twin, i_twin = _drive(twin_node, t0, T, _SITES[site], phase=phase,
                          overdue=True, today=True)
    assert i_twin is not None
    node, t0, T = _scenario('rest')
    frames, i_req = _drive(node, t0, T, _SITES[site], phase=phase,
                           overdue=True)
    assert _first_departure(twin) == i_twin
    assert _first_stop_frame(frames, node) == i_req + SHIFT, (
        'stop not at the committed horizon')
    dp, dv = _steps(frames)
    assert dp <= POS_TOL_MM and dv <= VEL_TOL_MM_S, (dp, dv, _steps(twin))


def test_a_tick_sampling_during_the_stop_build_reseeds_at_the_next_horizon(
        monkeypatch):
    """The race: an emitter tick samples between the hold's seed and its
    install. The install's precondition (under ``_plan_lock``, where the tick
    claims) refuses, and the hold is re-seeded at the next horizon -- still
    exact, and its first frame is SHIFT ticks after the one that raced (the
    committed-horizon seed, I-WIRE-8; re-pinned 2026-11-29 from 'the tick
    after')."""
    node, t0, T = _scenario('rest')
    k_raced = int(math.floor((t0 + _FRAC * T) / DT)) + 1   # `_drive`'s k_req + 1
    real_build = tn.planner.build_hold
    calls = []

    def racing_build(seed, *a, **kw):
        calls.append(seed)
        if len(calls) == 1:                 # the next tick fires mid-build
            tick = k_raced * DT
            time.perf_counter = lambda: tick
            node._emit_once(tick)
            time.perf_counter = lambda: tick + 0.002
        return real_build(seed, *a, **kw)

    def request(n):
        monkeypatch.setattr(tn.planner, 'build_hold', racing_build)
        _hold(n)

    out, i_req = _drive(node, t0, T, request, phase=_phases(1)[0], after=1)
    frames = out + [(k_raced * DT + LEAD, dict(node._pub.frames[-1]))]
    real = time.perf_counter
    try:
        for k in range(k_raced + 1, k_raced + 7):
            tick = k * DT
            time.perf_counter = lambda tick=tick: tick
            node._emit_once(tick)
            frames.append((tick + LEAD, dict(node._pub.frames[-1])))
    finally:
        time.perf_counter = real
    assert len(calls) == 2, 'the raced install was not re-seeded'
    assert _first_stop_frame(frames, node) == i_req + 1 + SHIFT
    dp, dv = _steps(frames)
    assert dp <= POS_TOL_MM and dv <= VEL_TOL_MM_S, (dp, dv)


# ── Excluded sites: seed at now, unchanged ───────────────────────────────────

def _streaming_rest_at_phase(phase):
    node, t0, T = _scenario('rest')
    out, _ = _drive(node, t0, T, lambda n: None, phase=phase, after=1)
    plan, pt0 = node._stream_plan_locked()
    last_tick = out[-1][0] - LEAD
    return node, plan, pt0, last_tick


def test_a_hold_while_a_lane_latch_is_known_is_still_seeded_at_now():
    """Excluded: with the firmware holding a latched lane it does not play the
    stream, so continuity with it buys nothing and a later seed would end the
    commanded hold further along the record. Seed and origin stay at now."""
    node, plan, pt0, last_tick = _streaming_rest_at_phase(0.5)
    node._lane_latched = True
    now = last_tick + 0.4 * DT
    real = time.perf_counter
    time.perf_counter = lambda: now
    try:
        _hold(node)
    finally:
        time.perf_counter = real
    assert node._plan_t0 == now
    assert node._handoff is None
    np.testing.assert_allclose(node._active_plan.state_at(0.0)[0],
                               plan.state_at(now - pt0)[0], atol=1e-9)


def test_a_guard_descent_is_still_seeded_at_now():
    """Excluded: a guard descent runs with the guard latched (leg output
    suppressed), collapsing the command onto the encoder; seeding it later
    would only lengthen that walk. Seed and origin stay at now."""
    node, plan, pt0, last_tick = _streaming_rest_at_phase(0.5)
    now = last_tick + 0.4 * DT
    real = time.perf_counter
    time.perf_counter = lambda: now
    try:
        node._on_robot_state(_robot_state())
        assert node._install_guard_descent() is True
    finally:
        time.perf_counter = real
    assert node._plan_t0 == now
    assert node._handoff is None
    np.testing.assert_allclose(node._active_plan.state_at(0.0)[0],
                               plan.state_at(now - pt0)[0], atol=1e-9)
