"""IDEA-34: the adaptive held Tilt (``human_catch_adaptive_tilt``, default
False; I-LEVEL-5).

One held juggling attitude per Attempt: the prior ``tilt_deg`` /
``tilt_az_deg``, then the running mean of the human Throws' arrival
DIRECTIONS (unit vectors, the prior weighted ``adaptive_prior_n`` Throws),
changed ONLY by ``HumanCatchPolicy.begin_return`` (the RETURN REST), by at
most ``adaptive_max_step_deg`` and never inside ``adaptive_deadband_deg``,
clamped at ``MAX_TILT_DEG``.  Every CATCH until the next RETURN holds exactly
that attitude (``fixed_tilt``).  The per-Throw colinear receive pin
(``human_catch_colinear_cup``) this file used to test was withdrawn the same
day: logbook ``2026-12-10-human-catch-adaptive-held-tilt``.
"""
from __future__ import annotations

import inspect
import math

import numpy as np
import pytest

from sim import human_catch_gate as g
from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.trajectory import tilt_geometry as tg

#: an arrival 8.2 deg off vertical (the 2026-12-09 median)
V8 = (600.0, -500.0, -5400.0)


def _dir(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def _deg(a, b=(0.0, 0.0)):
    return math.degrees(float(np.linalg.norm(np.subtract(a, b))))


def _pol(**kw):
    kw.setdefault('tilt_deg', 8.0)
    kw.setdefault('tilt_az_deg', 36.0)
    return hc.HumanCatchPolicy(**kw)


def test_off_is_the_constant_held_tilt_bit_for_bit():
    assert inspect.signature(hc.HumanCatchPolicy).parameters[
        'adaptive_tilt'].default is False
    for deg in (0.0, 8.0):
        p = _pol(tilt_deg=deg)
        before = p.held_tilt_rad()
        assert before == hc.held_tilt_rad(deg, 36.0)
        assert p.observe_arrival(V8) is False and p.arrivals_seen == 0
        p.begin_return()
        assert p.held_tilt_rad() == before and p.retilt_log is None
        assert p.tilted is (deg > 0.0)
        assert not p.attitude_text().startswith('Adaptive')


def test_on_starts_at_the_prior_and_only_begin_return_moves_it():
    p = _pol(adaptive_tilt=True)
    prior = p.held_tilt_rad()
    assert prior == hc.held_tilt_rad(8.0, 36.0) and p.tilted
    for _ in range(5):
        assert p.observe_arrival(V8) is True
    assert p.held_tilt_rad() == prior            # observing moves nothing
    p.phase = hc.WAITING
    p.begin_reseat()                              # the re-seat holds it
    assert p.held_tilt_rad() == prior
    p.begin_return()
    assert p.held_tilt_rad() != prior
    assert p.retilt_log.startswith('HUMAN-CATCH-ATTITUDE throws=5 ')


def test_the_attitude_after_k_throws_is_the_estimators_value():
    """Step bound wide open, deadband 0: begin_return lands exactly on
    tilt_to_receive(normalise(N * u_prior + sum of unit arrivals))."""
    n = 4.0
    p = _pol(adaptive_tilt=True, adaptive_prior_n=n,
             adaptive_max_step_deg=90.0, adaptive_deadband_deg=0.0)
    arrivals = [V8, (300.0, 200.0, -5900.0), (-100.0, 450.0, -6100.0)]
    for v in arrivals:
        p.observe_arrival(v)
    s = -tg.cup_axis(*hc.held_tilt_rad(8.0, 36.0)) * n + sum(
        _dir(v) for v in arrivals)
    want = tg.tilt_to_receive(s / np.linalg.norm(s))
    p.begin_return()
    assert p.held_tilt_rad() == pytest.approx(tuple(want), abs=1e-12)
    assert p.adaptive_target_rad() == pytest.approx(tuple(want), abs=1e-12)


def test_the_change_per_return_is_bounded_and_points_at_the_target():
    p = hc.HumanCatchPolicy(adaptive_tilt=True, adaptive_prior_n=0.0,
                            adaptive_max_step_deg=2.0,
                            adaptive_deadband_deg=0.0)
    assert p.held_tilt_rad() == (0.0, 0.0) and not p.tilted   # Level prior
    p.observe_arrival(V8)
    tgt = p.adaptive_target_rad()
    assert _deg(tgt) == pytest.approx(8.2, abs=0.1)
    seen = []
    for _ in range(6):
        old = p.held_tilt_rad()
        p.begin_return()
        seen.append(_deg(p.held_tilt_rad(), old))
    assert seen[:4] == pytest.approx([2.0, 2.0, 2.0, 2.0], abs=1e-9)
    assert seen[4] == pytest.approx(_deg(tgt) - 8.0, abs=1e-9)
    assert seen[5] == 0.0
    assert p.held_tilt_rad() == pytest.approx(tgt, abs=1e-12)
    assert p.tilted


def test_a_change_inside_the_deadband_does_not_retilt():
    p = _pol(adaptive_tilt=True, adaptive_deadband_deg=0.5)
    prior = p.held_tilt_rad()
    # an arrival exactly colinear with the prior: the mean does not move
    p.observe_arrival(-tg.cup_axis(*prior) * 6000.0)
    p.begin_return()
    assert p.held_tilt_rad() == prior and p.retilt_log is None
    # one 0.9 deg-off arrival among the prior's 4: the mean moves ~0.18 deg
    off = hc.held_tilt_rad(8.9, 36.0)
    p.observe_arrival(-tg.cup_axis(*off))
    assert 0.0 < _deg(p.adaptive_target_rad(), prior) < 0.5
    p.begin_return()
    assert p.held_tilt_rad() == prior


def test_the_attitude_is_clamped_at_max_tilt():
    p = _pol(adaptive_tilt=True, adaptive_prior_n=0.0,
             adaptive_max_step_deg=90.0)
    a = math.radians(20.0)
    p.observe_arrival((math.sin(a) * 6000.0, 0.0, -math.cos(a) * 6000.0))
    p.begin_return()
    axis = tg.cup_axis(*p.held_tilt_rad())
    assert math.degrees(math.acos(axis[2])) == pytest.approx(tg.MAX_TILT_DEG,
                                                            abs=1e-6)


def test_bad_arrivals_are_ignored_and_parameters_validated():
    p = _pol(adaptive_tilt=True)
    for v in ((0.0, 0.0, 0.0), (1.0, 0.0, 500.0), (float('nan'), 0, -1),
              None, (0.0, -500.0), (), [-500.0]):
        assert p.observe_arrival(v) is False
    assert p.arrivals_seen == 0
    for kw in (dict(adaptive_prior_n=-1.0), dict(adaptive_max_step_deg=0.0),
               dict(adaptive_deadband_deg=float('nan'))):
        with pytest.raises(ValueError):
            _pol(adaptive_tilt=True, **kw)


def test_a_throw_during_a_returning_rest_is_never_planned():
    """I-LEVEL-5: the attitude moves only while RETURNING, and a Throw first
    seen then is BUSY (never planned from a slewing attitude)."""
    p = _pol(adaptive_tilt=True)
    p.opening_done()
    p.phase = hc.RETURNING
    evt = hc.HumanThrowEvt(track_id=3, flight_seq=0, revision=0,
                           landing_mm=(-50.0, 0.0, 830.0),
                           landing_vel_mm_s=V8, landing_time_s=11.0)
    d = p.on_event(evt, 10.0)
    assert d.kind == hc.IGNORE and d.reason == hc.BUSY


def test_the_attitude_line_names_the_adaptive_tilt():
    text = _pol(adaptive_tilt=True).attitude_text()
    assert text.startswith('Adaptive held Tilt (IDEA-34, I-LEVEL-5): prior '
                           '8.0 deg toward az 36 deg weighted 4 Throws')


def test_feeds_and_robot_throws_do_not_read_the_switch():
    for fn in (sc.compile_reload_wait, sc.compile_human_catch):
        params = inspect.signature(fn).parameters
        assert not any('adaptive' in k or 'colinear' in k for k in params)


def test_the_lob_line_carries_the_commanded_tilt_and_residual():
    line = hc.format_lob_line((7, 0), 'CAUGHT', cup_tilt_deg=8.04,
                              cup_res_deg=0.73)
    assert line.endswith('cup_tilt_deg=8.0 cup_res_deg=0.7')
    assert 'cup_' not in hc.format_lob_line((7, 0), 'CAUGHT')
    assert hc.cup_residual_deg((0.0, 0.0), (0.0, 0.0, -4000.0)) == 0.0
    assert hc.cup_residual_deg((0.0, 0.0), (0.0, 0.0, 0.0)) is None
    assert hc.tilt_deg_of(None) is None


def test_the_sim_gate_replays_lobs_in_order_with_the_seam_identity():
    """The adaptive arm of the sim gate: each CATCH holds the attitude the
    previous RETURN REST ended at, from that REST's own terminal, and plans
    at the Sitting limits."""
    lobs = g.load_lobs('sim/human_catch_lobs_2026-12-09.json')[:6]
    gate = g.HumanCatchGate(limits=g.SITTING_LIMITS, pretilt_deg=8.0,
                            pretilt_az_deg=36.0, adaptive=True)
    prev_ret_tilt = hc.held_tilt_rad(8.0, 36.0)
    for lob in lobs:
        r = gate.check(lob)
        assert r.att == prev_ret_tilt
        if r.ok:
            assert r.ret is not None and r.ret[0] == 'OK'
            assert r.step_deg is not None and r.step_deg <= 2.0 + 1e-9
            prev_ret_tilt = gate.policy.held_tilt_rad()
