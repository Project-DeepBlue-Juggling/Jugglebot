"""BUG-223: a Splice's seam Hand rate is C2 against the Knots either side of it.

``unified_cycle._seam_velocity`` re-derives the seam Knot's rate of a
truncated-head Splice (I-PLAN-10 / I-PLAN-11).  The pose channels come out of
a 3-Knot ``decompose`` window bit for bit; the Hand did not, because since
BUG-146 a tilted series' interior Hand rates are a clamped cubic spline, which
a window whose ends are pinned to one-sided differences only approximates.
``validate_cycle`` Pass 5 rebuilds each span as a Hermite cubic from the
plan's (position, rate), so the miss became a Hand knot-acceleration step of
320 x the rate error at the seam.

Measured 2026-12-15 (``/tmp/probe_bug223b.py``, uncommitted): a level REST
spliced at every Knot of an aimed THROW (Apex 1.5 m, window 0.6 s, Level-rest
seed at the columns Site W, pose planner, the PWAY-11 P4 Sitting limits) at
7 / 9 / 11 deg.  On main the seam carried up to 3.39 rev/s^2 of Hand step
(7 deg, Knot 29) and 2 / 1 / 4 Splices (Knots 27-28 / 27 / 27-30) were
refused ``HAND_LIMIT_C2``; with the seam rate the spline over the three
joined Hand Knots, ends pinned to the rates those Knots carry, the step at
the seam is float noise and all of them are accepted in that sweep (this
file pins six cases of it).

Unmarked and parallel-safe: pure planner code, no filesystem, no ports.
"""
from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as st
from jugglebot.motion.trajectory import feasibility as fz

from tests.motion.test_hand_drop_rate_c2 import (_d_for_tilt, _hermite_jump,
                                                _sitting_limits, _throw)

APEX_M = 1.5
#: Below this a Hand knot-acceleration step is float noise (rev/s^2).
#: The gate's tolerance is 4.5 (1e-3 x the 4500 rev/s^2 Sitting Hand limit).
SEAM_C2_NOISE = 1e-6
#: Tail length per Tilt, as ``test_hand_drop_rate_c2`` flies them.
TAIL_S = {7.0: 0.30, 9.0: 0.30, 11.0: 0.40}


@pytest.fixture(scope='module')
def limits():
    return _sitting_limits()


@pytest.fixture(scope='module')
def geom():
    return StewartGeometry()


_THROWS = {}


def _aimed_throw(tilt_deg, limits, geom):
    if tilt_deg not in _THROWS:
        seed, term, got = _throw(APEX_M, _d_for_tilt(APEX_M, tilt_deg), 0.0, 0.6)
        assert got == pytest.approx(tilt_deg, abs=0.01)
        cfg = sg.SegmentConfig(planner_mode='pose', rest_tail_s=TAIL_S[tilt_deg])
        _THROWS[tilt_deg] = sg.plan_segment(sg.THROW, seed, term, cfg, limits,
                                            geom)
    return _THROWS[tilt_deg]


def _rest_from(plan, meta, k_s, limits, geom):
    """An empty level REST back to Site W, planned from Knot ``k_s``."""
    site = st.Site('W', np.array([-50.0, 0.0, st.CATCH_CUP_Z_MM]))
    term = sg.RestTerminal(rest_site_mm=site.rest_site_mm(), t_rest_s=0.6,
                           holds_ball=False)
    return sg.plan_segment(sg.REST, uc.state_at_knot(plan, meta, k_s), term,
                           sg.SegmentConfig(planner_mode='pose'), limits, geom)


#: (Tilt deg, splice Knot): each refused HAND_LIMIT_C2 on main, plus 7 deg
#: Knot 29, accepted on main with the sweep's largest seam step (3.39 rev/s^2).
CASES = [(7.0, 27), (7.0, 28), (7.0, 29), (9.0, 27), (11.0, 27), (11.0, 30)]


@pytest.mark.parametrize('tilt_deg, k_s', CASES)
def test_a_rest_spliced_into_a_throws_tilt_slew_is_hand_c2_at_the_seam(
        tilt_deg, k_s, limits, geom):
    """The Splice is accepted, its Hand is C2 at the seam to float noise, the
    head and the seam position are untouched, and the pose rate at the seam
    is still the 3-Knot window's, bit for bit."""
    throw = _aimed_throw(tilt_deg, limits, geom)
    plan, meta = throw.plan, throw.meta
    tail = _rest_from(plan, meta, k_s, limits, geom)
    try:
        spliced, new_meta = uc.splice_at(plan, meta, k_s, tail.plan, tail.meta,
                                         limits, geom)
    except uc.CycleInfeasible as exc:
        pytest.fail(f'{tilt_deg} deg, k_s {k_s}: splice refused: {exc}')
    assert new_meta.report.ok, new_meta.report.reasons

    jump = _hermite_jump(spliced.hand_rev, spliced.hand_vel_rps)
    assert abs(float(jump[k_s - 1])) < SEAM_C2_NOISE
    # The neighbours stay inside the gate's tolerance (they are re-gated).
    rep = fz.validate_cycle(spliced, limits, geom)
    assert rep.code == fz.OK, rep.reasons

    # Nothing the wire has read moves, and the seam position is pinned.
    assert np.array_equal(spliced.pose[:k_s + 1], plan.pose[:k_s + 1])
    assert np.array_equal(spliced.hand_rev[:k_s + 1], plan.hand_rev[:k_s + 1])
    assert np.array_equal(spliced.pose_vel[:k_s], plan.pose_vel[:k_s])
    assert np.array_equal(spliced.hand_vel_rps[:k_s], plan.hand_vel_rps[:k_s])
    # The pose channels are the window's re-derivation, unchanged by BUG-223.
    window_pv, _hv = uc._seam_velocity(new_meta.cup_plan, new_meta.tilts, k_s,
                                       limits)
    assert np.array_equal(spliced.pose_vel[k_s], window_pv)


def test_a_level_series_keeps_the_windows_hand_rate_bit_for_bit(limits, geom):
    """A level joined series has no spline in ``decompose``, so the window's
    analytic Hand rate is already the series value: ``hand_nbrs`` must not
    move it, not even by float noise."""
    throw = _aimed_throw(7.0, limits, geom)
    meta = throw.meta
    k_s = 20
    level = np.zeros_like(np.asarray(meta.tilts, dtype=float))
    plain = uc._seam_velocity(meta.cup_plan, level, k_s, limits)
    nbrs = ((0.0, 1.0, 5.0), (3.0, -3.0))   # anything: it must be ignored
    got = uc._seam_velocity(meta.cup_plan, level, k_s, limits, hand_nbrs=nbrs)
    assert np.array_equal(got[0], plain[0])
    assert got[1] == plain[1]


def _tilted_nbrs(throw, k_s):
    """``hand_nbrs`` as ``extend`` builds them at ``k_s``, but with the
    outer neighbours' rates moved so the clamped spline's seam rate differs
    from the window's."""
    plan = throw.plan
    p3 = (plan.hand_rev[k_s - 1], plan.hand_rev[k_s], plan.hand_rev[k_s + 1])
    rates = (plan.hand_vel_rps[k_s - 1] + 0.5, plan.hand_vel_rps[k_s + 1] - 0.5)
    return (p3, rates)


def test_a_saturated_seam_knot_keeps_the_windows_hand_rate_bit_for_bit(
        limits, geom, monkeypatch):
    """A seam Knot whose Hand stroke is at its clamp in the window keeps the
    window's rate: a spline through it would ask for a rate the clamped
    position cannot carry.  ``cr.decompose`` is monkeypatched so the window's
    ``slider_saturated[1]`` is True (no aimed Throw saturates the stroke at a
    seam Knot inside the Sitting limits); the control call with saturation
    left False proves the spline path WOULD have moved the rate, so only the
    guard keeps it."""
    throw = _aimed_throw(7.0, limits, geom)
    meta = throw.meta
    k_s = 28
    tilts = np.asarray(meta.tilts, dtype=float)
    assert np.any(tilts != 0.0)
    nbrs = _tilted_nbrs(throw, k_s)

    real_decompose = uc.cr.decompose
    force = {'sat': True}

    def decompose(*a, **kw):
        out = real_decompose(*a, **kw)
        sat = np.array(out.slider_saturated, dtype=bool)
        sat[1] = force['sat']
        return dataclasses.replace(out, slider_saturated=sat)

    monkeypatch.setattr(uc.cr, 'decompose', decompose)

    plain = uc._seam_velocity(meta.cup_plan, tilts, k_s, limits)
    got = uc._seam_velocity(meta.cup_plan, tilts, k_s, limits, hand_nbrs=nbrs)
    assert np.array_equal(got[0], plain[0])
    assert got[1] == plain[1]

    # Control: not saturated, the same call takes the spline path and moves it.
    force['sat'] = False
    moved = uc._seam_velocity(meta.cup_plan, tilts, k_s, limits,
                              hand_nbrs=nbrs)
    assert abs(moved[1] - plain[1]) > 1e-6


def test_a_declared_release_step_seam_gets_no_hand_nbrs(limits, geom,
                                                        monkeypatch):
    """C-HAND-5: at a seam on a declared release step the Hand step is the
    brake, so ``extend`` passes ``hand_nbrs=None`` and the seam keeps the
    window's rate.  ``_seam_is_release_step`` is forced True by monkeypatch on
    a tilted Splice that otherwise WOULD get ``hand_nbrs`` (the control run,
    asserted non-None); ``_seam_velocity`` is spied on for its ``hand_nbrs``
    kwarg and the seam Hand rate is compared to the ``hand_nbrs=None`` call."""
    throw = _aimed_throw(7.0, limits, geom)
    plan, meta = throw.plan, throw.meta
    k_s = 28
    tail = _rest_from(plan, meta, k_s, limits, geom)

    seen = []
    real_sv = uc._seam_velocity

    def spy(*a, **kw):
        seen.append(kw.get('hand_nbrs'))
        return real_sv(*a, **kw)

    monkeypatch.setattr(uc, '_seam_velocity', spy)

    # Control: the real, unforced Splice passes a non-None hand_nbrs.
    uc.splice_at(plan, meta, k_s, tail.plan, tail.meta, limits, geom)
    assert seen and seen[-1] is not None
    seen.clear()

    monkeypatch.setattr(uc, '_seam_is_release_step', lambda m, n: True)
    try:
        spliced, new_meta = uc.splice_at(plan, meta, k_s, tail.plan, tail.meta,
                                         limits, geom)
    except uc.CycleInfeasible:
        # Deliberately tolerated: the step is forged, so the gate may refuse
        # it, and that refusal is not what this test pins.  The spy assertion
        # below is the guard pin and runs either way; the rate equality is a
        # second check that runs whenever the Splice is accepted (it is, as
        # of 2026-12-16).
        spliced = None
    assert seen == [None]
    if spliced is not None:
        _pv, window_hv = real_sv(new_meta.cup_plan, new_meta.tilts, k_s,
                                 limits, hand_nbrs=None)
        assert spliced.hand_vel_rps[k_s] == window_hv
