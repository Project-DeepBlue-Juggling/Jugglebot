"""``human_exchange`` (PWAY-11 P4, U1): the Throw back's pure pieces
(``motion/skills/exchange.py``) and its nomination (``nominate.walk_exchange``).

Probed 2026-12-11 (``nominate.default_limits()``, the generated launch
constants; W = (-50, 0); the default Partner point (340, 225, 1100) mm, 450 mm
from W at bearing 30 deg; Apex 1.0 m above the Catch plane; release 1.25 s
after the install, i.e. 1.025 s after the MAGAZINE's origin; was 1.15 s until
the audit of 2026-12-12, which left a live install 24 ms of slack), the five
seeds:

    seed                  code  margin (binding)
    W                     OK    0.826 (vel)
    corner (+150, +150)   OK    0.517 (vel)
    corner (+150, -150)   OK    0.413 (vel)
    corner (-150, +150)   OK    0.493 (vel)
    corner (-150, -150)   OK    0.598 (vel)

release Tilt 7.08 deg, flight 0.831 s, arrival 3.82 m/s, release 1.0133 s after
the origin (the shape's earliest plus four whole knots of wait),
Catch-to-release 1.888 s (re-run 2026-12-12 at the 1.25 s lead: the seeds'
margins did not move).  At Apex 0.6 the
same point is refused MAGAZINE_TILT from every seed (12.64 deg).  Every
in-bounds point at Apex 1.0 (300 and 700 mm, nine bearings, z 800 and 1300)
planned from all five seeds, worst margin 0.289 (700 mm, bearing 135, z 1300,
Tilt 11.72 deg).
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import magazine_throw as mt
from jugglebot.motion.skills import nominate as nm
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import sites as st

W = np.array([-50.0, 0.0])
G = xc.G_MM_S2


def _hx(**kw):
    return dataclasses.replace(xc.ExchangeConfig(), **kw)


@pytest.fixture(scope='module')
def default_report():
    return nm.nominate(nm.NominationConfig('human_exchange', 1.0, 0.0, 0.0))


def test_the_default_is_nominated_with_its_figures(default_report):
    rep = default_report
    assert rep.ok, rep.refusals
    mags = [v for v in rep.verdicts if v.kind == mt.MAGAZINE]
    assert [v.site for v in mags] == [
        'W', 'corner (+150, +150)', 'corner (+150, -150)',
        'corner (-150, +150)', 'corner (-150, -150)']
    assert all(v.ok and v.margin > 0.3 for v in mags)
    x = rep.exchange
    assert x.point_mm == (340.0, 225.0, 1100.0)
    assert x.distance_mm == pytest.approx(450.0, abs=0.5)
    assert x.bearing_deg == pytest.approx(30.0, abs=0.1)
    assert x.tilt_deg == pytest.approx(7.08, abs=0.05)
    assert x.flight_s == pytest.approx(0.8307, abs=1e-3)
    assert x.arrival_mm_s == pytest.approx(3820.0, abs=20.0)
    assert x.margin == pytest.approx(0.413, abs=0.02)
    assert x.worst_seed == 'corner (+150, -150)'
    assert x.catch_to_release_s == pytest.approx(1.888, abs=0.002)
    text = rep.summary()
    for part in ('Partner point (340, 225, 1100) mm', '450 mm from W',
                 'bearing 30 deg', 'release Tilt 7.08 deg', 'flight 0.831 s',
                 'Apex 1.00 m', 'Leg margin 0.413', 'Catch-to-release 1.888 s'):
        assert part in text, (part, text)


def test_human_exchange_is_nominated_and_not_searched(default_report):
    assert 'human_exchange' in nm.NOMINATED_PATTERNS
    assert default_report.search_done is False


def test_a_held_tilt_is_refused_under_this_label():
    rep = nm.nominate(nm.NominationConfig('human_exchange', 1.0, 0.0, 0.0,
                                          hc_tilt_deg=5.0))
    assert not rep.ok and rep.refusals[0].startswith('COMPILE:')
    assert 'Level only' in rep.refusals[0]


def _walk(hx):
    counter = [0]
    vs, fig = nm.walk_exchange(hx, W, nm.default_limits(), nm._default_geom(),
                               counter=counter)
    return vs, fig, counter[0]


def test_the_tilt_ceiling_refuses_a_low_apex_from_every_seed():
    vs, _, n = _walk(_hx(apex_m=0.6))
    assert n == 5 and [v.code for v in vs] == [mt.MAGAZINE_TILT] * 5


@pytest.mark.parametrize('hx,code', [
    (dict(point_xy_mm=(250.0, 0.0)), xc.POINT_KEEPOUT),
    (dict(apex_m=1.3), xc.APEX_CAP),
    (dict(point_z_mm=1400.0), xc.POINT_Z),
    (dict(point_xy_mm=(700.0, 0.0)), xc.POINT_TOO_FAR),
])
def test_out_of_bounds_is_refused_by_name_before_any_plan(hx, code):
    vs, _, n = _walk(_hx(**hx))
    assert n == 0 and len(vs) == 1 and vs[0].code == code and not vs[0].ok


# -- the pure pieces ------------------------------------------------------------

def _lob(origin_xy, z0, vel0):
    vz = vel0[2]
    t = (vz + math.sqrt(vz * vz + 2.0 * G * (z0 - 830.0))) / G
    return xc.LobFit((origin_xy[0] + vel0[0] * t, origin_xy[1] + vel0[1] * t,
                      830.0), (vel0[0], vel0[1], vz - G * t))


def test_the_origin_is_the_ascending_crossing_of_the_release_height():
    fit = _lob((400.0, 250.0), 1100.0, (-700.0, -400.0, 3500.0))
    np.testing.assert_allclose(xc.lob_origin_xy(fit, 1100.0), (400.0, 250.0),
                               atol=1e-6)
    # higher on the same parabola: still the ascending side (closer to the
    # origin than the descending one would be)
    o2 = xc.lob_origin_xy(fit, 1300.0)
    assert np.hypot(*(o2 - (400.0, 250.0))) < np.hypot(
        *(o2 - np.asarray(fit.landing_mm[:2])))
    # a lob whose Apex is below the height has no origin there
    assert xc.lob_origin_xy(fit, 5000.0) is None
    assert xc.lob_origin_xy(xc.LobFit((0.0, 0.0, 830.0),
                                      (float('nan'), 0.0, -1.0)), 1100.0) is None


def test_the_horizontal_gravity_term_is_applied_when_given():
    fit = _lob((400.0, 250.0), 1100.0, (-700.0, -400.0, 3500.0))
    o = xc.lob_origin_xy(fit, 1100.0, g_xy_mmps2=(100.0, 0.0))
    assert o[0] > 400.0 + 1.0 and o[1] == pytest.approx(250.0)


def test_the_partner_point_is_the_default_then_the_mean_of_the_last_n():
    est = xc.PartnerPointEstimator((340.0, 225.0), 1100.0, mean_n=2)
    np.testing.assert_allclose(est.point_mm(), (340.0, 225.0, 1100.0))
    est.add(None)
    assert est.n == 0
    est.add((400.0, 200.0))
    np.testing.assert_allclose(est.point_mm(), (400.0, 200.0, 1100.0))
    est.add((300.0, 300.0))
    est.add((500.0, 100.0))
    np.testing.assert_allclose(est.point_mm(), (400.0, 200.0, 1100.0))
    frozen = est.point_mm()
    est.add((0.0, 0.0))
    np.testing.assert_allclose(frozen, (400.0, 200.0, 1100.0))


@pytest.mark.parametrize('point,apex,code', [
    ((340.0, 225.0, 1100.0), 1.0, None),
    ((340.0, 225.0, 1100.0), float('nan'), xc.POINT_INPUT),
    ((340.0, 225.0, 1100.0), 1.21, xc.APEX_CAP),
    ((340.0, 225.0, 1100.0), 0.2, xc.APEX_LOW),
    ((340.0, 225.0, 799.0), 1.0, xc.POINT_Z),
    ((340.0, 225.0, 1301.0), 1.0, xc.POINT_Z),
    ((-50.0, 299.0, 1100.0), 1.0, xc.POINT_TOO_NEAR),
    ((651.0, 0.0, 1100.0), 1.0, xc.POINT_TOO_FAR),
    ((-50.0, 300.0, 1100.0), 1.0, None),   # 300 from W, 150 out: inclusive
    ((-50.0, 301.0, 1100.0), 1.0, None),                # 151 mm outside the box
    ((-50.0, -299.5, 1100.0), 1.0, xc.POINT_TOO_NEAR),
    ((299.0, 0.0, 1100.0), 1.0, xc.POINT_KEEPOUT),      # 349 mm from W, 149 out
])
def test_the_bounds_check_names_each_bound(point, apex, code):
    got = xc.partner_point_refusal(point, W, apex)
    assert (got and got[0]) == code or (got is None and code is None), got
    if got is not None:
        assert 'Partner point' in got[1]


def test_the_shortest_catch_to_release_and_the_release_lead_default():
    """Decision 4: verdict close 0.50 + a tick + Dwell 0.10 + a tick +
    install lead 0.225 + the shape's earliest release 0.9133 = 1.788 s is
    the design's floor; the release lead adds the grid snap and the latency
    budget (1.25 s, release 1.025 s after the origin), and the node's
    Catch-to-release follows it: 1.900 s at the requested release."""
    assert ex.MISSED_CATCH_CLOSE_AFTER_LANDING_S == 0.50
    assert sc.install_lead_s(mt.MAGAZINE) == sc.LEAD_S == 0.225
    assert xc.INSTALL_GRID_SNAP_S == pytest.approx(sc.LEAD_S / sc.LEAD_KNOTS)
    lead = (sc.LEAD_S + xc.T_RELEASE_MIN_S + xc.INSTALL_GRID_SNAP_S
            + xc.INSTALL_LATENCY_BUDGET_S)
    assert xc.SHORTEST_RELEASE_LEAD_S == pytest.approx(
        math.ceil(lead / 0.025) * 0.025) == pytest.approx(1.25)
    assert xc.ExchangeConfig().release_lead_s == xc.SHORTEST_RELEASE_LEAD_S
    assert xc.shortest_catch_to_release_s(xc.T_RELEASE_MIN_S, 0.1) == \
        pytest.approx(1.7883, abs=1e-4)
    assert xc.shortest_catch_to_release_s(
        xc.SHORTEST_RELEASE_LEAD_S - sc.LEAD_S, 0.1) == \
        pytest.approx(1.9000, abs=1e-4)


@pytest.mark.parametrize('late_s, plans', [
    (0.0, True), (0.040, True), (0.080, True), (0.120, True),
    (0.125, False), (0.150, False)])
def test_the_release_lead_survives_a_late_receipt(late_s, plans):
    """Audit 2026-12-12: the install's release is ``now + release_lead_s``
    but ``trajectory_node`` plans from its own receipt time, snapped UP to
    the grid, + LEAD_S, so the release arrives ``late_s`` (latency + snap)
    nearer the origin.  At the 1.25 s lead it still plans 40 and 80 ms late
    (and 120 ms); past 124 ms (``T_RELEASE_MIN_S - h/2`` = 0.9008 s after
    the origin) it is refused MAGAZINE_WINDOW and the Ball is held.  At the
    old 1.15 s lead the edge was 24 ms."""
    seed = nm.rest_state(np.array([-50.0, 0.0, st.REST_CUP_Z_MM]))
    rel = np.array([-50.0, 0.0, 860.0])
    lim = nm.default_limits()
    t_rel = xc.SHORTEST_RELEASE_LEAD_S - sc.LEAD_S - late_s
    term = xc.exchange_terminal(rel, (340.0, 225.0, 1100.0), 1.0, t_rel)
    if plans:
        seg = mt.plan_magazine(seed, term, None, lim, nm._default_geom())
        assert seg.event_t_s >= xc.T_RELEASE_MIN_S - 1e-6
    else:
        with pytest.raises(Exception) as ei:
            mt.design_magazine(seed, term, lim)
        assert ei.value.code == mt.MAGAZINE_WINDOW


def test_t_release_min_is_the_shapes_earliest_release():
    """``T_RELEASE_MIN_S`` against ``design_magazine``: a request at it plans,
    a request one knot earlier is refused MAGAZINE_WINDOW."""
    seed = nm.rest_state(np.array([-50.0, 0.0, st.REST_CUP_Z_MM]))
    rel = np.array([-50.0, 0.0, 860.0])
    lim = nm.default_limits()
    term = xc.exchange_terminal(rel, (340.0, 225.0, 1100.0), 1.0,
                                xc.T_RELEASE_MIN_S)
    d = mt.design_magazine(seed, term, lim)
    assert d.t_release_s == pytest.approx(xc.T_RELEASE_MIN_S, abs=1e-4)
    early = dataclasses.replace(term, t_release_s=xc.T_RELEASE_MIN_S - 0.025)
    with pytest.raises(Exception) as ei:
        mt.design_magazine(seed, early, lim)
    assert ei.value.code == mt.MAGAZINE_WINDOW
