"""The joined exchange Throw (I-EXCH-2, stage 2 of
``joined-throw-design.md``, 2026-12-13): a human_exchange lob's Catch commits
the Throw back as ONE CATCH-then-THROW Segment (the Columns fold), Dwell
0.70 s by default, a 0.40 s per-request SETTLE tail, rest at W; any refusal
falls back to the flown plain Catch + stand-still MAGAZINE Throw back.

Every planner number here is real ``executor.check_segment`` output at the
live Sitting limits (600 / 5200 / 200000 / 4500), the design probe's setup:
9 of 9 Catch-box cells admissible at Dwell 0.70 / 0.55 / 0.45 with the 0.40 s
tail, the W cell refused at Dwell 0.27."""
from __future__ import annotations

import math

import numpy as np
import pytest

from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg

W = (-50.0, 0.0)
_B = math.radians(33.0)
#: the design's Partner point: 650 mm from W at bearing 33 deg, z 1100
POINT = (W[0] + 650.0 * math.cos(_B), W[1] + 650.0 * math.sin(_B), 1100.0)
LIMITS = nom.sitting_limits(600.0, 5200.0, 200000.0, 4500.0)
CFG = sg.SegmentConfig(planner_mode='pose')


def _hx(**kw):
    kw.setdefault('point_xy_mm', POINT[:2])
    kw.setdefault('point_z_mm', POINT[2])
    # the bounds are measured from the release xy: the away-100 cell is
    # 750 mm from the point, so the box walk widens the far bound to keep
    # the planner verdict in view (the default 700 mm has its own test)
    kw.setdefault('bounds', xc.ExchangeBounds(point_max_mm=800.0))
    return xc.ExchangeConfig(joined=True, **kw)


def _walk(dwell, radii=nom.JOINED_RADII_MM, **kw):
    return nom.walk_joined_exchange(_hx(joined_dwell_s=dwell, **kw), W, LIMITS,
                                    nom._default_geom(), CFG, radii=radii)


# -- E/F: the nomination walker over the Catch box, real planner output -------

@pytest.mark.parametrize('dwell', [0.70, 0.55, 0.45])
def test_the_joined_plan_is_admissible_at_every_catch_box_cell(dwell):
    vs = _walk(dwell)
    assert len(vs) == 9
    bad = [v.line() for v in vs if not v.ok]
    assert not bad, bad
    assert min(v.margin for v in vs) > 0.0


def test_at_dwell_027_the_joined_plan_is_refused_with_the_planner_code():
    v, = _walk(0.27, radii=())
    assert not v.ok and v.code == xc.JOINED_PLAN
    assert 'the joined Segment is refused' in v.message


def test_without_the_040_s_tail_the_w_cell_falls_below_the_box():
    """The global 0.30 s tail: the W cell plans but sits under the
    admissible line (design probe: margin -0.018)."""
    v, = _walk(0.70, radii=(), joined_rest_tail_s=0.30)
    assert not v.ok and v.code == xc.JOINED_MARGIN and v.margin < 0.0


def test_the_default_far_bound_from_the_release_xy_refuses_the_away_cell():
    vs = nom.walk_joined_exchange(
        xc.ExchangeConfig(joined=True, point_xy_mm=POINT[:2],
                          point_z_mm=POINT[2]), W, LIMITS,
        nom._default_geom(), CFG, radii=(100.0,))
    by = {v.site: v for v in vs}
    assert by['away 100'].code == xc.POINT_TOO_FAR
    assert 'release xy' in by['away 100'].message
    assert all(by[k].ok for k in ('W', 'toward 100', 'left 100', 'right 100'))


# -- B: the terminal the executor builds ---------------------------------------

def _skill(land_xy=W, lead=0.62, dwell=0.70, tail=0.40, **kw):
    land = np.array([land_xy[0], land_xy[1], 830.0])
    vel = nom._joined_lob_vel(POINT, land_xy)
    pt = xc.joined_point_throw(land, 100.0 + lead, POINT, 1.0, dwell, W, tail)
    return sc.compile_human_catch(land, vel, 100.0 + lead, 100.0, 0.05,
                                  point_throw=pt, **kw).skills[0], vel


def test_the_release_rides_the_caught_xy_and_a_reaim_keeps_the_rest_frozen():
    sk, vel = _skill()
    assert sk.receive_tilt == (0.0, 0.0) and sk.then_throw is None
    for xy in (W, (-20.0, 15.0)):     # the claim, then a re-aim
        lan = ex.Landing(pos_mm=np.array([xy[0], xy[1], 830.0]), vel_mm_s=vel,
                         t_land_abs_s=100.62)
        t = ex.joined_exchange_terminal(sk, lan)
        tt = t.then_throw
        assert tuple(tt.site_mm[:2]) == xy and tt.site_mm[2] == 860.0
        assert tt.t_release_s == pytest.approx(100.62 + 0.70, abs=1e-12)
        assert tuple(tt.target_mm) == POINT
        assert tuple(t.rest_site_mm) == (W[0], W[1], xc.st.REST_CUP_Z_MM)
        assert t.rest_tail_s == 0.40 and t.receive_tilt == (0.0, 0.0)
    assert ex.catch_rest_site_mm(sk, np.array([0.0, 0.0, 830.0]))[0] == W[0]


def test_a_joined_throw_on_a_held_tilt_catch_is_refused_by_name():
    with pytest.raises(ValueError, match='point_throw'):
        _skill(fixed_tilt=(0.05, 0.0))


# -- D: I-EXCH-2, one verdict listing every reason ------------------------------

class _Check:
    def __init__(self, planned, margin, code='OK', message=''):
        self.planned, self.margin, self.code, self.message = \
            planned, margin, code, message


def test_i_exch_2_the_verdict_lists_every_reason_at_once():
    far = (POINT[0] - 400.0, POINT[1] - 600.0)      # > 700 mm from the point
    r = xc.joined_refusals(far, POINT, 1.0, tilted=True,
                           check=_Check(False, float('nan'), 'LIMIT_JERK'))
    assert [c for c, _ in r] == [xc.JOINED_TILTED, xc.POINT_TOO_FAR,
                                 xc.JOINED_PLAN]
    m = xc.joined_refusals(W, POINT, 1.0, check=_Check(True, -0.01))
    assert [c for c, _ in m] == [xc.JOINED_MARGIN]
    assert [c for c, _ in xc.joined_refusals(W, POINT, 1.0)] == \
        [xc.JOINED_UNCHECKED]
    assert xc.joined_refusals(W, POINT, 1.0, check=_Check(True, 0.2)) == ()


# -- C: the policy's joined states ----------------------------------------------

def _evt():
    vel = tuple(float(v) for v in nom._joined_lob_vel(POINT, W))
    return hc.HumanThrowEvt(track_id=1, flight_seq=0, revision=0,
                            landing_mm=(W[0], W[1], 830.0),
                            landing_vel_mm_s=vel, landing_time_s=10.62,
                            fit_age_s=0.0, final=False)


def _claimed(**hx):
    p = hc.HumanCatchPolicy(home_xy_mm=W, plan_lead_s=math.inf,
                            exchange=_hx(**hx))
    p.opening_done()
    d = p.on_event(_evt(), 10.0)
    assert d.kind == hc.PLAN and p.phase == hc.CATCHING
    return p, d


def test_the_joined_claim_freezes_a_point_that_holds_this_lobs_origin():
    p, d = _claimed()
    assert p.partner.n == 1          # recorded at the claim, not at done
    j = p.begin_joined(d.evt)
    assert j.ok and p.phase == hc.CATCHING
    assert j.point_throw.t_release_abs_s == pytest.approx(10.62 + 0.70)
    p.joined_checked(d.key, _Check(True, 0.3))
    assert p.phase == hc.JOINED and p.joined_planned == 1
    p.joined_installed(10.07)
    assert p._own_window[0] == 10.07 and p._own_window[1] > 10.62 + 0.70


@pytest.mark.parametrize('code, caught, tag', [
    ('COMPLETED', True, 'JOINED_THROWN'),
    ('MISSED_CATCH', False, 'JOINED_EMPTY')])
def test_a_joined_lob_ends_at_w_caught_or_with_an_empty_stroke(code, caught,
                                                              tag):
    p, d = _claimed()
    p.begin_joined(d.evt)
    p.joined_checked(d.key, _Check(True, 0.3))
    out = p.on_executor_done(code, moved=True, caught=caught, ready_at_w=True)
    assert out.next == hc.TO_WAITING and out.reason == tag
    assert p.phase == hc.WAITING
    assert (p.joined_caught, p.empty_strokes) == ((1, 0) if caught else (0, 1))
    assert p.partner.n == 1          # never recorded twice


def test_a_refused_joined_check_falls_back_to_the_flown_path():
    p, d = _claimed()
    p.begin_joined(d.evt)
    j = p.joined_checked(d.key, _Check(False, float('nan'), 'HAND_LIMIT_C2'))
    assert not j.ok and p.phase == hc.CATCHING and p.current_joined is None
    assert 'HUMAN-EXCHANGE-JOINED-REFUSED' in p.joined_fallbacks[-1][1]
    out = p.on_executor_done('COMPLETED', moved=True, caught=True)
    assert out.next == hc.TO_HOLDING        # then rule H's MAGAZINE, as flown


def test_a_joined_install_refused_with_nothing_moved_plans_the_plain_catch():
    p, d = _claimed()
    p.begin_joined(d.evt)
    p.joined_checked(d.key, _Check(True, 0.3))
    out = p.on_executor_done('LIMIT_JERK', moved=False)
    assert out.next == hc.TO_PLAIN and p.phase == hc.CATCHING


def test_joined_off_keeps_the_origin_at_done_as_flown():
    p = hc.HumanCatchPolicy(home_xy_mm=W, plan_lead_s=math.inf,
                            exchange=xc.ExchangeConfig())
    p.opening_done()
    p.on_event(_evt(), 10.0)
    assert not p.joined_mode and p.partner.n == 0
    with pytest.raises(ValueError):
        p.begin_joined(_evt())
