"""3B2H chained exchange (``ExchangeConfig.chained``, 2026-12-14; study
``3b2h-study.md`` sections 1.4, 2 and 4; INVARIANTS I-EXCH-5).

Pure policy and geometry: the chain's plan-instant table, the policy's
claim/decline rules in phase JOINED, the chained Catch's verdict-window
open, and the lateral separation offsets.  With the switch off every path is
today's (the existing ``test_joined_exchange.py`` and
``test_skills_human_catch_policy.py`` pin that, untouched).

The table values (Delta 0.45 -> L* 0.635, Delta 0.525 -> 0.675, max 0.60,
slack one tick) come from the study's COMPUTED T1 cells (``study/grid4.py`` /
``study/ss.py``, two-step plain-then-upgrade, latency 0.115 s) and a probe of
this branch at W on 2026-12-14 (the same chain: B's plain Catch + joined
upgrade, then C's plain Catch planned at lead L and its upgrade, every solve
charged 0.115 s): OK at L 0.61 / 0.635 (Delta 0.45, 0.50) and 0.65 / 0.675
(Delta 0.55, 0.60), refused UPGRADE-LEAD at L 0.59 and 0.57.  The real-planner
pin is :func:`test_the_policy_instant_plans_on_the_real_planner_at_w`.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import schedule as sc

W = (-50.0, 0.0)
_B = math.radians(33.0)
POINT = (W[0] + 650.0 * math.cos(_B), W[1] + 650.0 * math.sin(_B), 1100.0)
T_LAND_B = 10.62
DWELL = 0.45


def _hx(**kw):
    kw.setdefault('point_xy_mm', POINT[:2])
    kw.setdefault('point_z_mm', POINT[2])
    kw.setdefault('joined', True)
    kw.setdefault('joined_dwell_s', DWELL)
    kw.setdefault('chained', True)
    kw.setdefault('own_throw_window', False)
    return xc.ExchangeConfig(**kw)


class _Check:
    def __init__(self, planned, margin, code='OK', message=''):
        self.planned, self.margin, self.code, self.message = \
            planned, margin, code, message


def _evt(track, t_land, revision=0, xy=W):
    vel = tuple(float(v) for v in nom._joined_lob_vel(POINT, np.array(xy)))
    return hc.HumanThrowEvt(track_id=track, flight_seq=0, revision=revision,
                            landing_mm=(xy[0], xy[1], 830.0),
                            landing_vel_mm_s=vel, landing_time_s=t_land,
                            fit_age_s=0.0, final=False)


def _joined(**hx):
    """A policy in phase JOINED: Ball B claimed, its joined Throw checked,
    released at T_LAND_B + DWELL."""
    p = hc.HumanCatchPolicy(home_xy_mm=W, plan_lead_s=math.inf,
                            exchange=_hx(**hx))
    p.opening_done()
    d = p.on_event(_evt(1, T_LAND_B), 10.0)
    assert d.kind == hc.PLAN
    assert p.begin_joined(d.evt).ok
    p.joined_checked(d.key, _Check(True, 0.3))
    assert p.phase == hc.JOINED
    return p, T_LAND_B + DWELL


# -- the configuration ----------------------------------------------------------

def test_chained_needs_the_joined_throw_and_the_identity_rule_alone():
    with pytest.raises(ValueError, match='joined'):
        xc.ExchangeConfig(chained=True, own_throw_window=False)
    with pytest.raises(ValueError, match='own_throw_window'):
        xc.ExchangeConfig(chained=True, joined=True)
    assert xc.ExchangeConfig(chained=True, joined=True,
                             own_throw_window=False).chained
    # defaults: off, and the lateral offsets are 0 (today)
    c = xc.ExchangeConfig()
    assert not c.chained and c.release_lateral_mm == 0.0 \
        and c.aim_lateral_mm == 0.0


@pytest.mark.parametrize('kw', [dict(release_lateral_mm=61.0),
                                dict(aim_lateral_mm=-551.0),
                                dict(release_lateral_mm=math.nan)])
def test_the_lateral_offsets_are_bounded(kw):
    with pytest.raises(ValueError, match='lateral'):
        xc.ExchangeConfig(**kw)


@pytest.mark.parametrize('delta, lead', [
    (0.44, None), (0.45, 0.635), (0.50, 0.635), (0.5249, 0.635),
    (0.525, 0.675), (0.60, 0.675), (0.6001, None), (math.nan, None)])
def test_the_plan_lead_table_is_the_study_t1_band(delta, lead):
    assert xc.chain_plan_lead_s(delta, _hx()) == lead


@pytest.mark.parametrize('kw', [
    dict(chain_lead_table=((0.50, 0.62), (0.45, 0.66))),   # not ascending
    dict(chain_lead_table=((0.50, 0.62),)),                # min not covered
    dict(chain_lead_table=((0.45, 0.0),)),                 # lead not > 0
    dict(chain_delta_max_s=0.40)])                         # max < min
def test_a_malformed_chain_config_is_refused_at_construction(kw):
    with pytest.raises(ValueError, match='chain_lead_table'):
        _hx(**kw)


def test_the_chain_window_open_is_the_executors_release_anchor():
    assert xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S == \
        ex.MISSED_CATCH_OPEN_AFTER_RELEASE_S


# -- the policy in phase JOINED ---------------------------------------------------

def test_switch_off_a_lob_during_joined_is_busy_as_today():
    p, _t = _joined(chained=False)
    d = p.on_event(_evt(2, 11.6), 11.0)
    assert d.reason == hc.BUSY and p.pending is None


def test_a_lob_touching_down_too_soon_after_the_release_is_declined_by_name():
    p, t_rel = _joined()
    d = p.on_event(_evt(2, t_rel + 0.40), t_rel + 0.40 - 0.68)
    assert d.kind == hc.IGNORE and d.reason == xc.CHAIN_TOO_EARLY
    assert '0.400 s after the release' in d.log and '0.450 s' in d.log
    assert p.chain_declines[xc.CHAIN_TOO_EARLY] == 1
    # final for the key: a later revision is KEY_DECLINED
    d2 = p.on_event(_evt(2, t_rel + 0.50, revision=1), t_rel - 0.2)
    assert d2.reason == hc.KEY_DECLINED and p.phase == hc.JOINED


def test_the_chained_claim_is_made_at_the_plan_instant_with_caught_evidence():
    p, t_rel = _joined()
    t_c = t_rel + 0.50                     # Delta 0.50 -> L* 0.62
    d = p.on_event(_evt(2, t_c), t_c - 0.68)
    assert d.kind == hc.PENDING and p.pending is not None
    assert 'HUMAN-EXCHANGE-CHAIN-PENDING' in d.log and 'lead 0.635' in d.log
    # a second lob while one is held: BUSY, as today
    assert p.on_event(_evt(3, t_c + 0.3), t_c - 0.6).reason == hc.BUSY
    assert p.poll(t_c - 0.64, prev_caught=True) is None     # not yet
    d = p.poll(t_c - 0.62, prev_caught=True)
    assert d.kind == hc.PLAN and d.chained
    assert d.window_open_abs_s == pytest.approx(t_rel + 0.10)
    assert 'HUMAN-EXCHANGE-CHAINED' in d.log
    assert p.phase == hc.CATCHING and p.claimed_key == (2, 0)
    assert (p.joined_caught, p.chained_planned) == (1, 1)
    assert p.current_joined is None
    # C's own joined Throw is frozen exactly as any lob's
    j = p.begin_joined(d.evt)
    assert j.ok and j.point_throw.t_release_abs_s == pytest.approx(t_c + DWELL)


def test_the_latest_revision_decides_delta_at_the_plan_instant():
    p, t_rel = _joined()
    p.on_event(_evt(2, t_rel + 0.56), t_rel + 0.56 - 0.70)   # L* 0.675
    p.on_event(_evt(2, t_rel + 0.42, revision=1), t_rel - 0.25)
    d = p.poll(t_rel - 0.25, prev_caught=True)
    assert d.reason == xc.CHAIN_TOO_EARLY and p.pending is None


@pytest.mark.parametrize('caught', [None, False])
def test_no_chain_on_a_ball_without_caught_evidence(caught):
    p, t_rel = _joined()
    t_c = t_rel + 0.46
    p.on_event(_evt(2, t_c), t_c - 0.68)
    d = p.poll(t_c - 0.62, prev_caught=caught)
    assert d.kind == hc.IGNORE and d.reason == xc.CHAIN_NOT_OPEN
    assert p.phase == hc.JOINED and p.joined_caught == 0


def test_a_passed_plan_instant_is_declined_never_planned_late():
    # what the node does today (FINDING): its first poll comes at B's
    # executor retire, about the release + 0.15 s
    p, t_rel = _joined()
    t_c = t_rel + 0.50
    p.on_event(_evt(2, t_c), t_c - 0.68)
    d = p.poll(t_rel + 0.15, prev_caught=True)
    assert d.reason == xc.CHAIN_MISSED_INSTANT and p.phase == hc.JOINED
    assert 'has passed' in d.log


def test_a_late_lob_is_held_for_the_ordinary_waiting_path():
    p, t_rel = _joined()
    t_c = t_rel + 1.40                     # past chain_delta_max_s
    d = p.on_event(_evt(2, t_c), t_c - 0.80)
    assert d.kind == hc.PENDING and 'ordinary lob' in d.log
    assert p.poll(t_c - 0.62, prev_caught=True) is None   # never chained
    out = p.on_executor_done('COMPLETED', True, caught=True, ready_at_w=True)
    assert out.next == hc.TO_WAITING
    d = p.poll(t_c - 0.60)                 # today's WAITING poll
    assert d.kind == hc.PLAN and not d.chained and d.window_open_abs_s is None


# -- the chained Catch's verdict window (I-CATCH-10) --------------------------------

def test_the_chained_catch_window_opens_after_the_previous_release():
    vel = (0.0, 0.0, -4000.0)
    today = sc.compile_human_catch((-50.0, 0.0, 830.0), vel, 20.0, 19.38, 0.05)
    assert today.skills[0].catch_open_abs_s == pytest.approx(19.38)
    ch = sc.compile_human_catch((-50.0, 0.0, 830.0), vel, 20.0, 19.38, 0.05,
                                catch_open_abs_s=19.65)
    assert ch.skills[0].catch_open_abs_s == pytest.approx(19.65)
    # an open before the plan instant is the plan instant (never earlier)
    early = sc.compile_human_catch((-50.0, 0.0, 830.0), vel, 20.0, 19.38,
                                   0.05, catch_open_abs_s=19.0)
    assert early.skills[0].catch_open_abs_s == pytest.approx(19.38)
    with pytest.raises(ValueError, match='catch_open_abs_s'):
        sc.compile_human_catch((-50.0, 0.0, 830.0), vel, 20.0, 19.38, 0.05,
                               catch_open_abs_s=20.0)


# -- lateral separation -----------------------------------------------------------

def test_zero_offsets_are_todays_geometry_bit_for_bit():
    for land in ((-50.0, 0.0, 830.0), (120.0, -140.0, 830.0)):
        a = xc.joined_geometry(land, POINT)
        b = xc.joined_geometry(land, POINT, None, 0.0)
        assert a == b
        assert xc.joined_release_xy(land) == xc.joined_release_xy(land, None)


def test_the_release_offset_moves_the_release_inside_the_box():
    n = xc.lateral_unit(W, POINT[:2])
    assert float(np.dot(n, np.subtract(POINT[:2], W))) == pytest.approx(0.0)
    assert n[1] > 0.0                       # left of a bearing toward +x
    off = 60.0 * n
    rel = xc.joined_release_xy((-50.0, 0.0), off)
    assert rel[0] == pytest.approx(-60.0)   # clipped to the +-60 mm box
    assert rel[1] == pytest.approx(60.0 * n[1])
    rel2 = xc.joined_release_xy((0.0, 0.0), 20.0 * n)
    assert np.allclose(rel2, 20.0 * n)


def test_the_aim_offset_is_across_the_release_bearing_and_bounds_checked():
    land = (-50.0, 0.0, 830.0)
    a = xc.joined_geometry(land, POINT)
    b = xc.joined_geometry(land, POINT, aim_lateral_mm=150.0)
    d = np.subtract(b.aim_mm[:2], a.aim_mm[:2])
    assert float(np.hypot(*d)) == pytest.approx(150.0)
    u = np.subtract(POINT[:2], a.release_xy_mm)
    assert float(np.dot(d, u)) == pytest.approx(0.0, abs=1e-9)
    assert b.aim_mm[2] == a.aim_mm[2]
    assert xc.joined_refusals(a.release_xy_mm, POINT, 1.0,
                              check=_Check(True, 0.2),
                              aim_lateral_mm=150.0) == ()
    # an aim moved onto the keep-out / beyond reach is refused by the
    # existing bounds, by name
    r = xc.joined_refusals(a.release_xy_mm, POINT, 1.0,
                           check=_Check(True, 0.2), aim_lateral_mm=550.0)
    assert r and all(c != xc.JOINED_PLAN for c, _t in r)


def test_the_frozen_release_offset_reaches_the_executor_terminal():
    p = hc.HumanCatchPolicy(home_xy_mm=W, plan_lead_s=math.inf,
                            exchange=_hx(release_lateral_mm=40.0,
                                         aim_lateral_mm=100.0))
    p.opening_done()
    d = p.on_event(_evt(1, T_LAND_B, xy=(0.0, 0.0)), 10.0)
    j = p.begin_joined(d.evt)
    assert j.ok
    off = np.asarray(j.point_throw.release_offset_mm)
    assert float(np.hypot(*off)) == pytest.approx(40.0)
    assert np.allclose(j.release_xy_mm, off)          # caught at (0, 0)
    sched = sc.compile_human_catch(d.evt.landing_mm, d.evt.landing_vel_mm_s,
                                   T_LAND_B, 10.0, 0.05,
                                   point_throw=j.point_throw)
    landing = ex.Landing(pos_mm=np.array(d.evt.landing_mm),
                         vel_mm_s=np.array(d.evt.landing_vel_mm_s),
                         t_land_abs_s=T_LAND_B)
    term = ex.joined_exchange_terminal(sched.skills[0], landing)
    assert np.allclose(term.then_throw.site_mm[:2], off)
    assert np.allclose(term.then_throw.target_mm, j.aim_mm)


# -- the real planner at the policy's instant ---------------------------------------

@pytest.mark.parametrize('delta', [0.45, 0.55])
def test_the_policy_instant_plans_on_the_real_planner_at_w(delta):
    """B's joined Segment at W (plain Catch at lead 0.62, then the joined
    upgrade, Dwell 0.45 s, the 2026-12-14 Partner point), then C's chained
    Catch at the EARLIEST lead the policy plans at for this Delta (L* minus
    the one-tick slack: the worst case of the 40 Hz poll), every solve charged
    0.115 s (the measured median, ``exchange-timing.md``): C's plain splice
    and C's joined upgrade are both accepted with margin >= 0, and C's
    verdict window opens 0.10 s after B's release.  Confirmed by the probe of
    2026-12-14 (Delta 0.45 L 0.61: margin 0.474; Delta 0.55 L 0.65: 0.262)."""
    from jugglebot.motion.skills import segments as sg
    from jugglebot.motion.skills import sites as st
    from tests.launch_shape import launch_release_acc_step
    hx = _hx()
    lat, reaim = 0.115, hc.HumanCatchPolicy(home_xy_mm=W).reaim_min_lead_s
    L = xc.chain_plan_lead_s(delta, hx) - hx.chain_lead_slack_s
    cfg = sg.SegmentConfig(planner_mode='pose',
                           release_acc_step=launch_release_acc_step())
    pt3 = np.array([448.0, 440.0, 1100.0])
    w = np.array(W)
    emit = nom._UpgradeEmitter(
        nom.rest_state(np.array([w[0], w[1], st.REST_CUP_Z_MM])), cfg,
        nom.default_limits(), nom._default_geom(), lat, None)
    land = np.array([w[0], w[1], st.CATCH_CUP_Z_MM])
    vel = nom._joined_lob_vel(pt3, w)
    t_b = 100.0 + nom.JOINED_LEAD_S
    plain_b = sc.compile_human_catch(land, vel, t_b, 100.0,
                                     nom.JOINED_LOOKAHEAD_S)
    ex_b = ex.SkillExecutor(plain_b, emit.installer)
    td = float(plain_b.skills[0].dispatch_s())
    ex_b.tick(td + 1e-6)
    up_b = ex_b.upgrade_live_catch(
        td + 1e-6 + lat, xc.joined_point_throw(land, t_b, pt3, 1.0, DWELL, w,
                                               0.40), min_lead_s=reaim)
    assert up_b.accepted
    t_rel = t_b + DWELL
    t_c = t_rel + delta
    plain_c = sc.compile_human_catch(
        land, vel, t_c, t_c - L, nom.JOINED_LOOKAHEAD_S,
        catch_open_abs_s=t_rel + xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S)
    assert plain_c.skills[0].catch_open_abs_s == pytest.approx(t_rel + 0.10)
    n0 = len(emit.calls)
    ex_c = ex.SkillExecutor(plain_c, emit.installer)
    tdc = float(plain_c.skills[0].dispatch_s())
    ex_c.tick(tdc + 1e-6)
    assert len(emit.calls) == n0 + 1 and emit.calls[-1][1].accepted
    up_c = ex_c.upgrade_live_catch(
        tdc + 1e-6 + lat, xc.joined_point_throw(land, t_c, pt3, 1.0, DWELL,
                                                w, 0.40), min_lead_s=reaim)
    assert up_c.accepted and float(up_c.margin) >= 0.0


def test_an_unknown_origin_lob_in_joined_stays_busy_as_today():
    """Audit 2026-12-15 finding 2: with `own_throw_window` forced off in
    chained mode, only a key the identity rule classifies PERSON is held in
    phase JOINED. A Fit that is not descending (origin UNKNOWN) keeps
    today's BUSY decline, for good; a descending Fit from the person's
    Throw is held as before."""
    p, t_rel = _joined()
    t_c = t_rel + 0.50
    up = _evt(2, t_c)
    up = hc.HumanThrowEvt(**{**up.__dict__, 'landing_vel_mm_s':
                             (0.0, 0.0, 500.0)}) if hasattr(up, '__dict__') \
        else up._replace(landing_vel_mm_s=(0.0, 0.0, 500.0))
    assert xc.flight_origin(up.landing_mm, up.landing_vel_mm_s,
                            up.landing_time_s, float('nan'), 75.0, 500.0,
                            p.workspace_half_mm).kind == xc.ORIGIN_UNKNOWN
    d = p.on_event(up, t_c - 0.68)
    assert d.kind == hc.IGNORE and d.reason == hc.BUSY and p.pending is None
    assert p.chain_declines[xc.CHAIN_TOO_EARLY] == 0
    # a person's lob in the same phase is still held (the chain's input)
    d2 = p.on_event(_evt(3, t_c), t_c - 0.68)
    assert d2.kind == hc.PENDING and p.pending is not None
