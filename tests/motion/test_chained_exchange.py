"""3B2H chained exchange (``ExchangeConfig.chained``, 2026-12-14; study
``3b2h-study.md`` sections 1.4, 2 and 4; INVARIANTS I-EXCH-5).

Pure policy and geometry: the chain's plan-instant rule, the policy's
claim/decline rules in phase JOINED, the chained Catch's verdict-window
open, and the lateral separation offsets.  With the switch off every path is
today's (the existing ``test_joined_exchange.py`` and
``test_skills_human_catch_policy.py`` pin that, untouched).

The plan-instant rule (re-derived 2026-12-15, replacing the two-row lead
table; the floor lowered 2026-12-15 after I-PLAN-20): C is claimed at the
first poll 0.150 s before B's release (C's plain Splice then lands >=
``chain_splice_after_release_s`` 0.075 s after it: past the release Knot and
the two protected Knots after it, I-PLAN-11), so L* = Delta + 0.150 s,
capped at 0.775 s (the plain Catch spans at most ``chain_max_splice_to_catch_s`` 0.55 s
from Splice to touch-down), and only while C's lead is >=
``chain_min_plan_lead_s`` 0.615 s (re-aim floor 0.43 + p90 solve 0.15 +
0.035); Delta 0.515-1.10 s (0.515: two ticks of claim window).  The
numbers come from the real-planner map of 2026-12-15 (scratchpad
``deb9/lead/``, node ask timing, W, five Knot phases, latency 0.08 / 0.115 /
0.150 s) recorded in ``logbook/2026-12-14-chained-exchange.md``.  The
real-planner pin is
:func:`test_the_policy_instant_plans_on_the_real_planner_at_w`.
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
MAX = xc.ExchangeConfig().chain_delta_max_s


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
    (0.5149, None), (0.515, 0.665), (0.60, 0.750), (0.62, 0.770),
    (0.625, 0.775), (0.70, 0.775), (0.90, 0.775), (MAX, 0.775),
    (MAX + 0.0001, None), (math.nan, None)])
def test_the_plan_lead_is_a_fixed_instant_before_the_release(delta, lead):
    """L* = LEAD_S (0.225) + min(Delta - 0.075, 0.55): the plan instant is
    0.150 s before B's release whatever Delta is, until the plain Catch's
    span cap holds the lead at 0.775 s (Delta >= 0.625); continuous."""
    got = xc.chain_plan_lead_s(delta, _hx())
    assert (got is None) if lead is None else got == pytest.approx(lead)


@pytest.mark.parametrize('kw', [
    dict(chain_splice_after_release_s=0.0),                # not > 0
    dict(chain_splice_after_release_s=0.30),               # > LEAD_S
    dict(chain_min_plan_lead_s=0.70),     # empty claim window at the min
    dict(chain_min_plan_lead_s=math.nan),
    dict(chain_delta_max_s=0.40)])                         # max < min
def test_a_malformed_chain_config_is_refused_at_construction(kw):
    with pytest.raises(ValueError, match='chain_delta_min_s'):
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
    assert '0.400 s after the release' in d.log and '0.515 s' in d.log
    assert p.chain_declines[xc.CHAIN_TOO_EARLY] == 1
    # final for the key: a later revision is KEY_DECLINED
    d2 = p.on_event(_evt(2, t_rel + 0.50, revision=1), t_rel - 0.2)
    assert d2.reason == hc.KEY_DECLINED and p.phase == hc.JOINED


def test_the_chained_claim_is_made_at_the_plan_instant_with_caught_evidence():
    p, t_rel = _joined()
    t_c = t_rel + 0.65                     # Delta 0.65 -> L* 0.775 (capped)
    d = p.on_event(_evt(2, t_c), t_c - 0.85)
    assert d.kind == hc.PENDING and p.pending is not None
    assert 'HUMAN-EXCHANGE-CHAIN-PENDING' in d.log and 'lead 0.775' in d.log
    # a second lob while one is held: BUSY, as today
    assert p.on_event(_evt(3, t_c + 0.3), t_c - 0.80).reason == hc.BUSY
    assert p.poll(t_c - 0.79, prev_caught=True) is None     # not yet
    d = p.poll(t_c - 0.77, prev_caught=True)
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
    p.on_event(_evt(2, t_rel + 0.70), t_rel + 0.70 - 0.85)   # L* 0.775
    p.on_event(_evt(2, t_rel + 0.42, revision=1), t_rel - 0.25)
    d = p.poll(t_rel - 0.25, prev_caught=True)
    assert d.reason == xc.CHAIN_TOO_EARLY and p.pending is None


@pytest.mark.parametrize('caught', [None, False])
def test_no_chain_on_a_ball_without_caught_evidence(caught):
    p, t_rel = _joined()
    t_c = t_rel + 0.60
    p.on_event(_evt(2, t_c), t_c - 0.68)
    d = p.poll(t_c - 0.66, prev_caught=caught)
    assert d.kind == hc.IGNORE and d.reason == xc.CHAIN_NOT_OPEN
    assert p.phase == hc.JOINED and p.joined_caught == 0


def test_a_passed_plan_instant_is_declined_never_planned_late():
    # a first poll after the plan instant with less than the minimum plan
    # lead left (B's release + 0.15 s: lead 0.45 s < 0.615 s)
    p, t_rel = _joined()
    t_c = t_rel + 0.60
    p.on_event(_evt(2, t_c), t_c - 0.68)
    d = p.poll(t_rel + 0.15, prev_caught=True)
    assert d.reason == xc.CHAIN_MISSED_INSTANT and p.phase == hc.JOINED
    assert 'too little lead' in d.log


def test_a_late_tick_inside_the_claim_window_still_plans():
    """Audit 2026-12-15 finding 7: the old slack was exactly one tick, so one
    late tick was a permanent miss. Now the window runs from L* down to the
    minimum plan lead: at the minimum Delta (0.515 s, L* 0.665 s) a poll two
    ticks late (lead 0.615 s) still plans."""
    p, t_rel = _joined()
    t_c = t_rel + 0.5151                  # just inside: float sums
    assert p.on_event(_evt(2, t_c), t_c - 0.68).kind == hc.PENDING
    d = p.poll(t_c - 0.615, prev_caught=True)
    assert d.kind == hc.PLAN and d.chained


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

@pytest.mark.parametrize('delta, lat', [(0.515, 0.115), (0.515, 0.14),
                                        (0.57, 0.15), (0.70, 0.15),
                                        (0.90, 0.115)])
def test_the_policy_instant_plans_on_the_real_planner_at_w(delta, lat):
    """B's joined Segment at W (plain Catch at lead 0.62, then the joined
    upgrade, Dwell 0.45 s, the 2026-12-14 Partner point), then C's chained
    Catch claimed at the WORST lead the policy plans at for this Delta (L*
    less two 40 Hz ticks, raised to the minimum plan lead), asked as the node
    asks it (the plain install IN the claim tick, the upgrade one solve
    later), every solve charged ``lat`` (B at 0.115 s, the latency it
    survives): C's plain Splice lands at least 0.075 s after B's release and at
    or after B's release Knot + 3 (the release Knot and the two protected
    Knots after it are not spliceable, I-PLAN-11), both of C's installs are accepted with margin >= 0, and C's verdict window
    opens 0.10 s after B's release.  Confirmed by the probe of 2026-12-15
    (``deb9/lead/wf_0.45.txt``, W: Delta 0.59 margin 0.40 / 0.35 at 0.115 /
    0.150 s; Delta 0.70 and 0.90 margin 0.47) and, for the lowered floor, by
    the 2026-12-15 region map.  (0.515, 0.14) not (0.515, 0.15): at latency
    exactly 0.150 s a claim that falls exactly on a Knot is refused
    SPLICE_TOO_LATE by the wire fence (zero grid slack; 1 Knot phase in 5 on
    a 5 ms grid), a known boundary, not a planner refusal."""
    from jugglebot.motion.skills import segments as sg
    from jugglebot.motion.skills import sites as st
    from tests.launch_shape import launch_release_acc_step
    hx = _hx()
    reaim = hc.HumanCatchPolicy(home_xy_mm=W).reaim_min_lead_s
    l_star = xc.chain_plan_lead_s(delta, hx)
    L = max(hx.chain_min_plan_lead_s, l_star - 0.05)
    cfg = sg.SegmentConfig(planner_mode='pose',
                           release_acc_step=launch_release_acc_step())
    pt3 = np.array([448.0, 440.0, 1100.0])
    w = np.array(W)
    emit = nom._UpgradeEmitter(
        nom.rest_state(np.array([w[0], w[1], st.REST_CUP_Z_MM])), cfg,
        nom.default_limits(), nom._default_geom(), 0.115, None)
    land = np.array([w[0], w[1], st.CATCH_CUP_Z_MM])
    vel = nom._joined_lob_vel(pt3, w)
    t_b = 100.0 + nom.JOINED_LEAD_S
    plain_b = sc.compile_human_catch(land, vel, t_b, 100.0,
                                     nom.JOINED_LOOKAHEAD_S)
    ex_b = ex.SkillExecutor(plain_b, emit.installer,
                            dispatch_lookahead_s=nom.JOINED_LOOKAHEAD_S)
    ex_b.tick(100.0 + 1e-6)
    up_b = ex_b.upgrade_live_catch(
        100.0 + 1e-6 + 0.115,
        xc.joined_point_throw(land, t_b, pt3, 1.0, DWELL, w, 0.40),
        min_lead_s=reaim)
    assert up_b.accepted
    rel = emit.record.meta.releases       # B's record, before C's install
    assert len(rel) == 1
    k_rel = int(round(float(rel[-1].t_s) / 0.025))
    t_rel = t_b + DWELL
    t_c = t_rel + delta
    t_p = t_c - L
    plain_c = sc.compile_human_catch(
        land, vel, t_c, t_p, nom.JOINED_LOOKAHEAD_S,
        catch_open_abs_s=t_rel + xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S)
    # the window opens at B's release + 0.10 s, or at the claim instant
    # when that is later (Delta 0.90: the claim is 0.175 s after B's release)
    assert plain_c.skills[0].catch_open_abs_s == pytest.approx(
        max(t_rel + 0.10, t_p))
    emit.solve_latency_s = lat
    n0 = len(emit.calls)
    ex_c = ex.SkillExecutor(plain_c, emit.installer,
                            dispatch_lookahead_s=nom.JOINED_LOOKAHEAD_S)
    ex_c.tick(t_p + 1e-6)
    assert len(emit.calls) == n0 + 1 and emit.calls[-1][1].accepted
    r1 = emit.calls[-1][1]
    assert r1.t0_s + r1.splice_k * 0.025 - t_rel >= 0.075 - 1e-6
    assert r1.splice_k >= k_rel + 3
    up_c = ex_c.upgrade_live_catch(
        t_p + 1e-6 + lat, xc.joined_point_throw(land, t_c, pt3, 1.0, DWELL,
                                                w, 0.40), min_lead_s=reaim)
    assert up_c.accepted and float(up_c.margin) >= 0.0


def test_an_unknown_origin_lob_in_joined_stays_busy_as_today():
    """Audit 2026-12-15 finding 2: with `own_throw_window` forced off in
    chained mode, only a key the identity rule classifies PERSON is held in
    phase JOINED. A Fit that is not descending (origin UNKNOWN) keeps
    today's BUSY decline, for good; a descending Fit from the person's
    Throw is held as before."""
    p, t_rel = _joined()
    t_c = t_rel + 0.65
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
