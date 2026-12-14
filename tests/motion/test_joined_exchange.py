"""The joined exchange Throw (I-EXCH-2, stage 2 of
``joined-throw-design.md``, 2026-12-13): a human_exchange lob's Catch commits
the Throw back as ONE CATCH-then-THROW Segment (the Columns fold), Dwell
0.45 s by default (0.70 s until 2026-12-15), a 0.40 s per-request SETTLE
tail, rest at W; any refusal falls back to the flown plain Catch + stand-still MAGAZINE Throw back.

Every planner number here is real ``executor.check_segment`` output at the
live Sitting limits (600 / 5200 / 200000 / 4500) in the LAUNCH release shape
(``tests/launch_shape.py``: continuous since 2026-12-05; until 2026-12-13
these tests planned the module default, the step, and passed what the robot
then refused).  J+ (2026-12-13): the release xy pulled in to +-60 mm, the aim
capped at 550 mm toward the stand, the release-lever jerk box (I-EXCH-3)."""
from __future__ import annotations

import dataclasses
import math
from unittest.mock import patch

import numpy as np
import pytest

from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as sites_mod
from tests.launch_shape import launch_release_acc_step

W = (-50.0, 0.0)
_B = math.radians(33.0)
#: the design's Partner point: 650 mm from W at bearing 33 deg, z 1100
POINT = (W[0] + 650.0 * math.cos(_B), W[1] + 650.0 * math.sin(_B), 1100.0)
LIMITS = nom.sitting_limits(600.0, 5200.0, 200000.0, 4500.0)
#: the launch shape, read from jugglebot_launch.py (never a literal)
CFG = sg.SegmentConfig(planner_mode='pose',
                       release_acc_step=launch_release_acc_step())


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


@pytest.mark.parametrize('dwell', [0.70, 0.55, 0.45])
def test_the_joined_segment_ends_at_the_waiting_rest_at_every_cell(dwell):
    """BUG-222 (2026-12-13): the joined Segment's SETTLE tail already ends in
    the state the waiting REST needs, so no RETURN REST is owed: at every
    nomination cell, in the launch shape, the last Knot has the Hand at
    ``sites.REST_HAND_REV`` at rest (velocity and acceleration 0), the
    Platform Level at W.  (The 'Hand at 0 rev' of the 2026-12-12 sim gate
    was the sim stream stopping at the record end, `skills_gate
    _stream_chain(hold_last_knot=...)`, not this plan.)"""
    segs = []
    real = sg.plan_segment

    def _capture(*a, **k):
        seg = real(*a, **k)
        segs.append(seg)
        return seg
    with patch.object(sg, 'plan_segment', _capture):
        vs = _walk(dwell)
    assert len(vs) == 9 and all(v.ok for v in vs), [v.line() for v in vs]
    # two steps per cell (I-EXCH-4): the plain Catch, then the joined upgrade
    # (the only one with a release), the upgrade replayed at every gap of the
    # sweep (2026-12-14); the tail claim is on every upgrade's plan
    segs = [g for g in segs if g.meta.t_release_s is not None
            and math.isfinite(float(g.meta.t_release_s))]
    assert len(segs) == 9 * len(nom.joined_upgrade_gaps_s())
    for seg in segs:
        p = seg.plan
        t_end = p.total_duration
        hand, hand_v = p.hand_at(t_end)
        assert hand == pytest.approx(sites_mod.REST_HAND_REV, abs=1e-6)
        assert hand_v == pytest.approx(0.0, abs=1e-6)
        assert p.hand_accel_at(t_end) == pytest.approx(0.0, abs=1e-6)
        assert float(np.asarray(p.hand_rev)[-1]) == pytest.approx(
            sites_mod.REST_HAND_REV, abs=1e-6)
        pose, vel, acc = (np.asarray(x, dtype=float)
                          for x in p.state_at(t_end)[:3])
        assert pose[:2] == pytest.approx(W, abs=1e-6)
        assert pose[3:6] == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
        assert np.abs(vel).max() < 1e-6 and np.abs(acc).max() < 1e-6
        # the tail is the per-request 0.40 s after the release
        assert t_end - seg.meta.t_release_s == pytest.approx(0.40, abs=1e-9)


def test_at_dwell_027_the_joined_plan_is_refused_with_the_planner_code():
    v, = _walk(0.27, radii=())
    assert not v.ok and v.code == xc.JOINED_PLAN
    assert 'the joined Segment is refused' in v.message


def test_the_040_s_tail_leaves_more_margin_than_the_global_030_s_tail():
    """Under the step and the plain box (until 2026-12-13) the global 0.30 s
    tail put the W cell under the admissible line (margin -0.018); under J+
    in the launch shape it plans (margin 0.139, 2026-12-13), and the
    per-request 0.40 s tail the joined Throw sends keeps more headroom."""
    short, = _walk(0.70, radii=(), joined_rest_tail_s=0.30)
    full, = _walk(0.70, radii=())
    assert full.ok and full.margin > short.margin


def test_a_stand_beyond_reach_is_thrown_toward_never_refused():
    """Owner, 2026-12-13: the default 700 mm far bound is checked on the AIM
    (capped at 550 mm), never on the stand: the away-100 cell, 750 mm from
    the stand, plans toward it."""
    vs = nom.walk_joined_exchange(
        xc.ExchangeConfig(joined=True, point_xy_mm=POINT[:2],
                          point_z_mm=POINT[2]), W, LIMITS,
        nom._default_geom(), CFG, radii=(100.0,))
    by = {v.site: v for v in vs}
    assert by['away 100'].ok, by['away 100'].message
    assert 'short of the stand' in by['away 100'].message


# -- B: the terminal the executor builds ---------------------------------------

def _skill(land_xy=W, lead=0.62, dwell=0.70, tail=0.40, **kw):
    land = np.array([land_xy[0], land_xy[1], 830.0])
    vel = nom._joined_lob_vel(POINT, land_xy)
    pt = xc.joined_point_throw(land, 100.0 + lead, POINT, 1.0, dwell, W, tail)
    return sc.compile_human_catch(land, vel, 100.0 + lead, 100.0, 0.05,
                                  point_throw=pt, **kw).skills[0], vel


def test_the_release_rides_the_clipped_caught_xy_and_a_reaim_keeps_the_rest_frozen():
    sk, vel = _skill()
    assert sk.receive_tilt == (0.0, 0.0) and sk.then_throw is None
    aim = xc.joined_geometry((W[0], W[1], 830.0), POINT).aim_mm
    assert np.hypot(aim[0] - W[0], aim[1] - W[1]) == pytest.approx(550.0)
    # the claim, a re-aim inside +-60 mm, a re-aim at the Cup box edge
    for xy, rel in ((W, W), ((-20.0, 15.0), (-20.0, 15.0)),
                    ((100.0, 150.0), (60.0, 60.0))):
        lan = ex.Landing(pos_mm=np.array([xy[0], xy[1], 830.0]), vel_mm_s=vel,
                         t_land_abs_s=100.62)
        t = ex.joined_exchange_terminal(sk, lan)
        tt = t.then_throw
        assert tuple(tt.site_mm[:2]) == rel and tt.site_mm[2] == 860.0
        assert t.lateral_lever_box is True
        assert ex._release_kind(sk, lan) == ('free_cup' if xy == rel
                                             else 'carried')
        assert tt.t_release_s == pytest.approx(100.62 + 0.70, abs=1e-12)
        assert tuple(tt.target_mm) == aim     # frozen at the claim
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
    near = (POINT[0] - 100.0, POINT[1])      # 100 mm from the stand
    r = xc.joined_refusals(near, POINT, 1.0, tilted=True,
                           check=_Check(False, float('nan'), 'LIMIT_JERK'))
    assert [c for c, _ in r] == [xc.JOINED_TILTED, xc.POINT_TOO_NEAR,
                                 xc.JOINED_PLAN]
    # a stand beyond 700 mm is never refused for its distance (the aim is)
    far = (POINT[0] - 400.0, POINT[1] - 600.0)
    assert xc.joined_refusals(far, POINT, 1.0, check=_Check(True, 0.2)) == ()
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
    assert j.point_throw.t_release_abs_s == pytest.approx(10.62 + xc.ExchangeConfig().joined_dwell_s)
    p.joined_checked(d.key, _Check(True, 0.3))
    assert p.phase == hc.JOINED and p.joined_planned == 1
    p.joined_installed(10.07)
    assert p._own_window[0] == 10.07 and p._own_window[1] > 10.62 + xc.ExchangeConfig().joined_dwell_s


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


# -- J+ (2026-12-13): the geometry, the lever box, the continuous release -------

def test_the_release_is_clipped_to_60_mm_and_the_aim_capped_at_550_mm():
    assert xc.joined_release_xy((100.0, -150.0)) == (60.0, -60.0)
    assert xc.joined_release_xy((-20.0, 15.0)) == (-20.0, 15.0)
    g = xc.joined_geometry((0.0, 150.0, 830.0), (550.0, 300.0, 1100.0))
    assert g.release_xy_mm == (0.0, 60.0)
    d = float(np.hypot(550.0, 240.0))
    assert g.short_mm == pytest.approx(d - 550.0)
    assert np.hypot(g.aim_mm[0], g.aim_mm[1] - 60.0) == pytest.approx(550.0)
    assert g.aim_mm[2] == 1100.0 and g.stand_mm == (550.0, 300.0, 1100.0)
    near = xc.joined_geometry((0.0, 0.0, 830.0), (400.0, 0.0, 1100.0))
    assert near.aim_mm == near.stand_mm and near.short_mm == 0.0


def test_an_admitted_aim_never_exceeds_550_mm_or_enters_the_keep_out():
    """Over a grid of Catches and stands: whatever the verdict admits aims
    at most 550 mm from its release and at least the keep-out outside the
    Cup box (the stand's keep-out is checked too)."""
    ok = 0
    for lx in (-150.0, -50.0, 0.0, 150.0):
        for ly in (-150.0, 0.0, 150.0):
            for d in (250.0, 400.0, 650.0, 900.0, 1400.0):
                for b in range(0, 360, 30):
                    p = (d * math.cos(math.radians(b)),
                         d * math.sin(math.radians(b)), 1100.0)
                    g = xc.joined_geometry((lx, ly, 830.0), p)
                    rel = g.release_xy_mm
                    dist = float(np.hypot(g.aim_mm[0] - rel[0],
                                          g.aim_mm[1] - rel[1]))
                    assert dist <= xc.JOINED_AIM_MAX_MM + 1e-9
                    if xc.joined_refusals(rel, p, 1.0,
                                          check=_Check(True, 0.2)):
                        continue
                    ok += 1
                    for q in (g.aim_mm, p):
                        assert xc._dist_outside_box(
                            np.asarray(q[:2]), 150.0) >= 150.0
    assert ok > 50


def _jplus_terminal(land_xy, stand, *, lever=True, inset=True, dwell=0.70):
    """The joined CATCH terminal exactly as the robot builds it (claim ->
    compile -> ``joined_exchange_terminal``), with the lever box or the
    inset optionally taken away for the pinned contrasts."""
    land = np.array([land_xy[0], land_xy[1], 830.0])
    vel = nom._joined_lob_vel(stand, land_xy)
    pt = xc.joined_point_throw(land, 100.62, stand, 1.0, dwell, W, 0.40)
    sk = sc.compile_human_catch(land, vel, 100.62, 100.0, 0.05,
                                point_throw=pt).skills[0]
    term = ex.joined_exchange_terminal(sk, ex.Landing(
        pos_mm=land, vel_mm_s=vel, t_land_abs_s=100.62))
    if not inset:
        tt = term.then_throw
        term = dataclasses.replace(term, then_throw=dataclasses.replace(
            tt, site_mm=np.array([land[0], land[1], tt.site_mm[2]])))
    if not lever:
        term = dataclasses.replace(term, lateral_lever_box=False)
    return sk, term


def _check(sk, term):
    seed = nom.rest_state(np.array([W[0], W[1], sites_mod.REST_CUP_Z_MM]))
    return ex.check_segment(None, seed, ex.CATCH, term, sk.dispatch_s(),
                            cfg=CFG, limits=LIMITS, geom=nom._default_geom(),
                            reserve_fresh_lead=True)


def test_the_w_cell_at_450_mm_needs_the_lever_box_under_the_launch_shape():
    """The 2026-12-13 study's pinned pair (continuous release, W cell,
    stand 450 mm, Dwell 0.70): refused under the plain 300 m/s^3 box,
    admissible with the release-lever box."""
    stand = (W[0] + 450.0 * math.cos(_B), W[1] + 450.0 * math.sin(_B), 1100.0)
    sk, plain = _jplus_terminal(W, stand, lever=False)
    r = _check(sk, plain)
    assert not (r.planned and r.margin >= 0.0), (r.code, r.margin)
    sk, lever = _jplus_terminal(W, stand)
    r = _check(sk, lever)
    assert r.planned and r.margin >= 0.05, (r.code, r.margin, r.message)


def test_a_catch_at_y_150_needs_the_inset():
    """A Catch on the Cup box edge cannot be thrown outward from there; the
    release pulled in to +-60 mm plans (both with the lever box)."""
    land = (0.0, 150.0)
    stand = (550.0, 300.0, 1100.0)
    sk, edge = _jplus_terminal(land, stand, inset=False)
    r = _check(sk, edge)
    assert not (r.planned and r.margin >= 0.0), (r.code, r.margin)
    sk, inset = _jplus_terminal(land, stand)
    r = _check(sk, inset)
    assert r.planned and r.margin >= 0.05, (r.code, r.margin, r.message)


def test_only_the_flagged_terminal_plans_with_the_lever_box():
    """A CATCH without ``lateral_lever_box`` hands both windows exactly
    ``_cup_cfg(cfg)`` (every Segment before the field, bit for bit); the
    joined terminal hands both the widened box, 300 + tan(theta) * 6000."""
    from jugglebot.motion import unified_cycle as uc
    seen = []
    real_steady, real_settle = uc.plan_steady, uc.plan_settle

    def steady(*a, **k):
        seen.append(('steady', k['cup_cfg']))
        return real_steady(*a, **k)

    def settle(*a, **k):
        seen.append(('settle', k['cup_cfg']))
        return real_settle(*a, **k)

    stand = (W[0] + 450.0 * math.cos(_B), W[1] + 450.0 * math.sin(_B), 1100.0)
    base = sg._cup_cfg(CFG)
    for lever in (False, True):
        sk, term = _jplus_terminal(W, stand, lever=lever)
        seen.clear()
        with patch.object(uc, 'plan_steady', steady), \
                patch.object(uc, 'plan_settle', settle):
            _check(sk, term)
        assert [w for w, _ in seen][:2] == ['steady', 'settle']
        tt = term.then_throw
        lam = sg.release_tan_tilt(tt.site_mm, tt.target_mm, tt.flight_s)
        want = (base if not lever else dataclasses.replace(
            base, max_jerk_xy=base.max_jerk_xy + lam * base.max_jerk_z))
        assert all(c == want for _, c in seen[:2]), seen
        assert lever or seen[0][1].max_jerk_xy == 300.0
    assert 0.10 < lam < 0.20          # about 7 deg at 450 mm


def test_the_lever_box_needs_a_carried_release():
    sk, term = _jplus_terminal(W, POINT)
    with pytest.raises(ValueError, match='lateral_lever_box'):
        dataclasses.replace(term, then_throw=None, rest_tail_s=None)
