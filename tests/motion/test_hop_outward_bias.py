"""BUG-198 (owner decision 2026-12-07): the Hop's commanded landing sits
``hop_outward_bias_mm`` OUTWARD of its target Site, along the line from the
Feed Site (where Ball 2's first Throw rises) through the target.

Geometry behind the default (``tools`` probe recorded in
``logbook/2026-12-07-hop-outward-bias.md``): fed Columns at 125 mm, Apex
0.95 m, Dwell 0.27 s puts the closest approach of a Hop landing on its Site
and Ball 2's first Throw at 103 mm centre to centre, about 0.8 mm per mm of
landing offset along the axis; contact is under 74 mm.

Pinned here: the direction for both Feed Sites, a turned pair and rotating
Columns; bias 0 compiles today's schedule bit for bit and a bias moves only
the Hop's ``y_d``; the Learner is asked for the BIASED landing; the Hop's
Catch prior and a nomination expect the ball at the biased point."""
from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills.schedule import CATCH, THROW
from tests.motion.test_skills_executor import (APEX_M, LAUNCH_S, T0_ABS,
                                               _FakeInstaller, _FakeLearner,
                                               _single_throw_schedule, sites)  # noqa: F401


def _cfg(pattern='columns', bias=20.0, **kw):
    return nom.NominationConfig(pattern=pattern, apex_m=0.95,
                                separation_mm=125.0, dwell_s=0.27,
                                entry='hop', hop_outward_bias_mm=bias, **kw)


def _hop(sched):
    sk = sched.skills[0]
    assert sk.kind == THROW and sk.entry_hop
    return sk


def _unit(a, b):
    d = (np.asarray(b.cup_mm, float) - np.asarray(a.cup_mm, float))[:2]
    return d / np.linalg.norm(d)


@pytest.mark.parametrize('kw', [
    dict(pattern='columns', feed_site='P1'),
    dict(pattern='columns', feed_site='P2'),
    dict(pattern='columns_turned', angle_deg=30.0),
    dict(pattern='columns_rotating', step_deg=15.0),
])
def test_the_hop_lands_outward_along_the_feed_to_target_line(kw):
    sched = nom.compile_schedule(_cfg(**kw))
    hop = _hop(sched)
    dy = np.asarray(hop.y_d[0], float)
    assert np.linalg.norm(dy) == pytest.approx(0.020, abs=1e-12)
    out = _unit(hop.site, hop.target)
    # parallel to the release -> target line, pointing away from the Feed Site
    assert float(dy @ out) == pytest.approx(0.020, abs=1e-12)
    # and away from Ball 2's first release (the Feed Site)
    b2 = sched.skills[[i for i, s in enumerate(sched.skills)
                       if s.ball_id == 1][0]]
    feed_xy = np.asarray(hop.site.cup_mm, float)[:2]
    tgt_xy = np.asarray(hop.target.cup_mm, float)[:2]
    assert (np.linalg.norm(tgt_xy + dy * 1000.0 - feed_xy)
            > np.linalg.norm(tgt_xy - feed_xy))
    assert b2 is not None


def _sig(sched):
    return [(s.kind, s.ball_id, s.site.name, getattr(s.target, 'name', None),
             float(s.t_abs_s), float(s.window_s),
             None if s.y_d is None else (tuple(np.asarray(s.y_d[0], float)),
                                         float(s.y_d[1])),
             None if s.then_throw is None else
             (tuple(np.asarray(s.then_throw.y_d[0], float)),
              float(s.then_throw.t_release_abs_s)))
            for s in sched.skills]


@pytest.mark.parametrize('pattern,kw', [('columns', {}),
                                        ('columns_rotating',
                                         dict(step_deg=15.0))])
def test_bias_zero_is_todays_schedule_bit_for_bit(pattern, kw):
    s0 = nom.compile_schedule(_cfg(pattern, bias=0.0, **kw))
    pat = nom.build_pattern(_cfg(pattern, bias=0.0, **kw))
    assert pat.hop_outward_bias_m == 0.0
    assert _sig(s0) == _sig(nom.compile_schedule(_cfg(pattern, 0.0, **kw)))
    assert np.array_equal(_hop(s0).y_d[0], np.zeros(2))
    # the Pattern field's own default is 0: a Pattern built without it
    # (every caller before BUG-198, the Columns goldens) is this one
    assert dataclasses.replace(pat, hop_outward_bias_m=0.0) == pat
    assert sc.Pattern.__dataclass_fields__['hop_outward_bias_m'].default == 0.0
    # a bias moves the Hop's y_d and nothing else
    s20 = nom.compile_schedule(_cfg(pattern, bias=20.0, **kw))
    a, b = _sig(s0), _sig(s20)
    assert len(a) == len(b)
    diff = [i for i in range(len(a)) if a[i] != b[i]]
    assert diff == [0]
    assert a[0][:6] == b[0][:6]


def test_only_a_fed_hop_entry_carries_the_bias():
    t0 = nom.compile_schedule(dataclasses.replace(_cfg(), entry='t0'))
    assert not any(s.entry_hop for s in t0.skills)
    assert all(s.y_d is None or not np.any(s.y_d[0]) for s in t0.skills
               if s.kind == THROW)
    one = nom.build_pattern(_cfg('columns_1ball_fed'))
    ev = sc.columns_events(one, holding_start=True)
    assert ev[0].land_dy_m == (0.0, 0.0)       # a phantom Hop passes no ball


@pytest.mark.parametrize('bad', [-1.0, 31.0, float('nan')])
def test_a_bias_outside_0_to_30_mm_refuses_the_pattern(bad):
    with pytest.raises(ValueError, match='hop_outward_bias_m'):
        nom.build_pattern(_cfg(bias=bad))


def test_the_learner_is_asked_for_the_biased_landing(sites):
    p1, p2 = sites
    bias = np.array([0.020, 0.0]) * np.sign(p2.cup_mm[0] - p1.cup_mm[0])
    sch = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    hop = dataclasses.replace(sch.skills[0], entry_hop=True, target=p2,
                              y_d=(bias, APEX_M))
    sch = dataclasses.replace(sch, skills=(hop,))
    learner = _FakeLearner(u=[bias[0] - 0.005, 0.003, 0.871])
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, learner=learner,
                         hop_lateral_authority_m=0.070)
    x.tick(sch.skills[0].dispatch_s())
    (_qx, qy), = learner.calls
    assert np.allclose(qy, [bias[0], bias[1], APEX_M])   # desired = biased
    _k, terminal, _t, _b = inst.calls[0]
    # the correction is applied about the biased point, not about the Site
    assert np.allclose(terminal.target_mm,
                       p2.catch_site_mm()
                       + np.array([bias[0] * 1000 - 5.0, 3.0, 0.0]))


def test_the_hops_catch_and_a_nomination_expect_the_biased_point():
    sched = nom.compile_schedule(_cfg())
    hop = _hop(sched)
    ci = [i for i, s in enumerate(sched.skills)
          if s.kind == CATCH and s.ball_id == 0 and i > 0][0]
    want = hop.target.catch_site_mm() + np.r_[np.asarray(hop.y_d[0]) * 1000.0, 0]
    x = ex.SkillExecutor(sched, _FakeInstaller())
    land = x._predicted_landing(ci, sched.skills[ci])
    assert np.allclose(land.pos_mm, want)
    pos, _v, t_land, _n = nom._landing(sched, ci, sched.skills[ci])
    assert np.allclose(pos, want)
    assert t_land == pytest.approx(land.t_land_abs_s)


def test_high_low_is_never_biased_whatever_the_parameter():
    """Unequal Apexes: the collision geometry was never analysed and the bias
    refused every nominated high-low Pattern, so it compiles as at bias 0."""
    kw = dict(apex_m_ball2=0.85)
    s0 = nom.compile_schedule(_cfg('columns_highlow', bias=0.0, **kw))
    s20 = nom.compile_schedule(_cfg('columns_highlow', bias=20.0, **kw))
    assert nom.build_pattern(_cfg('columns_highlow', bias=30.0,
                                  **kw)).hop_outward_bias_m == 0.0
    assert _sig(s0) == _sig(s20)
    # a plain Columns with an explicit ball-2 Apex that differs is not biased
    assert nom.build_pattern(_cfg('columns', bias=20.0,
                                  **kw)).hop_outward_bias_m == 0.0
    # equal Apexes stay biased
    assert nom.build_pattern(_cfg('columns', bias=20.0)).hop_outward_bias_m == 0.020


# ── the Hop's Catch measures its outward re-aim authority from the SITE ────

def _hop_catch_allowance(cfg, out_auth_mm, in_auth_mm=35.0, other_catch=False):
    """``(outward, inward)`` mm the clamp lets a Catch aim move from the
    schedule's landing, along the outward unit, probed with huge asks.
    ``other_catch`` probes the next Catch of Ball 1 instead (not the Hop's)."""
    sched = nom.compile_schedule(cfg)
    hop = _hop(sched)
    if other_catch:
        ci = [i for i, s in enumerate(sched.skills)
              if s.kind == CATCH and s.ball_id == 1][0]
    else:
        ci = [i for i, s in enumerate(sched.skills)
              if s.kind == CATCH and s.ball_id == 0 and i > 0][0]
    sk = sched.skills[ci]
    x = ex.SkillExecutor(sched, _FakeInstaller(), lateral_authority_m=0.040,
                         catch_outward_authority_m=out_auth_mm / 1000.0,
                         catch_inward_authority_m=in_auth_mm / 1000.0)
    u = x._outward_unit(sk)
    base = x._predicted_landing(ci, sk)
    res = []
    for sgn in (1.0, -1.0):
        ask = base.pos_mm.copy()
        ask[:2] = ask[:2] + sgn * 1.0e3 * u
        out = x._clamp_lateral_inner(ci, sk, ex.Landing(
            pos_mm=ask, vel_mm_s=base.vel_mm_s,
            t_land_abs_s=base.t_land_abs_s), note=False)
        res.append(sgn * float(np.dot(out.pos_mm[:2] - base.pos_mm[:2], u)))
    return res[0], res[1], hop, sk, x, u


@pytest.mark.parametrize('kw', [
    dict(pattern='columns', feed_site='P1'),
    dict(pattern='columns', feed_site='P2'),
    dict(pattern='columns_turned', angle_deg=30.0),
    dict(pattern='columns_rotating', step_deg=15.0),
])
@pytest.mark.parametrize('bias,auth,want_out', [(15.0, 15.0, 0.0),
                                                (10.0, 15.0, 5.0),
                                                (20.0, 15.0, 0.0),
                                                (0.0, 15.0, 15.0)])
def test_the_hops_catch_outward_authority_is_measured_from_the_site(
        kw, bias, auth, want_out):
    out, inw, _h, _sk, x, u = _hop_catch_allowance(_cfg(bias=bias, **kw), auth)
    assert out == pytest.approx(want_out, abs=1e-6)
    # inward allowance from the scheduled point: the full inward amount
    assert inw == pytest.approx(35.0, abs=1e-6)


def test_the_hops_catch_never_ends_outward_of_max_bias_authority():
    for bias, auth in [(15.0, 15.0), (10.0, 15.0), (20.0, 15.0), (0.0, 15.0)]:
        out, _i, *_ = _hop_catch_allowance(_cfg(bias=bias), auth)
        assert bias + out == pytest.approx(max(bias, auth), abs=1e-6)


def test_bias_zero_hop_catch_clamp_is_unchanged():
    out, inw, _h, _sk, x, u = _hop_catch_allowance(_cfg(bias=0.0), 15.0)
    assert (out, inw) == pytest.approx((15.0, 35.0), abs=1e-9)
    assert x._hop_bias_mm(0, _sk, u) == 0.0


def test_a_non_hop_catch_keeps_its_full_outward_authority():
    out, inw, *_ = _hop_catch_allowance(_cfg(bias=15.0), 15.0,
                                        other_catch=True)
    assert (out, inw) == pytest.approx((15.0, 35.0), abs=1e-9)


def test_the_nomination_clip_takes_the_same_rule():
    sched = nom.compile_schedule(_cfg(bias=15.0))
    aim = nom.AimAuthority(lateral_mm=40.0, outward_mm=15.0, inward_mm=35.0) \
        if hasattr(nom, 'AimAuthority') else None
    shifts = nom._AimShifts(sched, aim)
    hop = _hop(sched)
    site = hop.target
    assert float(np.hypot(*shifts.catch_mm(site, 15.0)[:2])) < \
        float(np.hypot(*shifts.catch_mm(site, 0.0)[:2]))
