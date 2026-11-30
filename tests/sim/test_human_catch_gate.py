"""``sim/human_catch_gate.py`` -- the ``human_catch`` Pattern's sim gate
(IDEA-16): the 27 recorded lobs of the Sitting of 2026-11-30 replayed through
the executor's own install gate.

**Marker policy: UNMARKED (per-commit).**  It drives ``motion/skills``
(the schedule, the policy's edge aim, ``executor.check_segment``), the
hardware-safety surface that is never demoted to ``nightly``.

The oracle check (report-human-catch.md step 2: the harness must reproduce
the Sitting's refusals "within a lob or two" before it can gate steps 3-5),
at the limits that Sitting flew (600 / 5200 / 200000, Hand 4500: the launch
log of 2026-11-30 19:47 refuses ``LIMIT_ACC ... > 5200.00`` six times; the
first cut of this file said 8000, and every level peak is under 5200, so the
classification is the same at both), probed 2026-12-01:

* live ``SETTLE_SITE``: 459 465 476 480 484 487 493 499 505 512 529 (11).
  The harness refuses the same set less 480 (10): its plan-time Fit is
  31-33 mm outside the box, so the edge aim takes it here; live the gate
  refused it (the live revision at the plan instant is not in the fixture).
* live installs: 16 lobs with bag data; the harness plans 15 of them OK and
  refuses 541 ``LIMIT_JERK`` (264k at plan lead 0.544 s, the shortest of
  the day; live it installed, its live peak is not logged).
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from sim import human_catch_gate as g

LIVE_SETTLE_SITE = {459, 465, 476, 480, 484, 487, 493, 499, 505, 512, 529}
#: The two documented differences between the harness and the live gate.
KNOWN_DIFF = {480, 541}


@pytest.fixture(scope='module')
def lobs():
    return g.load_lobs()


@pytest.fixture(scope='module')
def level(lobs):
    gate = g.HumanCatchGate(limits=g.SITTING_LIMITS)
    return {r.id: r for r in gate.run(lobs)}


def test_fixture_is_the_27_lobs_with_bag_data(lobs):
    assert len(lobs) == 27
    assert sum(1 for lob in lobs if lob.outcome.startswith('REFUSED')) == 11


def test_level_reproduces_the_live_settle_site_refusals(level):
    refused = {i for i, r in level.items() if r.code == 'SETTLE_SITE'}
    assert refused == LIVE_SETTLE_SITE - KNOWN_DIFF


def test_level_plans_every_live_install_but_the_known_one(level, lobs):
    installed = {lob.id for lob in lobs if not lob.outcome.startswith('REFUSED')}
    ok = {i for i, r in level.items() if r.ok}
    assert installed - KNOWN_DIFF <= ok
    assert ok - installed <= KNOWN_DIFF
    for i in ok:
        vel, acc, jerk = level[i].peaks
        assert vel <= 600.0 and acc <= 5200.0 and jerk <= 200000.0


def test_zero_pretilt_is_the_level_gate_exactly():
    gate = g.HumanCatchGate(pretilt_deg=0.0, pretilt_az_deg=36.0)
    assert gate.tilt == (0.0, 0.0)
    assert not gate.held


def test_pretilt_is_clamped_at_the_receive_tilt_cap():
    rx, ry = g.pretilt(20.0, 36.0)
    assert math.degrees(math.hypot(rx, ry)) == pytest.approx(12.0, abs=1e-6)
    # leans toward the thrower's azimuth: the Cup axis xy points at +36 deg
    axis = g.tg.cup_axis(rx, ry)
    assert math.degrees(math.atan2(axis[1], axis[0])) == pytest.approx(36.0,
                                                                       abs=1e-6)


def test_held_axis_catch_cannot_take_a_lob(lobs):
    """The reload's held-axis branch is not the human_catch pre-tilt: its
    capture move slides at most 46 mm onto the held line (2026-12-01 probe:
    lob 490, 24 mm from the wait Site, needs 52.6 mm at 8 deg)."""
    gate = g.HumanCatchGate(pretilt_deg=8.0, catch_mode='held')
    lob = next(lob for lob in lobs if lob.id == 490)
    assert gate.check(lob).code == 'CATCH_AXIS'


# -- the constant-attitude Catch (``fixed_tilt``, 2026-12-01) ---------------

def _tilted_gate(deg=4.0):
    return g.HumanCatchGate(pretilt_deg=deg, catch_mode='fixed',
                            with_return=False)


def test_the_pretilted_seed_keeps_the_cup_on_the_wait_site():
    """The seed is the planned pre-tilt REST's terminal: the Platform at
    the tilt with the CUP still at the wait Site (the lever arm moves the
    centroid, not the cup)."""
    gate = _tilted_gate(8.0)
    seed = gate.seed()
    assert np.allclose(np.asarray(seed.pose)[3:5], gate.tilt, atol=1e-9)
    cup = np.asarray(seed.to_cup_state(
        g.uc.build_realize_config(gate.limits)).pos) * 1000.0
    assert np.allclose(cup[:2], gate.wait_rest_mm()[:2], atol=0.5)


def test_fixed_tilt_none_or_level_is_the_level_catch_bit_for_bit():
    args = ((-40.0, 10.0, 830.0), (300.0, -500.0, -4000.0), 100.7, 100.0,
            0.05)
    base = g.sc.compile_human_catch(*args)
    for fixed in (None, (0.0, 0.0)):
        sk = g.sc.compile_human_catch(*args, fixed_tilt=fixed).skills[0]
        ref = base.skills[0]
        for f in dataclasses.fields(sk):
            a, b = getattr(sk, f.name), getattr(ref, f.name)
            if f.name in ('site', 'landing_prior'):   # carry ndarrays
                for ff in dataclasses.fields(a):
                    assert np.array_equal(getattr(a, ff.name),
                                          getattr(b, ff.name)), ff.name
            else:
                assert a == b, f.name
    assert base.skills[0].receive_tilt == (0.0, 0.0)
    assert base.skills[0].fixed_tilt is None


def test_fixed_tilt_holds_the_attitude_at_every_knot(lobs):
    """The CATCH Segment holds the pre-tilt from the seed through the rest
    terminal while it translates to the Landing (lob 490, 24 mm)."""
    gate = _tilted_gate(4.0)
    lob = next(lob for lob in lobs if lob.id == 490)
    sched = g.sc.compile_human_catch(
        lob.fit_xy.tolist() + [g.st.CATCH_CUP_Z_MM], lob.vel_mm_s,
        g.T_NOW + lob.plan_lead_s, g.T_NOW, g.DISPATCH_LOOKAHEAD_S,
        fixed_tilt=gate.tilt)
    sk = sched.skills[0]
    assert sk.fixed_tilt == gate.tilt and sk.receive_tilt is None
    lp = sk.landing_prior
    term = g.sg.CatchTerminal(
        landing_mm=lp.pos_mm, landing_vel_mm_s=lp.vel_mm_s,
        t_land_s=float(lob.plan_lead_s) - 0.1, rest_site_mm=sk.site.rest_site_mm(),
        fixed_tilt=sk.fixed_tilt)
    seg = g.sg.plan_segment(g.sc.CATCH, gate.seed(), term, gate.cfg,
                            gate.limits, gate.geom)
    tilts = np.asarray(seg.plan.pose)[:, 3:5]
    assert np.max(np.abs(tilts - np.asarray(gate.tilt))) < 1e-6
    moved = np.ptp(np.asarray(seg.plan.pose)[:, :2], axis=0)
    assert np.hypot(*moved) > 10.0          # it translated


def test_fixed_tilt_refuses_a_seed_off_the_attitude(lobs):
    """The seam rule it shares with ``hold_tilt``: the Platform must
    already be AT the attitude (the pre-tilted wait REST)."""
    gate = _tilted_gate(4.0)
    lob = next(lob for lob in lobs if lob.id == 490)
    term = g.sg.CatchTerminal(
        landing_mm=lob.fit_xy.tolist() + [g.st.CATCH_CUP_Z_MM],
        landing_vel_mm_s=lob.vel_mm_s, t_land_s=0.5,
        rest_site_mm=gate.wait_rest_mm(), fixed_tilt=gate.tilt)
    level_seed = g.nom.rest_state(gate.wait_rest_mm())
    with pytest.raises(g.uc.CycleInfeasible) as exc:
        g.sg.plan_segment(g.sc.CATCH, level_seed, term, gate.cfg,
                          gate.limits, gate.geom)
    assert exc.value.code == 'TILT_PIN'


@pytest.mark.parametrize('bad', [
    dict(receive_tilt=(0.0, 0.0)), dict(hold_tilt=(0.01, 0.0)),
])
def test_fixed_tilt_excludes_the_other_catch_attitudes(bad):
    with pytest.raises(ValueError):
        g.sg.CatchTerminal(landing_mm=(0.0, 0.0, 830.0),
                           landing_vel_mm_s=(0.0, 0.0, -4000.0), t_land_s=0.5,
                           rest_site_mm=(0.0, 0.0, 750.0),
                           fixed_tilt=(0.02, 0.0), **bad)
    with pytest.raises(ValueError):
        g.sc.Skill(kind=g.sc.CATCH, ball_id=0,
                   site=g.st.Site('X', np.array([0.0, 0.0, 830.0])),
                   t_abs_s=1.0, window_s=0.5, fixed_tilt=(0.02, 0.0), **bad)


def test_fixed_tilt_is_a_landing_field_only():
    with pytest.raises(ValueError):
        g.uc.plan_settle(g.uc.CycleGoals(period_s=1.0,
                                         settle_site_mm=(0.0, 0.0, 750.0),
                                         fixed_tilt=(0.02, 0.0)),
                         g.nom.rest_state(np.array([0.0, 0.0, 750.0])),
                         g.nom.sitting_limits(*g.SITTING_LIMITS),
                         g.StewartGeometry())


@pytest.mark.parametrize('lob_id, code', [(469, 'LIMIT_JERK'),
                                          (543, 'MARGIN')])
def test_a_4_deg_fixed_pretilt_loses_lobs_the_level_catch_plans(lobs, level,
                                                                lob_id, code):
    """The 2026-12-01 finding the acceptance rule turns on: from 3 deg up
    the constant-attitude Catch refuses lobs the level gate plans (2 deg is
    the largest angle that plans all of them), because the Legs cancel the
    lateral component of the Hand's stroke along a tilted axis (4 deg, 469:
    143k -> 200k jerk; 543: 111k -> 196k, margin below 0)."""
    assert level[lob_id].ok
    lob = next(lob for lob in lobs if lob.id == lob_id)
    assert _tilted_gate(4.0).check(lob).code == code


def test_residual_of_a_level_cup_is_the_arrival_angle(lobs):
    lob = lobs[0]
    v = lob.vel_mm_s
    angle = math.degrees(math.atan2(np.hypot(v[0], v[1]), -v[2]))
    assert g.residual_deg((0.0, 0.0), v) == pytest.approx(angle, abs=1e-6)


# -- the Banking scale and ladder (IDEA-32 / TKT-119, 2026-12-01) ------------

@pytest.fixture(scope='module')
def ladder(lobs):
    gate = g.HumanCatchGate(limits=g.SITTING_LIMITS, banking_ladder=True)
    return {r.id: r for r in gate.run(lobs)}


def test_the_ladder_off_is_one_full_banking_solve_per_lob(level):
    for r in level.values():
        assert len(r.tried) == 1 and r.tried[0][0] == 1.0
        assert r.banking_scale == (1.0 if r.ok else None)


def test_the_ladder_takes_lob_541_at_half_banking(ladder):
    """541: full Banking LIMIT_JERK (264k on Leg 2, 0.10 s after touch-down),
    half Banking plans (161.5k, the same peak as no Banking)."""
    r = ladder[541]
    assert [c for _s, c in r.tried] == ['LIMIT_JERK', 'OK']
    assert r.banking_scale == 0.5 and r.peaks[2] <= 200000.0


def test_the_ladder_keeps_full_banking_wherever_it_plans(level, ladder):
    for i, r in level.items():
        if r.ok:
            assert ladder[i].banking_scale == 1.0
            assert ladder[i].peaks == r.peaks
        if r.code == 'SETTLE_SITE':     # no Banking changes it: one solve
            assert ladder[i].tried == ((1.0, 'SETTLE_SITE'),)


def test_no_banking_plans_541_too_at_less_leg_jerk(lobs, level):
    off = {r.id: r for r in g.HumanCatchGate(limits=g.SITTING_LIMITS,
                                             banking_scale=0.0).run(lobs)}
    ok_on = {i for i, r in level.items() if r.ok}
    ok_off = {i for i, r in off.items() if r.ok}
    assert ok_off == ok_on | {541}
    med = lambda rs, ids: float(np.median([rs[i].peaks[2] for i in ids]))  # noqa: E731
    assert med(off, ok_on) < 0.85 * med(level, ok_on)
