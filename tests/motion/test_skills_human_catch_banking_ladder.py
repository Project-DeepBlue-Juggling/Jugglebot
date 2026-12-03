"""The human Catch's Banking scale and Banking ladder (IDEA-32 / TKT-119,
2026-12-01): ``cup_realize.RealizeConfig.banking_scale``,
``CycleGoals.banking_scale``, ``CatchTerminal.banking_scale``,
``HumanCatchPolicy(banking_scale=, banking_ladder=)`` and
``human_catch.walk_banking_ladder``.

**Marker policy: UNMARKED (per-commit).**  ``motion/`` planner surface.
"""
from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.trajectory import cup_realize as cr
from jugglebot.motion.trajectory import tilt_geometry as tg
from jugglebot.motion import unified_cycle as uc


@dataclasses.dataclass
class _Res:
    code: str

    @property
    def ok(self):
        return self.code == 'OK'


def _plan_from(table):
    calls = []

    def plan(scale):
        calls.append(scale)
        return _Res(table[scale])
    return plan, calls


# -- the walk ----------------------------------------------------------------

def test_the_walk_tries_the_rungs_in_order_and_takes_the_first_that_plans():
    plan, calls = _plan_from({1.0: 'LIMIT_JERK', 0.5: 'OK', 0.0: 'OK'})
    walk = hc.walk_banking_ladder(plan, (1.0, 0.5, 0.0), lambda r: r.ok)
    assert calls == [1.0, 0.5]                    # 0.0 never solved
    assert walk.planned and walk.scale == 0.5 and walk.rung == 1
    assert walk.tried == ((1.0, 'LIMIT_JERK'), (0.5, 'OK'))
    assert walk.result.code == 'OK'


def test_a_walk_with_no_planning_rung_returns_the_last_refusal():
    plan, calls = _plan_from({1.0: 'LIMIT_JERK', 0.5: 'LIMIT_ACC',
                              0.0: 'HAND_LIMIT_C2'})
    walk = hc.walk_banking_ladder(plan, (1.0, 0.5, 0.0), lambda r: r.ok)
    assert calls == [1.0, 0.5, 0.0]
    assert not walk.planned and walk.scale is None and walk.rung is None
    assert walk.result.code == 'HAND_LIMIT_C2'


@pytest.mark.parametrize('code', sorted(hc.LADDER_FINAL_CODES))
def test_a_refusal_no_banking_changes_ends_the_walk(code):
    plan, calls = _plan_from({1.0: code, 0.5: 'OK', 0.0: 'OK'})
    walk = hc.walk_banking_ladder(plan, (1.0, 0.5, 0.0), lambda r: r.ok)
    assert calls == [1.0] and not walk.planned


def test_a_one_rung_walk_is_the_single_solve():
    plan, calls = _plan_from({1.0: 'LIMIT_JERK'})
    walk = hc.walk_banking_ladder(plan, (1.0,), lambda r: r.ok)
    assert calls == [1.0] and walk.result.code == 'LIMIT_JERK'
    with pytest.raises(ValueError):
        hc.walk_banking_ladder(plan, (), lambda r: r.ok)


def test_the_banking_line_names_the_rung_and_every_try():
    plan, _ = _plan_from({1.0: 'LIMIT_JERK', 0.5: 'OK'})
    walk = hc.walk_banking_ladder(plan, (1.0, 0.5, 0.0), lambda r: r.ok)
    assert hc.format_banking_line((541, 3), walk) == (
        'HUMAN-CATCH-BANKING id=541 seq=3 rung=1 scale=0.5 '
        'tried=1:LIMIT_JERK,0.5:OK')
    plan, _ = _plan_from({1.0: 'LIMIT_JERK', 0.5: 'MARGIN', 0.0: 'MARGIN'})
    walk = hc.walk_banking_ladder(plan, (1.0, 0.5, 0.0), lambda r: r.ok)
    assert 'rung=NONE scale=NONE' in hc.format_banking_line((480, 0), walk)


# -- the policy --------------------------------------------------------------

def test_the_ladder_is_off_by_default_and_the_scale_is_full():
    pol = hc.HumanCatchPolicy()
    assert pol.banking_ladder is False and pol.banking_scale == 1.0
    assert pol.banking_rungs() == (1.0,)


@pytest.mark.parametrize('scale,rungs', [(1.0, (1.0, 0.5, 0.0)),
                                          (0.5, (0.5, 0.25, 0.0)),
                                          (0.0, (0.0,))])
def test_the_ladder_rungs_are_fractions_of_the_scale(scale, rungs):
    pol = hc.HumanCatchPolicy(banking_scale=scale, banking_ladder=True)
    assert pol.banking_rungs() == rungs


@pytest.mark.parametrize('bad', [-0.1, 1.5, float('nan')])
def test_a_banking_scale_outside_0_1_is_refused(bad):
    with pytest.raises(ValueError):
        hc.HumanCatchPolicy(banking_scale=bad)
    with pytest.raises(ValueError):
        sg.CatchTerminal(landing_mm=[0, 0, 830], landing_vel_mm_s=[0, 0, -4000],
                         t_land_s=0.5, rest_site_mm=[0, 0, 750],
                         banking_scale=bad)


def test_a_partial_bank_is_a_standalone_catch_field():
    tt = sg.ThrowAfterCatch(t_release_s=1.0, site_mm=[0, 0, 860],
                            target_mm=[0, 0, 860], flight_s=0.5)
    with pytest.raises(ValueError, match='then_throw'):
        sg.CatchTerminal(landing_mm=[0, 0, 830], landing_vel_mm_s=[0, 0, -4000],
                         t_land_s=0.5, rest_site_mm=[0, 0, 750],
                         then_throw=tt, banking_scale=0.5)


# -- the planner -------------------------------------------------------------

def _acc():
    """A cup acceleration series that is seated at every knot but the dive
    (knots 4-5 faster than g), with lateral content to bank into."""
    t = np.linspace(0.0, 1.0, 12)
    acc = np.stack([3.0 * np.sin(2 * np.pi * t), -2.0 * np.cos(np.pi * t),
                    np.zeros_like(t)], axis=1)
    acc[4:6, 2] = -12.0
    return acc


def test_full_banking_is_the_unscaled_prescription_bit_for_bit():
    """Default-off = today: at scale 1.0 every seated knot is
    ``tilt_to_receive(g - a_cup)`` exactly, as before the field existed."""
    acc = _acc()
    cfg = cr.RealizeConfig()
    assert cfg.banking_scale == 1.0
    raw = cr._banking_raw(acc, cfg)
    g_vec = np.array([0.0, 0.0, -float(cfg.gravity_mps2)])
    for k in (0, 1, 2, 3, 6, 11):
        assert np.array_equal(raw[k], tg.tilt_to_receive(
            g_vec - acc[k], max_tilt_deg=cfg.max_tilt_deg))
    assert np.array_equal(raw[4], raw[3]) and np.array_equal(raw[5], raw[3])


def test_a_partial_bank_scales_every_seated_knot_and_keeps_the_seam_pin():
    acc = _acc()
    full = cr._banking_raw(acc, cr.RealizeConfig())
    half = cr._banking_raw(acc, cr.RealizeConfig(banking_scale=0.5))
    assert np.allclose(half, 0.5 * full, rtol=0, atol=1e-15)
    assert not np.any(cr._banking_raw(acc, cr.RealizeConfig(banking_scale=0.0)))
    # an unseated knot 0 carries the (never scaled) seam pin
    acc[0, 2] = -12.0
    start = (0.01, -0.02)
    out = cr._banking_raw(acc, cr.RealizeConfig(banking_scale=0.5), start)
    assert tuple(out[0]) == start


def test_the_scale_reaches_the_realize_config_through_the_goals():
    from jugglebot.motion.trajectory.limits import TrajectoryLimits
    import jugglebot.hardware_config as hw
    limits = TrajectoryLimits.from_config(hw)
    assert uc.build_realize_config(limits).banking_scale == 1.0
    assert uc.build_realize_config(limits,
                                   banking_scale=0.25).banking_scale == 0.25
    assert uc.CycleGoals(period_s=1.0).banking_scale == 1.0
