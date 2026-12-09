"""IDEA-34: the colinear Cup (``human_catch_colinear_cup``, default False).

The switch moves only the touch-down pin of the human Catch
(``schedule.compile_human_catch(colinear_cup=...)``): off, the Skill is the
level Catch bit for bit; on, the pin is ``tilt_to_receive`` of the
plan-instant Fit, so the Cup axis is anti-parallel to the arrival at the
Catch knot, up to the 12 deg clamp.  A re-aim keeps the first plan's pin
(it rides on the Skill).  Logbook ``2026-12-10-human-catch-colinear-cup``.
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from sim import human_catch_gate as g
from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.trajectory import tilt_geometry as tg

#: an 8.2 deg arrival (the 2026-12-09 median) leaning toward -x / +y
ARGS = ((-40.0, 10.0, 830.0), (600.0, -500.0, -5400.0), 100.7, 100.0, 0.05)


def _fields_equal(a, b):
    for f in dataclasses.fields(a):
        x, y = getattr(a, f.name), getattr(b, f.name)
        if f.name in ('site', 'landing_prior'):       # carry ndarrays
            for ff in dataclasses.fields(x):
                assert np.array_equal(getattr(x, ff.name),
                                      getattr(y, ff.name)), ff.name
        else:
            assert x == y, f.name


def test_switch_off_is_the_level_catch_bit_for_bit():
    base = g.sc.compile_human_catch(*ARGS)
    off = g.sc.compile_human_catch(*ARGS, colinear_cup=False)
    _fields_equal(off.skills[0], base.skills[0])
    assert base.skills[0].receive_tilt == (0.0, 0.0)
    assert hc.HumanCatchPolicy().colinear_cup is False


def test_switch_on_pins_the_cup_anti_parallel_to_the_arrival():
    sk = g.sc.compile_human_catch(*ARGS, colinear_cup=True).skills[0]
    want = tg.tilt_to_receive(np.asarray(ARGS[1], float))
    assert np.allclose(sk.receive_tilt, want, atol=1e-12)
    assert sk.fixed_tilt is None
    assert hc.cup_residual_deg(sk.receive_tilt, ARGS[1]) < 0.5
    assert hc.tilt_deg_of(sk.receive_tilt) == pytest.approx(
        hc.arrival_deg_from_vel(ARGS[1]), abs=1e-6)
    # everything but the pin is the level Catch's
    base = g.sc.compile_human_catch(*ARGS).skills[0]
    _fields_equal(dataclasses.replace(sk, receive_tilt=(0.0, 0.0)), base)


def test_the_clamp_binds_at_12_deg_and_leaves_the_rest_as_residual():
    """A 20 deg arrival: the pin saturates at MAX_TILT_DEG toward the
    thrower and the residual is the 8 deg the clamp withholds."""
    a = math.radians(20.0)
    vel = (5000.0 * math.sin(a), 0.0, -5000.0 * math.cos(a))
    sk = g.sc.compile_human_catch(ARGS[0], vel, *ARGS[2:],
                                  colinear_cup=True).skills[0]
    assert hc.tilt_deg_of(sk.receive_tilt) == pytest.approx(tg.MAX_TILT_DEG,
                                                            abs=1e-6)
    assert hc.cup_residual_deg(sk.receive_tilt, vel) == pytest.approx(
        8.0, abs=1e-6)
    axis = tg.cup_axis(*sk.receive_tilt)
    assert axis[0] < 0.0          # the Cup leans toward the thrower (-x)


def test_a_held_tilt_and_the_colinear_cup_are_refused_together():
    with pytest.raises(ValueError, match='colinear_cup'):
        hc.HumanCatchPolicy(tilt_deg=8.0, colinear_cup=True)
    with pytest.raises(ValueError, match='colinear_cup'):
        g.sc.compile_human_catch(*ARGS, fixed_tilt=(0.05, 0.05),
                                 colinear_cup=True)
    # a level fixed_tilt is the level Catch, so the pair is fine there
    sk = g.sc.compile_human_catch(*ARGS, fixed_tilt=(0.0, 0.0),
                                  colinear_cup=True).skills[0]
    assert sk.receive_tilt != (0.0, 0.0)


def test_a_reaim_keeps_the_first_plans_pin():
    """The executor builds every re-aim terminal from the same Skill
    (``_catch_terminal`` reads ``skill.receive_tilt``), so a re-aim moves the
    touch-down, never the attitude: the design choice of the logbook entry
    (the Fit's direction moves 0.7 deg median, 1.2 max)."""
    import inspect
    from jugglebot.motion.skills import executor as ex
    src = inspect.getsource(ex.SkillExecutor._catch_terminal)
    assert 'receive_tilt=skill.receive_tilt' in src


def test_feeds_and_robot_throws_do_not_read_the_switch():
    """Only the human Catch compiler takes it: the columns feed CATCH and the
    reload keep their own pins."""
    import inspect
    for fn in (g.sc.compile_reload, g.sc.compile_columns):
        assert 'colinear_cup' not in inspect.signature(fn).parameters


def test_the_attitude_line_names_the_colinear_cup():
    assert hc.HumanCatchPolicy().attitude_text() == (
        'Level (Tilt 0); full Banking (scale 1)')
    text = hc.HumanCatchPolicy(colinear_cup=True,
                               banking_scale=0.0).attitude_text()
    assert text.startswith('Level wait; colinear Cup at each Catch')
    assert text.endswith('Banking off (scale 0)')


def test_the_lob_line_carries_the_commanded_tilt_and_residual():
    line = hc.format_lob_line((7, 0), 'CAUGHT', cup_tilt_deg=8.04,
                              cup_res_deg=0.73)
    assert line.endswith('cup_tilt_deg=8.0 cup_res_deg=0.7')
    assert 'cup_' not in hc.format_lob_line((7, 0), 'CAUGHT')
    assert hc.cup_residual_deg((0.0, 0.0), (0.0, 0.0, -4000.0)) == 0.0
    assert hc.cup_residual_deg((0.0, 0.0), (0.0, 0.0, 0.0)) is None
    assert hc.tilt_deg_of(None) is None


def test_the_nomination_rehearses_the_clamp_pin_toward_the_azimuth():
    base = dict(pattern='human_catch', apex_m=0.9, separation_mm=100.0,
                dwell_s=0.27)
    c = nom.NominationConfig(**base, hc_colinear_cup=True)
    sk = nom.compile_schedule(c).skills[0]
    assert hc.tilt_deg_of(sk.receive_tilt) == pytest.approx(
        nom.HC_COLINEAR_NOMINAL_DEG, abs=1e-6)
    axis = tg.cup_axis(*sk.receive_tilt)
    az = math.degrees(math.atan2(axis[1], axis[0]))
    assert az == pytest.approx(c.hc_tilt_az_deg, abs=1e-6)
    off = nom.compile_schedule(nom.NominationConfig(**base)).skills[0]
    assert off.receive_tilt == (0.0, 0.0)
