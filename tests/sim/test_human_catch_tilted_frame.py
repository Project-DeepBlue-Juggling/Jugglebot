"""FEAT-74 P1: the tilted-frame Cup rows through ``sim/human_catch_gate.py``.

A ``fixed_tilt`` Catch (the ``human_catch`` pre-tilt) is planned with the
lateral objective and the lateral jerk box on the Platform channel
``cup_xy - lam·cup_z`` (``cup_cycle.CatchEvent.lateral_lever``, set by
``unified_cycle._events_for`` from ``fixed_tilt`` alone), so the Legs no
longer pay for the lateral projection of the Hand's stroke.  Plan:
``plans/active/tilted-frame-cup-solver.md`` § 3 (the prototype's numbers)
and § 6 P1.

Pinned here (run 2026-12-01, Sitting limits 600 / 5200 / 200000, Hand 4500,
az +36 deg, the 27 recorded lobs of 2026-11-30): 10 lobs are
``SETTLE_SITE`` at every Tilt, 17 reach the planner, the level Catch plans 15.
With the P2 Platform-channel acceleration box
(``unified_cycle.tilted_frame_acc_xy``) the tilted frame plans 16 at 4 deg
(median Leg jerk 71.4k mm/s^3) and 16 at 8 deg (69.5k): every lob the level
Catch plans, plus 541 (level ``LIMIT_JERK``).  P1 alone planned 13 at both,
losing the far edge-aimed lobs 469 and 532 on Leg acceleration (5093 / 5641
mm/s^2 for 469); before P1, today's ``fixed_tilt`` planned 12 (4 deg,
median 101k) and 8 (8 deg, 163k).  Diagnosis: logbook
``2026-12-01-tilted-frame-far-lob-acceleration``.

**Marker policy: UNMARKED (per-commit).**  It drives ``motion/skills`` and
the planner substrate through the executor's own install gate, the
hardware-safety surface that is never demoted to ``nightly``.  It lives in
its own file (not ``test_human_catch_gate.py``) so that file's Banking-ladder
work and this one do not share a hunk.
"""
from __future__ import annotations

import numpy as np
import pytest

from sim import human_catch_gate as g

LIMITS = (600.0, 5200.0, 200000.0, 4500.0)
#: The far edge-aimed lobs the P1 rows lost on Leg acceleration at 4 and
#: 8 deg (plan § 3) and the P2 box plans.
FAR_LOBS = {469, 532}
#: Planned by the tilted frame and refused by the level Catch (LIMIT_JERK).
GAINED = {541}


@pytest.fixture(scope='module')
def lobs():
    return g.load_lobs()


@pytest.fixture(scope='module')
def level(lobs):
    return {r.id: r for r in g.HumanCatchGate(limits=LIMITS).run(lobs)}


def _tilted(lobs, deg):
    gate = g.HumanCatchGate(limits=LIMITS, pretilt_deg=deg,
                            catch_mode='fixed', with_return=False)
    return {r.id: r for r in gate.run(lobs)}


@pytest.fixture(scope='module')
def tilted(lobs):
    return {deg: _tilted(lobs, deg) for deg in (4.0, 8.0)}


# RE-PINNED 2026-12-02 (BUG-170, MARGIN_FRAC_ACC 0.94 on Leg acceleration only):
# lob 480 (Leg acceleration 4754 level, 4881 and 4858 mm/s^2 tilted, between
# 0.90 and 0.94 of 5200) now plans level and tilted, so 15 -> 16 level and
# 16 -> 17 tilted; jerk medians 71354 -> 71954 and 69508 -> 74411.
@pytest.mark.parametrize('deg, n_ok, jerk_median', [(4.0, 17, 71954.0),
                                                    (8.0, 17, 74411.0)])
def test_the_tilted_frame_plan_counts_at_4_and_8_deg(level, tilted, deg,
                                                     n_ok, jerk_median):
    res = tilted[deg]
    ok = {i for i, r in res.items() if r.ok}
    level_ok = {i for i, r in level.items() if r.ok}
    assert len(level_ok) == 16
    assert len(ok) == n_ok
    assert level_ok <= ok and FAR_LOBS <= ok
    assert ok - level_ok == GAINED
    assert sum(1 for r in res.values() if r.code == 'SETTLE_SITE') == 10
    peaks = np.array([res[i].peaks for i in ok])
    assert float(np.median(peaks[:, 2])) == pytest.approx(jerk_median,
                                                          rel=0.02)
    # every planned lob is inside the Sitting limits
    assert np.all(peaks <= np.array(LIMITS[:3]))
    # and the tilted frame is what cut the Leg jerk: about 0.73 to 0.75 of the
    # level Catch's median (98.9k), with the three high-jerk far lobs and,
    # since 2026-12-02, lob 480 in the set (the bound was 0.75 until then;
    # 8 deg reads 0.753 with lob 480)
    level_peaks = np.array([level[i].peaks for i in level_ok])
    assert np.median(peaks[:, 2]) < 0.76 * np.median(level_peaks[:, 2])


def test_the_far_lobs_plan_inside_the_admissible_margin(level, tilted):
    """FEAT-74 P2: the far lobs 469 and 532 (aims about 165 mm from the
    wait Site, beyond the Cup from the thrower) plan at 4 and 8 deg with Leg
    acceleration inside 0.9 of the limit.  Under P1 alone 469 read 5093
    (4 deg, ``MARGIN``) and 5641 (8 deg, ``LIMIT_ACC``) mm/s^2: the stroke
    from the rest height to the catch plane along the leaning axis carries
    the Cup toward the thrower, so the Platform has to reach about 18 mm
    further away from the thrower at 8 deg and brake harder before
    touch-down.  Before P1, a 4 deg ``fixed_tilt`` refused 469 ``LIMIT_JERK``
    and 543 ``MARGIN``; 543 plans too."""
    for deg in (4.0, 8.0):
        res = tilted[deg]
        for i in FAR_LOBS:
            assert res[i].ok, (deg, i, res[i].code)
            assert res[i].peaks[1] < 0.9 * LIMITS[1]
            assert res[i].peaks[2] < 0.9 * LIMITS[2]
    assert level[543].ok and tilted[4.0][543].ok


def test_the_return_rest_at_the_tilt_plans(lobs):
    """The RETURN REST at the held Tilt, from a tilted-frame Catch's own
    rest terminal, plans (lob 490, the nearest to the wait Site)."""
    gate = g.HumanCatchGate(limits=LIMITS, pretilt_deg=8.0,
                            catch_mode='fixed', with_return=True)
    res = gate.check(next(lob for lob in lobs if lob.id == 490))
    assert res.ok
    assert res.ret is not None and res.ret[0] == 'OK'


def test_the_acc_box_is_the_leg_limit_at_the_catch_platform_pose():
    """``unified_cycle.tilted_frame_acc_xy``: the per-axis box ``A`` at which
    the worst Leg's acceleration at the Catch's Platform pose, ``max over
    the box's corners of |J_i,xy · a|``, is exactly the Leg limit; tighter
    for a far Catch (lob 469's aim) than at the wait Site."""
    from jugglebot.motion import unified_cycle as uc
    from jugglebot.motion.geometry import StewartGeometry
    from jugglebot.motion.trajectory import cup_cycle as cc
    from jugglebot.motion.trajectory import feasibility as fz
    from jugglebot.motion.trajectory import tilt_geometry as tg
    geom = StewartGeometry()
    lim = g.nom.sitting_limits(*LIMITS)
    rcfg = uc.build_realize_config(lim, banking=False)
    tilt = g.pretilt(8.0, 36.0)
    lam = np.asarray(tg.cup_axis(*tilt)[:2])

    def box(xy_mm):
        site = np.array([xy_mm[0], xy_mm[1], 830.0]) / 1000.0
        catch = cc.CatchEvent(0, 0.3, site, np.array([0.0, 0.0, -4.0]),
                              lateral_lever=lam)
        a = uc.tilted_frame_acc_xy(catch, tilt, lim, geom, rcfg)
        p = site[:2] * 1000.0 - lam * (830.0 - tg.CUP_TILT_CENTER_Z_MM)
        J = fz._batched_jacobian(np.array(
            [[p[0], p[1], rcfg.active_z_mm, tilt[0], tilt[1], 0.0]]), geom)[0][0]
        corners = np.array([[sx, sy] for sx in (-1, 1) for sy in (-1, 1)]) * a
        worst = np.max(np.abs(J[:, :2] @ corners.T)) * 1000.0      # mm/s^2
        assert worst == pytest.approx(LIMITS[1], rel=1e-12)
        return a

    far, wait = box((-128.0, -150.0)), box(g.WAIT_XY)
    assert 6.8 < far < 7.1 and wait > 8.5
