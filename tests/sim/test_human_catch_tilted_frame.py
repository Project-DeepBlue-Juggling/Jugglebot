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
The tilted frame plans 13 at 4 deg (median / max Leg jerk 65.6k / 135k
mm/s^3) and 13 at 8 deg (63.4k / 168k), losing the two far edge-aimed lobs
469 and 532 at both: the prototype's § 3 row, number for number.  Before
the rows, today's ``fixed_tilt`` planned 12 (4 deg, median 101k) and 8
(8 deg, 163k).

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
#: The lobs the level gate plans that the tilted frame does not, at 4 and
#: 8 deg (plan § 3: far, edge-aimed, already the level plan's tightest on
#: Leg acceleration; P2 is the bounded attempt at them).
FAR_LOBS = {469, 532}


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


@pytest.mark.parametrize('deg, n_ok, jerk_median', [(4.0, 13, 65599.0),
                                                    (8.0, 13, 63387.0)])
def test_the_tilted_frame_plan_counts_at_4_and_8_deg(level, tilted, deg,
                                                     n_ok, jerk_median):
    res = tilted[deg]
    ok = {i for i, r in res.items() if r.ok}
    level_ok = {i for i, r in level.items() if r.ok}
    assert len(level_ok) == 15
    assert len(ok) == n_ok
    assert level_ok - ok == FAR_LOBS
    assert ok <= level_ok
    assert sum(1 for r in res.values() if r.code == 'SETTLE_SITE') == 10
    peaks = np.array([res[i].peaks for i in ok])
    assert float(np.median(peaks[:, 2])) == pytest.approx(jerk_median,
                                                          rel=0.02)
    # every planned lob is inside the Sitting limits
    assert np.all(peaks <= np.array(LIMITS[:3]))
    # and the tilted frame is what cut the Leg jerk: a third under the
    # level Catch's median (98.9k)
    level_peaks = np.array([level[i].peaks for i in level_ok])
    assert np.median(peaks[:, 2]) < 0.7 * np.median(level_peaks[:, 2])


def test_the_rows_plan_lobs_todays_fixed_tilt_refused(level, tilted):
    """The finding the rows were built for: before them, a 4 deg
    ``fixed_tilt`` refused 469 ``LIMIT_JERK`` and 543 ``MARGIN`` (the Legs
    cancelling the stroke's lateral projection).  With them 543 plans
    (113k), and 469 is a ``MARGIN`` on Leg acceleration, not jerk."""
    at4 = tilted[4.0]
    assert level[543].ok and at4[543].ok
    assert at4[469].code == 'MARGIN'
    assert at4[469].peaks[2] < LIMITS[2]


def test_the_return_rest_at_the_tilt_plans(lobs):
    """The RETURN REST at the held Tilt, from a tilted-frame Catch's own
    rest terminal, plans (lob 490, the nearest to the wait Site)."""
    gate = g.HumanCatchGate(limits=LIMITS, pretilt_deg=8.0,
                            catch_mode='fixed', with_return=True)
    res = gate.check(next(lob for lob in lobs if lob.id == 490))
    assert res.ok
    assert res.ret is not None and res.ret[0] == 'OK'
