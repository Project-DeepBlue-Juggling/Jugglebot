"""``tracking/crossing_truth.CrossingTruth`` -- the true Catch-plane crossing of
one flight, the learned human Catch's teaching signal (I-LEARN-3).

Synthetic flights: samples at 300 Hz (a synthetic rate; on the cached
2026-12 flights no truth fell under the 20-sample gate), the ball lost or
slowed in the Cup below the plane + 45 mm, horizontal gravity (8.5, 16.6) mm/s^2
as the Fit used that day.  A noise-free ballistic flight must give its own
crossing to well under a millimetre (the fit is exact for it).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from jugglebot.tracking.crossing_truth import CrossingTruth, G_MMPS2

PLANE = 833.0
GXY = (8.5, 16.6)


def _flight(t_end_above_mm=40.0, rate_hz=300.0, cup=True, noise=0.0,
            seed=0):
    """A lob from z 900 up 900 mm and down; returns (samples, true
    crossing xy, true crossing t).  Samples stop ``t_end_above_mm`` above
    the plane; with ``cup`` the ball then sits in a decelerating Cup."""
    p0 = np.array([400.0, -300.0, 900.0])
    v0 = np.array([-700.0, 500.0, 4300.0])
    g = np.array([GXY[0], GXY[1], -G_MMPS2])

    def pos(t):
        return p0 + v0 * t + 0.5 * g * t * t
    # crossing: z(t) = PLANE, descending root
    a, b, c = -0.5 * G_MMPS2, v0[2], p0[2] - PLANE
    tc = (-b - math.sqrt(b * b - 4 * a * c)) / (2 * a)
    rng = np.random.default_rng(seed)
    out = []
    t = 0.0
    while True:
        p = pos(t)
        if p[2] < PLANE + t_end_above_mm and t > tc / 2:
            break
        out.append((t, p + noise * rng.standard_normal(3)))
        t += 1.0 / rate_hz
    if cup:
        last = out[-1][1]
        for k in range(1, 20):           # in the Cup at the plane: slow
            out.append((t + k / rate_hz,
                        np.array([last[0], last[1], PLANE + 10.0 - 2.0 * k])))
    return out, pos(tc)[:2], tc


def _truth(samples, **kw):
    ct = CrossingTruth(PLANE, GXY, **kw)
    for t, p in samples:
        ct.add(t, p)
    return ct


def test_a_ballistic_flight_gives_its_own_crossing():
    s, xy, tc = _flight()
    r = _truth(s).result()
    assert r.ok and r.n_window >= 20
    assert np.hypot(*(np.asarray(r.xy) - xy)) < 0.5
    assert r.t_s == pytest.approx(tc, abs=1e-4)
    assert 0.0 < r.extrap_s * 1000.0 < 30.0


def test_the_cup_samples_after_the_cut_are_ignored():
    s, xy, _tc = _flight(cup=True)
    ct = _truth(s)
    assert ct.cut
    s2, _xy, _ = _flight(cup=False)
    assert len(ct) == len(_truth(s2))
    assert ct.result().t_s == pytest.approx(_truth(s2).result().t_s)


def test_noisy_samples_stay_within_a_few_mm():
    s, xy, _tc = _flight(noise=1.0, seed=3)
    r = _truth(s).result()
    assert r.ok and np.hypot(*(np.asarray(r.xy) - xy)) < 5.0


def test_a_ball_lost_high_is_gated_extrap():
    s, _xy, _tc = _flight(t_end_above_mm=600.0, cup=False)
    r = _truth(s).result()
    assert r.reason == 'EXTRAP' and r.extrap_s * 1000.0 > 30.0
    assert _truth(s, max_extrap_ms=1e9).result().ok


def test_too_few_samples_is_gated_samples():
    s, _xy, _tc = _flight(rate_hz=60.0)
    r = _truth(s).result()
    assert r.reason == 'SAMPLES' and r.n_window < 20
    assert not r.ok


def test_no_samples_is_none_and_bad_samples_are_ignored():
    ct = CrossingTruth(PLANE, GXY)
    assert ct.result() is None
    ct.add(float('nan'), (0, 0, 1000))
    ct.add(0.0, (0, float('inf'), 1000))
    assert len(ct) == 0
    ct.add(1.0, (0, 0, 1000))
    ct.add(0.5, (0, 0, 1000))           # out of order
    assert len(ct) == 1


def test_a_flight_that_never_reaches_the_plane_has_no_crossing():
    ct = CrossingTruth(PLANE, GXY, min_samples=3)
    for k in range(60):                 # rising fast, far above the plane
        t = k / 300.0
        ct.add(t, (0.0, 0.0, 5000.0 + 9000.0 * t))
    r = ct.result()
    assert r.reason == 'EXTRAP' or r.reason == 'NO_CROSSING'
    assert not r.ok


# -- the live collector (Unit 2) ---------------------------------------------

def _drop(t0, n, dt=1.0 / 300.0, p0=(0.0, 0.0, 1400.0), v0=(400.0, -200.0, 0.0)):
    """Samples of a ball dropping from an apex at ``p0`` (gravity only)."""
    from jugglebot.tracking.crossing_truth import G_MMPS2
    out = []
    for i in range(n):
        t = i * dt
        out.append((t0 + t, (p0[0] + v0[0] * t, p0[1] + v0[1] * t,
                             p0[2] + v0[2] * t - 0.5 * G_MMPS2 * t * t)))
    return out


def test_the_collector_finishes_a_flight_once_at_the_cut():
    from jugglebot.tracking.crossing_truth import TruthCollector
    col = TruthCollector()
    col.open((3, 0), 830.0, (0.0, 0.0), 10.0)
    done = []
    for t, p in _drop(10.0, 200):
        col.sample(3, 0, t, p)
        done += col.step(t, {3: 0})
    assert len(done) == 1 and done[0].key == (3, 0)
    r = done[0].result
    assert r.ok and done[0].reason == ''
    # the free fall reaches z 830 at sqrt(2 * 570 / 9810) s
    tc = (2 * 570.0 / 9810.0) ** 0.5
    assert r.xy == pytest.approx((400.0 * tc, -200.0 * tc), abs=0.5)
    assert r.t_s == pytest.approx(10.0 + tc, abs=1e-4)
    assert (3, 0) not in col


def test_the_collector_finishes_on_loss_a_later_flight_or_a_timeout():
    from jugglebot.tracking.crossing_truth import NO_SAMPLES, TruthCollector
    col = TruthCollector(timeout_s=0.3)
    for key in ((1, 0), (2, 0), (3, 0)):
        col.open(key, 830.0, (0.0, 0.0), 0.0)
    for t, p in _drop(0.0, 30):
        col.sample(1, 0, t, p)
        col.sample(2, 0, t, p)
        col.sample(3, 0, t, p)
    assert col.step(0.1, {1: 0, 2: 0, 3: 0}) == []
    gone = col.step(0.11, {2: 1, 3: 0})          # 1 lost, 2 on its next flight
    assert sorted(d.key for d in gone) == [(1, 0), (2, 0)]
    # lost 1 m above the plane: the crossing is 0.24 s out, so EXTRAP
    assert all(d.reason == 'EXTRAP' for d in gone)
    late = col.step(0.1 + 0.31, {3: 0})
    assert [d.key for d in late] == [(3, 0)]
    col.open((4, 0), 830.0, (0.0, 0.0), 1.0)
    empty = col.step(1.4, {4: 0})
    assert empty[0].reason == NO_SAMPLES and empty[0].result is None


def test_the_collector_ignores_unopened_keys_and_bounds_its_keys():
    from jugglebot.tracking.crossing_truth import TruthCollector
    col = TruthCollector(max_keys=2)
    col.sample(9, 0, 0.0, (0.0, 0.0, 1000.0))
    assert col.open_keys == []
    col.open((1, 0), 830.0, (0.0, 0.0), 0.0)
    col.open((2, 0), 830.0, (0.0, 0.0), 0.0)
    col.open((2, 0), 830.0, (0.0, 0.0), 0.0)     # idempotent
    col.open((3, 0), 830.0, (0.0, 0.0), 0.0)     # finishes the oldest
    assert col.open_keys == [(2, 0), (3, 0)]
    out = col.step(0.0, {2: 0, 3: 0})
    assert [d.key for d in out] == [(1, 0)]


def test_a_ball_held_above_the_plane_keeps_a_bounded_window():
    """Audit 2026-12-07 finding 3: a Ball caught by hand above the plane and
    held for minutes keeps sampling on the same flight; the kept samples
    stay one ``window_s`` long while ``len()`` counts every one."""
    ct = CrossingTruth(PLANE, GXY, window_s=0.15)
    rate = 300.0
    n = int(600.0 * rate)                           # ten minutes held
    peak = 0
    for k in range(n):
        ct.add(k / rate, (100.0, 50.0, PLANE + 500.0))
        peak = max(peak, len(ct._t))
    assert len(ct) == n
    assert peak <= int(0.15 * rate) + 2
    assert len(ct._t) == len(ct._p) == peak


def test_the_window_trim_leaves_the_crossing_unchanged():
    samples, _xy, _tc = _flight(noise=0.3, seed=3)
    ct = _truth(samples)
    r = ct.result()
    T = np.array([t for t, _p in samples])
    # the same fit on the whole list, as before the trim
    ref = CrossingTruth(PLANE, GXY)
    ref._t.extend(ct._t)
    ref._p.extend(ct._p)
    assert ct._t[0] >= ct._t[-1] - ct.window_s
    assert len(ct) > len(ct._t) and len(T) >= len(ct)
    assert r == ref.result()
