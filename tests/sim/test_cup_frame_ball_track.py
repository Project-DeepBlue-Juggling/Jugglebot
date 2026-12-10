"""Synthetic-track tests for tools/probes/cup_frame_ball_track.py (pure geometry + classifier).

Tracks are Cup-frame ballistic falls at ~5.9 m/s sampled at 300 Hz (the Mocap rate), z up the Cup
axis, origin at the seated Ball centre. Sample step (about 20 mm) is the real one.
"""
from __future__ import annotations

import importlib.util
import os

import numpy as np

_P = os.path.join(os.path.dirname(__file__), "..", "..", "tools", "probes", "cup_frame_ball_track.py")
_spec = importlib.util.spec_from_file_location("cup_frame_ball_track", _P)
cf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cf)

DT = 1.0 / 300.0


def _fall(x0, y0, vz=-5900.0, z0=300.0, t_end=0.12):
    t = np.arange(0.0, t_end, DT)
    return t, np.stack([np.full_like(t, x0), np.full_like(t, y0), z0 + vz * t], axis=1)


def _bounce(x, y):
    """Falls to z=0 on the axis, then rebounds upward and out (a real bounce-out)."""
    t1, a = _fall(x, y, t_end=0.0575)  # z 300 -> about -39: the centre reaches the seated level
    t2 = t1[-1] + DT * np.arange(1, 25)
    z2 = a[-1, 2] + 3000.0 * (t2 - t1[-1])  # leaves upward at 3 m/s
    b = np.stack([np.full_like(t2, x) + 400.0 * (t2 - t1[-1]), np.full_like(t2, y), z2], axis=1)
    return np.concatenate([t1, t2]), np.concatenate([a, b])


def test_caught_like_fall_into_cup_centre():
    t, P = _fall(0.0, 0.0, t_end=0.07)
    P[:, 2] = np.maximum(P[:, 2], 0.0)  # seated: rides at z=0
    r = cf.classify_track(t, P)
    assert r["cls"] == "IN_STAYED"
    assert cf.end_inside_seat(P[-1])


def test_in_then_out():
    t, P = _bounce(5.0, 0.0)
    r = cf.classify_track(t, P)
    assert r["cls"] == "IN_THEN_OUT", r
    assert r["min_d_rim_mm"] < cf.BALL_R_MM


def test_rim_strike_grazes_rim_without_entering():
    t, P = _fall(55.0, 0.0)  # 20 mm outside a 35 mm rim, descends past the rim plane
    P = P.copy()
    # deflect upward-outward after it reaches the rim plane (no entry)
    k = int(np.argmax(P[:, 2] <= 5.0))
    P[k:, 2] = P[k, 2] + 2000.0 * (t[k:] - t[k])
    P[k:, 0] = P[k, 0] + 1500.0 * (t[k:] - t[k])
    r = cf.classify_track(t, P)
    assert r["cls"] == "RIM_STRIKE", r
    assert r["min_d_rim_mm"] <= cf.BALL_R_MM + cf.RIM_CONTACT_TOL_MM


def test_clean_miss_100mm_out():
    t, P = _fall(135.0, 0.0)  # 100 mm outside the rim
    r = cf.classify_track(t, P)
    assert r["cls"] == "CLEAN_MISS", r
    assert r["min_d_rim_mm"] > cf.BALL_R_MM + cf.RIM_CONTACT_TOL_MM


def test_unknown_when_few_samples_or_never_descends():
    t, P = _fall(0.0, 0.0, t_end=0.02)
    assert cf.classify_track(t[:4], P[:4])["cls"] == "UNKNOWN"
    assert cf.classify_track(t, P)["cls"] == "UNKNOWN"  # z stays above 135 mm (needs the crossing)


def test_cup_frame_and_rim_distance():
    s = cf.seat_centre(2.0)
    assert np.allclose(cf.to_cup_frame(s[None, :], 2.0), 0.0)
    assert abs(float(cf.rim_distance(35.0, cf.RIM_Z_MM))) < 1e-9


def test_link_track_follows_ball_and_ignores_fixture():
    t, P = _fall(10.0, 5.0, t_end=0.1)
    fixture = np.array([[150.0, 150.0, 20.0]])
    frames = [(float(tt), np.vstack([p[None, :], fixture]), np.vstack([p[None, :], fixture])) for tt, p in zip(t, P)]
    lt, lp = cf.link_track(frames, seed_t=float(t[3]))
    assert len(lt) == len(t)
    assert np.allclose(lp, P)
