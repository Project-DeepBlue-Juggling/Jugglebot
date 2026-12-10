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


def test_log_stamp_accepts_clock_and_epoch(monkeypatch):
    # the launch log's own HH:MM:SS.mmm with an explicit date and zone (AEDT = UTC+11)
    t = cf.log_stamp_to_epoch("17:50:01.536", "2026-12-10", 11.0)
    assert abs(t - (1796821200.0 + 17 * 3600 + 50 * 60 + 1.536)) < 1e-6
    assert cf.log_stamp_to_epoch("1796885401.5", None) == 1796885401.5  # bare epoch still accepted
    assert cf.bag_date("/x/2026-12-10_17-47-13/") == "2026-12-10"


def test_parse_log_strips_ansi_and_reads_clock(tmp_path):
    f = tmp_path / "l.log"
    f.write_text("\x1b[2m17:50:01.536\x1b[0m \x1b[94mskill\x1b[0m HUMAN-CATCH-LOB id=8 seq=0 outcome=CAUGHT arrival_deg=11.2 x\n")
    rows = cf.parse_log(str(f), "2026-12-10", 11.0)
    assert rows[0]["id"] == 8 and abs(rows[0]["log_t"] - (1796821200.0 + 17 * 3600 + 50 * 60 + 1.536)) < 1e-6


def test_link_track_follows_ball_carried_by_the_cup():
    # after landing the Ball rides the Hand (Platform frame moves fast) but is static in the Cup frame
    ts = DT * np.arange(40)
    cup = np.tile(np.array([[5.0, 3.0, 10.0]]), (40, 1))
    cup[:20, 2] = 200.0 - 5900.0 * ts[:20]
    cup[:20, 2] = np.maximum(cup[:20, 2], 10.0)
    hand_dz = -1300.0 * ts  # Hand dives at 1.3 m/s: the Platform-frame point is cup + seat
    plat = cup + np.stack([np.zeros(40), np.zeros(40), hand_dz + 300.0], axis=1)
    frames = [(float(t), plat[i][None, :], cup[i][None, :]) for i, t in enumerate(ts)]
    lt, lp = cf.link_track(frames, seed_t=float(ts[3]))
    assert len(lt) == 40


def test_is_settled():
    t = np.arange(0, 0.2, DT)
    still = np.tile([1.0, 2.0, 3.0], (len(t), 1)) + 0.5 * np.random.RandomState(0).randn(len(t), 3)
    rolling = still + np.stack([t * 600.0, 0 * t, 0 * t], axis=1)
    assert cf.is_settled(t, still)
    assert not cf.is_settled(t, rolling)


def test_hand_marker_residuals_follow_the_tilt():
    # a Platform tilted 8 deg about x; the Hand marker rides rigidly, so the residual in the Platform frame is zero
    ang = np.radians(8.0)
    pose = (10.0, 20.0, 800.0, np.sin(ang / 2), 0.0, 0.0, np.cos(ang / 2))
    assert abs(cf.tilt_deg(pose) - 8.0) < 1e-6
    rev = 0.05
    hm_local = np.array([cf.HAND_MARKER_XY_MM[0], cf.HAND_MARKER_XY_MM[1], cf.hand_marker_local_z(rev)])
    from jugglebot.tracking.trapped_ball import INITIAL_HEIGHT_MM, quat_to_matrix
    R = quat_to_matrix(*pose[3:7])  # to_platform_frame computes (world - c) @ R, so world = c + local @ R.T
    world = np.array([pose[0], pose[1], pose[2] + INITIAL_HEIGHT_MM]) + (hm_local + np.array([3.0, 0, 0])) @ R.T
    seg = [(1.0 + 0.01 * k, world[None, :], pose) for k in range(5)]
    hand = np.array([[0.0, rev, 0.0, 0.0, 0.0], [5.0, rev, 0.0, 0.0, 0.0]])
    out = cf.hand_marker_residuals(seg, np.full(5, rev), hand, tl=0.5)
    assert len(out) == 5 and abs(out[0][0] - 8.0) < 1e-6
    assert np.allclose(out[0][1], [3.0, 0, 0], atol=1e-6)
