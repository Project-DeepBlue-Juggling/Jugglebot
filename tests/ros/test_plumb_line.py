"""Mocap plumb line (jugglebot.plumb_line): gravity direction from a hanging weight.

Contract under test. Four unlabelled markers (a 3-marker bracket, one tip marker
on the string) among dozens of decoys give, per frame, the suspension point and
the tip (``find_plumb_line``); a window of frames gives the horizontal gravity
vector (``PlumbLineEstimator``); ``decide`` says ADOPT / PENDING / REFUSED
against the last accepted record. Pinned here:

* SIGN: a bob displaced toward +x from its suspension point means gx > 0
  (this repo has had this sign backwards once: tools/probes/level_vs_ballfit.py);
* exact recovery of a known gravity direction, with and without noise/swing;
* every refusal reason, singly, and two gate failures at once;
* decide(): the band, the geometry caps, the config (no-geometry) reference;
* the state file round-trip and its malformed-file fallbacks.

Synthetic data only, built from the committed template.
"""
from __future__ import annotations

import json
import math

import numpy as np
import pytest

from jugglebot import plumb_line as pl
from jugglebot.tracking.ballistics import GRAVITY_MMPS2

G = GRAVITY_MMPS2
TPL = pl.load_plumb_template()
S0 = np.array([500.0, -300.0, 2300.0])      # suspension point in the Mocap frame
PERIOD_S = 2.65


# ---------------------------------------------------------------------------
#  Synthetic scene
# ---------------------------------------------------------------------------

def rot_between(a, b):
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(a @ b)
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1.0 + c)


def rot_about(axis, deg):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    a = math.radians(deg)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


TRUE_DOWN = unit([0.0044, 0.0084, -1.0])     # ~ 9.5 mrad tilt: gx = 43.1, gy = 82.4 mm/s^2


def expected_g(d):
    return G * d[0] / -d[2], G * d[1] / -d[2]


def place_bracket(down=TRUE_DOWN, yaw_deg=0.0, wobble_deg=3.0, origin=S0):
    """(R, t): bracket local -> Mocap with its hole roughly along ``down``."""
    R = rot_between(TPL.design_down, down)
    R = rot_about(down, yaw_deg) @ R
    R = rot_about([1.0, 0.3, 0.0], wobble_deg) @ R
    t = origin - R @ TPL.suspension_mm
    return R, t


def triangle_from_sides(a, b, c):
    """Points A, B, C with |AB| = a, |AC| = b, |BC| = c."""
    x = (a * a + b * b - c * c) / (2 * a)
    return np.array([[0, 0, 0], [a, 0, 0], [x, math.sqrt(b * b - x * x), 0]])


class Scene:
    """A bracket, a pendulum tip and decoys; ``frame(t)`` -> (n, 3) points."""

    def __init__(self, down=TRUE_DOWN, L=1750.0, yaw_deg=0.0, wobble_deg=3.0, swing_mm=0.0,
                 noise_mm=0.0, n_decoys=45, seed=1, tip_present=True, second_bracket=False,
                 extra_decoys=True, bracket_drift_mm_per_s=0.0, length_wobble_mm=0.0,
                 flip_bracket=False):
        self.rng = np.random.default_rng(seed)
        self.down = unit(down)
        self.L = L
        self.swing = swing_mm
        self.noise = noise_mm
        self.tip_present = tip_present
        self.drift = bracket_drift_mm_per_s
        self.length_wobble = length_wobble_mm
        R, t = place_bracket(self.down, yaw_deg, wobble_deg)
        if flip_bracket:                       # hole axis up: the bracket is upside down
            R = rot_about([1.0, 0.0, 0.0], 180.0) @ R
            t = S0 - R @ TPL.suspension_mm
        self.R, self.t = R, t
        self.bracket = TPL.markers_mm @ R.T + t
        self.susp = R @ TPL.suspension_mm + t
        helper = np.array([1.0, 0.0, 0.0]) if abs(self.down[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        self.e1 = unit(np.cross(self.down, helper))
        self.e2 = np.cross(self.down, self.e1)
        phase = self.rng.uniform(0, 2 * math.pi, 2)
        self.phase = phase
        decoys = []
        while len(decoys) < n_decoys:
            p = np.array([self.rng.uniform(-3000, 3000), self.rng.uniform(-3000, 3000),
                          self.rng.uniform(0, 2800)])
            if np.hypot(*(p[:2] - self.susp[:2])) > 400.0:      # keep random decoys out of the line's column
                decoys.append(p)
        if extra_decoys:
            decoys.append(self.susp + np.array([5.0, 3.0, -600.0]))     # near-vertical, too short a line
            decoys.append(self.susp + np.array([-4.0, 6.0, -2800.0]))   # near-vertical, too long a line
            s12, s13, s23 = TPL.sides_mm
            tri = triangle_from_sides(s12 + 3.0, s13 + 3.0, s23 + 3.0)   # every side 3 mm off
            decoys.extend(list(tri + np.array([-1500.0, 800.0, 1000.0])))
        if second_bracket:
            R2 = rot_about([0, 0, 1], 70.0)
            decoys.extend(list(TPL.markers_mm @ R2.T + np.array([-1200.0, -900.0, 1200.0])))
        self.decoys = np.array(decoys)

    def tip_at(self, tt):
        w = 2 * math.pi / PERIOD_S
        lat = (self.e1 * self.swing * math.cos(w * tt + self.phase[0])
               + self.e2 * 0.6 * self.swing * math.sin(w * tt + self.phase[1]))
        bob = self.down * self.length_wobble * math.sin(3.1 * tt)
        return self.susp + self.down * self.L + lat + bob

    def frame(self, tt, shuffle=True, drop_bracket=None, drop_tip=False):
        br = self.bracket + np.array([self.drift * tt, 0.0, 0.0])
        pts = [br, self.decoys]
        if drop_bracket is not None:
            pts[0] = np.delete(br, drop_bracket, axis=0)
        if self.tip_present and not drop_tip:
            pts.append(self.tip_at(tt)[None])
        P = np.vstack(pts)
        if self.noise:
            P = P + self.rng.normal(0.0, self.noise, P.shape)
        if shuffle:
            P = P[self.rng.permutation(len(P))]
        return P


def run_window(scene, seconds=12.0, hz=30.0, dropout=0.0, finder=True):
    """Feed the scene through the finder into an estimator; (estimator, n_found)."""
    est = pl.PlumbLineEstimator(TPL)
    found = 0
    n = int(seconds * hz) + 1
    for i in range(n):
        tt = i / hz
        drop = scene.rng.random() < dropout
        P = scene.frame(tt, drop_tip=drop)
        res = pl.find_plumb_line(P, TPL)
        found += bool(res.ok)
        est.add(tt, res)
    return est, found


def tilt_error_mrad(meas, down):
    gx, gy = expected_g(down)
    return 1000.0 * math.hypot(meas.gx_mmps2 - gx, meas.gy_mmps2 - gy) / G


def direct_obs(R, t, tip):
    """A PlumbObservation built straight from geometry (bypasses the finder)."""
    Q = TPL.markers_mm @ R.T + t
    susp = R @ TPL.suspension_mm + t
    d = tip - susp
    return pl.PlumbObservation(bracket_mm=Q, R=R, suspension_mm=susp, tip_mm=np.asarray(tip, float),
                               bracket_rms_mm=0.0, line_length_mm=float(np.linalg.norm(d)),
                               orientation_deg=0.0)


def direct_window(tip_fn, bracket_fn=None, seconds=12.0, hz=10.0, miss_every=0):
    est = pl.PlumbLineEstimator(TPL)
    for i in range(int(seconds * hz) + 1):
        tt = i / hz
        if miss_every and i % miss_every == 0:
            est.add(tt, None)
            continue
        R, t = np.eye(3), np.zeros(3)
        if bracket_fn is not None:
            t = bracket_fn(tt)
        est.add(tt, direct_obs(R, t, tip_fn(tt, t)))
    return est


def codes(x):
    return [r.code for r in x.reasons]


# ---------------------------------------------------------------------------
#  Finder
# ---------------------------------------------------------------------------

def test_finder_recovers_suspension_and_tip_exactly_noise_free():
    sc = Scene()
    res = pl.find_plumb_line(sc.frame(0.0), TPL)
    assert res.ok, res.reasons
    assert np.allclose(res.suspension_mm, sc.susp, atol=1e-9)
    assert np.allclose(res.tip_mm, sc.tip_at(0.0), atol=1e-9)
    assert res.bracket_rms_mm < 1e-9
    assert abs(res.line_length_mm - 1750.0) < 1e-9


def test_marker_order_does_not_matter():
    sc = Scene()
    P = sc.frame(0.0, shuffle=False)
    a = pl.find_plumb_line(P, TPL)
    for seed in range(5):
        Q = P[np.random.default_rng(seed).permutation(len(P))]
        b = pl.find_plumb_line(Q, TPL)
        assert b.ok
        assert np.allclose(a.suspension_mm, b.suspension_mm, atol=1e-9)
        assert np.allclose(a.tip_mm, b.tip_mm, atol=1e-9)


def test_hint_gives_same_result_as_no_hint():
    sc = Scene(noise_mm=0.3)
    first = pl.find_plumb_line(sc.frame(0.0), TPL)
    P = sc.frame(0.1)
    plain = pl.find_plumb_line(P, TPL)
    hinted = pl.find_plumb_line(P, TPL, hint=first)
    assert plain.ok and hinted.ok
    assert hinted.bracket_indices == plain.bracket_indices and hinted.tip_index == plain.tip_index
    assert np.allclose(hinted.suspension_mm, plain.suspension_mm, atol=1e-12)
    assert np.allclose(hinted.tip_mm, plain.tip_mm, atol=1e-12)


def test_hint_that_no_longer_matches_falls_back_to_full_search():
    sc = Scene()
    first = pl.find_plumb_line(sc.frame(0.0), TPL)
    sc2 = Scene(yaw_deg=90.0, seed=2)                 # bracket moved far from the hint
    P = sc2.frame(0.0)
    assert np.allclose(pl.find_plumb_line(P, TPL, hint=first).suspension_mm, sc2.susp, atol=1e-9)


def test_arbitrary_bracket_yaw_does_not_change_the_answer():
    outs = []
    for yaw in (0.0, 37.0, 141.0, 250.0):
        sc = Scene(yaw_deg=yaw, seed=3)
        est, found = run_window(sc, seconds=10.5, hz=10.0)
        assert found == len(est)
        m = est.measure()
        assert m.ok, m.reasons
        outs.append((m.gx_mmps2, m.gy_mmps2))
    assert np.ptp(np.array(outs), axis=0).max() < 1e-6 * G


def test_works_with_200_markers():
    sc = Scene(n_decoys=200, seed=4)
    assert pl.find_plumb_line(sc.frame(0.0), TPL).ok


def test_rows_with_nan_and_extra_columns_are_tolerated():
    sc = Scene()
    P = sc.frame(0.0)
    P = np.hstack([P, np.full((len(P), 1), 0.4)])                   # residual column
    P = np.vstack([P, [np.nan, np.nan, np.nan, 0.0]])
    assert pl.find_plumb_line(P, TPL).ok


def test_reason_no_bracket_when_a_bracket_marker_is_missing():
    res = pl.find_plumb_line(Scene().frame(0.0, drop_bracket=1), TPL)
    assert not res.ok and res.codes == [pl.R_NO_BRACKET]


def test_reason_too_few_points():
    res = pl.find_plumb_line(np.zeros((3, 3)), TPL)
    assert res.codes == [pl.R_TOO_FEW_POINTS]


def test_reason_bracket_ambiguous_with_a_second_copy():
    res = pl.find_plumb_line(Scene(second_bracket=True).frame(0.0), TPL)
    assert not res.ok and res.codes == [pl.R_BRACKET_AMBIGUOUS]


def test_reason_tip_not_found_when_only_out_of_range_decoys_hang_below():
    res = pl.find_plumb_line(Scene().frame(0.0, drop_tip=True), TPL)
    assert not res.ok and res.codes == [pl.R_TIP_NOT_FOUND]


def test_reason_tip_ambiguous_with_two_markers_in_the_cone():
    sc = Scene()
    P = np.vstack([sc.frame(0.0), sc.susp + sc.down * 1500.0 + [3.0, 2.0, 0.0]])
    res = pl.find_plumb_line(P, TPL)
    assert not res.ok and res.codes == [pl.R_TIP_AMBIGUOUS]


def test_reason_orientation_when_bracket_is_upside_down_mirrored_correspondence():
    """The bracket flipped over: the labelled triangle still fits, the tip hangs
    on the wrong side of its plane; the orientation check is what rejects it."""
    res = pl.find_plumb_line(Scene(flip_bracket=True).frame(0.0), TPL)
    assert not res.ok and res.codes == [pl.R_ORIENTATION_MISMATCH]


def test_reason_orientation_when_the_string_is_far_from_the_hole_axis():
    sc = Scene(wobble_deg=40.0)
    res = pl.find_plumb_line(sc.frame(0.0), TPL)
    assert not res.ok and res.codes == [pl.R_ORIENTATION_MISMATCH]


def test_triangle_decoy_with_sides_3mm_off_is_not_a_bracket():
    sc = Scene(n_decoys=0, extra_decoys=True)
    P = sc.frame(0.0, drop_bracket=0)           # only the 3-mm-off triangle (+ the tip) can match
    assert pl.find_plumb_line(P, TPL).codes == [pl.R_NO_BRACKET]


# ---------------------------------------------------------------------------
#  Window estimator: recovery and the sign
# ---------------------------------------------------------------------------

def test_exact_recovery_noise_free():
    sc = Scene(seed=5)
    est, found = run_window(sc, seconds=10.5, hz=10.0)
    m = est.measure()
    assert m.ok, m.reasons
    assert tilt_error_mrad(m, TRUE_DOWN) < 1e-6
    gx, gy = expected_g(TRUE_DOWN)
    assert m.gx_mmps2 == pytest.approx(gx, abs=1e-6) and m.gy_mmps2 == pytest.approx(gy, abs=1e-6)
    assert m.line_length_mm == pytest.approx(1750.0, abs=1e-6)
    assert m.suspension_mm == pytest.approx(sc.susp, abs=1e-8)
    assert m.frames_used == m.frames_offered == found
    assert m.tilt_mrad == pytest.approx(1000 * math.hypot(TRUE_DOWN[0], TRUE_DOWN[1]) / -TRUE_DOWN[2], rel=1e-3)


def test_recovery_with_noise_swing_and_dropouts_within_0p2_mrad():
    sc = Scene(L=1750.0, swing_mm=1.5, noise_mm=0.3, seed=6)
    est, found = run_window(sc, seconds=12.0, hz=30.0, dropout=0.04)
    m = est.measure()
    assert m.ok, m.reasons
    assert tilt_error_mrad(m, TRUE_DOWN) < 0.2
    assert 0.5 < m.swing_halfrange_mm < 2.5
    assert m.frames_used < m.frames_offered
    assert m.sigma_method == 'blocks' and 0.0 < m.sigma_mrad < 0.5
    assert m.window_s == pytest.approx(12.0, abs=1e-9)


def test_sign_pin_bob_displaced_plus_x_means_gx_positive():
    """Hand-computable: tip 1.75 mm toward +x at 1750 mm below -> gx = +G * 0.001."""
    plus_x = direct_window(lambda t, o: TPL.suspension_mm + o + [1.75, 0.0, -1750.0])
    m = plus_x.measure()
    assert m.gx_mmps2 == pytest.approx(G * 0.001, rel=1e-9) and m.gx_mmps2 > 0
    assert m.gy_mmps2 == pytest.approx(0.0, abs=1e-9)
    assert m.tilt_x_mrad == pytest.approx(1.0, rel=1e-9)
    minus_y = direct_window(lambda t, o: TPL.suspension_mm + o + [0.0, -3.5, -1750.0]).measure()
    assert minus_y.gy_mmps2 == pytest.approx(-G * 0.002, rel=1e-9) and minus_y.gy_mmps2 < 0
    assert minus_y.tilt_y_mrad == pytest.approx(-2.0, rel=1e-9)


def test_sign_pin_through_the_finder_chain():
    sc = Scene(down=unit([0.02, 0.0, -1.0]), seed=7)                 # hangs toward +x
    est, _ = run_window(sc, seconds=10.5, hz=10.0)
    m = est.measure()
    assert m.gx_mmps2 == pytest.approx(G * 0.02, rel=1e-9) and m.gx_mmps2 > 0
    assert m.gy_mmps2 == pytest.approx(0.0, abs=1e-6)
    assert m.direction[2] < 0 and m.direction[0] > 0


# ---------------------------------------------------------------------------
#  Window estimator: quality gates
# ---------------------------------------------------------------------------

def _clean_tip(t, o):
    return TPL.suspension_mm + o + [3.0, 6.0, -1750.0]


def test_gate_window_too_short():
    m = direct_window(_clean_tip, seconds=5.0).measure()
    assert not m.ok and codes(m) == [pl.R_WINDOW_TOO_SHORT]


def test_gate_valid_fraction_low():
    m = direct_window(_clean_tip, miss_every=2).measure()          # half the frames missed
    assert not m.ok and codes(m) == [pl.R_VALID_FRACTION_LOW]


def test_gate_swing_too_large():
    w = 2 * math.pi / PERIOD_S
    m = direct_window(lambda t, o: _clean_tip(t, o) + [8.0 * math.cos(w * t), 0.0, 0.0], seconds=13.25).measure()
    assert not m.ok and codes(m) == [pl.R_SWING_TOO_LARGE]
    assert m.swing_halfrange_mm > pl.MAX_SWING_MM


def test_gate_bracket_rms_high():
    est = pl.PlumbLineEstimator(TPL)
    for i in range(121):
        o = direct_obs(np.eye(3), np.zeros(3), TPL.suspension_mm + [3.0, 6.0, -1750.0])
        o.bracket_mm = o.bracket_mm.copy()
        o.bracket_mm[2] += unit(o.bracket_mm[2] - o.bracket_mm[0]) * 4.5   # a side 4.5 mm long: no rigid fit
        est.add(i / 10.0, o)
    m = est.measure()
    assert not m.ok and codes(m) == [pl.R_BRACKET_RMS_HIGH]


def test_gate_bracket_moved():
    m = direct_window(_clean_tip, bracket_fn=lambda t: np.array([0.5 * t, 0.0, 0.0])).measure()
    # the tip moves with the bracket, so the block means walk too: DIRECTION_UNSTABLE rides along
    assert not m.ok and set(codes(m)) == {pl.R_BRACKET_MOVED, pl.R_DIRECTION_UNSTABLE}


def test_gate_length_unstable():
    m = direct_window(lambda t, o: _clean_tip(t, o) + [0.0, 0.0, 6.0 * math.sin(2.0 * t)]).measure()
    assert not m.ok and codes(m) == [pl.R_LENGTH_UNSTABLE]


def test_gate_tilt_too_large():
    m = direct_window(lambda t, o: TPL.suspension_mm + o + [40.0, 0.0, -1750.0]).measure()   # 22.9 mrad
    assert not m.ok and codes(m) == [pl.R_TILT_TOO_LARGE]


def test_two_gate_failures_are_both_listed():
    w = 2 * math.pi / PERIOD_S
    m = direct_window(lambda t, o: _clean_tip(t, o) + [8.0 * math.cos(w * t), 0.0, 0.0],
                      bracket_fn=lambda t: np.array([0.5 * t, 0.0, 0.0]), seconds=13.25).measure()
    assert set(codes(m)) == {pl.R_SWING_TOO_LARGE, pl.R_BRACKET_MOVED}


def test_window_short_and_valid_fraction_both_listed():
    m = direct_window(_clean_tip, seconds=5.0, miss_every=2).measure()
    assert set(codes(m)) == {pl.R_WINDOW_TOO_SHORT, pl.R_VALID_FRACTION_LOW}


def test_refusal_when_nothing_was_found():
    est = pl.PlumbLineEstimator(TPL)
    for i in range(50):
        est.add(i * 0.3, pl.find_plumb_line(Scene(tip_present=False).frame(0.0), TPL))
    r = est.measure()
    assert not r.ok and isinstance(r, pl.PlumbLineRefusal)
    assert pl.R_NO_VALID_FRAMES in codes(r) and pl.R_VALID_FRACTION_LOW in codes(r)
    assert pl.PlumbLineEstimator(TPL).measure().reasons[0].code == pl.R_NO_VALID_FRAMES


def test_estimator_prune_and_clear():
    est = direct_window(_clean_tip)
    n = len(est)
    est.prune_before(6.0)
    assert 0 < len(est) < n
    est.clear()
    assert len(est) == 0


def test_gate_direction_unstable_when_the_bob_creeps_within_the_swing_gate():
    """A bob creeping 0 -> 5.5 mm over the window (half-range 2.75 mm, full range
    5.5 mm: both swing gates pass) walks the block means; only the estimator's own
    block sigma sees it."""
    m = direct_window(lambda t, o: TPL.suspension_mm + o + [3.0 + 5.5 * t / 12.0, 6.0, -1750.0],
                      seconds=12.0).measure()
    assert not m.ok and codes(m) == [pl.R_DIRECTION_UNSTABLE]
    assert m.sigma_method == 'blocks' and m.sigma_mrad > pl.MAX_SIGMA_MRAD
    assert m.swing_halfrange_mm < pl.MAX_SWING_MM


def test_direction_sigma_gate_does_not_apply_to_the_frame_fallback():
    """With < 3 blocks (a short window) sigma is the optimistic per-frame figure:
    WINDOW_TOO_SHORT is the gate that fires, never DIRECTION_UNSTABLE."""
    m = direct_window(lambda t, o: TPL.suspension_mm + o + [3.0 + 0.5 * t, 6.0, -1750.0], seconds=5.0).measure()
    assert m.sigma_method == 'frames' and pl.R_DIRECTION_UNSTABLE not in codes(m)


def _stray_window(frac_stray=0.02, lateral_mm=85.0):
    est = pl.PlumbLineEstimator(TPL)
    n = 121
    stray = set(np.linspace(3, n - 4, max(1, round(frac_stray * n)), dtype=int).tolist())
    for i in range(n):
        tip = TPL.suspension_mm + [3.0, 6.0, -1750.0]
        if i in stray:
            tip = tip + [lateral_mm, 0.0, 0.0]          # another marker, at the tip's depth
        est.add(i / 10.0, direct_obs(np.eye(3), np.zeros(3), tip))
    return est, len(stray)


def test_stray_tip_frames_do_not_bias_the_direction():
    """2 % of frames carry a marker 85 mm lateral at the tip's depth. A plain mean
    is ~0.8 mrad off; the median + lateral outlier drop leaves < 0.1 mrad, and the
    dropped frames count as invalid."""
    est, n_stray = _stray_window(0.02)
    m = est.measure()
    assert m.ok, m.reasons
    clean = TPL.suspension_mm + [3.0, 6.0, -1750.0]
    want = clean - TPL.suspension_mm
    want = want / np.linalg.norm(want)
    assert tilt_error_mrad(m, want) < 0.1
    assert m.frames_dropped == n_stray and m.frames_used == m.frames_offered - n_stray
    # the same frames through a plain mean would have been ~0.8 mrad off (the failure this pins)
    tips = np.array([o.tip_mm for o in est._obs])
    plain = (tips.mean(axis=0) - m.suspension_mm)
    plain /= np.linalg.norm(plain)
    assert 1000.0 * abs(plain[0] - want[0]) > 0.7


def test_many_stray_frames_fail_the_valid_fraction_not_the_direction():
    est, _ = _stray_window(0.30)
    m = est.measure()
    assert pl.R_VALID_FRACTION_LOW in codes(m) and m.frames_dropped > 0


def test_a_burst_inside_the_lateral_cut_still_trips_the_full_range_gate():
    """A few frames 7 mm lateral (inside the 9 mm outlier cut) stay in the window; the
    percentile half-range ignores them, the full-range gate does not."""
    est = pl.PlumbLineEstimator(TPL)
    for i in range(121):
        tip = TPL.suspension_mm + [3.0, 6.0, -1750.0] + ([9.0, 0.0, 0.0] if i in (40, 41, 80) else [0, 0, 0])
        est.add(i / 10.0, direct_obs(np.eye(3), np.zeros(3), tip))
    m = est.measure()
    assert m.swing_halfrange_mm < pl.MAX_SWING_MM and pl.R_SWING_TOO_LARGE in codes(m)
    assert 'full range' in [r for r in m.reasons if r.code == pl.R_SWING_TOO_LARGE][0].detail


def _sine_window(amp_mm):
    w = 2 * math.pi / PERIOD_S
    return direct_window(lambda t, o: _clean_tip(t, o) + [amp_mm * math.sin(w * t), 0.0, 0.0],
                         seconds=13.25).measure()


def test_swing_gate_boundary_2p5_passes_3p5_refuses():
    ok, bad = _sine_window(2.5), _sine_window(3.5)
    assert ok.ok, ok.reasons
    assert pl.R_SWING_TOO_LARGE in codes(bad) and bad.swing_halfrange_mm > pl.MAX_SWING_MM


def _fraction_window(valid_fraction):
    est = pl.PlumbLineEstimator(TPL)
    n = 121
    drop = set(np.linspace(5, n - 6, round((1.0 - valid_fraction) * n), dtype=int).tolist())
    for i in range(n):
        est.add(i / 10.0, None if i in drop else direct_obs(np.eye(3), np.zeros(3), _clean_tip(0, np.zeros(3))))
    return est.measure()


def test_valid_fraction_boundary_0p85_passes_0p75_refuses():
    ok, bad = _fraction_window(0.85), _fraction_window(0.75)
    assert ok.ok, ok.reasons
    assert codes(bad) == [pl.R_VALID_FRACTION_LOW]


def test_a_hinted_marker_that_moved_3mm_falls_back_and_does_not_return_the_stale_triple():
    sc = Scene()
    first = pl.find_plumb_line(sc.frame(0.0), TPL)
    assert first.ok
    P = sc.frame(0.1, shuffle=False)
    side = unit(sc.bracket[0] - sc.bracket[1])
    i0 = int(np.argmin(np.linalg.norm(P - sc.bracket[0], axis=1)))
    P[i0] = P[i0] + 3.0 * side                      # |M1M2| now 3 mm long: beyond the 1.5 mm tolerance
    hinted = pl.find_plumb_line(P, TPL, hint=first)
    plain = pl.find_plumb_line(P, TPL)
    assert not hinted.ok and hinted.codes == [pl.R_NO_BRACKET]      # full search ran and found nothing
    assert not plain.ok and plain.codes == hinted.codes


def test_anchor_rules_and_round_trip(tmp_path):
    m = _good()
    first = pl.accepted_record(m, '2026-11-01T00:00:00Z', 'auto')                    # first ever: its own anchor
    assert first.anchor is not None and first.anchor.when_iso == first.when_iso and first.anchor.anchor is None
    auto = pl.accepted_record(m, '2026-11-05T00:00:00Z', 'auto', previous=first)    # keeps the anchor
    assert auto.anchor == first.anchor
    owner = pl.accepted_record(m, '2026-11-09T00:00:00Z', 'owner', previous=auto)   # owner re-anchors
    assert owner.anchor.when_iso == owner.when_iso and owner.anchor.how == 'owner'
    off = pl.accepted_record(m, '2026-11-10T00:00:00Z', 'offline-owner', previous=auto)
    assert off.anchor.how == 'offline-owner'
    p = str(tmp_path / 's.json')
    pl.dump_reference(p, auto)
    back, why = pl.load_reference(p, [43.0, 83.0])
    assert why == [] and back == auto and json.load(open(p))['schema'] == 1
    legacy = pl.reference_to_dict(auto)
    del legacy['anchor']                                  # an old schema-1 file: still loads, anchor unknown
    assert pl.reference_from_dict(legacy).anchor is None
    legacy['anchor'] = {'schema': 1, 'gx_mmps2': 'bad'}   # a damaged anchor does not discard the vector
    assert pl.reference_from_dict(legacy).anchor is None
    assert pl.anchor_distance_mrad(pl.reference_from_dict(pl.reference_to_dict(auto))) == pytest.approx(0.0, abs=1e-9)


# ---------------------------------------------------------------------------
#  decide()
# ---------------------------------------------------------------------------

def _good():
    sc = Scene(swing_mm=1.0, noise_mm=0.3, seed=8)
    est, _ = run_window(sc, seconds=12.0, hz=20.0)
    m = est.measure()
    assert m.ok, m.reasons
    return m


def _ref_offset(m, mrad, with_geometry=True, dsusp=0.0, dlen=0.0):
    return pl.PlumbReference(m.gx_mmps2 + mrad * G / 1000.0, m.gy_mmps2,
                             (tuple(m.suspension_mm + [dsusp, 0, 0]) if with_geometry else None),
                             (m.line_length_mm + dlen) if with_geometry else None,
                             '2026-11-30T09:00:00', 'plumb' if with_geometry else 'config')


def test_decide_adopt_inside_band():
    m = _good()
    d = pl.decide(m, _ref_offset(m, 0.8))
    assert d.outcome == pl.ADOPT and d.reasons == []
    assert d.delta_mrad == pytest.approx(0.8, rel=1e-6)


def test_decide_pending_just_outside_band():
    m = _good()
    d = pl.decide(m, _ref_offset(m, 1.2))
    assert d.outcome == pl.PENDING and codes(d) == [pl.R_DIRECTION_MOVED]
    assert '1.20 mrad' in d.reasons[0].detail


def test_decide_pending_on_moved_suspension():
    m = _good()
    d = pl.decide(m, _ref_offset(m, 0.1, dsusp=8.0))
    assert d.outcome == pl.PENDING and codes(d) == [pl.R_SUSPENSION_MOVED]
    assert d.delta_suspension_mm == pytest.approx(8.0, abs=1e-6) and '8.0 mm' in d.reasons[0].detail


def test_decide_pending_on_changed_length():
    m = _good()
    d = pl.decide(m, _ref_offset(m, 0.1, dlen=-9.0))
    assert d.outcome == pl.PENDING and codes(d) == [pl.R_LENGTH_CHANGED]
    assert d.delta_length_mm == pytest.approx(9.0, abs=1e-6)


def test_decide_lists_every_pending_reason():
    m = _good()
    d = pl.decide(m, _ref_offset(m, 2.0, dsusp=8.0, dlen=8.0))
    assert set(codes(d)) == {pl.R_DIRECTION_MOVED, pl.R_SUSPENSION_MOVED, pl.R_LENGTH_CHANGED}


def test_decide_refused_when_swinging():
    sc = Scene(swing_mm=8.0, seed=9)
    est, _ = run_window(sc, seconds=13.25, hz=20.0)
    m = est.measure()
    d = pl.decide(m, _ref_offset(m, 0.0))
    assert d.outcome == pl.REFUSED and codes(d) == [pl.R_SWING_TOO_LARGE]


def test_decide_refused_on_a_refusal_object():
    r = pl.PlumbLineEstimator(TPL).measure()
    d = pl.decide(r, pl.config_reference([43.0, 83.0]))
    assert d.outcome == pl.REFUSED and codes(d)[0] == pl.R_NO_VALID_FRAMES


def test_decide_with_config_reference_has_no_geometry_comparison():
    m = _good()
    near = pl.decide(m, pl.config_reference([m.gx_mmps2 + 5.0, m.gy_mmps2]))     # ~0.5 mrad
    assert near.outcome == pl.ADOPT and near.delta_suspension_mm is None and near.delta_length_mm is None
    far = pl.decide(m, pl.config_reference([m.gx_mmps2 + 50.0, m.gy_mmps2]))
    assert far.outcome == pl.PENDING and codes(far) == [pl.R_DIRECTION_MOVED]


# ---------------------------------------------------------------------------
#  State file and summaries
# ---------------------------------------------------------------------------

def test_state_round_trip(tmp_path):
    m = _good()
    rec = pl.accepted_record(m, '2026-11-30T09:15:00', 'owner')
    assert rec.source == 'plumb' and rec.how == 'owner' and rec.has_geometry
    p = str(tmp_path / 'plumb_state.json')
    pl.dump_reference(p, rec)
    back, why = pl.load_reference(p, [43.0, 83.0])
    assert why == []
    assert back == rec
    assert json.load(open(p))['schema'] == pl.STATE_SCHEMA


def test_state_missing_malformed_and_unknown_schema_fall_back_to_config(tmp_path):
    cfg = [43.0, 83.0]
    ref, why = pl.load_reference(str(tmp_path / 'absent.json'), cfg)
    assert ref.source == 'config' and not ref.has_geometry and codes(type('X', (), {'reasons': why})) == [pl.R_STATE_MISSING]
    bad = tmp_path / 'bad.json'
    bad.write_text('{not json')
    assert pl.load_reference(str(bad), cfg)[1][0].code == pl.R_STATE_MALFORMED
    bad.write_text('[1, 2]')
    assert pl.load_reference(str(bad), cfg)[1][0].code == pl.R_STATE_MALFORMED
    bad.write_text(json.dumps({'schema': 99, 'gx_mmps2': 1.0, 'gy_mmps2': 2.0}))
    ref, why = pl.load_reference(str(bad), cfg)
    assert why[0].code == pl.R_STATE_SCHEMA_UNKNOWN and (ref.gx_mmps2, ref.gy_mmps2) == (43.0, 83.0)
    bad.write_text(json.dumps({'schema': 1, 'gx_mmps2': 'x', 'gy_mmps2': 2.0}))
    assert pl.load_reference(str(bad), cfg)[1][0].code == pl.R_STATE_MALFORMED
    bad.write_text(json.dumps({'schema': 1, 'gx_mmps2': 1.0, 'gy_mmps2': 2.0, 'suspension_mm': [1, 2, 3]}))
    assert pl.load_reference(str(bad), cfg)[1][0].code == pl.R_STATE_MALFORMED


def test_summary_lines():
    m = _good()
    rec = pl.accepted_record(m, '2026-11-30T09:15:00')
    ok = pl.format_summary(pl.decide(m, _ref_offset(m, 0.21)))
    assert ok.startswith('Plumb line OK: gravity_world_xy=(') and 'mm/s^2' in ok and 'tilt ' in ok
    assert 'adopted (0.21 mrad from last accepted 2026-11-30)' in ok and '\n' not in ok
    pend = pl.format_summary(pl.decide(m, _ref_offset(m, 3.0)))
    assert 'PENDING' in pend and pl.R_DIRECTION_MOVED in pend and 'not applied' in pend
    sc = Scene(swing_mm=8.0, seed=9)
    est, _ = run_window(sc, seconds=13.25, hz=20.0)
    ref = pl.format_summary(pl.decide(est.measure(), rec))
    assert 'REFUSED' in ref and pl.R_SWING_TOO_LARGE in ref and 'keeping plumb gravity_world_xy' in ref
    cfg = pl.format_summary(pl.decide(m, pl.config_reference([m.gx_mmps2, m.gy_mmps2])))
    assert 'from last accepted config' in cfg
