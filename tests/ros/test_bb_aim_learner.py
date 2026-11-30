"""Tests for jugglebot.bb_aim_learner (BUG-160): Ball Butler's online aim learner.

Pure module, no ROS. The law, gates, cap and persistence are the design
report's (offline/report-bb-learner-design.md, 2026-11-30); the replay
regression replays the 12 Feeds of the launch of 2026-11-30 20:26
(bbl_feeds.csv, the Tracker's Fit as the learner's measurement, the offline
free-fall fit as the score).
"""
from __future__ import annotations

import json
import math
import os
import statistics

import pytest

from jugglebot import bb_aim_learner as bal
from jugglebot.bb_aim_learner import (
    BBAimLearner,
    BBAimLearnerConfig,
    FitLatch,
    KeyState,
    clip_to_cap,
)

KEY = 'jugglebot'
GOOD = dict(n_fit=150, spread_mm=0.4, fit_age_s=0.03)


def _learner(**kw):
    return BBAimLearner(BBAimLearnerConfig(**kw))


def _norm(v):
    return math.hypot(v[0], v[1])


# ── the law ───────────────────────────────────────────────────────────────

def test_cold_start_is_zero_for_any_key():
    L = _learner()
    assert L.correction(KEY) == (0.0, 0.0)
    assert L.correction('Catching_Cone') == (0.0, 0.0)


def test_defaults_are_the_design_values():
    c = BBAimLearnerConfig()
    assert (c.gain, c.cap_mm, c.reject_mm, c.min_fit_samples, c.max_fit_spread_mm,
            c.max_fit_age_s, c.stale_after_s, c.outlier_reset_count) == (
                0.3, 40.0, 60.0, 20, 15.0, 0.15, 43200.0, 3)


def test_constant_plant_converges_at_0_7_per_feed():
    """Ball lands at T + c + p: the residual after n Feeds is p * 0.7^n."""
    L = _learner()
    p = (-30.0, 6.0)
    for n in range(15):
        c = L.correction(KEY)
        r = (c[0] + p[0], c[1] + p[1])
        assert _norm(r) == pytest.approx(_norm(p) * 0.7 ** n, rel=1e-9)
        assert L.observe(KEY, r, **GOOD).verdict == bal.LEARNED
    c = L.correction(KEY)
    assert _norm((c[0] + p[0], c[1] + p[1])) < 1.0


def test_a_step_change_is_83_percent_absorbed_in_5_feeds():
    L = _learner()
    st = L.states.setdefault(KEY, KeyState())
    st.c_mm = (10.0, 0.0)            # converged on p = (-10, 0)
    p = (-30.0, 0.0)                 # the plant steps by -20 mm
    for _ in range(5):
        c = L.correction(KEY)
        L.observe(KEY, (c[0] + p[0], c[1] + p[1]), **GOOD)
    absorbed = (L.correction(KEY)[0] - 10.0) / 20.0
    assert absorbed == pytest.approx(1 - 0.7 ** 5, abs=1e-9)
    assert absorbed > 0.83


@pytest.mark.parametrize('kw,word', [
    (dict(residual_mm=None), bal.NO_FIT),
    (dict(residual_mm=(float('nan'), 1.0)), bal.NO_FIT),
    (dict(residual_mm=(1.0, float('inf'))), bal.NO_FIT),
    (dict(residual_mm=(5.0, 5.0), n_fit=19, spread_mm=0.4, fit_age_s=0.03), bal.FIT_POOR),
    (dict(residual_mm=(5.0, 5.0), n_fit=150, spread_mm=15.1, fit_age_s=0.03), bal.FIT_POOR),
    (dict(residual_mm=(5.0, 5.0), n_fit=150, spread_mm=float('nan'), fit_age_s=0.03),
     bal.FIT_POOR),
    (dict(residual_mm=(5.0, 5.0), n_fit=150, spread_mm=0.4, fit_age_s=0.151), bal.FIT_POOR),
    (dict(residual_mm=(50.0, 40.0), **GOOD), bal.OUTLIER),
])
def test_each_gate_leaves_c_bit_for_bit_and_counts_a_skip(kw, word):
    L = _learner()
    L.observe(KEY, (-12.3456789, 4.321), **GOOD)
    before = L.states[KEY].c_mm
    n_l = L.states[KEY].n_learned
    residual = kw.pop('residual_mm')
    obs = L.observe(KEY, residual, wall_s=99.0, **kw)
    assert obs.verdict == word
    assert L.states[KEY].c_mm == before          # bit for bit, no decay
    assert obs.c_before == obs.c_after == before
    assert L.states[KEY].n_learned == n_l
    assert L.states[KEY].n_skipped == 1


def test_gate_edges_are_inclusive():
    L = _learner()
    obs = L.observe(KEY, (60.0, 0.0), n_fit=20, spread_mm=15.0, fit_age_s=0.15)
    assert obs.verdict == bal.LEARNED


def test_the_cap_keeps_direction():
    L = _learner(gain=1.0)
    obs = L.observe(KEY, (-45.0, -45.0 * 0.75), **GOOD)   # asks |c| = 56.25
    c = L.correction(KEY)
    assert _norm(c) == pytest.approx(40.0)
    assert c[1] / c[0] == pytest.approx(0.75)
    assert c[0] > 0 and c[1] > 0
    assert obs.capped and obs.asked_norm_mm == pytest.approx(56.25)


def test_a_cap_of_zero_gives_zero():
    L = _learner(cap_mm=0.0)
    for _ in range(5):
        L.observe(KEY, (-30.0, 10.0), **GOOD)
    assert L.correction(KEY) == (0.0, 0.0)


def test_the_cap_holds_on_every_read_path():
    """A stored vector above the cap (hand-edited file, a cap lowered since)
    is clipped on construction and on every read; a NaN reads zero."""
    L = BBAimLearner(BBAimLearnerConfig(), {KEY: KeyState(c_mm=(300.0, -400.0))})
    assert _norm(L.correction(KEY)) == pytest.approx(40.0)
    L.states[KEY].c_mm = (1e9, 1e9)                       # mutated behind its back
    assert _norm(L.correction(KEY)) == pytest.approx(40.0)
    L.states[KEY].c_mm = (float('nan'), 3.0)
    assert L.correction(KEY) == (0.0, 0.0)
    assert clip_to_cap((3.0, 4.0), float('nan')) == (0.0, 0.0)
    assert clip_to_cap((3.0, 4.0), -1.0) == (0.0, 0.0)
    assert clip_to_cap(None, 40.0) == (0.0, 0.0)


def test_keys_are_independent():
    L = _learner()
    L.observe(KEY, (-20.0, 0.0), **GOOD)
    assert L.correction('Catching_Cone') == (0.0, 0.0)
    L.observe('Catching_Cone', (0.0, 10.0), **GOOD)
    assert L.correction(KEY) == pytest.approx((6.0, 0.0))
    assert L.correction('Catching_Cone') == pytest.approx((0.0, -3.0))


@pytest.mark.parametrize('field,value', [
    ('gain', float('nan')), ('gain', 0.0), ('gain', 1.5), ('cap_mm', float('inf')),
    ('cap_mm', -1.0), ('reject_mm', float('nan')), ('max_fit_spread_mm', float('inf')),
    ('max_fit_age_s', float('nan')), ('stale_after_s', float('nan')),
    ('min_fit_samples', 2.5), ('min_fit_samples', -1),
    ('outlier_reset_count', 0), ('outlier_reset_count', 1.5),
])
def test_a_non_finite_or_out_of_range_config_raises(field, value):
    with pytest.raises(ValueError):
        BBAimLearnerConfig(**{field: value})


# ── persistence ───────────────────────────────────────────────────────────

def test_json_round_trip(tmp_path):
    L = _learner()
    L.observe(KEY, (-20.0, 3.0), wall_s=1000.0, last={'throw_time_s': 12.5}, **GOOD)
    L.observe(KEY, (99.0, 0.0), wall_s=1001.0, **GOOD)      # OUTLIER, counted
    L.observe('Catching_Cone', (4.0, -2.0), wall_s=1002.0, **GOOD)
    p = bal.state_path(str(tmp_path))
    assert p == os.path.join(str(tmp_path), 'bb_aim', 'bb_aim_state.json')
    bal.save_atomic(p, L.to_json())
    M = BBAimLearner.from_json(bal.load_state(p))
    for k in (KEY, 'Catching_Cone'):
        a, b = L.states[k], M.states[k]
        assert (a.c_mm, a.n_learned, a.n_skipped, a.updated_wall_s) == (
            b.c_mm, b.n_learned, b.n_skipped, b.updated_wall_s)
    assert M.states[KEY].n_skipped == 1
    assert json.load(open(p))['schema'] == 1


def test_a_missing_file_loads_as_none(tmp_path):
    assert bal.load_state(str(tmp_path / 'nope.json')) is None


def test_a_stale_key_starts_at_zero():
    L = BBAimLearner(BBAimLearnerConfig(), {
        KEY: KeyState(c_mm=(12.0, -1.0), n_learned=37, updated_wall_s=1000.0),
        'Catching_Cone': KeyState(c_mm=(5.0, 0.0), n_learned=3, updated_wall_s=40000.0)})
    reset = L.expire_stale(1000.0 + 12 * 3600.0 + 1.0)
    assert [k for k, _ in reset] == [KEY]
    assert reset[0][1] == pytest.approx(12 * 3600.0 + 1.0)
    assert L.correction(KEY) == (0.0, 0.0) and L.states[KEY].n_learned == 0
    assert L.correction('Catching_Cone') == (5.0, 0.0)


@pytest.mark.parametrize('payload', [
    '{"schema": 2, "keys": {}}',
    '{"keys": {}}',
    '[1, 2]',
    '{"schema": 1, "keys": []}',
    '{"schema": 1, "keys": {"jugglebot": {"c_mm": [1.0]}}}',
    '{"schema": 1, "keys": {"jugglebot": {"c_mm": ["a", 1.0]}}}',
    '{"schema": 1, "keys": {"jugglebot": {"c_mm": [NaN, 1.0]}}}',
    '{"schema": 1, "keys": {"jugglebot": {"c_mm": [Infinity, 1.0]}}}',
    '{"schema": 1, "keys": {"jugglebot": 7}}',
    '{"schema": 1, "keys": {"jugglebot": {}}}',
    'not json {',
])
def test_a_malformed_file_is_refused_whole(tmp_path, payload):
    p = tmp_path / 's.json'
    p.write_text(payload)
    with pytest.raises(ValueError):
        BBAimLearner.from_json(bal.load_state(str(p)))


def test_save_is_atomic_and_leaves_no_temp_file(tmp_path, monkeypatch):
    p = str(tmp_path / 'bb_aim' / 'bb_aim_state.json')
    bal.save_atomic(p, {'schema': 1, 'keys': {}})
    good = open(p).read()

    def _boom(src, dst):
        raise OSError('disk full (probe)')
    monkeypatch.setattr(bal.os, 'replace', _boom)
    with pytest.raises(OSError):
        bal.save_atomic(p, {'schema': 1, 'keys': {'x': 1}})
    assert open(p).read() == good                       # the old file survives
    assert os.listdir(os.path.dirname(p)) == ['bb_aim_state.json']


def test_save_refuses_a_non_finite_payload(tmp_path):
    with pytest.raises(ValueError):
        bal.save_atomic(str(tmp_path / 's.json'), {'v': float('nan')})


# ── residual and Fit latch ────────────────────────────────────────────────

def test_residual_is_brought_to_the_announced_plane_and_rotated():
    yaw = math.radians(-40.0)
    # Fit 10 mm above the plane, falling at 5000 mm/s with 1000 mm/s in +x:
    # 2 ms more flight moves it +2 mm in x.
    r = bal.residual_bb_local((105.0, 50.0, 840.0), (1000.0, 0.0, -5000.0),
                              (100.0, 50.0, 830.0), yaw)
    ex, ey = 7.0, 0.0
    assert r == pytest.approx((ex * math.cos(yaw), -ex * math.sin(yaw)), abs=0.01)
    assert not all(math.isfinite(v) for v in bal.residual_bb_local(
        (float('nan'), 0.0, 830.0), (0.0, 0.0, -5000.0), (0.0, 0.0, 830.0), 0.0))


def test_fit_latch_counts_and_spreads_the_last_eight():
    f = FitLatch()
    assert f.n == 0 and f.spread_mm() == math.inf
    for i in range(20):
        f.offer(float(i), (100.0 if i < 12 else 0.0, 0.0, 830.0), (0.0, 0.0, -5000.0))
    assert f.n == 20 and f.last_t_s == 19.0
    assert f.spread_mm() == pytest.approx(0.0)          # the last 8 agree
    f.offer(20.0, (8.0, 0.0, 830.0), (0.0, 0.0, -5000.0))
    assert f.spread_mm() == pytest.approx(7.0)          # mean 1, worst 7 away


# ── replay regression: launch 2026-11-30 20:26 (L3), 12 Feeds ─────────────

# (trk_p_lx, trk_p_ly, off_p_lx, off_p_ly, trk_nfit, trk_spread_mm,
#  trk_last_before_land_s, bb_yaw_off_deg, robot_yaw_deg, off_e_rx) from
# bbl_feeds.csv: p = the plant error at the command, BB-local mm (trk = the
# Tracker's Fit, what the node sees; off = the offline free-fall fit, the
# score); off_e_rx = the uncorrected robot-frame along error that flew.
L3_FEEDS = [
    (-4.9, -16.5, -4.7, -12.6, 175, 0.3, 0.031, -40.256, -41.45, -4.4),
    (-15.4, -21.4, -11.5, -10.0, 147, 0.3, 0.032, -40.256, -41.48, -11.3),
    (-19.6, -16.1, -20.7, -10.5, 163, 0.5, 0.036, -40.256, -41.5, -20.4),
    (-10.4, -4.4, -11.7, 1.7, 124, 0.5, 0.04, -40.256, -41.49, -11.7),
    (-29.3, -7.5, -23.9, 0.2, 199, 0.4, 0.031, -40.256, -41.61, -23.9),
    (-20.2, -26.1, -18.2, -19.9, 151, 0.3, 0.036, -40.256, -41.61, -17.7),
    (-27.5, -14.8, -26.1, -8.7, 197, 0.3, 0.03, -40.256, -41.86, -25.8),
    (-30.8, -19.2, -27.5, -8.7, 168, 0.4, 0.035, -40.256, -41.86, -27.2),
    (-2.9, -10.1, -3.2, -1.2, 204, 0.3, 0.033, -40.256, -42.15, -3.2),
    (-25.7, -13.5, -21.7, -3.3, 151, 0.4, 0.033, -40.256, -42.15, -21.5),
    (-7.3, -6.5, -8.5, -4.6, 189, 0.2, 0.031, -40.256, -42.16, -8.4),
    (-29.4, -15.2, -24.2, -8.2, 161, 0.4, 0.034, -40.256, -42.16, -23.9),
]


def test_replay_l3_inside_10_mm_from_feed_4():
    """From zero at the design defaults (g 0.3, cap 40): median robot-frame
    |dx| over Feeds 4.. is <= 10 mm (offline replay 8.7 mm), against 19 mm
    uncorrected over the launch."""
    L = _learner()
    dx = []
    for (tx, ty, ox, oy, nfit, spread, age, bb_yaw, robot_yaw, _e) in L3_FEEDS:
        c = L.correction(KEY)
        phi = math.radians(bb_yaw - robot_yaw)
        rt = (c[0] + ox, c[1] + oy)
        dx.append(math.cos(phi) * rt[0] - math.sin(phi) * rt[1])
        obs = L.observe(KEY, (c[0] + tx, c[1] + ty), n_fit=nfit, spread_mm=spread,
                        fit_age_s=age)
        assert obs.verdict == bal.LEARNED
        assert _norm(L.correction(KEY)) <= 40.0
    assert statistics.median(abs(v) for v in dx[4:]) <= 10.0
    assert statistics.median(abs(r[-1]) for r in L3_FEEDS) > 15.0


# ── audit fixes (2026-12-01) ──────────────────────────────────────────────

def test_three_consecutive_outliers_reset_c_to_zero():
    L = _learner()
    L.states[KEY] = KeyState(c_mm=(20.0, -5.0), updated_wall_s=10.0)
    for i in range(2):
        obs = L.observe(KEY, (70.0, 0.0), wall_s=11.0, **GOOD)
        assert obs.verdict == bal.OUTLIER and not obs.outlier_reset
        assert L.correction(KEY) == (20.0, -5.0)
    L.observe(KEY, None, **GOOD)                                    # NO_FIT: no count,
    L.observe(KEY, (5.0, 0.0), n_fit=3, spread_mm=0.1, fit_age_s=0.03)  # FIT_POOR: no reset
    obs = L.observe(KEY, (70.0, 0.0), wall_s=12.0, **GOOD)
    assert obs.outlier_reset and obs.c_after == (0.0, 0.0)
    assert L.correction(KEY) == (0.0, 0.0) and L.states[KEY].outlier_streak == 0
    obs = L.observe(KEY, (10.0, 0.0), **GOOD)                      # learns from zero
    assert obs.verdict == bal.LEARNED and L.correction(KEY) == pytest.approx((-3.0, 0.0))


def test_a_learned_feed_between_outliers_restarts_the_count():
    L = _learner()
    L.observe(KEY, (70.0, 0.0), **GOOD)
    L.observe(KEY, (70.0, 0.0), **GOOD)
    L.observe(KEY, (10.0, 0.0), **GOOD)                            # LEARNED
    c = L.correction(KEY)
    L.observe(KEY, (70.0, 0.0), **GOOD)
    obs = L.observe(KEY, (70.0, 0.0), **GOOD)
    assert not obs.outlier_reset and L.correction(KEY) == c
    assert L.states[KEY].outlier_streak == 2


def test_the_outlier_streak_survives_a_save(tmp_path):
    L = _learner()
    L.observe(KEY, (70.0, 0.0), **GOOD)
    p = bal.state_path(str(tmp_path))
    bal.save_atomic(p, L.to_json())
    assert BBAimLearner.from_json(bal.load_state(p)).states[KEY].outlier_streak == 1


def test_a_never_learned_zero_key_is_not_expired_but_an_undated_c_is():
    L = BBAimLearner(BBAimLearnerConfig(), {
        KEY: KeyState(n_skipped=4), 'b': KeyState(c_mm=(5.0, 0.0))})
    reset = L.expire_stale(1e9)
    assert reset == [('b', math.inf)]
    assert L.states[KEY].n_skipped == 4 and L.correction('b') == (0.0, 0.0)


def test_save_does_not_fsync(tmp_path, monkeypatch):
    def _no(fd):
        raise AssertionError('fsync called')
    monkeypatch.setattr(bal.os, 'fsync', _no)
    bal.save_atomic(str(tmp_path / 's.json'), {'schema': 1, 'keys': {}})


def test_plane_carry_uses_gravity_for_a_large_drop():
    """An analytic ballistic: launched at t=0 from (0, 0, 2000) mm with
    (800, -300, 1500) mm/s. The Fit sample is the state at t1 = 0.6 s; the
    announced plane is 500 mm below it; the expected landing is the
    trajectory's own crossing of that plane on the way down."""
    g = bal.G_MM_S2
    x0, z0, vx, vy, vz0 = 0.0, 2000.0, 800.0, -300.0, 1500.0
    t1 = 0.6
    z1 = z0 + vz0 * t1 - 0.5 * g * t1 ** 2
    vz1 = vz0 - g * t1
    za = z1 - 500.0
    t2 = (vz0 + math.sqrt(vz0 ** 2 + 2 * g * (z0 - za))) / g     # descending root
    want = (x0 + vx * t2, vy * t2)
    r = bal.residual_bb_local((x0 + vx * t1, vy * t1, z1), (vx, vy, vz1), (0.0, 0.0, za), 0.0)
    assert r == pytest.approx(want, abs=1e-6)
    # and from below the plane (Fit point past it): back up the same leg
    r = bal.residual_bb_local((x0 + vx * t2, vy * t2, za), (vx, vy, vz0 - g * t2),
                              (0.0, 0.0, z1), 0.0)
    assert r == pytest.approx((x0 + vx * t1, vy * t1), abs=1e-6)


def test_plane_carry_matches_the_linear_form_for_a_small_drop():
    fit, vel, ann = (105.0, 50.0, 833.0), (1000.0, -400.0, -5000.0), (100.0, 50.0, 830.0)
    dt = (ann[2] - fit[2]) / vel[2]
    linear = (fit[0] + vel[0] * dt - ann[0], fit[1] + vel[1] * dt - ann[1])
    assert bal.residual_bb_local(fit, vel, ann, 0.0) == pytest.approx(linear, abs=0.1)


def test_plane_above_the_apex_falls_back_to_linear():
    r = bal.residual_bb_local((0.0, 0.0, 800.0), (1000.0, 0.0, -100.0), (0.0, 0.0, 900.0), 0.0)
    assert r == pytest.approx((-1000.0, 0.0))
