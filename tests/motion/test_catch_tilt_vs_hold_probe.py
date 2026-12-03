"""tools/probes/catch_tilt_vs_hold.py: the pure functions on synthetic data (no bag, no ROS).

Pins: the hold angle IS acos(n_z) of the cup axis (the definition skill_node prints), the
tilt-vector round trip through the production ``cup_axis`` rotation, the excess against a
hold, the window selection, the Attempt/Catch grouping of a synthetic launch log, and the
second-derivative estimator on a known sinusoid. Parallel-safe: tmp_path only, no ports.
"""
from __future__ import annotations

import importlib.util
import math
import os

import numpy as np

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _load():
    spec = importlib.util.spec_from_file_location(
        'catch_tilt_vs_hold', os.path.join(_ROOT, 'tools', 'probes', 'catch_tilt_vs_hold.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


P = _load()


def _quat_about_x(deg):
    h = math.radians(deg) / 2
    return (math.cos(h), math.sin(h), 0.0, 0.0)


def test_tilt_from_pose_matches_hold_definition():
    import sys
    sys.path.insert(0, os.path.join(_ROOT, 'ros_ws', 'src', 'jugglebot'))
    from jugglebot.motion.trajectory import tilt_geometry as tg
    rx, ry = math.radians(6.0), math.radians(-7.5)
    hold_deg = math.degrees(math.hypot(rx, ry))            # what skill_node logs
    axis = tg.cup_axis(rx, ry)
    assert abs(float(P.tilt_deg_from_axis(axis)) - hold_deg) < 1e-9
    v = P.tilt_vector_deg(axis)
    assert np.allclose(v, [6.0, -7.5], atol=1e-9)


def test_body_axis_from_quaternion_and_zero_tilt():
    n = P.body_z_axis(*_quat_about_x(10.0))
    assert abs(float(P.tilt_deg_from_axis(n)) - 10.0) < 1e-9
    assert float(P.tilt_deg_from_axis(P.body_z_axis(1.0, 0.0, 0.0, 0.0))) == 0.0


def test_excess_against_hold_and_peak_timing():
    t = np.linspace(0.0, 2.0, 201)
    # tilt vector: 10 deg hold plateau, then a 4 deg overshoot 0.2 s after t_land = 1.0
    mag = np.full_like(t, 10.0)
    mag[(t > 1.15) & (t < 1.25)] = 14.0
    vec = np.stack([mag, np.zeros_like(t)], axis=1)
    r = P.excess_vs_hold(t, vec, np.zeros(2), 10.0, 0.0, 1.6, 1.0)
    assert abs(r['peak'] - 14.0) < 1e-9 and abs(r['excess'] - 4.0) < 1e-9
    assert 0.1 < r['t_peak_rel_land'] < 0.3                 # after the landing
    # a baseline offset is removed before the magnitude
    r2 = P.excess_vs_hold(t, vec + np.array([0.0, 0.5]), np.array([0.0, 0.5]), 10.0, 0.0, 1.6, 1.0)
    assert abs(r2['excess'] - 4.0) < 1e-9
    # no hold line -> NaN excess, peak still reported
    r3 = P.excess_vs_hold(t, vec, np.zeros(2), float('nan'), 0.0, 1.6, 1.0)
    assert math.isnan(r3['excess']) and r3['peak'] == 14.0


def test_window_selection_is_inclusive_and_empty_safe():
    t = np.array([0.0, 1.0, 2.0, 3.0])
    assert P.window_slice(t, 1.0, 2.0).tolist() == [False, True, True, False]
    r = P.excess_vs_hold(t, np.zeros((4, 2)), np.zeros(2), 5.0, 10.0, 11.0, 10.5)
    assert r['n'] == 0 and math.isnan(r['peak'])


def test_baseline_uses_only_quiet_windows():
    t = np.linspace(0, 20, 2001)
    vec = np.tile([0.3, -0.2], (len(t), 1)).astype(float)
    vec[(t > 8.4) & (t < 8.8)] += 5.0                       # moving before the 2nd Attempt
    b, n = P.baseline_vector(t, vec, [5.0, 10.0])
    assert n == 1 and np.allclose(b, [0.3, -0.2])


def test_second_derivative_of_sinusoid_and_time_alignment():
    t = np.arange(0, 2, 0.01)
    y = 100.0 * np.sin(2 * np.pi * 1.0 * t)
    a = P.sg_second_derivative(t, y)
    true = -100.0 * (2 * np.pi) ** 2 * np.sin(2 * np.pi * t)
    ok = np.isfinite(a)
    assert np.max(np.abs(a[ok] - true[ok])) < 0.01 * 100 * (2 * np.pi) ** 2
    bridge = np.arange(0, 5, 0.01)
    log = bridge + 1000.0 + 0.002 * np.sin(bridge)           # constant offset + jitter
    j = P.to_jetson_time(bridge, log)
    assert np.max(np.abs(j - log)) < 0.003


_LOG = """\
100.0 [skill_node-10] [INFO] [100.0] [skill_node]: columns (reload) started: x
100.5 [skill_node-10] [DEBUG] [100.5] [skill_node]: reload: ThrowAnnouncement received -- compiled -- hold tilt capped at 12.0 deg, resulting hold 9.452 deg
101.0 [trajectory_node-9] [DEBUG] [101.0] [trajectory_node]: install_segment CATCH Ball 1: splice_k=0, plan 59.0 ms, peaks hand acc 2258 rev/s^2 (50.2% of 4500), leg vel 65.4% acc 70.0%, buffer max
101.1 [trajectory_node-9] [DEBUG] [101.1] [trajectory_node]: install_segment CATCH Ball 1: splice_k=4, plan 43.7 ms, peaks hand, leg vel 65.4% acc 96.8%, buffer max
101.2 [skill_node-10] [DEBUG] [101.2] [skill_node]: 101.100 CATCH-AIM skill 3: source=schedule landing=(1.0, 2.0, 830.0) mm t_land=101.900
102.5 [trajectory_node-9] [DEBUG] [102.5] [trajectory_node]: install_segment CATCH Ball 2: splice_k=17, plan 78.4 ms, leg vel 60.0% acc 40.0%, buffer max
102.6 [skill_node-10] [DEBUG] [102.6] [skill_node]: 102.500 CATCH-AIM skill 4: source=schedule landing=(1.0, 2.0, 830.0) mm t_land=103.300
104.0 [skill_node-10] [ERROR] [104.0] [skill_node]: columns ENDED (MISSED_CATCH) at the CATCH: x
104.1 [teensy_bridge_node-11] [ERROR] [104.1] [teensy_bridge_node]: Teensy guard FAULT LATCHED: fault_state=MAX_DEVIATION (hand first to cross, dev=-4.9 rev at trip) live
200.0 [skill_node-10] [INFO] [200.0] [skill_node]: columns started: hop entry
200.5 [trajectory_node-9] [DEBUG] [200.5] [trajectory_node]: install_segment CATCH Ball 1: splice_k=0, plan 1 ms, leg vel 1.0% acc 10.0%, buffer max
200.6 [skill_node-10] [DEBUG] [200.6] [skill_node]: 200.500 CATCH-AIM skill 3: source=schedule landing=(1.0, 2.0, 830.0) mm t_land=201.200
202.0 [skill_node-10] [INFO] [202.0] [skill_node]: columns done (one ball held): 5/5 caught
"""


def test_launch_log_grouping_hold_and_latch():
    atts = P.parse_launch_log(_LOG.splitlines())
    assert len(atts) == 2
    a1, a2 = atts
    assert abs(a1['hold_deg'] - 9.452) < 1e-9 and a1['end'] == 'MISSED_CATCH'
    assert len(a1['catches']) == 2                              # first+re-aim merged
    c = a1['catches'][0]
    assert c['plan_acc_pct'] == 96.8 and c['installs'] == 2 and c['t_land'] == 101.9
    assert a1['latches'] and 'hand first' in a1['latches'][0][2]
    assert math.isnan(a2['hold_deg']) and a2['end'] == 'done' and a2['latches'] == []


def test_verdict_line_names_the_owner_part():
    atts = P.parse_launch_log(_LOG.splitlines())
    rows = [dict(attempt=1, catch=1, skill=3, hold_deg=9.452, tilt_excess_deg=4.0,
                 tilt_peak_deg=13.4, t_peak_rel_land_s=0.1, plan_acc_mm_s2=5034.0),
            dict(attempt=1, catch=2, skill=4, hold_deg=9.452, tilt_excess_deg=1.0,
                 tilt_peak_deg=10.4, t_peak_rel_land_s=-0.1, plan_acc_mm_s2=2000.0)]
    s, v = P.summarise(rows, atts, {})
    assert s['n_above'] == 1 and s['worst']['catch'] == 1 and s['latch_attempts'] == [1]
    assert 'tilt FAIL' in v and "Base joints: owner's note needed" in v
