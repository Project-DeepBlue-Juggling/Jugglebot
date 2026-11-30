"""Kinematics of ``tools/probes/stow_from_tilt.py`` (FEAT-74 P5): IK/FK round trip, the
trapezoid profile, a level start, and the synchronised comparison profile.  Pure numpy; no
hardware, no ROS."""

from __future__ import annotations

import importlib.util
import math
import os

import numpy as np
import pytest

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_PROBE = os.path.join(_REPO, 'tools', 'probes', 'stow_from_tilt.py')


@pytest.fixture(scope='module')
def probe():
    spec = importlib.util.spec_from_file_location('stow_from_tilt', _PROBE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def geom_limits(probe):
    g = probe.StewartGeometry()
    return g, probe.WorkspaceLimits.from_geometry(g)


@pytest.mark.parametrize('tilt', [0.0, 4.0, 8.0, 12.0])
@pytest.mark.parametrize('az', [36.0, 200.0])
def test_start_pose_ik_fk_round_trip_and_tilt(probe, geom_limits, tilt, az):
    g, _ = geom_limits
    pos, R = probe.start_pose(g, tilt, az, (-50.0, 0.0))
    assert probe.tilt_of(R) == pytest.approx(tilt, abs=1e-6)
    ext = probe.pose_to_leg_lengths(pos, R, g)
    p2, R2, _ = probe.leg_lengths_to_pose(ext, g, initial_guess=(np.zeros(3), np.eye(3)))
    assert np.allclose(p2, pos, atol=1e-4)
    assert np.allclose(R2, R, atol=1e-8)
    if tilt > 0.0:   # the Platform normal leans toward the requested azimuth
        lean = math.degrees(math.atan2(R[1, 2], R[0, 2])) % 360.0
        assert lean == pytest.approx(az % 360.0, abs=1e-6)


def test_trapezoid_profile_shape(probe):
    t = np.arange(0.0, 3.0, 0.001)
    pos, T = probe.trap_profile(2.0, 0.0, t)           # long: cruises
    v, a, d = probe.VEL_RPS, probe.ACC_RPS2, 2.0
    assert T == pytest.approx(d / v + v / a, abs=1e-9)
    assert pos[0] == 2.0 and pos[-1] == pytest.approx(0.0, abs=1e-12)
    assert np.all(np.diff(pos) <= 1e-12)
    assert np.max(np.abs(np.diff(pos))) / 0.001 == pytest.approx(v, rel=2e-3)
    pos_s, T_s = probe.trap_profile(0.1, 0.0, t)       # short: triangular, never reaches vmax
    assert T_s == pytest.approx(2.0 * math.sqrt(0.1 / a), rel=1e-9)
    assert np.max(np.abs(np.diff(pos_s))) / 0.001 < v


def test_level_start_has_no_tilt_and_never_leaves_the_stow_attitude(probe, geom_limits):
    g, lim = geom_limits
    r = probe.analyse(g, lim, 0.0, 36.0, (0.0, 0.0), dt=0.02)
    assert r['start_tilt_deg'] == pytest.approx(0.0, abs=1e-6)
    assert r['fk_failures'] == 0
    # The calibrated Stow pose itself is ~0.88 deg off level (plans/archived/kinematic-calibration.md):
    # a level start's peak is that end attitude, not a Tilt created on the way down.
    assert r['peak_tilt_deg'] <= r['end_tilt_deg'] + 0.05
    assert r['end_tilt_deg'] < 1.0


def test_each_leg_arrives_at_zero_and_sync_arrives_together(probe, geom_limits):
    g, lim = geom_limits
    r = probe.analyse(g, lim, 8.0, 36.0, (-50.0, 0.0), dt=0.02)
    assert r['arrival_spread_s'] > 0.1                        # per-Leg time-optimal, not synchronised
    rs = probe.analyse(g, lim, 8.0, 36.0, (-50.0, 0.0), dt=0.02, sync=True)
    assert rs['arrival_spread_s'] == 0.0
    assert rs['peak_tilt_deg'] == pytest.approx(8.0, abs=0.05)   # sync: the Tilt only falls
    assert rs['fk_failures'] == 0 and r['fk_failures'] == 0
    t, ext, _ = probe.descent(np.array(r['start_ext_mm']), g, 0.02)
    assert np.all(ext[-1] == pytest.approx(0.0, abs=1e-9))
    assert np.all(np.diff(ext, axis=0) <= 1e-9)
