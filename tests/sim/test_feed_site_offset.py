"""tools/probes/feed_site_offset.py: the geometry (frame transform, plane crossing,
Site subtraction signs) on a synthetic ballistic Feed, and the log parser on a
synthetic launch.log. No bag needed (BUG-160's measuring tool)."""
from __future__ import annotations

import importlib.util
import math
import os
import sys

import numpy as np

_PROBES = os.path.join(os.path.dirname(__file__), '..', '..', 'tools', 'probes')
sys.path.insert(0, _PROBES)
_spec = importlib.util.spec_from_file_location('feed_site_offset', os.path.join(_PROBES, 'feed_site_offset.py'))
S = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(S)

G = S.G_MM_S2
YAW = math.radians(-40.0)
R = np.array([[math.cos(YAW), -math.sin(YAW), 0.0], [math.sin(YAW), math.cos(YAW), 0.0], [0.0, 0.0, 1.0]])
T = np.array([100.0, -50.0, 3.0])
OFF = (4.0, 6.0)
SITE = (-62.5, 0.0)


def _flight(true_dx, true_dy, t_cross=10.0, vz=-3000.0, lat=(300.0, -200.0)):
    """Samples at 300 Hz of a free fall that crosses the robot-frame plane z=830
    at schedule-frame ``Site + (true_dx, true_dy)`` (Platform offset OFF in force)."""
    zw = S.world_plane_z(830.0, R, T)
    sched = np.array([SITE[0] + true_dx, SITE[1] + true_dy])
    robot_xy = sched + np.array(OFF)
    cross_w = S.to_world((robot_xy[0], robot_xy[1], 830.0), R, T)
    ts = np.arange(t_cross - 0.35, t_cross + 0.06, 1.0 / 300.0)
    tau = ts - t_cross
    ps = np.stack([cross_w[0] + lat[0] * tau, cross_w[1] + lat[1] * tau,
                   zw + vz * tau - 0.5 * G * tau ** 2], axis=1)
    return ts, ps, zw


def test_frame_roundtrip_and_plane_height():
    p = np.array([12.0, -7.0, 830.0])
    np.testing.assert_allclose(S.to_robot(S.to_world(p, R, T), R, T), p, atol=1e-9)
    assert abs(S.world_plane_z(830.0, R, T) - 833.0) < 1e-9      # yaw-only R: z + t_z


def test_plane_crossing_recovers_time_and_world_xy():
    ts, ps, zw = _flight(7.0, -4.0)
    ta, x, y = S.fit_plane_crossing(ts, ps, zw, t_land=10.0)
    assert abs(ta - 10.0) < 1e-6
    cross_w = S.to_world((SITE[0] + 7.0 + OFF[0], SITE[1] - 4.0 + OFF[1], 830.0), R, T)
    assert abs(x - cross_w[0]) < 1e-6 and abs(y - cross_w[1]) < 1e-6


def test_site_error_signs():
    for dx, dy in ((7.0, -4.0), (-12.0, 9.0), (0.0, 0.0)):
        ts, ps, zw = _flight(dx, dy)
        _ta, x, y = S.fit_plane_crossing(ts, ps, zw, t_land=10.0)
        got = S.site_error((x, y), zw, R, T, OFF, SITE)
        assert abs(got[0] - dx) < 1e-6 and abs(got[1] - dy) < 1e-6
    # +x error means the ball crossed on the +x side of the Site in the schedule frame
    assert S.site_error(S.to_world((SITE[0] + 5 + OFF[0], SITE[1] + OFF[1], 830.0), R, T)[:2],
                        833.0, R, T, OFF, SITE)[0] > 0


def test_offset_sign_and_rotation_are_not_ignorable():
    ts, ps, zw = _flight(7.0, -4.0)
    _ta, x, y = S.fit_plane_crossing(ts, ps, zw, t_land=10.0)
    wrong_offset = S.site_error((x, y), zw, R, T, (-OFF[0], -OFF[1]), SITE)
    assert abs(wrong_offset[0] - 7.0) > 7.0 and abs(wrong_offset[1] + 4.0) > 10.0
    no_rot = S.site_error((x, y), zw, np.eye(3), T, OFF, SITE)
    assert math.hypot(no_rot[0] - 7.0, no_rot[1] + 4.0) > 20.0


def test_rebound_samples_after_landing_are_ignored():
    ts, ps, zw = _flight(7.0, -4.0)
    ts2 = np.concatenate([ts, 10.12 + np.arange(0, 39) / 300.0])
    reb = np.stack([np.full(39, 900.0), np.full(39, 900.0), np.linspace(zw + 150, zw + 150, 39)], axis=1)
    ps2 = np.vstack([ps, reb])
    ta, x, y = S.fit_plane_crossing(ts2, ps2, zw, t_land=10.0)
    ok = S.fit_plane_crossing(ts, ps, zw, t_land=10.0)
    assert abs(x - ok[1]) < 1e-6 and abs(y - ok[2]) < 1e-6


def _line(t, node, lvl, txt):
    return '%.4f [%s-1] [%s] [%.9f] [%s]: %s' % (t, node, lvl, t, node, txt)


def test_parse_log_feed_facts(tmp_path):
    p = tmp_path / 'launch.log'
    L = [
        _line(100.0, 'skill_node', 'DEBUG', 'tracker landings are now corrected by (x -3.7, y -5.6) mm (mocap -> schedule frame): x'),
        _line(100.1, 'skill_node', 'INFO', 'columns started: hop entry: Ball 1 held at P1 -- x . mocap frame offset 6.7 mm'),
        _line(100.2, 'skill_node', 'DEBUG', 'BB aim: robot frame (-58.8, 5.6, 830.0) mm -> world (-156.0, 236.8, 834.2) mm'),
        _line(100.3, 'skill_node', 'INFO', 'columns feed bias: request (-62.5, 0.0) mm, bias [+0.0, +0.0] mm, corrected prior (-62.5, -0.0) mm (schedule frame; columns_feed_bb_bias_mm) for Ball 2'),
        _line(103.0, 'skill_node', 'DEBUG', '102.9 CATCH-AIM skill 1: source=tracker landing=(-33.0, -3.9, 830.0) mm t_land=103.9'),
        _line(103.1, 'skill_node', 'DEBUG', '103.0 RESEND skill 1: the fit moved the landing 10.0 mm / -0.002 s (re-aim 1 of 2) -- spliced CATCH dx=-0.7 dy=-10.0'),
        _line(103.2, 'skill_node', 'DEBUG', '103.1 RESEND-SKIPPED WITHIN-TOLERANCE skill 1: the tracker landing is 5.9 mm / -0.001 s from the committed aim dx=-5.9 dy=-2.4'),
        _line(103.7, 'skill_node', 'DEBUG', '103.6 CATCH-AIM skill 2: source=schedule:learned landing=(62.5, -0.1, 830.0) mm t_land=104.5'),
        _line(103.9, 'ball_butler_node', 'INFO', 'BB aim learner jugglebot: landed (+15, -12) mm from the announcement (along +8 / lateral -18) x'),
        _line(104.4, 'skill_node', 'DEBUG', '104.3 END MISSED_CATCH: the CATCH of Ball 2 (skill 1) produced no ball -- x'),
        _line(110.0, 'skill_node', 'INFO', 'columns (reload) started: x . mocap frame offset 1.0 mm'),
    ]
    p.write_text('\n'.join(L) + '\n')
    att = S.parse_log(str(p))
    assert [a['n'] for a in att] == [1, 2] and att[0]['entry'] == 'hop' and att[1]['entry'] == 'reload'
    f = att[0]['feed']
    assert att[1]['feed'] is None
    assert f['offset'] == (3.7, 5.6)                      # offset = -(corrected-by)
    assert f['site'] == (-62.5, -0.0) and f['request'] == (-62.5, 0.0)
    assert f['aim0'][:3] == (-33.0, -3.9, 'tracker')
    assert np.allclose(f['fit_adj'], (-6.6, -12.4))       # re-aim + residual
    assert f['learner'] == (15, -12)
    assert att[0]['lost_to_feed'] is True and f['caught'] is False
    # executor Fit vs Site = initial aim + adjustments - Site
    fx = f['aim0'][0] + f['fit_adj'][0] - f['site'][0]
    assert abs(fx - (-33.0 - 6.6 + 62.5)) < 1e-9


def test_summary_verdict_clauses():
    rows = [dict(attempt=i, feed=i, entry='hop', lost=False, dx=5.0, dy=1.0, fit_dx=5.0) for i in range(1, 25)]
    _t, v = S.summarize('T', rows)
    assert v['verdict'].startswith('PASS')
    rows[6]['lost'] = rows[7]['lost'] = True               # two losses in 8 in a row
    _t, v = S.summarize('T', rows)
    assert v['verdict'].startswith('PASS pro rata / FAIL strict')
    for r in rows:
        r['dx'] = 20.0
    _t, v = S.summarize('T', rows)
    assert v['verdict'].startswith('FAIL')
    _t, v = S.summarize('T', rows[:5])
    assert v['verdict'].startswith('INCONCLUSIVE')
