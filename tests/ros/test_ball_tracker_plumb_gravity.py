"""FEAT-27: `ball_tracker_node` takes the plumb line's gravity vector.

`mocap_node` publishes the horizontal gravity (mm/s^2, Mocap frame) of the
plumb line on the latched `plumb_line/gravity_world_xy`; the Tracker applies it
through the SAME call the live `ros2 param set` uses (`set_gravity_world_xy`),
logs one INFO line, and never lets a bad vector in. Pinned here: a valid vector
is applied; `plumb_line_gravity: false` ignores it; NaN / over-cap vectors are
refused with the old value kept; a later manual `ros2 param set` wins; a vector
that arrives while a ball is being fitted waits for the flight to end; and the
start-up line operators read is unchanged.
"""
from __future__ import annotations

import math
import re
import types

import numpy as np
import pytest

from geometry_msgs.msg import Vector3Stamped
from jugglebot.ball_tracker_node import BallTrackerNode
from jugglebot.tracking.ball import Ball, BallStatus, TrackingConfidence
from jugglebot.tracking.ballistics import GRAVITY_MMPS2
from tests.ros.conftest import MockLogger, _MockParameter


@pytest.fixture
def logs(monkeypatch):
    rec = []
    for lvl in ('info', 'warn', 'warning', 'error', 'debug'):
        def make(lvl=lvl):
            def f(self, msg, **kw):
                rec.append((lvl, msg))
            return f
        monkeypatch.setattr(MockLogger, lvl, make())
    return rec


def _msg(x, y, z=-GRAVITY_MMPS2):
    m = Vector3Stamped()
    m.vector.x, m.vector.y, m.vector.z = x, y, z
    return m


def _lines(logs, level, needle):
    return [t for lvl, t in logs if lvl == level and needle in t]


def test_subscribes_latched_to_the_plumb_topic():
    node = BallTrackerNode()
    sub = node._subscriptions['plumb_line/gravity_world_xy']
    assert sub.msg_type is Vector3Stamped
    assert sub.qos.durability == node._subscriptions['robot_frame'].qos.durability
    assert node.get_parameter('plumb_line_gravity').value is True


def test_a_valid_vector_is_applied_with_one_info_line(logs):
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(43.1, 82.4))
    assert node._tracker.gravity_world_xy_mmps2 == (43.1, 82.4)
    assert _lines(logs, 'info', 'gravity_world_xy_mmps2 -> (43.1, 82.4) (plumb line; FEAT-27)')
    # the same vector again changes nothing and logs nothing more
    n = len(logs)
    node._on_plumb_gravity(_msg(43.1, 82.4))
    assert len(logs) == n


def test_z_is_ignored():
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(10.0, -20.0, z=12345.0))
    assert node._tracker.gravity_world_xy_mmps2 == (10.0, -20.0)


def test_the_bool_parameter_turns_the_effect_off():
    node = BallTrackerNode()
    node.set_parameters([_MockParameter(False, name='plumb_line_gravity')])
    node._on_plumb_gravity(_msg(10.0, 20.0))
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)
    node.set_parameters([_MockParameter(True, name='plumb_line_gravity')])
    node._on_plumb_gravity(_msg(10.0, 20.0))
    assert node._tracker.gravity_world_xy_mmps2 == (10.0, 20.0)


@pytest.mark.parametrize('x, y', [
    (math.nan, 1.0), (1.0, math.inf), (-math.inf, 0.0),
    (0.03 * GRAVITY_MMPS2, 0.0),                       # 30 mrad
    (0.015 * GRAVITY_MMPS2, 0.015 * GRAVITY_MMPS2),    # 21.2 mrad total
])
def test_nan_and_over_cap_are_refused_and_the_old_value_kept(logs, x, y):
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(x, y))
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)
    assert len(_lines(logs, 'warn', 'plumb line gravity')) == 1
    assert not _lines(logs, 'info', '(plumb line; FEAT-27)')


def test_just_under_the_cap_is_accepted():
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(0.0199 * GRAVITY_MMPS2, 0.0))
    assert node._tracker.gravity_world_xy_mmps2[0] == pytest.approx(0.0199 * GRAVITY_MMPS2)


def test_a_manual_param_set_after_a_plumb_message_wins():
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(10.0, 20.0))
    node.set_parameters([_MockParameter([0.0, 0.0], name='gravity_world_xy_mmps2')])
    assert node._tracker.gravity_world_xy_mmps2 == (0.0, 0.0)
    # ...and no later frame brings the plumb value back
    node._apply_plumb_pending()
    assert node._tracker.gravity_world_xy_mmps2 == (0.0, 0.0)


def test_the_ros_parameter_keeps_the_launch_value():
    """Documented limit: writing the parameter from inside the node would
    re-enter the set-parameters callback, so `ros2 param get` shows the launch
    value; the Tracker's own value (logged) is the truth."""
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(10.0, 20.0))
    assert list(node.get_parameter('gravity_world_xy_mmps2').value) == [43.0, 83.0]
    assert node._tracker.gravity_world_xy_mmps2 == (10.0, 20.0)


def _in_flight(node, status=BallStatus.IN_FLIGHT):
    ball = Ball(id=7, status=status, tracking=TrackingConfidence.CONFIRMED, source='ball_butler')
    node._tracker._balls[7] = ball
    node._tracker._flight_fits[7] = types.SimpleNamespace(gravity_xy_mmps2=None)
    return ball


def test_a_vector_that_arrives_mid_flight_waits_for_the_flight_to_end(logs):
    node = BallTrackerNode()
    ball = _in_flight(node)
    node._on_plumb_gravity(_msg(10.0, 20.0))
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)      # not applied mid-flight
    assert node._plumb_pending == (10.0, 20.0)
    node._apply_plumb_pending()                                      # still flying
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)
    ball.status = BallStatus.CAUGHT                                  # terminal: no flight in progress
    node._apply_plumb_pending()
    assert node._tracker.gravity_world_xy_mmps2 == (10.0, 20.0)
    assert node._plumb_pending is None
    assert len(_lines(logs, 'info', '(plumb line; FEAT-27)')) == 1


def test_a_manual_set_drops_a_waiting_plumb_vector():
    node = BallTrackerNode()
    _in_flight(node)
    node._on_plumb_gravity(_msg(10.0, 20.0))
    node.set_parameters([_MockParameter([5.0, 6.0], name='gravity_world_xy_mmps2')])
    assert node._plumb_pending is None
    node._tracker._balls.clear()
    node._apply_plumb_pending()
    assert node._tracker.gravity_world_xy_mmps2 == (5.0, 6.0)


def test_the_startup_line_operators_read_is_unchanged(logs):
    BallTrackerNode()
    up = [t for lvl, t in logs if lvl == 'info' and t.startswith('Ball tracker up (')]
    assert len(up) == 1
    assert re.search(r'^Ball tracker up \(landing plane z=\d+ mm, detect_human_throws=False, '
                     r'gravity_world_xy=\(43\.0, 83\.0\) mm/s\^2, human_throw_exclusion_box\(x,z mm\)=',
                     up[0]), up[0]


# ---- runtime toggle: the bool restores / re-applies the vector in force --------

def _set(node, name, value):
    node.set_parameters([_MockParameter(value, name=name)])


def test_plumb_off_restores_the_parameter_value_and_on_reapplies_the_kept_vector(logs):
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(10.0, 20.0))
    assert node._tracker.gravity_world_xy_mmps2 == (10.0, 20.0)
    _set(node, 'plumb_line_gravity', False)
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)            # the parameter value, back in force
    assert len(_lines(logs, 'info', 'gravity_world_xy_mmps2 -> (43.0, 83.0) (plumb line off')) == 1
    node._on_plumb_gravity(_msg(11.0, 21.0))                                # still kept while off, not applied
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)
    _set(node, 'plumb_line_gravity', True)
    assert node._tracker.gravity_world_xy_mmps2 == (11.0, 21.0)            # the LAST valid vector
    assert len(_lines(logs, 'info', 'gravity_world_xy_mmps2 -> (11.0, 21.0) (plumb line on again')) == 1


def test_plumb_off_restores_a_manually_set_parameter_value_not_the_launch_one():
    node = BallTrackerNode()
    _set(node, 'gravity_world_xy_mmps2', [5.0, 6.0])
    node._on_plumb_gravity(_msg(10.0, 20.0))
    _set(node, 'plumb_line_gravity', False)
    assert node._tracker.gravity_world_xy_mmps2 == (5.0, 6.0)
    _set(node, 'gravity_world_xy_mmps2', [1.0, 2.0])                        # a manual set still wins
    assert node._tracker.gravity_world_xy_mmps2 == (1.0, 2.0)


def test_the_toggle_with_no_plumb_message_ever_is_a_launch_behaviour_no_op(logs):
    node = BallTrackerNode()
    n = len(logs)
    _set(node, 'plumb_line_gravity', False)
    _set(node, 'plumb_line_gravity', True)
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)
    assert node._plumb_pending is None and node._plumb_last is None
    assert not [t for lvl, t in logs[n:] if 'gravity_world_xy_mmps2 ->' in t]


def test_the_toggle_waits_for_a_flight_in_progress(logs):
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(10.0, 20.0))
    ball = _in_flight(node)
    _set(node, 'plumb_line_gravity', False)
    assert node._tracker.gravity_world_xy_mmps2 == (10.0, 20.0)             # the flight keeps its vector
    ball.status = BallStatus.CAUGHT
    node._apply_plumb_pending()
    assert node._tracker.gravity_world_xy_mmps2 == (43.0, 83.0)


def test_a_vector_just_under_20_mrad_that_mocap_node_can_adopt_is_accepted(logs):
    """mocap_node publishes G * tan(tilt) for tilt < 20 mrad: 19.999 mrad is
    G * 0.0200017, above a plain 0.020 * G cap."""
    g = math.tan(0.019999) * GRAVITY_MMPS2
    assert g > 0.020 * GRAVITY_MMPS2
    node = BallTrackerNode()
    node._on_plumb_gravity(_msg(g, 0.0))
    assert node._tracker.gravity_world_xy_mmps2 == (g, 0.0)
    node2 = BallTrackerNode()
    node2._on_plumb_gravity(_msg(g / math.sqrt(2), g / math.sqrt(2)))
    assert node2._tracker.gravity_world_xy_mmps2[0] == pytest.approx(g / math.sqrt(2))
    assert not _lines(logs, 'warn', 'plumb line gravity')
