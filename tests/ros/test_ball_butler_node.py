"""Tests for jugglebot.ball_butler_node.BallButlerNode.

Service handler logic — target resolution + inverse-ballistics call +
delegation to the bb/throw action.  ROS2 is mocked via tests/ros/conftest.py.
"""

from __future__ import annotations

import math

import pytest
from pathlib import Path

from geometry_msgs.msg import Point
from jugglebot_interfaces.msg import (
    BallButlerCalibrationResult,
    RigidBodyPose,
    RigidBodyPoses,
)
from jugglebot_interfaces.srv import BallButlerThrow


def _calibration(x_mm=0.0, y_mm=0.0, z_mm=0.0, yaw_offset_rad=0.0, success=True):
    msg = BallButlerCalibrationResult()
    msg.position_mm = Point(x=x_mm, y=y_mm, z=z_mm)
    msg.yaw_offset_rad = yaw_offset_rad
    msg.success = success
    return msg


def _rigid_bodies(named_positions):
    """Build a RigidBodyPoses msg from a dict {name: (x, y, z)} in mm."""
    msg = RigidBodyPoses()
    for name, (x, y, z) in named_positions.items():
        body = RigidBodyPose()
        body.name = name
        # body.pose.pose.position — three deep, matches the real msg structure
        body.pose.pose.position = Point(x=x, y=y, z=z)
        msg.bodies.append(body)
    return msg


def _make_bb_node(**params):
    """A BallButlerNode with parameter overrides at construction (the mock
    Node declares every parameter at its default otherwise)."""
    from unittest.mock import patch
    from jugglebot.ball_butler_node import BallButlerNode
    orig = BallButlerNode.declare_parameter

    def _decl(self, name, default_value):
        return orig(self, name, params.get(name, default_value))
    with patch.object(BallButlerNode, 'declare_parameter', _decl):
        return BallButlerNode()


@pytest.fixture(autouse=True)
def _runtime_dir(tmp_path, monkeypatch):
    """Every node in this file keeps its aim-learner state under its own
    tmp_path (runtime_paths honours JUGGLEBOT_RUNTIME_DIR), never shared."""
    d = tmp_path / 'runtime'
    monkeypatch.setenv('JUGGLEBOT_RUNTIME_DIR', str(d))
    return d


@pytest.fixture
def node():
    """A ball_butler_node at the production defaults (aim learner ON, from
    an empty tmp state: zero correction) with the table DISABLED, so the
    test assertions exercise the raw transform / solver only. Set
    `_aim_correction_matrix` (learner off) to exercise the table path."""
    n = _make_bb_node()
    # Force identity regardless of what's installed at share/jugglebot/resources/
    n._aim_correction_matrix = None
    n._aim_correction_source = '(disabled by test)'
    return n


@pytest.fixture
def calibrated_node(node):
    # BB at the origin, yaw offset 0. Test targets sit at BB-local y = +400 mm:
    # with the hand on its true side (s = +105.65 mm since 2026-10-09) a target
    # needs local y >~ +105 mm, or the yaw solution falls below 0 deg.
    node._on_bb_calibration(_calibration(x_mm=0.0, y_mm=0.0, z_mm=0.0,
                                         yaw_offset_rad=0.0))
    return node


class TestPreflight:
    def test_no_calibration_yet_returns_failure(self, node):
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is False
        assert 'calibration' in res.message.lower()

    def test_unknown_target_returns_failure_with_known_list(self, calibrated_node):
        calibrated_node._on_rigid_bodies(_rigid_bodies({'Other_Body': (100, 0, 0)}))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is False
        assert 'Catching_Cone' in res.message
        # Lists known bodies so the operator can fix the dropdown / QTM label
        assert 'Other_Body' in res.message

    def test_empty_target_list_lists_none(self, calibrated_node):
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is False
        assert '<none>' in res.message


class TestSuccessPath:
    def test_typical_throw_succeeds_and_invokes_throw_action(self, calibrated_node):
        # Cone 1.2 m in front, slightly to the left, at BB origin Z.
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1200.0, 400.0, 0.0),
        }))
        # Spy on the throw action client's goal send.
        action = calibrated_node._throw_action
        sent_goals = []
        orig_send = action.send_goal_async

        def _spy(goal):
            sent_goals.append(goal)
            return orig_send(goal)
        action.send_goal_async = _spy

        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())

        assert res.success is True
        assert 'Catching_Cone' in res.message
        assert 0.0 < res.throw_speed_mps <= 5.0
        assert math.radians(12.0) <= res.pitch_rad <= math.radians(85.0)
        assert res.predicted_tof_s > 0
        # Default delay applied (caller passed 0.0).  Default is the
        # `throw_delay_s` ROS param (declared at 2.5 s — gives the slow
        # pitch axis time to settle before the hand fires).
        from jugglebot.ball_butler_node import _DEFAULT_THROW_DELAY_S
        assert res.throw_delay_s == pytest.approx(_DEFAULT_THROW_DELAY_S)

        # bb/throw received a goal with the same yaw/pitch/speed the node
        # returned, with announcement suppressed so the node's own
        # (solver-correct) announcement is the only one.
        assert len(sent_goals) == 1
        bb_goal = sent_goals[0]
        assert bb_goal.yaw_angle_rad == pytest.approx(res.yaw_rad)
        assert bb_goal.pitch_angle_rad == pytest.approx(res.pitch_rad)
        assert bb_goal.throw_speed == pytest.approx(res.throw_speed_mps)
        # The release is ABSOLUTE (PROTOCOL_VERSION 10) and pulled EARLIER than
        # the announced delay by the constant command->release actuator latency,
        # so the ball actually leaves at the announced time (res.throw_delay_s
        # itself is unchanged). It is computed from the SAME `now` the
        # announcement is stamped with: release = ann.throw_time - push lag -
        # latency, exactly — dispatch latency can no longer separate them.
        import jugglebot.hardware_config as hw
        from jugglebot.ball_butler_node import BB_RELEASE_PUSH_LAG_S
        release_latency_s = hw.BB_OP_THROW_RELEASE_LATENCY_MS / 1000.0
        assert release_latency_s > 0.0
        assert not hasattr(bb_goal, 'throw_time')     # the relative field is gone
        ann = calibrated_node.throw_announcement_pub.published[-1]
        assert bb_goal.release_wall_s == pytest.approx(
            ann.throw_time / 1e9 - BB_RELEASE_PUSH_LAG_S - release_latency_s, abs=1e-9)
        assert bb_goal.release_wall_s == pytest.approx(
            res.throw_delay_s - release_latency_s)    # MockClock now == 0
        assert bb_goal.suppress_announcement is True

    def test_publishes_throw_announcement_with_solver_landing_geometry(self, calibrated_node):
        """The node's announcement should report landing_position = the
        actual target (cone position in world frame), and predicted_tof_sec
        matching the solver — not predict_throw's platform-plane projection."""
        cone_world = (1200.0, 400.0, 0.0)
        calibrated_node._on_rigid_bodies(_rigid_bodies({'Catching_Cone': cone_world}))

        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())

        pub = calibrated_node.throw_announcement_pub
        assert len(pub.published) == 1, "expected exactly one ThrowAnnouncement"
        ann = pub.published[0]

        # Landing position is the actual cone position, not a projection
        assert ann.landing_position.x == pytest.approx(cone_world[0])
        assert ann.landing_position.y == pytest.approx(cone_world[1])
        assert ann.landing_position.z == pytest.approx(cone_world[2])
        # ToF matches the solver's
        assert ann.predicted_tof_sec == pytest.approx(res.predicted_tof_s)
        # Target identified by name so a multi-target session can match
        assert ann.target_id == 'Catching_Cone'
        assert ann.thrower_name == 'ball_butler'

    def test_announced_initial_position_is_the_release_point_not_the_origin(self, calibrated_node):
        """BUG-94: the announced ball start is bb_release_state's release point
        (for the announced aim and calibration), not the calibrated BB origin;
        the announced velocity is that same release velocity."""
        from jugglebot.can.throw_ballistics import bb_release_state
        calibrated_node._on_bb_calibration(_calibration(
            x_mm=100.0, y_mm=-50.0, z_mm=0.0, yaw_offset_rad=0.0))
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1300.0, 350.0, 0.0),   # same BB-local target as the fixture
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        ann = calibrated_node.throw_announcement_pub.published[0]

        # local aim comes back out of the announced world velocity
        v = (ann.initial_velocity.x, ann.initial_velocity.y, ann.initial_velocity.z)
        speed = math.sqrt(sum(c * c for c in v)) / 1000.0
        pitch = math.asin(v[2] / (speed * 1000.0))
        yaw_local = math.atan2(v[1], v[0])
        release, rel_v = bb_release_state(
            yaw_local, pitch, speed, (100.0, -50.0, 0.0), 0.0)
        assert (ann.initial_position.x, ann.initial_position.y,
                ann.initial_position.z) == pytest.approx(release, abs=1e-6)
        assert v == pytest.approx(rel_v, abs=1e-3)
        origin_gap = math.dist(release, (100.0, -50.0, 0.0))
        assert origin_gap > 50.0   # the old origin start would be wrong by this much

    def test_announced_release_point_applies_the_yaw_offset_exactly_once(self, calibrated_node):
        """BUG-94, nonzero yaw offset (0.3 rad): the expected release point is
        written out from the geometry (hw constants, hand-rolled trig, no call
        into bb_release_state) with the WORLD azimuth taken from the announced
        world velocity, so a doubled or a missing offset in the position makes
        it disagree with the velocity's azimuth and fails."""
        import jugglebot.hardware_config as hw
        off = 0.3
        origin = (100.0, -50.0, 20.0)
        calibrated_node._on_bb_calibration(_calibration(
            x_mm=origin[0], y_mm=origin[1], z_mm=origin[2], yaw_offset_rad=off))
        # world target: rotate a BB-local point by the offset so the aim is sensible
        lx, ly = 1200.0, 300.0
        tx = origin[0] + lx * math.cos(off) - ly * math.sin(off)
        ty = origin[1] + lx * math.sin(off) + ly * math.cos(off)
        calibrated_node._on_rigid_bodies(_rigid_bodies({'Catching_Cone': (tx, ty, 0.0)}))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        ann = calibrated_node.throw_announcement_pub.published[0]

        vx, vy, vz = (ann.initial_velocity.x, ann.initial_velocity.y,
                      ann.initial_velocity.z)
        v = math.sqrt(vx * vx + vy * vy + vz * vz)
        world_yaw = math.atan2(vy, vx)
        pitch = math.asin(vz / v)
        # world azimuth = local aim (~ the BB-local bearing; the solver aims from the
        # release point, so it differs by under ~0.1 rad) plus the offset ONCE
        assert world_yaw - math.atan2(ly, lx) == pytest.approx(off, abs=0.15)

        a = hw.BB_GEOM_RELEASE_L_POSITION_MM * math.cos(pitch) - hw.BB_GEOM_PITCH_D_OFFSET_MM
        s = hw.BB_GEOM_YAW_S_OFFSET_MM
        exp = (origin[0] + a * math.cos(world_yaw) - s * math.sin(world_yaw),
               origin[1] + a * math.sin(world_yaw) + s * math.cos(world_yaw),
               origin[2] + hw.BB_GEOM_RELEASE_L_POSITION_MM * math.sin(pitch))
        got = (ann.initial_position.x, ann.initial_position.y, ann.initial_position.z)
        assert got == pytest.approx(exp, abs=1e-6)

    def test_caller_specified_delay_is_used(self, calibrated_node):
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1200.0, 400.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        req.throw_delay_s = 2.5
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        assert res.throw_delay_s == pytest.approx(2.5)

    def test_yaw_offset_applied_in_world_to_bb_local(self, calibrated_node):
        """With yaw_offset=+90°, world (x, y) appears at BB-local (y, -x)."""
        # Re-calibrate this node fixture with a 90° yaw offset
        calibrated_node._on_bb_calibration(_calibration(
            x_mm=0.0, y_mm=0.0, z_mm=0.0, yaw_offset_rad=math.pi / 2))
        # Cone at world (-400, +1200) -> BB local (+1200, +400): on the hand
        # side, so reachable with positive s.
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (-400.0, 1200.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        # BB-local position field is populated and matches the transform
        assert res.target_position_bb_local_mm.x == pytest.approx(1200.0, abs=1e-6)
        assert res.target_position_bb_local_mm.y == pytest.approx(400.0, abs=1e-6)


class TestReleaseLagCorrection:
    """The announcement timing bias. `throw_time = now + delay + BB_RELEASE_PUSH_LAG_S`
    and `landing_time = throw_time + tof + BB_FLIGHT_BIAS_S`, and both are applied
    only in ball_butler_node's published ThrowAnnouncement. skill_node.py's
    `_install_announced_reload` reads throw_time/landing_time verbatim and does
    not correct them again.

    Re-centred 2026-10-12 on the first absolute-release sitting (bridge FW 29,
    bag ~/Desktop/rosbags/2026-10-12_23-24-02, n=17). With the old 0.037 + 0.015,
    the free-fall arrival at the catch plane was 50.6 ms early (sd 2.2 ms). The
    per-throw `bb/throw C1:` lines measure the dispatch latency the old 37 ms
    contained (it no longer delays the release) at 35.7 ms; the remaining
    ~15 ms is flight. New sum: 0.001 s. See the comment at the constants."""

    def test_constants_pinned_to_the_2026_10_12_free_fall_recentre(self):
        # A pin, not a physics check. The sum is what the schedule-pinned feed
        # catch sees: replaying the 2026-10-12 bag with it gives arrival -
        # landing_time = +0.4 ms (sd 2.2, n=17), against -50.6 ms at the old
        # 0.052. Change it only from a fresh free-fall-fit measurement, and
        # update the comment at the constants with the (bag, n, mean, sd).
        from jugglebot.ball_butler_node import (
            BB_FLIGHT_BIAS_S, BB_RELEASE_PUSH_LAG_S)
        assert BB_RELEASE_PUSH_LAG_S == pytest.approx(0.001, abs=1e-9)
        assert BB_FLIGHT_BIAS_S == pytest.approx(0.000, abs=1e-9)
        assert BB_RELEASE_PUSH_LAG_S + BB_FLIGHT_BIAS_S == pytest.approx(0.001, abs=1e-9)

    def test_throw_time_and_landing_time_include_measured_bias(self, calibrated_node):
        from jugglebot.ball_butler_node import (
            BB_FLIGHT_BIAS_S, BB_RELEASE_PUSH_LAG_S)

        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1200.0, 400.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True

        ann = calibrated_node.throw_announcement_pub.published[0]
        # MockClock.now() is always t=0 under the ROS2 mock (tests/ros/conftest.py),
        # so the mock Time's to_msg() (nanoseconds, as an int) is directly
        # dispatch(0) + delay + lag, in seconds once divided by 1e9.
        expected_throw_time_s = res.throw_delay_s + BB_RELEASE_PUSH_LAG_S
        expected_landing_time_s = (expected_throw_time_s
                                    + res.predicted_tof_s + BB_FLIGHT_BIAS_S)
        assert ann.throw_time / 1e9 == pytest.approx(expected_throw_time_s, abs=1e-6)
        assert ann.landing_time / 1e9 == pytest.approx(expected_landing_time_s, abs=1e-6)


class TestPointTargetExtension:
    """Phase-7 BallButlerThrow point-target extension: use_target_point skips QTM and
    aims at a caller-supplied world point; aim_only commands speed 0 (the 7a fast-path)."""

    def test_use_target_point_skips_qtm_lookup(self, calibrated_node):
        # No rigid bodies received at all — the QTM lookup would fail, but
        # use_target_point bypasses it entirely.
        action = calibrated_node._throw_action
        sent_goals = []
        orig_send = action.send_goal_async

        def _spy(goal):
            sent_goals.append(goal)
            return orig_send(goal)
        action.send_goal_async = _spy

        req = BallButlerThrow.Request()
        req.use_target_point = True
        req.target_point_global_mm = Point(x=1200.0, y=400.0, z=0.0)
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())

        assert res.success is True
        assert res.target_position_global_mm.x == pytest.approx(1200.0)
        assert res.target_position_global_mm.y == pytest.approx(400.0)
        assert len(sent_goals) == 1
        assert sent_goals[0].throw_speed > 0.0        # a real throw (not aim_only)

    def test_aim_only_commands_zero_speed_and_no_announcement(self, calibrated_node):
        action = calibrated_node._throw_action
        sent_goals = []
        orig_send = action.send_goal_async

        def _spy(goal):
            sent_goals.append(goal)
            return orig_send(goal)
        action.send_goal_async = _spy

        req = BallButlerThrow.Request()
        req.use_target_point = True
        req.aim_only = True
        req.target_point_global_mm = Point(x=1200.0, y=400.0, z=0.0)
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())

        assert res.success is True
        assert len(sent_goals) == 1
        assert sent_goals[0].throw_speed == pytest.approx(0.0)   # aim-only: no ball flies
        assert sent_goals[0].release_wall_s == pytest.approx(0.0)
        # No ThrowAnnouncement for an aim-only command (nothing to catch).
        assert len(calibrated_node.throw_announcement_pub.published) == 0

    def test_unknown_name_still_fails_when_not_use_target_point(self, calibrated_node):
        # The default path (use_target_point false) still requires a known QTM target.
        req = BallButlerThrow.Request()
        req.target_name = 'Nonexistent'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is False
        assert 'not in latest rigid_body_poses' in res.message

    def test_point_target_with_name_announces_that_target_id(self, calibrated_node):
        """The reload coordinator sets target_name, so the ThrowAnnouncement carries
        target_id == that name (not the default 'point'). The tracker tags the ball's
        destination from target_id; a 'point' announcement would be dropped by the whole
        catch pipeline (fix 1)."""
        req = BallButlerThrow.Request()
        req.use_target_point = True
        req.target_name = 'jugglebot'
        req.target_point_global_mm = Point(x=1200.0, y=400.0, z=0.0)
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        anns = calibrated_node.throw_announcement_pub.published
        assert len(anns) == 1
        assert anns[0].target_id == 'jugglebot'

    def test_point_target_without_name_defaults_to_point(self, calibrated_node):
        """Without a name the announcement falls back to 'point' (the pre-fix behaviour,
        still exercised by non-reload callers)."""
        req = BallButlerThrow.Request()
        req.use_target_point = True
        req.target_point_global_mm = Point(x=1200.0, y=400.0, z=0.0)
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        assert calibrated_node.throw_announcement_pub.published[0].target_id == 'point'

    def test_non_finite_point_is_rejected(self, calibrated_node):
        """A NaN/inf point would flow into a NaN yaw/pitch/speed firmware command — the
        node must reject it loudly and throw nothing (fix 8)."""
        for bad in (float('nan'), float('inf')):
            req = BallButlerThrow.Request()
            req.use_target_point = True
            req.target_point_global_mm = Point(x=bad, y=0.0, z=744.3)
            res = calibrated_node._svc_throw_at_target(
                req, BallButlerThrow.Response())
            assert res.success is False
            assert 'finite' in res.message.lower()
        # Nothing was thrown / announced across either bad request.
        assert len(calibrated_node.throw_announcement_pub.published) == 0


class TestInfeasible:
    def test_target_too_far_returns_failure_with_solver_message(self, calibrated_node):
        # 100 m in front (5 m toward the hand side, so yaw stays in range):
        # no pitch satisfies the 5 m/s speed cap
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (100_000.0, 5_000.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is False
        assert 'Inverse-ballistics failed' in res.message
        assert 'No feasible trajectory' in res.message

    def test_throw_action_unavailable_returns_failure(self, calibrated_node):
        # Simulate the throw action provider (teensy_bridge_node) being down:
        # action.server_is_ready() returns False.
        calibrated_node._throw_action._server_ready = False
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1200.0, 400.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is False
        assert 'bb/throw' in res.message


class TestAimCorrection:
    """The 2D affine aim correction applied between global_to_bb_local
    and solve_throw_local. These run with the aim learner OFF: the table
    is only ever loaded with the learner off (BUG-160, never stacked)."""

    @pytest.fixture(autouse=True)
    def _learner_off(self, node):
        node._aim_learner = None

    def test_identity_when_no_matrix_loaded(self, node):
        """No correction loaded → input passes through unchanged."""
        assert node._aim_correction_matrix is None
        x_c, y_c = node._apply_aim_correction(1234.0, 5678.0)
        assert x_c == 1234.0
        assert y_c == 5678.0

    def test_matrix_applied_correctly(self, node):
        # Pure-translation matrix: shift by (+100, -50)
        node._aim_correction_matrix = ((1.0, 0.0, 100.0), (0.0, 1.0, -50.0))
        x_c, y_c = node._apply_aim_correction(1000.0, 500.0)
        assert x_c == pytest.approx(1100.0)
        assert y_c == pytest.approx(450.0)

    def test_full_affine_applied(self, node):
        # 90° rotation + translation: (x, y) → (-y, x) + (10, 20)
        node._aim_correction_matrix = ((0.0, -1.0, 10.0), (1.0, 0.0, 20.0))
        x_c, y_c = node._apply_aim_correction(100.0, 200.0)
        assert x_c == pytest.approx(-200.0 + 10.0)
        assert y_c == pytest.approx(100.0 + 20.0)

    def test_correction_feeds_solver_via_service(self, calibrated_node):
        """When correction is loaded, the solver receives the corrected
        BB-local position (not the raw one)."""
        # Pick a matrix that shifts target by (+200, 0) in BB-local frame
        calibrated_node._aim_correction_matrix = (
            (1.0, 0.0, 200.0), (0.0, 1.0, 0.0))
        # Cone at world (1000, 400, 0) with no BB yaw offset → BB-local (1000, 400)
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1000.0, 400.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())

        assert res.success is True
        # Solver got the corrected target: BB-local (1200, 400), not (1000, 400).
        assert res.target_position_bb_local_mm.x == pytest.approx(1200.0)
        assert res.target_position_bb_local_mm.y == pytest.approx(400.0)
        # The message should surface the correction delta
        assert 'aim corr' in res.message

    def test_no_correction_note_when_disabled(self, calibrated_node):
        """With correction off, the success message has no '[aim corr: ...]' tag."""
        assert calibrated_node._aim_correction_matrix is None
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1000.0, 400.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        assert 'aim corr' not in res.message

    def test_load_from_file(self, node, tmp_path):
        """A valid JSON file at the given absolute path is loaded."""
        import json
        path = tmp_path / 'mat.json'
        path.write_text(json.dumps({
            'matrix': [[0.5, 0.0, 10.0],
                       [0.0, 0.5, 20.0],
                       [0.0, 0.0, 1.0]],
            'n_pairs': 12,
            'provenance': {'warning': 'test fixture — not real',
                           'requires_corrected_positive_s': True},
        }))
        node._aim_correction_matrix = None
        node._load_aim_correction(str(path))
        assert node._aim_correction_matrix is not None
        assert node._aim_correction_matrix[0] == (0.5, 0.0, 10.0)
        assert node._aim_correction_matrix[1] == (0.0, 0.5, 20.0)

    def test_missing_file_falls_back_to_identity(self, node):
        node._aim_correction_matrix = None
        node._load_aim_correction('/nonexistent/path/missing.json')
        assert node._aim_correction_matrix is None  # identity (no correction)

    def test_malformed_matrix_falls_back_to_identity(self, node, tmp_path):
        """A bad matrix shape doesn't crash the node — falls back to identity
        so the rest of the system keeps working."""
        import json
        path = tmp_path / 'bad.json'
        path.write_text(json.dumps({'matrix': [[1, 2]]}))  # wrong shape
        node._aim_correction_matrix = None
        node._load_aim_correction(str(path))
        assert node._aim_correction_matrix is None

    def test_load_with_invert_inverts_the_matrix(self, node, tmp_path):
        """`invert=True` loads the mathematical inverse — applying the
        inverted matrix to a point and then the original to the result
        should return the original point."""
        import json
        # Pick a matrix with non-trivial 2x2 + translation
        mat = [[2.0, 0.0, 10.0],
               [0.0, 0.5, -5.0],
               [0.0, 0.0,  1.0]]
        path = tmp_path / 'm.json'
        path.write_text(json.dumps({'matrix': mat,
                                    'provenance': {'requires_corrected_positive_s': True}}))
        node._aim_correction_matrix = None
        node._load_aim_correction(str(path), invert=True)
        assert node._aim_correction_matrix is not None
        # Inverse of [[2,0,10],[0,0.5,-5]] is [[0.5,0,-5],[0,2,10]]
        (a, b, tx), (c, d, ty) = node._aim_correction_matrix
        assert (a, b, tx) == pytest.approx((0.5, 0.0, -5.0))
        assert (c, d, ty) == pytest.approx((0.0, 2.0, 10.0))

    @pytest.mark.parametrize('needs_positive, s_mm', [(True, -105.65), (False, 105.65)])
    def test_correction_and_hand_offset_must_be_deployed_together(
            self, node, tmp_path, monkeypatch, needs_positive, s_mm):
        """2026-10-09: the hand offset s flipped to +105.65 mm and the aim
        correction was refitted for it. Either half alone aims wrong without
        any error, so a matrix fitted for the other sign of s is refused."""
        import json
        import jugglebot.ball_butler_node as bbn
        monkeypatch.setattr(bbn.hw, 'BB_GEOM_YAW_S_OFFSET_MM', s_mm)
        path = tmp_path / 'pair.json'
        path.write_text(json.dumps({
            'matrix': [[0.93, -0.02, 37.6], [-0.017, 0.985, 15.6]],
            'provenance': {'requires_corrected_positive_s': needs_positive}}))
        node._aim_correction_matrix = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        node._load_aim_correction(str(path))
        assert node._aim_correction_matrix is None

    def test_shipped_correction_pairs_with_shipped_hand_offset(self, node):
        """The resource file the launch loads by default must load under the
        committed hardware_config: positive s, 2026-10-09 refit, not inverted."""
        import json
        import jugglebot.hardware_config as hw
        resources = Path(__file__).resolve().parents[2] / 'ros_ws/src/jugglebot/resources'
        shipped = resources / 'throw_affine_correction.json'
        assert hw.BB_GEOM_YAW_S_OFFSET_MM == pytest.approx(105.65)
        node._aim_correction_matrix = None
        node._load_aim_correction(str(shipped))
        assert node._aim_correction_matrix is not None
        assert node._aim_correction_matrix[0] == pytest.approx((0.93058, -0.02322, 37.582), abs=1e-3)
        prov = json.loads(shipped.read_text())['provenance']
        assert prov['fit_from_session'] == '20261009T002142_931068Z'
        # The archived negative-s matrix must be refused under the new s.
        node._load_aim_correction(str(resources / 'throw_affine_correction_2026-06-09_negative_s.json'))
        assert node._aim_correction_matrix is None


class TestInvertAffine3x3:
    """Module-level helper: invert a 3x3 affine matrix in pure Python."""

    def test_inverts_identity_to_identity(self):
        from jugglebot.ball_butler_node import _invert_affine_3x3
        I = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        inv = _invert_affine_3x3(I)
        for r in range(3):
            for c in range(3):
                assert inv[r][c] == pytest.approx(I[r][c])

    def test_inverts_pure_translation(self):
        from jugglebot.ball_butler_node import _invert_affine_3x3
        T = [[1.0, 0.0, 10.0], [0.0, 1.0, -5.0], [0.0, 0.0, 1.0]]
        inv = _invert_affine_3x3(T)
        # Inverse of pure translation just negates the offsets
        assert inv[0][2] == pytest.approx(-10.0)
        assert inv[1][2] == pytest.approx(5.0)
        # Linear part still identity
        assert (inv[0][0], inv[0][1]) == pytest.approx((1.0, 0.0))
        assert (inv[1][0], inv[1][1]) == pytest.approx((0.0, 1.0))

    def test_inverts_rotation_plus_translation_correctly(self):
        """A·A^-1 ≈ I (numerically)."""
        from jugglebot.ball_butler_node import _invert_affine_3x3
        import math
        ang = math.radians(20.0)
        A = [[math.cos(ang), -math.sin(ang), 100.0],
             [math.sin(ang),  math.cos(ang),  50.0],
             [0.0, 0.0, 1.0]]
        Ainv = _invert_affine_3x3(A)
        # Multiply A @ Ainv manually (3x3)
        prod = [[sum(A[i][k] * Ainv[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        I = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        for r in range(3):
            for c in range(3):
                assert prod[r][c] == pytest.approx(I[r][c], abs=1e-9)

    def test_raises_on_singular_matrix(self):
        from jugglebot.ball_butler_node import _invert_affine_3x3
        S = [[1.0, 2.0, 0.0], [2.0, 4.0, 0.0], [0.0, 0.0, 1.0]]  # rows linearly dependent
        with pytest.raises(ValueError, match='singular'):
            _invert_affine_3x3(S)


class TestThrowDelayParam:
    """The `throw_delay_s` ROS param sets the default delay for the throw."""

    def test_default_is_value_of_module_constant(self, calibrated_node):
        from jugglebot.ball_butler_node import _DEFAULT_THROW_DELAY_S
        assert calibrated_node._default_throw_delay_s == pytest.approx(
            _DEFAULT_THROW_DELAY_S)

    def test_caller_zero_uses_default(self, calibrated_node):
        from jugglebot.ball_butler_node import _DEFAULT_THROW_DELAY_S
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1200.0, 400.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        req.throw_delay_s = 0.0
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        assert res.throw_delay_s == pytest.approx(_DEFAULT_THROW_DELAY_S)


class TestCacheUpdates:
    def test_rigid_body_cache_updates_per_message(self, calibrated_node):
        calibrated_node._on_rigid_bodies(_rigid_bodies({'A': (1, 2, 3)}))
        assert calibrated_node._target_positions_mm['A'] == (1, 2, 3)
        calibrated_node._on_rigid_bodies(_rigid_bodies({'A': (4, 5, 6), 'B': (7, 8, 9)}))
        assert calibrated_node._target_positions_mm['A'] == (4, 5, 6)
        assert calibrated_node._target_positions_mm['B'] == (7, 8, 9)

    def test_unsuccessful_calibration_ignored(self, node):
        node._on_bb_calibration(_calibration(success=False))
        assert node._bb_position_mm is None


# ── bb/aim: manual aim from the GUI's editable Yaw/Pitch readouts ──────────


def _heartbeat(state, connected=True, yaw_deg=10.0, pitch_deg=90.0):
    from types import SimpleNamespace
    return SimpleNamespace(state=state, connected=connected, ball_in_hand=False,
                           state_data=0, yaw_deg=yaw_deg, pitch_deg=pitch_deg,
                           hand_pos_mm=0.0)


def _aim(node, yaw_deg, pitch_deg):
    from jugglebot_interfaces.srv import BallButlerAim
    req = BallButlerAim.Request()
    req.yaw_deg = yaw_deg
    req.pitch_deg = pitch_deg
    return node._svc_aim(req, BallButlerAim.Response())


@pytest.fixture
def aim_node(node):
    """IDLE orchestrator + IDLE, connected BB, with a spy on bb/throw goals."""
    from std_msgs.msg import String
    from jugglebot.protocol_config import BallButlerStates
    node._on_orchestrator_state(String(data='IDLE'))
    node._on_heartbeat(_heartbeat(BallButlerStates.IDLE))
    node.sent_goals = []
    orig = node._throw_action.send_goal_async

    def _spy(goal):
        node.sent_goals.append(goal)
        return orig(goal)
    node._throw_action.send_goal_async = _spy
    return node


class TestManualAim:
    def test_in_range_sends_speed_zero_goal_in_radians(self, aim_node):
        res = _aim(aim_node, 45.0, 30.0)
        assert res.success is True
        assert len(aim_node.sent_goals) == 1
        g = aim_node.sent_goals[0]
        assert g.throw_speed == 0.0          # aim/track: no ball leaves
        assert g.yaw_angle_rad == pytest.approx(math.radians(45.0))
        assert g.pitch_angle_rad == pytest.approx(math.radians(30.0))

    def test_accepted_while_bb_already_tracking(self, aim_node):
        from jugglebot.protocol_config import BallButlerStates
        aim_node._on_heartbeat(_heartbeat(BallButlerStates.TRACKING))
        assert _aim(aim_node, 45.0, 30.0).success is True

    def test_range_edges_are_inclusive(self, aim_node):
        import jugglebot.hardware_config as hw
        assert _aim(aim_node, hw.BB_YAW_LIM_MIN_DEG, hw.BB_PITCH_DEG_MIN).success
        assert _aim(aim_node, hw.BB_YAW_LIM_MAX_DEG, hw.BB_PITCH_DEG_MAX).success

    @pytest.mark.parametrize('yaw, pitch, word', [
        (150.0, 30.0, 'Yaw'),        # beyond the 120° soft limit
        (-1.0, 30.0, 'Yaw'),
        (45.0, 5.0, 'Pitch'),        # below the 12° floor
        (45.0, 95.0, 'Pitch'),
        (float('nan'), 30.0, 'Yaw'),
        (45.0, float('inf'), 'Pitch'),
    ])
    def test_out_of_range_is_refused_not_clamped(self, aim_node, yaw, pitch, word):
        res = _aim(aim_node, yaw, pitch)
        assert res.success is False
        assert word in res.message
        assert aim_node.sent_goals == []

    @pytest.mark.parametrize('orch', ['ACTIVE:SPACEMOUSE', 'ACTIVE', 'BOOT',
                                      'HOMING', 'LEVELLING', 'FAULT'])
    def test_refused_unless_orchestrator_idle(self, aim_node, orch):
        from std_msgs.msg import String
        aim_node._on_orchestrator_state(String(data=orch))
        res = _aim(aim_node, 45.0, 30.0)
        assert res.success is False
        assert 'IDLE' in res.message
        assert aim_node.sent_goals == []

    def test_refused_before_any_orchestrator_state(self, node):
        from jugglebot.protocol_config import BallButlerStates
        node._on_heartbeat(_heartbeat(BallButlerStates.IDLE))
        assert _aim(node, 45.0, 30.0).success is False

    @pytest.mark.parametrize('state_name', ['THROWING', 'RELOADING',
                                            'CALIBRATING', 'ERROR', 'BOOT'])
    def test_refused_unless_bb_idle_or_tracking(self, aim_node, state_name):
        from jugglebot.protocol_config import BallButlerStates
        aim_node._on_heartbeat(_heartbeat(BallButlerStates[state_name]))
        res = _aim(aim_node, 45.0, 30.0)
        assert res.success is False
        assert state_name in res.message
        assert aim_node.sent_goals == []

    def test_refused_when_bb_disconnected(self, aim_node):
        from jugglebot.protocol_config import BallButlerStates
        aim_node._on_heartbeat(_heartbeat(BallButlerStates.IDLE, connected=False))
        res = _aim(aim_node, 45.0, 30.0)
        assert res.success is False
        assert 'disconnected' in res.message

    def test_aim_does_not_publish_a_throw_outcome(self, aim_node):
        """A 1 Hz aim renewal must never reach bb/throw_outcome's consumers."""
        assert _aim(aim_node, 45.0, 30.0).success is True
        from types import SimpleNamespace
        fut = SimpleNamespace(result=lambda: SimpleNamespace(accepted=True))
        published = []
        aim_node.throw_outcome_pub.publish = published.append
        aim_node._on_aim_goal_response(fut)
        assert published == []


# ── bb/cancel_throw (bridge FW 30 / BB FW 9, 2026-10-13) ─────────────────────

class _CancelSpy:
    """Records bb/cancel calls made through the node's client."""
    def __init__(self, node, ready=True):
        self.calls = []
        cli = node._bb_cancel_cli
        cli._ready = ready

        def _call_async(request):
            from tests.ros.conftest import MockFuture
            self.calls.append(request)
            return MockFuture()
        cli.call_async = _call_async


class _GoalHandle:
    def __init__(self, accepted):
        self.accepted = accepted

    def get_result_async(self):
        from tests.ros.conftest import MockFuture
        return MockFuture()


def _done_future(value):
    from tests.ros.conftest import MockFuture
    f = MockFuture()
    f.set_result(value)
    return f


class TestCancelThrow:
    def _trigger(self, node):
        from std_srvs.srv import Trigger
        return node._svc_cancel_throw(Trigger.Request(), Trigger.Response())

    def test_no_pending_goal_forwards_to_bridge_at_once(self, node):
        spy = _CancelSpy(node)
        res = self._trigger(node)
        assert res.success is True
        assert len(spy.calls) == 1

    def test_unavailable_bridge_service_is_a_failure(self, node):
        spy = _CancelSpy(node, ready=False)
        res = self._trigger(node)
        assert res.success is False
        assert 'unavailable' in res.message
        assert spy.calls == []

    def test_cancel_before_goal_acceptance_is_deferred_then_sent(self, node):
        """A cancel while the throw goal is not yet accepted by the bridge is
        deferred (the bridge would answer NOTHING_PENDING, then throw) and
        sent the moment the goal is accepted."""
        spy = _CancelSpy(node)
        node._throw_goals_unacked = 1          # one throw goal in flight
        res = self._trigger(node)
        assert res.success is True and 'DEFERRED' in res.message
        assert spy.calls == []
        node._on_throw_goal_response(_done_future(_GoalHandle(True)), 'jb',
                                     True)
        assert len(spy.calls) == 1
        assert node._cancel_on_accept is False
        assert node._throw_goals_unacked == 0

    def test_deferred_cancel_dropped_when_goal_refused(self, node):
        spy = _CancelSpy(node)
        node._throw_goals_unacked = 1
        self._trigger(node)
        node._on_throw_goal_response(_done_future(_GoalHandle(False)), 'jb',
                                     True)
        assert spy.calls == []                 # nothing will be thrown
        assert node._cancel_on_accept is False

    def test_aim_goal_response_does_not_consume_the_throw_window(self, node):
        spy = _CancelSpy(node)
        node._throw_goals_unacked = 1
        self._trigger(node)
        # An aim (counted=False) response must not fire the deferred cancel.
        node._on_throw_goal_response(_done_future(_GoalHandle(True)), 'jb')
        assert spy.calls == []
        assert node._cancel_on_accept is True

    def test_throw_dispatch_counts_unacked_goal(self, calibrated_node):
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1200.0, 400.0, 0.0),
        }))
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        before = calibrated_node._throw_goals_unacked
        res = calibrated_node._svc_throw_at_target(req, BallButlerThrow.Response())
        assert res.success is True
        assert calibrated_node._throw_goals_unacked == before + 1


class TestThrowOutcomeIdentity:
    """BUG-2: the relayed verdict ends with the throw's release instant."""

    def _relay(self, node, release_wall_s, message):
        from types import SimpleNamespace
        published = []
        node.throw_outcome_pub.publish = published.append
        fut = _done_future(SimpleNamespace(
            result=SimpleNamespace(success=False, message=message)))
        node._on_throw_result(fut, 'jb', release_wall_s)
        return [m.data for m in published]

    def test_verdict_carries_the_release_suffix_and_keeps_its_prefix(self, node):
        base = 'THROW_REJECTED_BAD_STATE (axis=n/a, detail1=0)'
        (data,) = self._relay(node, 1234.5, base)
        assert data == base + ' release_wall_s=1234.500000'

    def test_a_goal_without_a_release_is_relayed_unchanged(self, node):
        base = 'OK (axis=n/a, detail1=0)'
        assert self._relay(node, 0.0, base) == [base]

    def test_the_goal_release_is_handed_to_the_result_relay(
            self, calibrated_node):
        """The dispatch path must carry `goal.release_wall_s` through the
        goal-response callback into `_on_throw_result`."""
        calibrated_node._on_rigid_bodies(_rigid_bodies({
            'Catching_Cone': (1200.0, 400.0, 0.0),
        }))
        goals = []
        orig = calibrated_node._throw_action.send_goal_async

        def _spy(goal):
            goals.append(goal)
            return orig(goal)
        calibrated_node._throw_action.send_goal_async = _spy
        req = BallButlerThrow.Request()
        req.target_name = 'Catching_Cone'
        assert calibrated_node._svc_throw_at_target(
            req, BallButlerThrow.Response()).success is True
        release = goals[0].release_wall_s
        assert release > 0.0

        relayed = []
        calibrated_node._on_throw_result = (
            lambda fut, tid, rel=0.0: relayed.append(rel))

        class _H(_GoalHandle):
            def get_result_async(self):
                return _done_future(None)
        calibrated_node._on_throw_goal_response(
            _done_future(_H(True)), 'jb', True, release)
        assert relayed == [release]


# ─────────────────────────────────────────────────────────────────────────
# Online aim learner hook (BUG-160)
# ─────────────────────────────────────────────────────────────────────────

class _Clock:
    """A settable node clock (the mock's own always reads 0)."""
    def __init__(self, t_s=0.0):
        self.t_s = t_s

    def now(self):
        from tests.ros.conftest import MockTime
        return MockTime(int(round(self.t_s * 1e9)))


def _ball(throw_time_s, landing, vel=(1000.0, 0.0, -5000.0), source='ball_butler',
          status=1, from_fit=True):
    from jugglebot_interfaces.msg import BallState
    from geometry_msgs.msg import Vector3
    from tests.ros.conftest import MsgTime
    b = BallState()
    b.source = source
    b.status = status
    b.landing_from_fit = from_fit
    b.throw_time = MsgTime(sec=int(throw_time_s),
                           nanosec=int(round((throw_time_s % 1) * 1e9)))
    b.landing_position = Point(x=landing[0], y=landing[1], z=landing[2])
    b.landing_velocity = Vector3(x=vel[0], y=vel[1], z=vel[2])
    return b


def _balls(*balls):
    from jugglebot_interfaces.msg import BallStateArray
    return BallStateArray(balls=list(balls))


TARGET = (1200.0, 400.0, 0.0)     # world == BB-local (BB at origin, yaw 0)


@pytest.fixture
def lnode(calibrated_node):
    """Learner ON (production default), the robot at TARGET, a settable clock,
    and a spy on the bb/throw goals."""
    n = calibrated_node
    n._clock = _Clock(0.0)
    n._on_rigid_bodies(_rigid_bodies({'jugglebot': TARGET}))
    n.sent_goals = []
    orig = n._throw_action.send_goal_async

    def _spy(goal):
        n.sent_goals.append(goal)
        return orig(goal)
    n._throw_action.send_goal_async = _spy
    return n


def _feed(n, aim_only=False, name='jugglebot', point=TARGET, use_point=True):
    """A Feed as skill_node requests it: use_target_point + the robot's name."""
    req = BallButlerThrow.Request()
    req.target_name = name
    req.aim_only = aim_only
    req.use_target_point = use_point
    req.target_point_global_mm = Point(x=point[0], y=point[1], z=point[2])
    return n._svc_throw_at_target(req, BallButlerThrow.Response())


def _set_c(n, c, age_s=60.0):
    import time as _t
    from jugglebot.bb_aim_learner import KeyState
    n._aim_learner.states['jugglebot'] = KeyState(c_mm=c, updated_wall_s=_t.time() - age_s)


def _fly(n, landing, k=25, t0=None, tt=None):
    """k converged Fit samples for the pending Feed `tt` (default: the only
    one), received in flight."""
    tt = tt if tt is not None else next(iter(n._aim_pending))
    e = n._aim_pending[tt]
    t = t0 if t0 is not None else e['t_land'] - 0.3
    for i in range(k):
        n._clock.t_s = t + i * 0.01
        n._on_balls(_balls(_ball(tt, landing)))
    return tt, e


def _write_state(runtime_dir, text):
    p = runtime_dir / 'bb_aim' / 'bb_aim_state.json'
    p.parent.mkdir(parents=True)
    p.write_text(text)
    return p


class TestAimLearnerHook:
    def test_command_is_target_plus_c_and_the_announcement_stays_uncorrected(self, lnode):
        from jugglebot.can.throw_ballistics import solve_throw_local
        _set_c(lnode, (12.0, -5.0))
        res = _feed(lnode)
        assert res.success, res.message
        want = solve_throw_local(TARGET[0] + 12.0, TARGET[1] - 5.0, 0.0)
        g = lnode.sent_goals[-1]
        assert (g.yaw_angle_rad, g.pitch_angle_rad, g.throw_speed) == (
            want.yaw_rad, want.pitch_rad, want.speed_mps)
        assert (res.target_position_bb_local_mm.x, res.target_position_bb_local_mm.y) == (
            TARGET[0] + 12.0, TARGET[1] - 5.0)
        ann = lnode.throw_announcement_pub.published[-1]
        assert (ann.landing_position.x, ann.landing_position.y,
                ann.landing_position.z) == TARGET
        assert len(lnode._aim_pending) == 1
        e = next(iter(lnode._aim_pending.values()))
        assert e['c'] == (12.0, -5.0) and e['target'] == TARGET
        assert next(iter(lnode._aim_pending)) == pytest.approx(ann.throw_time * 1e-9)

    def test_aim_only_applies_c_but_registers_no_observation(self, lnode):
        from jugglebot.can.throw_ballistics import solve_throw_local
        _set_c(lnode, (12.0, -5.0))
        res = _feed(lnode, aim_only=True)
        assert res.success
        want = solve_throw_local(TARGET[0] + 12.0, TARGET[1] - 5.0, 0.0)
        assert lnode.sent_goals[-1].yaw_angle_rad == want.yaw_rad
        assert lnode.sent_goals[-1].throw_speed == 0.0
        assert res.target_position_bb_local_mm.x == TARGET[0] + 12.0
        assert lnode._aim_pending == {}
        assert lnode.throw_announcement_pub.published == []

    def test_a_feed_with_a_fit_is_observed_once_with_the_right_residual(
            self, lnode, _runtime_dir):
        calls = []
        orig = lnode._aim_learner.observe

        def _spy(*a, **kw):
            calls.append((a, kw))
            return orig(*a, **kw)
        lnode._aim_learner.observe = _spy
        _feed(lnode)
        tt, e = _fly(lnode, (TARGET[0] + 10.0, TARGET[1] - 4.0, 0.0))
        lnode._clock.t_s = e['t_land'] + 0.4
        lnode._aim_learner_tick()
        assert calls == []                                   # not before t_land + 0.5
        lnode._clock.t_s = e['t_land'] + 0.6
        lnode._aim_learner_tick()
        lnode._aim_learner_tick()
        assert len(calls) == 1
        (key, r), kw = calls[0]
        assert key == 'jugglebot' and r == pytest.approx((10.0, -4.0))
        assert kw['n_fit'] == 25 and kw['spread_mm'] == pytest.approx(0.0)
        assert lnode._aim_learner.correction('jugglebot') == pytest.approx((-3.0, 1.2))
        assert lnode._aim_pending == {}
        # saved under JUGGLEBOT_RUNTIME_DIR (tmp_path), and a restart loads it
        import json
        p = _runtime_dir / 'bb_aim' / 'bb_aim_state.json'
        assert json.loads(p.read_text())['keys']['jugglebot']['c_mm'] == pytest.approx(
            [-3.0, 1.2])
        n2 = _make_bb_node()
        assert n2._aim_learner.correction('jugglebot') == pytest.approx((-3.0, 1.2))
        assert 'jugglebot c=(-3, +1) mm from 0.0 h ago, n=1' in n2._aim_learner_note
        status = lnode.aim_learner_status_pub.published[-1].data
        assert status.startswith('ON ') and 'jugglebot=(-3.0,+1.2)/n1' in status

    def test_late_samples_are_not_latched(self, lnode):
        _feed(lnode)
        tt = next(iter(lnode._aim_pending))
        e = lnode._aim_pending[tt]
        _fly(lnode, (TARGET[0] + 10.0, 400.0, 0.0), k=25, t0=e['t_land'] - 0.015)
        assert e['latch'].n == 0

    @pytest.mark.parametrize('kw', [
        dict(dt=0.005), dict(source='human_throw'), dict(status=2), dict(from_fit=False)])
    def test_a_foreign_or_unconverged_track_is_ignored_and_times_out_no_fit(
            self, lnode, kw):
        _set_c(lnode, (5.0, 5.0))
        _feed(lnode)
        tt = next(iter(lnode._aim_pending))
        e = lnode._aim_pending[tt]
        kw = dict(kw)
        dt = kw.pop('dt', 0.0)
        for i in range(25):
            lnode._clock.t_s = e['t_land'] - 0.5 + i * 0.01
            lnode._on_balls(_balls(_ball(tt + dt, (TARGET[0] + 10.0, 400.0, 0.0), **kw)))
        assert e['latch'].n == 0
        lnode._clock.t_s = e['t_land'] + 4.9
        lnode._aim_learner_tick()
        assert tt in lnode._aim_pending                      # still waiting
        lnode._clock.t_s = e['t_land'] + 5.0
        lnode._aim_learner_tick()
        assert lnode._aim_pending == {}
        st = lnode._aim_learner.states['jugglebot']
        assert st.c_mm == (5.0, 5.0) and st.n_skipped == 1 and st.n_learned == 0
        assert st.last['verdict'] == 'NO_FIT'

    def test_two_feeds_in_flight_each_learn_from_their_own_throw_time(self, lnode):
        seen = []
        orig = lnode._aim_learner.observe

        def _spy(*a, **kw):
            seen.append((kw['last']['throw_time_s'], tuple(a[1])))
            return orig(*a, **kw)
        lnode._aim_learner.observe = _spy
        _feed(lnode)                                         # Ball 1 (reload)
        lnode._clock.t_s = 0.5
        _feed(lnode)                                         # Ball 2, 0.5 s later
        t1, t2 = sorted(lnode._aim_pending)
        assert t2 - t1 == pytest.approx(0.5)
        e1, e2 = lnode._aim_pending[t1], lnode._aim_pending[t2]
        for i in range(25):                                  # interleaved on /balls
            lnode._clock.t_s = e1['t_land'] - 0.3 + i * 0.01
            lnode._on_balls(_balls(
                _ball(t1, (TARGET[0] + 10.0, TARGET[1], 0.0)),
                _ball(t2, (TARGET[0], TARGET[1] - 6.0, 0.0))))
        for i in range(25):
            lnode._clock.t_s = e2['t_land'] - 0.3 + i * 0.01
            lnode._on_balls(_balls(_ball(t2, (TARGET[0], TARGET[1] - 6.0, 0.0))))
        lnode._clock.t_s = e2['t_land'] + 0.6
        lnode._aim_learner_tick()
        assert [t for t, _ in seen] == pytest.approx([t1, t2])
        assert seen[0][1] == pytest.approx((10.0, 0.0))
        assert seen[1][1] == pytest.approx((0.0, -6.0))

    def test_a_throw_refused_for_the_shifted_target_is_clean_and_learns_nothing(
            self, lnode, monkeypatch):
        import jugglebot.ball_butler_node as bbn
        real = bbn.solve_throw_local

        def _solver(x, y, z):
            if x > TARGET[0] + 1.0:
                raise ValueError('out of reach (probe)')
            return real(x, y, z)
        monkeypatch.setattr(bbn, 'solve_throw_local', _solver)
        _set_c(lnode, (30.0, 0.0))
        res = _feed(lnode)
        assert res.success is False
        assert 'aim learner correction (+30, +0) mm applied' in res.message
        assert lnode.sent_goals == []
        assert lnode.throw_announcement_pub.published == []
        assert lnode._aim_pending == {}
        assert lnode._aim_learner.states['jugglebot'].c_mm == (30.0, 0.0)

    def test_a_hand_edited_state_beyond_the_cap_is_commanded_at_the_cap(
            self, _runtime_dir):
        import json
        import time as _t
        _write_state(_runtime_dir, json.dumps({'schema': 1, 'keys': {'jugglebot': {
            'c_mm': [30.0, 40.0], 'updated_wall_s': _t.time()}}}))
        n = _make_bb_node(aim_learner_cap_mm=10.0)
        n._on_bb_calibration(_calibration())
        n._on_rigid_bodies(_rigid_bodies({'jugglebot': TARGET}))
        res = _feed(n)
        assert res.success, res.message
        assert res.target_position_bb_local_mm.x == pytest.approx(TARGET[0] + 6.0)
        assert res.target_position_bb_local_mm.y == pytest.approx(TARGET[1] + 8.0)

    @pytest.mark.parametrize('text', [
        '{"schema": 1, "keys": {"jugglebot": {"c_mm": [NaN, 0]}}}', 'garbage',
        '{"schema": 9}'])
    def test_a_corrupt_state_file_starts_at_zero_without_crashing(self, _runtime_dir, text):
        _write_state(_runtime_dir, text)
        n = _make_bb_node()
        assert n._aim_learner is not None
        assert n._aim_learner.correction('jugglebot') == (0.0, 0.0)
        assert 'state file refused' in n._aim_learner_note

    def test_a_stale_key_starts_at_zero(self, _runtime_dir):
        import json
        import time as _t
        _write_state(_runtime_dir, json.dumps({'schema': 1, 'keys': {'jugglebot': {
            'c_mm': [20.0, 0.0], 'n_learned': 9,
            'updated_wall_s': _t.time() - 19.4 * 3600}}}))
        n = _make_bb_node()
        assert n._aim_learner.correction('jugglebot') == (0.0, 0.0)
        assert 'jugglebot starts at zero (state 19.4 h old)' in n._aim_learner_note

    def test_reset_param_ignores_the_file(self, _runtime_dir):
        import json
        import time as _t
        _write_state(_runtime_dir, json.dumps({'schema': 1, 'keys': {'jugglebot': {
            'c_mm': [20.0, 0.0], 'updated_wall_s': _t.time()}}}))
        n = _make_bb_node(aim_learner_reset=True)
        assert n._aim_learner.correction('jugglebot') == (0.0, 0.0)
        assert 'aim_learner_reset' in n._aim_learner_note

    def test_a_bad_learner_parameter_leaves_it_off(self):
        n = _make_bb_node(aim_learner_gain=float('nan'))
        assert n._aim_learner is None
        assert n.aim_learner_status_pub.published[-1].data == 'OFF'

    def test_table_and_learner_both_on_is_an_error_and_runs_the_learner_only(self):
        from unittest.mock import patch
        from rclpy.node import Node
        mock_logger = type(Node('_probe').get_logger())
        errors = []
        orig = mock_logger.error

        def _err(self, msg, **kw):
            errors.append(msg)
            return orig(self, msg, **kw)
        with patch.object(mock_logger, 'error', _err):
            n = _make_bb_node(apply_aim_correction=True)
        assert n._aim_learner is not None
        assert n._aim_correction_matrix is None
        assert any('both on' in m and 'NOT loaded' in m for m in errors)

    def test_calibration_throws_neither_apply_nor_learn(self, lnode):
        from jugglebot.can.throw_ballistics import solve_throw_local
        _set_c(lnode, (12.0, -5.0))
        lnode._cal_active = True
        lnode._cal_throws = [(0, TARGET)]
        lnode._cal_idx = 0
        lnode._execute_calibration_throw()
        want = solve_throw_local(*TARGET)
        assert lnode.sent_goals[-1].yaw_angle_rad == want.yaw_rad
        assert lnode.sent_goals[-1].throw_speed == want.speed_mps
        assert lnode._aim_pending == {}

    def test_learner_off_has_no_side_effects_and_the_pre_learner_command(
            self, _runtime_dir):
        from jugglebot.can.throw_ballistics import solve_throw_local
        n = _make_bb_node(aim_learner=False)
        assert n._aim_learner is None
        assert 'balls' not in n._subscriptions
        assert n.aim_learner_status_pub.published[-1].data == 'OFF'
        n._on_bb_calibration(_calibration())
        n._on_rigid_bodies(_rigid_bodies({'jugglebot': TARGET}))
        sent = []
        orig = n._throw_action.send_goal_async

        def _spy(goal):
            sent.append(goal)
            return orig(goal)
        n._throw_action.send_goal_async = _spy
        res = _feed(n)
        want = solve_throw_local(*TARGET)
        assert (sent[0].yaw_angle_rad, sent[0].pitch_angle_rad, sent[0].throw_speed) == (
            want.yaw_rad, want.pitch_rad, want.speed_mps)
        assert (res.target_position_bb_local_mm.x, res.target_position_bb_local_mm.y) == (
            TARGET[0], TARGET[1])
        assert n._aim_pending == {}
        assert not (_runtime_dir / 'bb_aim').exists()

    def test_the_learner_hooks_are_wired_and_the_status_is_latched(self, node):
        from rclpy.qos import DurabilityPolicy
        assert 'balls' in node._subscriptions
        pub = node.aim_learner_status_pub
        assert pub.topic_name == 'bb/aim_learner_status'
        assert pub.qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
        assert pub.published[-1].data.startswith('ON g=0.3 cap=40')



class TestAimLearnerAuditFixes:
    """Audit follow-up (2026-12-01)."""

    def test_non_identity_pose_learns_in_bb_local_with_the_yaw_at_the_throw(self, lnode):
        yaw = math.radians(-40.3)
        bb = (150.0, -80.0, 0.0)
        lnode._on_bb_calibration(_calibration(x_mm=bb[0], y_mm=bb[1], z_mm=bb[2],
                                              yaw_offset_rad=yaw))
        co, si = math.cos(yaw), math.sin(yaw)
        world = (bb[0] + 1200.0 * co - 400.0 * si, bb[1] + 1200.0 * si + 400.0 * co, 0.0)
        res = _feed(lnode, point=world)
        assert res.success, res.message
        assert res.target_position_bb_local_mm.x == pytest.approx(1200.0)
        short = (world[0] - 20.0 * co, world[1] - 20.0 * si, 0.0)   # 20 mm short along BB x
        _tt, e = _fly(lnode, short)
        lnode._bb_yaw_offset_rad = yaw + math.radians(25.0)   # re-calibrated mid-flight
        lnode._clock.t_s = e['t_land'] + 0.6
        lnode._aim_learner_tick()
        assert lnode._aim_learner.correction('jugglebot') == pytest.approx((6.0, 0.0), abs=1e-6)

    def test_a_track_that_ends_early_is_fit_poor(self, lnode):
        _feed(lnode)
        tt = next(iter(lnode._aim_pending))
        e = lnode._aim_pending[tt]
        _fly(lnode, (TARGET[0] + 10.0, TARGET[1], 0.0), t0=e['t_land'] - 0.6)  # last at -0.36 s
        lnode._clock.t_s = e['t_land'] + 0.6
        lnode._aim_learner_tick()
        st = lnode._aim_learner.states['jugglebot']
        assert st.last['verdict'] == 'FIT_POOR' and st.c_mm == (0.0, 0.0)
        assert st.n_skipped == 1 and st.n_learned == 0

    @pytest.mark.parametrize('kw', [
        dict(use_point=False),                     # named-body lookup
        dict(name='Coordinates'),                  # the GUI's coordinate throw
        dict(name=''),                             # unnamed point
        dict(name='point')])
    def test_only_a_named_point_feed_is_corrected_or_learned(self, lnode, kw):
        from jugglebot.can.throw_ballistics import solve_throw_local
        _set_c(lnode, (12.0, -5.0))
        res = _feed(lnode, **kw)
        assert res.success, res.message
        assert lnode.sent_goals[-1].yaw_angle_rad == solve_throw_local(*TARGET).yaw_rad
        assert res.target_position_bb_local_mm.x == TARGET[0]
        assert lnode._aim_pending == {}

    def test_three_outlier_feeds_reset_c_save_and_warn_once(self, lnode, _runtime_dir):
        import json
        warns = []
        lnode._logger.warning = lambda msg, **kw: warns.append(msg)
        _set_c(lnode, (20.0, 0.0))
        for _ in range(3):
            _feed(lnode)
            _tt, e = _fly(lnode, (TARGET[0] + 70.0, TARGET[1], 0.0))
            lnode._clock.t_s = e['t_land'] + 0.6
            lnode._aim_learner_tick()
            lnode._clock.t_s = e['t_land'] + 1.0
        assert lnode._aim_learner.correction('jugglebot') == (0.0, 0.0)
        assert warns == ['BB aim learner jugglebot: 3 consecutive OUTLIERs (|r| ~70 mm) -- '
                         'correction reset to zero']
        p = _runtime_dir / 'bb_aim' / 'bb_aim_state.json'
        assert json.loads(p.read_text())['keys']['jugglebot']['c_mm'] == [0.0, 0.0]

    def test_a_key_gone_stale_since_startup_is_reset_at_use(self, lnode):
        infos = []
        lnode._logger.info = lambda msg, **kw: infos.append(msg)
        _set_c(lnode, (20.0, 0.0), age_s=13 * 3600.0)
        res = _feed(lnode)
        assert res.target_position_bb_local_mm.x == TARGET[0]
        assert any(m.startswith('BB aim learner jugglebot: state 13.0 h old -- correction '
                                'reset to zero') for m in infos)

    def test_a_never_learned_key_says_so_at_startup(self, _runtime_dir):
        import json
        _write_state(_runtime_dir, json.dumps({'schema': 1, 'keys': {'jugglebot': {
            'c_mm': [0.0, 0.0], 'n_skipped': 3, 'updated_wall_s': 0.0}}}))
        n = _make_bb_node()
        assert 'jugglebot never learned' in n._aim_learner_note

    def test_runtime_set_of_a_learner_param_is_refused_and_others_are_not(self, node):
        from tests.ros.conftest import _MockParameter
        r = node.set_parameters([_MockParameter(0.5, name='aim_learner_gain')])
        assert r[0].successful is False and 'read at startup' in r[0].reason
        assert node.get_parameter('aim_learner_gain').value == 0.3
        r = node.set_parameters([_MockParameter(False, name='aim_learner')])
        assert r[0].successful is False
        r = node.set_parameters([_MockParameter(3.0, name='throw_delay_s'),
                                 _MockParameter(0.7, name='calib_settle_time_s')])
        assert all(x.successful for x in r)
        assert node.get_parameter('calib_settle_time_s').value == 0.7


def test_accuracy_calibration_active_is_latched_false_at_start_and_on_stop(node):
    """bb/accuracy_calibration_active: the orchestrator's Ball Butler
    auto-calibration waits on it (owner, 2026-12-14)."""
    pub = node.accuracy_calibration_active_pub
    assert [msg.data for msg in pub.published] == [False]
    node._cal_active = True
    node._publish_accuracy_calibration_active()
    node._stop_calibration()
    assert [msg.data for msg in pub.published] == [False, True, False]
