"""FEAT-50: the Tracker node logs (log-only) a throttled WARN for a marker dwelling under the Hand."""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from jugglebot import ball_tracker_node
from jugglebot.ball_tracker_node import BallTrackerNode
from jugglebot.tracking import trapped_ball


class _Clock:
    """The monotonic clock the node reads for pose / Hand staleness: it moves only when a test says so."""

    def __init__(self):
        self.now = 1.0e6

    def monotonic(self):
        return self.now


@pytest.fixture(autouse=True)
def clock(monkeypatch):
    # BUG-192: the staleness checks read the wall clock, so a loaded box that took longer than
    # HAND_STALE_S to feed the Mocap frames made the detector idle after its first WARN.
    c = _Clock()
    monkeypatch.setattr(ball_tracker_node, 'time', c)
    return c


def _node():
    node = BallTrackerNode()
    node._logger = MagicMock()
    node.get_logger = lambda: node._logger
    return node


def _poses():
    pose = SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
    return SimpleNamespace(bodies=[SimpleNamespace(name='Platform', pose=pose)])


def _frame(t, label=''):
    # world z = initial height + local z -> Platform-frame (16, 22, -26)
    m = SimpleNamespace(position=SimpleNamespace(
        x=16.0, y=22.0, z=trapped_ball.INITIAL_HEIGHT_MM - 26.0), label=label)
    sec = int(t)
    return SimpleNamespace(markers=[m], stamp=SimpleNamespace(
        sec=sec, nanosec=int((t - sec) * 1e9)))


def _drive(node, seconds, t0=1000.0):
    for i in range(int(seconds * 300)):
        node._on_mocap(_frame(t0 + i / 300.0))


def _under_warnings(node):
    return [c for c in node._logger.warning.call_args_list if 'under the Hand' in c[0][0]]


def test_warns_and_throttles_to_one_hertz(clock):
    node = _node()
    node._on_rigid_body_poses(_poses())
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    _drive(node, 2.5)
    w = _under_warnings(node)
    assert len(w) == 3, w        # ~0.3 s, ~1.3 s, ~2.3 s
    assert 'Hand at 2.60 rev' in w[0][0][0] and '(16, 22, -26) mm' in w[0][0][0]


def test_stale_inputs_silence_then_refreshed_inputs_warn_again(clock):
    # The clock the node reads is the test's: inputs go stale only when the test moves it past the limit.
    node = _node()
    node._on_rigid_body_poses(_poses())
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    clock.now += 100 * trapped_ball.HAND_STALE_S      # pose and Hand now stale: silence
    _drive(node, 1.5)
    assert _under_warnings(node) == []
    node._on_rigid_body_poses(_poses())                # refreshed inputs: warns again
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    _drive(node, 2.5, t0=2000.0)
    assert len(_under_warnings(node)) == 3


def test_labelled_marker_is_ignored():
    node = _node()
    node._on_rigid_body_poses(_poses())
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    for i in range(600):
        node._on_mocap(_frame(1000.0 + i / 300.0, label='Ball Butler - 1'))
    assert _under_warnings(node) == []


def test_no_hand_telemetry_or_pose_or_stale_means_silence(clock):
    node = _node()
    node._on_rigid_body_poses(_poses())
    _drive(node, 1.5)                       # no telemetry yet
    assert _under_warnings(node) == []
    node = _node()
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    _drive(node, 1.5)                       # no Platform pose yet
    assert _under_warnings(node) == []
    node = _node()
    node._on_rigid_body_poses(_poses())
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    node._trapped_hand_mono = clock.monotonic() - 5.0   # stale
    _drive(node, 1.5)
    assert _under_warnings(node) == []
    node._logger.warning.assert_not_called()


# ---------------------------------------------------------------------------
# 2026-11-25 audit findings (FEAT-50 held branch)
# ---------------------------------------------------------------------------
def test_stale_platform_pose_suppresses_the_warning(clock):
    node = _node()
    node._on_rigid_body_poses(_poses())
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    node._trapped_pose_mono = clock.monotonic() - 5.0   # pose from before a Mocap dropout
    _drive(node, 1.5)
    assert _under_warnings(node) == []
    node._on_rigid_body_poses(_poses())                 # a fresh pose re-enables it
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    _drive(node, 1.5, t0=2000.0)
    assert _under_warnings(node)


def test_decimation_feeds_every_stride_th_frame_only():
    node = _node()
    node._on_rigid_body_poses(_poses())
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    node._trapped = MagicMock()
    node._trapped.update.return_value = []
    for i in range(600):
        node._on_mocap(_frame(1000.0 + i / 300.0))
    assert node._trapped.update.call_count == 600 // trapped_ball.STRIDE


def test_detector_exception_is_swallowed_and_logged_once():
    node = _node()
    node._on_rigid_body_poses(_poses())
    node._on_hand_telemetry(SimpleNamespace(pos_meas=2.6))
    node._trapped = MagicMock()
    node._trapped.update.side_effect = RuntimeError('boom')
    _drive(node, 2.0)                                   # 600 frames: must not raise
    assert node._trapped.update.call_count > 1          # still called each stride, never fatal
    failed = [c for c in node._logger.warning.call_args_list if 'check failed' in c[0][0]]
    assert len(failed) == 1, failed
