"""The emitter wake-gap WARN quotes the firmware cover for the configured frame depth."""
from __future__ import annotations

import pytest

from jugglebot import cover_text
from teensy_link import gap_monitor as gm


@pytest.mark.parametrize('n,hand,leg', [(3, 70.0, 80.0), (4, 95.0, 105.0), (7, 170.0, 180.0)])
def test_lane_covers_follow_the_depth_and_match_the_gap_monitor(n, hand, leg):
    assert cover_text.lane_covers_ms(n) == (hand, leg)
    c = gm.covers_ms(n)
    assert (c.hand, c.leg) == (hand, leg)


def test_the_warn_text_quotes_the_configured_depth(monkeypatch):
    from tests.ros.test_trajectory_node_rt_param import _capture_factory
    import jugglebot.trajectory_node as tn
    for n, want in ((3, '~70 ms, the legs past ~80 ms'), (7, '~170 ms, the legs past ~180 ms')):
        _capture_factory(monkeypatch)
        monkeypatch.setattr(tn.hw, 'JB_TRAJ_FRAME_KNOTS', n)
        node = tn.TrajectoryNode(start_emitter=False)
        lines = []
        node.get_logger().warning = lambda m, *a, **k: lines.append(str(m))
        node._max_emit_gap_s = 0.090
        node._publish_status()
        assert len(lines) == 1 and want in lines[0]
