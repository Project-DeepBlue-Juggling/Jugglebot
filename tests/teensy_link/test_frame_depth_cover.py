"""U4: the host's cover numbers derive from the frame depth, unchanged at 3.

PROTOCOL 15 / FW 54: the firmware's cover is (frame_knots - 1) knot periods plus
the group's grace. ``gap_monitor`` / ``stop_record`` / the bridge's STOP text read
the depth from ``teensy_link.frame_depth`` (``trajectory_op.frame_knots``).
At the default 3 every threshold and word is the one the 2-knot host used.
"""
from __future__ import annotations

import re
from pathlib import Path

import pytest

from teensy_link import frame_depth, gap_monitor as gm, stop_record as sr

_REPO = Path(__file__).resolve().parents[2]


def test_the_configured_depth_is_read_from_the_generated_config():
    import jugglebot.hardware_config as hw
    assert (frame_depth.FRAME_KNOTS, frame_depth.COMMITTED_KNOTS) == (
        hw.JB_TRAJ_FRAME_KNOTS, hw.JB_TRAJ_COMMITTED_KNOTS) == (3, 3)


def test_default_depth_thresholds_are_the_historical_literals():
    assert gm.SCHED_COVER_SPAN_MS == 50.0
    assert gm.SCHED_COVER_LEG_MS == 80.0
    assert gm.SCHED_COVER_HAND_MS == 70.0
    assert gm.SCHED_COVER_MS == 70.0
    assert gm.HAND_C1_COVER_MS == 64.0
    assert gm.RX_AGE_EDGES_MS == (25, 50, 70)
    assert sr.KNOT_US == 25_000 and sr.STAMP_GAP_US == 26_000
    assert sr.COVER_US == 50_000


@pytest.mark.parametrize('n,span,leg,hand,c1', [
    (3, 50.0, 80.0, 70.0, 64.0),
    (4, 75.0, 105.0, 95.0, 89.0),
    (7, 150.0, 180.0, 170.0, 164.0),     # the design's N = 7: C1 164, C2 170 / 180
])
def test_covers_follow_the_depth(n, span, leg, hand, c1):
    c = gm.covers_ms(n)
    assert (c.span, c.leg, c.hand, c.hand_c1, c.judged) == (span, leg, hand, c1, hand)
    assert sr.cover_us(n) == int(span * 1000)


def test_the_stamp_gap_threshold_is_the_frame_cadence_not_the_depth():
    """A deep frame rides through a late successor, but a stamp hole is still a
    hole: the threshold stays one knot at every depth."""
    src = (_REPO / 'teensy_link' / 'stop_record.py').read_text()
    assert re.search(r'^STAMP_GAP_US = KNOT_US \+ 1_000$', src, re.M)


def test_no_depth_dependent_literal_is_left_in_the_derived_modules():
    """The cover is (N-1) knots: no '2 * knot' / '2.0 * ' spelling in code."""
    for f in ('gap_monitor.py', 'stop_record.py'):
        code = '\n'.join(l.split('#')[0] for l in
                         (_REPO / 'teensy_link' / f).read_text().splitlines())
        assert not re.search(r'\b2(\.0)? \* (SCHED_KNOT_DT_MS|KNOT_US)', code), f
