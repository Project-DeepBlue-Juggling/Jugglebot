"""The firmware lane covers, as the emitter wake-gap WARN quotes them.

Pure Python, no ROS and no ``teensy_link`` import (``trajectory_node`` runs
without the repo root on its PYTHONPATH). The arithmetic is the one
``teensy_link.gap_monitor.covers_ms`` uses and the bridge's STOP WARN prints:
``(frame_knots - 1)`` Knot periods of 25 ms plus the group's grace (Hand 20 ms,
Legs 30 ms since FW 44). 70 / 80 ms at the default depth 3, 170 / 180 ms at 7.
The two grace values are copies, pinned equal to ``gap_monitor`` by
``tests/ros/test_cover_text.py``. Advisory text only: no threshold reads this.
"""

from __future__ import annotations

KNOT_DT_MS = 25.0
GRACE_HAND_MS = 20.0
GRACE_LEG_MS = 30.0


def lane_covers_ms(frame_knots: int) -> tuple:
    """``(hand_cover_ms, leg_cover_ms)`` for a frame of ``frame_knots`` Knots."""
    span = (int(frame_knots) - 1) * KNOT_DT_MS
    return span + GRACE_HAND_MS, span + GRACE_LEG_MS
