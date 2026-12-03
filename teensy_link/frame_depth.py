"""The configured Setpoint frame depth, for the host's derived cover numbers.

PROTOCOL 15 / FW 56 (the stall work, formerly called FW 54): a frame carries ``frame_knots`` Knots (3..7) and the
firmware's cover is ``(frame_knots - 1)`` knot periods plus the group's grace.
Everything on the host that used to say "2 knots x 25 ms" (the gap monitor's
STOP cover, the STOP record's expiry, the bridge's verdict text) reads the depth
from here, so one config value (``trajectory_op.frame_knots``, default 3) moves
all of them together and, at the default, none of them moves.

Reads ``config/generated/hardware_config.py`` by path (no ``sys.path`` edit, no
module-name collision with ``jugglebot.hardware_config``). A missing generated
file falls back to the FW 53 depth 3/3: these numbers only judge advisory text
and WARN thresholds, never the wire (the pump takes its depth from the frame).
Pure Python, no ROS imports.
"""

from __future__ import annotations

import importlib.util as _ilu
import os as _os

#: The firmware's knot period (``SEGMENT_T_S``) in ms, fixed 40 Hz.
KNOT_DT_MS = 25.0
#: The FW 53 frame: u0, u1, u2 (and the lower bound of the wire's depth).
MIN_FRAME_KNOTS = 3


def _load():
    path = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..',
                         'config', 'generated', 'hardware_config.py')
    try:
        spec = _ilu.spec_from_file_location('_teensy_link_hw_depth', path)
        mod = _ilu.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return int(mod.JB_TRAJ_FRAME_KNOTS), int(mod.JB_TRAJ_COMMITTED_KNOTS)
    except (OSError, AttributeError, ImportError, ValueError, TypeError):
        return MIN_FRAME_KNOTS, MIN_FRAME_KNOTS


FRAME_KNOTS, COMMITTED_KNOTS = _load()


def cover_span_ms(frame_knots: int = FRAME_KNOTS) -> float:
    """The playing frame's cover before any grace: ``(N - 1)`` knot periods."""
    return (int(frame_knots) - 1) * KNOT_DT_MS
