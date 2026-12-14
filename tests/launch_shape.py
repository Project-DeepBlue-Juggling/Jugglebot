"""The release shape the robot flies, READ from ``jugglebot_launch.py``.

BUG-224 / the 2026-12-13 joined exchange refusals: every offline check of the
joined Segment planned the module default (``unified_cycle.RELEASE_ACC_STEP``,
the step) while the launch default is the continuous release. Tests of a
Segment that will fly build their ``SegmentConfig`` from this, never from a
literal, so the next change to the launch default re-runs them in the new
shape.
"""
from __future__ import annotations

from sim.launch_shape import LAUNCH_FILE  # noqa: F401
from sim.launch_shape import launch_default  # noqa: F401
from sim.launch_shape import launch_release_acc_step  # noqa: F401
