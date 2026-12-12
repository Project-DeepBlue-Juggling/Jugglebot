"""The release shape the robot flies, READ from ``jugglebot_launch.py``.

BUG-224 / the 2026-12-13 joined exchange refusals: every offline check of the
joined Segment planned the module default (``unified_cycle.RELEASE_ACC_STEP``,
the step) while the launch default is the continuous release. Tests of a
Segment that will fly build their ``SegmentConfig`` from this, never from a
literal, so the next change to the launch default re-runs them in the new
shape.
"""
from __future__ import annotations

import os
import re

LAUNCH_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                           'ros_ws', 'src', 'jugglebot', 'launch',
                           'jugglebot_launch.py')


def launch_default(name: str) -> str:
    """The default of ``DeclareLaunchArgument(name, default_value=...)``."""
    with open(LAUNCH_FILE) as fh:
        text = fh.read()
    m = re.search(r"DeclareLaunchArgument\(\s*'%s',\s*default_value='([^']*)'"
                  % re.escape(name), text)
    assert m, 'launch argument %r not found' % name
    return m.group(1)


def launch_release_acc_step() -> bool:
    """``True`` = the step, ``False`` = the continuous release."""
    v = launch_default('release_acc_step').lower()
    assert v in ('true', 'false'), v
    return v == 'true'
