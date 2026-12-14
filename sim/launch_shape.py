"""The release shape the robot flies, READ from ``jugglebot_launch.py``.

BUG-224: one parser for every offline check (the skill-stack sim gate, the
human-exchange gate, the tests).  The module default
``unified_cycle.RELEASE_ACC_STEP`` is the step; the launch default is the
continuous release (2026-12-05).  Pure Python, no ROS imports.
"""
from __future__ import annotations

import os
import re

LAUNCH_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                           'ros_ws', 'src', 'jugglebot', 'launch',
                           'jugglebot_launch.py')


def launch_default(name: str) -> str:
    """The default of ``DeclareLaunchArgument(name, default_value=...)``.
    Raises ``RuntimeError`` when the argument is not found."""
    with open(LAUNCH_FILE) as fh:
        text = fh.read()
    m = re.search(r"DeclareLaunchArgument\(\s*'%s',\s*default_value='([^']*)'"
                  % re.escape(name), text)
    if not m:
        raise RuntimeError('launch argument %r not found in %s'
                           % (name, LAUNCH_FILE))
    return m.group(1)


def launch_release_acc_step() -> bool:
    """``True`` = the step, ``False`` = the continuous release."""
    v = launch_default('release_acc_step').lower()
    if v not in ('true', 'false'):
        raise RuntimeError('release_acc_step default %r is not true/false'
                           % v)
    return v == 'true'


def resolve_release_acc_step(override) -> bool:
    """An explicit ``override`` (bool) wins; ``None`` = the launch default."""
    return launch_release_acc_step() if override is None else bool(override)
