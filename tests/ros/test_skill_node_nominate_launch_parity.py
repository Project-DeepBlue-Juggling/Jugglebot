"""BUG-224: a nomination judges the release shape the robot flies.

The launch file's ``release_acc_step`` default (continuous, ``false``, since
2026-12-05) is not the module default (``unified_cycle.RELEASE_ACC_STEP``,
the step). Every offline check that ran at the module default passed what the
robot then refused. These tests feed the node the ``trajectory/status`` a
launch-default ``trajectory_node`` publishes, with the shape READ from
``jugglebot_launch.py`` (never restated), and nominate each string the
Sitting sheets use.
"""
from __future__ import annotations

import os
import re
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from jugglebot import skill_node as sn
from jugglebot.motion.skills import nominate as nom
from tests.ros.test_skill_node import _status
from tests.ros.test_skill_node_nominate import _nominate_req, _ready_node

_LAUNCH = os.path.join(os.path.dirname(sn.__file__), '..', 'launch',
                       'jugglebot_launch.py')
#: the nominate strings the Sitting sheets on main run
_STRINGS = (
    'human_exchange',
    'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27',
    'human_catch',
    # I-EXCH-2 / I-EXCH-3 (2026-12-13): the joined exchange Throw at the
    # three Dwells of the Sitting sheet's ladder
    'human_exchange,joined=1,dwell_s=0.70',
    'human_exchange,joined=1,dwell_s=0.55',
    'human_exchange,joined=1,dwell_s=0.45',
)


def _launch_default(name):
    """The default of ``DeclareLaunchArgument(name, default_value=...)``."""
    with open(_LAUNCH) as fh:
        text = fh.read()
    m = re.search(r"DeclareLaunchArgument\(\s*'%s',\s*default_value='([^']*)'"
                  % re.escape(name), text)
    assert m, 'launch argument %r not found' % name
    return m.group(1)


def _launch_node(tag):
    nom.clear_cache()      # a cached report would skip the walk under test
    node, _ = _ready_node(tag)
    node._on_traj_status(_status(
        release_acc_step=_launch_default('release_acc_step').lower()))
    return node


def test_the_launch_default_is_read_not_assumed():
    assert _launch_default('release_acc_step').lower() in ('true', 'false')


@pytest.mark.parametrize('data', _STRINGS)
def test_each_sitting_sheet_nomination_is_viable_at_the_launch_shape(data):
    node = _launch_node('parity')
    resp = _nominate_req(node, data)
    assert resp.success is True, resp.message


@pytest.mark.parametrize('data', _STRINGS)
def test_the_nomination_plans_with_the_launch_release_shape(data):
    want = _launch_default('release_acc_step').lower() == 'true'
    node = _launch_node('shape')
    seen = []
    real = nom.segment_config

    def spy(config):
        seen.append(config.release_acc_step)
        return real(config)

    with patch.object(nom, 'segment_config', spy):
        _nominate_req(node, data)
    assert seen and all(s is want for s in seen), seen


def test_walk_exchange_hands_the_nomination_config_to_plan_magazine():
    """The Throw back's walk passes the Segment config (not ``None``)."""
    node = _launch_node('mag')
    got = []
    from jugglebot.motion.skills import magazine_throw as mt
    real = mt.plan_magazine

    def spy(seed, term, cfg, *a, **k):
        got.append(cfg)
        return real(seed, term, cfg, *a, **k)

    with patch.object(mt, 'plan_magazine', spy):
        resp = _nominate_req(node, 'human_exchange')
    assert resp.success is True, resp.message
    want = _launch_default('release_acc_step').lower() == 'true'
    assert got and all(c is not None and c.release_acc_step is want
                       for c in got), got
