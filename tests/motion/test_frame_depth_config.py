"""trajectory_op.frame_knots / committed_knots: the host's PROTOCOL 15 frame depth.

Two values in ``hardware_config.yaml`` (default 3 and 3, the FW 53 frame) feed
the emitter and the pump. The generator refuses a depth the wire cannot carry,
because the firmware would drop every such frame and the link would go dark.
"""
from __future__ import annotations

import importlib.util
import os

import pytest

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))


def _gen():
    spec = importlib.util.spec_from_file_location(
        'generate_config_under_test',
        os.path.join(_REPO, 'config', 'generate_config.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_shipped_depth_is_the_fw53_frame():
    import jugglebot.hardware_config as hw
    assert (hw.JB_TRAJ_FRAME_KNOTS, hw.JB_TRAJ_COMMITTED_KNOTS) == (3, 3)


@pytest.mark.parametrize('n,c', [(3, 3), (4, 3), (4, 4), (7, 3), (7, 4)])
def test_valid_depths_pass(n, c):
    _gen()._check_trajectory_op_frame_depth(
        {'trajectory_op': {'frame_knots': n, 'committed_knots': c}})


@pytest.mark.parametrize('n,c', [
    (2, 2), (8, 4), (7, 8), (3, 4), (5, 1), (0, 0), (3.0, 3), (3, '3'), (True, 3),
    (3, 2), (4, 2), (7, 5), (7, 7), (7, 2)])  # committed depth: 3 or 4 only (fresh-REST rewrite bound)
def test_invalid_depths_are_refused(n, c):
    with pytest.raises(RuntimeError):
        _gen()._check_trajectory_op_frame_depth(
            {'trajectory_op': {'frame_knots': n, 'committed_knots': c}})
