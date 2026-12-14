"""BUG-224: the skill-stack sim gate plans the release shape the robot flies.

Until 2026-12-15 ``SkillsGate`` built ``SegmentConfig`` with no
``release_acc_step`` (the module default, the step) while the launch default
is the continuous release.  One parser (``sim/launch_shape.py``) now feeds
every offline check; ``--release-acc-step`` overrides.
"""
from __future__ import annotations

import pytest

import sim.human_exchange_gate as hxg
import sim.launch_shape as ls
import sim.skills_gate as sg
from tests import launch_shape as tls


def test_gate_plans_the_launch_shape_by_default():
    want = ls.launch_release_acc_step()
    gate = sg.SkillsGate(sg.SkillsGateConfig())
    assert gate.seg_cfg.release_acc_step is want
    assert sg.SkillsGate(sg.SelfTossGateConfig()).seg_cfg.release_acc_step \
        is want


@pytest.mark.parametrize('flag', [True, False])
def test_gate_override_wins(flag):
    gate = sg.SkillsGate(sg.SkillsGateConfig(release_acc_step=flag))
    assert gate.seg_cfg.release_acc_step is flag
    gate = sg.SkillsGate(sg.SelfTossGateConfig(release_acc_step=flag))
    assert gate.seg_cfg.release_acc_step is flag


def test_cli_flag_maps_to_override():
    class A:
        release_acc_step = None
    assert sg._rel_step(A) is None
    A.release_acc_step = 'true'
    assert sg._rel_step(A) is True
    A.release_acc_step = 'false'
    assert sg._rel_step(A) is False


def test_one_parser_everywhere():
    # identity, not just equal values: both names ARE sim.launch_shape's parser
    assert tls.launch_release_acc_step is ls.launch_release_acc_step
    assert hxg.launch_release_acc_step is ls.launch_release_acc_step
    want = ls.launch_release_acc_step()
    assert tls.launch_release_acc_step() is want
    assert hxg.launch_release_acc_step() is want
    assert tls.LAUNCH_FILE == ls.LAUNCH_FILE
