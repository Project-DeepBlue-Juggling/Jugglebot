"""BUG-198: skill_node's ``hop_outward_bias_mm`` (launch default 15 mm) reaches
the Pattern through the one builder the node and a nomination share."""
from __future__ import annotations

import numpy as np

from jugglebot.motion.skills import nominate as nom
from tests.ros.test_skill_node import _node_with_client


def test_the_node_default_is_15_mm_and_reaches_the_fed_pattern():
    node, _client = _node_with_client()
    assert float(node.get_parameter('hop_outward_bias_mm').value) == 15.0
    cfg = node._nomination_config('columns', 0.95, 125.0, 0.27)
    assert cfg.hop_outward_bias_mm == 15.0
    pat = nom.build_pattern(cfg)
    assert pat.hop_outward_bias_m == 0.015 or cfg.entry != 'hop'
    if cfg.entry == 'hop':
        hop = nom.compile_schedule(cfg).skills[0]
        assert np.linalg.norm(hop.y_d[0]) == 0.015


def test_zero_disables():
    node, _client = _node_with_client()
    node._params['hop_outward_bias_mm'] = 0.0
    cfg = node._nomination_config('columns', 0.95, 125.0, 0.27)
    assert nom.build_pattern(cfg).hop_outward_bias_m == 0.0
