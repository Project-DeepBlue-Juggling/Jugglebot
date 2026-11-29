"""BENCH-ONLY forwarder fault hook of teensy_bridge_node (FW 54 stall validation).

``stream_forwarder_fault_injection`` is '' by default: the forwarder child is spawned WITHOUT
``--allow-fault-injection`` and the ``/fwd_fault_delay`` service does not exist. The one accepted
non-empty value is the explicit marker; anything else (or the marker without ``stream_forwarder``
armed) stops the node. With the marker the child gets the flag, the service exists, and it forwards
``fault_delay`` only when the firmware reports RIG_BENCH. No wall-clock assertion.
"""

from __future__ import annotations

import types

import pytest
import zmq

from teensy_link.activate import DIAG_FLAG_RIG_BENCH

from tests.ros._bridge_harness import _build_paired_node, _link_kv, _teardown
from tests.ros.test_teensy_bridge_node_stream_forwarder import _Pub, _params, _record_sends


@pytest.fixture
def pub():
    p_ = _Pub()
    yield p_
    p_.close()


def _svc(node, ms):
    res = types.SimpleNamespace(success=None, message='')
    return node._svc_fwd_fault_delay(types.SimpleNamespace(data=float(ms)), res)


def test_default_off_no_flag_no_service(monkeypatch, pub):
    _params(monkeypatch, {'stream_forwarder': True, 'stream_forwarder_sub_addr': pub.addr})
    teensy, client, node = _build_paired_node()
    try:
        assert '--allow-fault-injection' not in node._fwd.argv
        assert 'fwd_fault_delay' not in node._services
        assert _link_kv(node)['fwd_fault_injection'] == '0'
    finally:
        _teardown(teensy, client, node)


@pytest.mark.parametrize('value', ['true', '1', 'bench', 'BENCH-ONLY-I-UNDERSTAND'])
def test_wrong_marker_refuses_to_start(monkeypatch, pub, value):
    _params(monkeypatch, {'stream_forwarder': True, 'stream_forwarder_sub_addr': pub.addr,
                          'stream_forwarder_fault_injection': value})
    with pytest.raises(RuntimeError, match='REFUSED'):
        _build_paired_node()


def test_marker_without_forwarder_creates_nothing(monkeypatch):
    """Forwarder off: the parameter is never declared, so it cannot arm anything."""
    _params(monkeypatch, {'stream_forwarder': False,
                          'stream_forwarder_fault_injection': 'bench-only-i-understand'})
    teensy, client, node = _build_paired_node()
    try:
        assert node._fwd is None and node._fwd_fault_inj is False
        assert 'fwd_fault_delay' not in node._services
    finally:
        _teardown(teensy, client, node)


def test_marker_passes_flag_creates_service_and_forwards(monkeypatch, pub):
    _params(monkeypatch, {'stream_forwarder': True, 'stream_forwarder_sub_addr': pub.addr,
                          'stream_forwarder_fault_injection': 'bench-only-i-understand'})
    teensy, client, node = _build_paired_node()
    try:
        assert '--allow-fault-injection' in node._fwd.argv
        assert 'fwd_fault_delay' in node._services
        assert _link_kv(node)['fwd_fault_injection'] == '1'
        sent = _record_sends(node)
        # not the bench rig as far as the firmware says: refused, nothing sent
        r = _svc(node, 50.0)
        assert r.success is False and 'RIG_BENCH' in r.message and not sent
        node._latest_diag[6] = types.SimpleNamespace(flags=DIAG_FLAG_RIG_BENCH)
        for bad in (0.0, -5.0, 301.0, float('nan')):
            assert _svc(node, bad).success is False
        assert not sent
        r = _svc(node, 50.0)
        assert r.success is True
        assert sent == [('fault_delay', {'ms': 50.0})]
    finally:
        _teardown(teensy, client, node)
