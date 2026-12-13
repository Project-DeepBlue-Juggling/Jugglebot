"""BUG-221: a service reply faster than Foxy `Client.call_async`'s
send-then-register gap was silently dropped, and the tick thread then waited
the full `_SERVICE_WAIT_S` under `_tick_lock`.

`tests/ros/conftest.py` mocks rclpy on every box, so these tests stand in a
Foxy-shaped fake `Client` (same attribute names and the same
`_execute_client` lookup-or-drop as /opt/ros/foxy .../rclpy/executors.py:362)
through `sys.modules`.  Parallel-safe: no ports, no files.
"""

from __future__ import annotations

import sys
import types

import pytest

import jugglebot.skill_node as sn
from jugglebot.motion.skills import bump as sk_bump
from tests.ros.test_skill_node import _node_with_client, _response


class _Future:
    def __init__(self):
        self._done, self._res, self._cbs = False, None, []

    def done(self):
        return self._done

    def result(self):
        return self._res

    def add_done_callback(self, cb):
        if self._done:
            cb(self)
        else:
            self._cbs.append(cb)

    def set_result(self, r):
        self._done, self._res = True, r
        for cb in self._cbs:
            cb(self)


class _Handle:
    def __enter__(self):
        return object()

    def __exit__(self, *a):
        return False


class _FoxyClient:
    """The attributes `_service_call_supported` feature-detects."""

    class srv_type:                                           # noqa: N801
        class Request:
            pass

    def __init__(self, reply_during_send):
        self.handle = _Handle()
        self._pending_requests = {}
        self.reply_during_send = reply_during_send
        self.seq = 0
        self.dropped = []

    def remove_pending_request(self, future):
        for k, v in list(self._pending_requests.items()):
            if v is future:
                del self._pending_requests[k]

    def executor_takes(self, seq, response):
        """executors.py `_execute_client`: look up by sequence, drop on miss."""
        try:
            fut = self._pending_requests[seq]
        except KeyError:
            self.dropped.append(seq)
            return
        fut.set_result(response)

    def call_async(self, request):          # the plain Foxy order, for control
        seq = self._send(request)
        fut = _Future()
        self._pending_requests[seq] = fut
        return fut

    def _send(self, request):
        self.seq += 1
        if self.reply_during_send:           # reply beats the registration
            self.executor_takes(self.seq, 'REPLY')
        return self.seq


class _Logger:
    def __init__(self):
        self.lines = []

    def warning(self, msg):
        self.lines.append(msg)


@pytest.fixture
def foxy(monkeypatch):
    log = _Logger()
    holder = {}

    def send(capsule, req):
        return holder['cli']._send(req)
    impl = types.SimpleNamespace(rclpy_send_request=send)
    mods = {
        'rclpy.client': types.SimpleNamespace(Client=_FoxyClient),
        'rclpy.impl': types.ModuleType('rclpy.impl'),
        'rclpy.impl.implementation_singleton':
            types.SimpleNamespace(rclpy_implementation=impl),
        'rclpy.task': types.SimpleNamespace(Future=_Future),
        'rclpy.logging': types.SimpleNamespace(get_logger=lambda name: log),
    }
    for k, v in mods.items():
        monkeypatch.setitem(sys.modules, k, v)

    def make(reply_during_send):
        cli = _FoxyClient(reply_during_send)
        holder['cli'] = cli
        return cli
    return make, log


def test_control_plain_call_async_loses_an_early_reply(foxy):
    make, _ = foxy
    cli = make(True)
    fut = cli.call_async(cli.srv_type.Request())
    assert not fut.done() and cli.dropped == [1]      # the bug, modelled


def test_call_service_keeps_a_reply_that_beats_registration(foxy):
    make, log = foxy
    cli = make(True)
    fut = sn._call_service(cli, cli.srv_type.Request())
    assert fut.done() and fut.result() == 'REPLY'
    assert cli.dropped == []
    tr = fut._jb_trace
    assert tr['early'] and tr['id'] == 1
    assert tr['t_send'] <= tr['t_reg'] and tr['t_recv'] is not None
    assert cli._pending_requests == {}                # removed on completion
    assert len(log.lines) == 1 and 'request id 1' in log.lines[0]


def test_call_service_normal_order_and_stamps(foxy):
    make, log = foxy
    cli = make(False)
    fut = sn._call_service(cli, cli.srv_type.Request())
    assert not fut.done() and not fut._jb_trace['early']
    cli.executor_takes(1, 'LATE')
    assert fut.result() == 'LATE' and fut._jb_trace['t_recv'] is not None
    assert log.lines == [] and cli._pending_requests == {}


def test_call_service_falls_back_when_not_foxy_shaped(foxy):
    make, _ = foxy
    cli = make(False)
    cli._pending_requests = None                      # a newer-rclpy shape
    cli.call_async = lambda r: 'PLAIN'
    assert sn._call_service(cli, cli.srv_type.Request()) == 'PLAIN'
    assert cli.seq == 0                               # nothing sent twice

    class Fake:                                       # a test double
        def call_async(self, r):
            return 'FAKE'
    assert sn._call_service(Fake(), object()) == 'FAKE'


def test_wait_timeout_logs_one_line_with_the_request_trace():
    node, _ = _node_with_client(response=_response())
    log = _Logger()
    node.get_logger = lambda: log
    fut = _Future()
    fut._jb_trace = {'id': 42, 't_send': 1.0, 't_reg': 1.0, 't_recv': None,
                     'early': False}
    assert node._wait_future(fut, 0.01) is None
    assert len(log.lines) == 1
    assert 'request id 42' in log.lines[0] and 'reply received none' in log.lines[0]


def _bump(node, t_catch, now):
    node._now_s = lambda: now
    return node._bumper(0, 1, [3.0, 4.0], t_catch, now)


def test_bump_wait_is_bounded_by_the_freeze_instant_and_timeout_is_not_terminal():
    node, _ = _node_with_client(response=_response())
    waits = []
    node._wait_future = lambda fut, timeout_s=sn._SERVICE_WAIT_S: (
        waits.append(timeout_s))                      # None = no answer
    node.get_logger = lambda: _Logger()
    lead = sk_bump.BUMP_FREEZE_LEAD_S
    res = _bump(node, 100.0 + lead + 0.5, 100.0)
    assert waits[-1] == pytest.approx(0.5)
    assert (res.accepted, res.code, res.terminal) == (False, 'SERVICE_TIMEOUT', False)
    _bump(node, 100.0 + lead + 10.0, 100.0)           # far catch: old bound
    assert waits[-1] == sn._SERVICE_WAIT_S
    _bump(node, 100.0 + lead - 0.1, 100.0)            # past freeze: no wait
    assert waits[-1] == 0.0
