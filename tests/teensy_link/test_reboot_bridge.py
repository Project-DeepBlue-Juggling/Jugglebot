"""FW 58 host half: REBOOT_BRIDGE wire bytes, never-retried pin, the launch-down CLI logic, and the
firmware Leg current trip (Diagnostic bit6) reaching the Activate monitor as LEG_CURRENT_IMBALANCE.
The CLI core is driven with a fake RPC client and a scripted heartbeat watch (injected clock)."""

from __future__ import annotations

import struct

import pytest

from config.generated import udp_protocol as gen
from teensy_link import protocol as p
from teensy_link import rpc_args
from teensy_link.rpc import NON_IDEMPOTENT_METHODS, RpcError, RpcTimeout
from teensy_link.activate import (ActivateMonitor, AxisStatus, DIAG_FLAG_LEG_IQ_TRIP,
                                  REASON_LEG_CURRENT_IMBALANCE, AXIS_STATE_CLOSED_LOOP)


# ── wire ────────────────────────────────────────────────────────────────────────────────────

def test_packer_is_the_generated_magic_little_endian():
    blob = rpc_args.encode_reboot_bridge()
    assert blob == struct.pack('<I', gen.REBOOT_BRIDGE_MAGIC) == bytes.fromhex('30544252')
    assert len(blob) == gen.ARG_REBOOT_BRIDGE_SIZE == 4
    assert gen.REBOOT_BRIDGE_MAGIC == 0x52425430


def test_method_is_0x67_and_associated_with_its_arg():
    assert int(p.RpcMethod.REBOOT_BRIDGE) == 0x67
    assert rpc_args.METHOD[p.RpcMethod.REBOOT_BRIDGE] is p.ArgRebootBridge


def test_result_decoder_round_trip():
    res = rpc_args.decode_reboot_bridge_result(bytes([0x11, 0x41]))
    assert (res.refuse_mask, res.axis_mask) == (0x11, 0x41)
    assert p.ResultRebootBridge(0x11, 0x41).pack() == bytes([0x11, 0x41])


def test_reboot_bridge_is_never_retried():
    assert int(p.RpcMethod.REBOOT_BRIDGE) in NON_IDEMPOTENT_METHODS


def test_refusal_words_name_every_bit_and_axes_in_glossary_words():
    lines = rpc_args.describe_reboot_refusal(0x3F, 0b1000101)
    assert len(lines) == 6
    joined = '\n'.join(lines)
    assert 'Leg 0' in joined and 'Leg 2' in joined and 'Hand' in joined and 'Leg 1' not in joined
    assert rpc_args.describe_reboot_refusal(0x80, 0) == ['unknown refuse bits 0x80']


# ── CLI core ────────────────────────────────────────────────────────────────────────────────

class _Clock:
    def __init__(self):
        self.t = 100.0

    def mono(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


class _Watch:
    """Scripted heartbeat feed: uptime follows a function of the fake clock."""

    def __init__(self, clock, uptime_fn):
        self.clock, self.fn = clock, uptime_fn
        self.beats, self.identity, self._last = [], None, None

    def snapshot(self):
        t = self.clock.t
        start = self._last if self._last is not None else t - 0.3
        k = start
        while k + 0.1 <= t:
            k += 0.1
            up = self.fn(k)
            if up is not None:
                self.beats.append((k, up))
        self._last = k
        return list(self.beats), self.identity


class _Rpc:
    def __init__(self, exc=None):
        self.exc, self.calls = exc, []

    def call(self, method, args=b"", **kw):
        self.calls.append((int(method), args))
        if self.exc is not None:
            raise self.exc
        return b"\x00\x00"


def _run(tlb, rpc, watch, clock, **kw):
    lines = []
    code = tlb.reboot_bridge_session(None, rpc, watch, monotonic=clock.mono, sleep=clock.sleep,
                                     out=lines.append, **kw)
    return code, '\n'.join(lines)


def _ident_after(watch, clock, reset_t):
    orig = watch.snapshot

    def snap():
        beats, _ = orig()
        ident = (58, 15, clock.t) if clock.t > reset_t + 1.0 else None
        return beats, ident
    watch.snapshot = snap


def test_ok_and_reset_confirmed_by_uptime_going_backwards():
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    t_req = c.t + 0.3        # the request goes out right after the first heartbeats
    # up 60 s, bridge resets 0.05 s after the request, dark 2 s, then uptime restarts near 0
    watch = _Watch(c, lambda k: 60000 + int((k - 100.0) * 1000) if k < t_req + 0.05
                   else (None if k < t_req + 2.0 else int((k - t_req - 2.0) * 1000) + 500))
    _ident_after(watch, c, t_req + 2.0)
    rpc = _Rpc()
    code, out = _run(tlb, rpc, watch, c)
    assert code == 0, out
    assert 'RESET CONFIRMED' in out and 'FW 58 / protocol 15' in out
    assert rpc.calls == [(int(p.RpcMethod.REBOOT_BRIDGE), rpc_args.encode_reboot_bridge())]


def test_reset_right_after_a_power_up_is_confirmed_although_new_uptime_exceeds_the_old():
    # Pre-flash audit F2: old boot at 800 ms when the request goes out, the new boot's FIRST
    # heartbeat reads 1500 ms three seconds later: above the old reading, below what the old
    # clock would read by then (3.8 s). "below the previous maximum" missed this.
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    t_req = c.t + 0.3
    watch = _Watch(c, lambda k: 800 + int((k - 100.0) * 1000) if k < t_req + 0.05
                   else (None if k < t_req + 2.5 else 1500 + int((k - t_req - 2.5) * 1000)))
    _ident_after(watch, c, t_req + 2.5)
    code, out = _run(tlb, _Rpc(), watch, c)
    assert code == 0 and 'RESET CONFIRMED' in out, out


def test_a_u32_uptime_wrap_without_a_reset_is_not_read_as_one():
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    start = 2 ** 32 - 1000                       # the old clock wraps about 0.9 s into the session
    watch = _Watch(c, lambda k: (start + int((k - 100.0) * 1000)) % 2 ** 32)
    code, out = _run(tlb, _Rpc(), watch, c)
    assert code != 0 and 'ABANDONED' in out and 'RESET CONFIRMED' not in out


def test_a_reset_is_still_confirmed_across_the_u32_wrap():
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    t_req = c.t + 0.3
    start = 2 ** 32 - 1000
    watch = _Watch(c, lambda k: (start + int((k - 100.0) * 1000)) % 2 ** 32 if k < t_req + 0.05
                   else (None if k < t_req + 2.0 else int((k - t_req - 2.0) * 1000) + 500))
    _ident_after(watch, c, t_req + 2.0)
    code, out = _run(tlb, _Rpc(), watch, c)
    assert code == 0 and 'RESET CONFIRMED' in out, out


@pytest.mark.parametrize('mask,axes,expect', [
    (0x01 | 0x08, 0, ['ARMED', 'STREAM']),
    (0x10, 0b1000010, ['DRIVE_NOT_IDLE', 'Leg 1', 'Hand']),
])
def test_refusal_prints_each_bit_and_exits_nonzero(mask, axes, expect):
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    watch = _Watch(c, lambda k: 60000)
    err = RpcError(int(p.RpcMethod.REBOOT_BRIDGE), int(p.RpcStatus.ERR_REJECTED),
                   payload=p.ResultRebootBridge(mask, axes).pack())
    rpc = _Rpc(err)
    code, out = _run(tlb, rpc, watch, c)
    assert code != 0 and 'REFUSED' in out
    for word in expect:
        assert word in out
    assert len(rpc.calls) == 1                       # sent once


def test_abandoned_reboot_is_named_and_nonzero():
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    watch = _Watch(c, lambda k: 60000 + int((k - 100.0) * 1000))   # keeps counting up: no reset
    code, out = _run(tlb, _Rpc(), watch, c)
    assert code != 0 and 'ABANDONED' in out


def test_no_reply_is_not_retried_and_a_lost_request_is_not_called_a_reset():
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    watch = _Watch(c, lambda k: 60000 + int((k - 100.0) * 1000))
    rpc = _Rpc(RpcTimeout(int(p.RpcMethod.REBOOT_BRIDGE), 0, 1.0))
    code, out = _run(tlb, rpc, watch, c, return_wait_s=5.0)
    assert code != 0 and 'NOT retried' in out and len(rpc.calls) == 1


def test_old_firmware_names_the_flash_it_needs():
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    err = RpcError(int(p.RpcMethod.REBOOT_BRIDGE), int(p.RpcStatus.ERR_UNKNOWN_METHOD))
    code, out = _run(tlb, _Rpc(err), _Watch(c, lambda k: 60000), c)
    assert code != 0 and 'FW < 58' in out


def test_no_link_sends_nothing():
    import tools.teensy_link_bridge as tlb
    c = _Clock()
    rpc = _Rpc()
    code, out = _run(tlb, rpc, _Watch(c, lambda k: None), c)
    assert code != 0 and rpc.calls == []


def test_cli_refuses_beside_a_live_launch(monkeypatch, capsys):
    """The single-owner bind is the launch-down protection: LinkBusyError sends nothing."""
    import tools.teensy_link_bridge as tlb
    from teensy_link.client import LinkBusyError

    class _Busy:
        def __init__(self, *a, **k):
            pass

        def start(self):
            raise LinkBusyError(98, 'port in use')
    monkeypatch.setattr(tlb, 'TeensyLinkClient', _Busy)
    assert tlb.run_reboot_bridge('127.0.0.1', False) == 1
    assert 'launch-down only' in capsys.readouterr().out


# ── BUG-213: Diagnostic bit6 -> LEG_CURRENT_IMBALANCE ──────────────────────────────────────

def _st(**kw):
    base = dict(axis_state=AXIS_STATE_CLOSED_LOOP, pos_rev=1.0, vel_rps=1.0)
    base.update(kw)
    return AxisStatus(**base)


def test_flag_0x40_ends_the_activate_with_the_current_imbalance_name():
    assert DIAG_FLAG_LEG_IQ_TRIP == 0x40
    mon = ActivateMonitor([0, 1], {0: 2.0, 1: 2.0})
    mon.step(0.0, {0: _st(), 1: _st()})
    # the firmware ladder abort holds the Legs in the same tick: HELD must not mask the cause
    res = mon.step(1.0, {0: _st(iq_trip=True, held=True), 1: _st(held=True)})
    assert res.failed[0].startswith(REASON_LEG_CURRENT_IMBALANCE)
    assert 'FIRMWARE' in res.failed[0]
    assert res.failed[1].startswith('HELD')


def test_a_sticky_bit_from_a_previous_trip_is_not_honoured_before_a_clear_one():
    mon = ActivateMonitor([0], {0: 2.0})
    res = mon.step(0.0, {0: _st(iq_trip=True)})
    assert not res.failed


def test_node_message_is_one_name_when_host_and_firmware_trip_together():
    from jugglebot import activate_current_check as icc
    failed = {2: icc.TRIP_TAG + ': the can-bridge FIRMWARE ended the activate', 3: 'HELD: x'}
    assert icc.firmware_trip_axes(failed) == [2]
    only_fw = icc.firmware_trip_message(failed)
    both = icc.firmware_trip_message(failed, icc.TRIP_TAG + ': leg 2 ...', 2.0)
    assert only_fw.count('FIRMWARE ended the ladder') == 1 and 'host check agrees' not in only_fw
    assert both.startswith(only_fw) and 'host check agrees after 2.0 s' in both
    assert icc.firmware_trip_message({3: 'HELD: x'}) is None
