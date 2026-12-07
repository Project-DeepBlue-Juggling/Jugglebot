"""FW 57 (U7b): the host waits for the firmware ladder before configuring or arming.

2026-12-07: the host called Activate done from the Legs' positions while the firmware
ACTIVATE ladder still waited on the Hand, reconfigured the Legs and armed; 8.6 s later the
ladder's timeout sent the Legs to Stow (scratchpad unit11-fast-stow.md). Under FW 57 a
running ladder owns its drives: configuration RPCs on an owned axis answer
ERR_LADDER_ACTIVE and an arm is refused (arm_refused_ladder). These tests pin the host side:
  * ``_run_activate`` ends only when the ACTIVATE bit is clear, and an abnormal end
    (LADDER_EVENT) fails it with the event's text and blocks arming;
  * arming is refused while any ladder runs, and a firmware arm refusal disarms the node;
  * ERR_LADDER_ACTIVE is named, logged and never retried by ``_call_rpc``;
  * Homing (a Leg, the Hand) sends no RPC a HOME ladder would refuse.
"""

from __future__ import annotations

import threading
import time
import types

import jugglebot.hardware_config as hw
import jugglebot.teensy_bridge_node as tbn

from teensy_link import RpcMethod, RpcStatus, MsgType, Diagnostic, rpc_args
from teensy_link import ladder_event as le
import udp_protocol as gen  # noqa: E402  (on sys.path via teensy_link.protocol)

from tests.ros._bridge_harness import _build_paired_node, _poll, _teardown

CLOSED_LOOP = 8
IDLE = 1
_ACT = int(gen.HeartbeatT2JFlags.ACTIVATE_ACTIVE)


def _hb(teensy, flags=0, owned=0, holding=0, phase=0, arm_refused=0):
    hb = gen.HeartbeatT2J(
        t_teensy_us=int(time.time() * 1_000_000), link_state=int(gen.LinkState.UP),
        bus1_health=int(gen.BusHealth.OK), bus2_health=int(gen.BusHealth.OK),
        fault_state=0, flags=flags, uptime_ms=0, ladder_phase=phase,
        ladder_holding_mask=holding, ladder_owned_mask=owned, arm_refused_ladder=arm_refused)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())


def _legs_arrived(teensy, axes):
    pos = [0.0] * 7
    for a in axes:
        pos[a] = float(hw.JB_OP_ACTIVATE_POSITION_REVS[a])
    teensy.send_telemetry(pos_rev=pos, vel_rps=[0.0] * 7)
    for a in axes:
        teensy.send_to_jetson(int(MsgType.DIAGNOSTIC),
                              Diagnostic(axis_id=a, axis_state=CLOSED_LOOP, active_errors=0).pack())


def _hand_park_timeout_event(seq=7):
    z = (0.0,) * 7
    pos = (0.0,) * 6 + (0.0613,)
    return le.LadderEventRecord(
        ev_seq=seq, repeat=0, ladder=le.LadderId.ACTIVATE,
        kind=le.LadderEventKind.HAND_PARK_TIMEOUT, reason=gen.LadderReason.TIMEOUT, phase=3,
        holding_mask=0x40, holding_axis=6, owned_mask=0x40, t_mono_us=0, tx_mono_us=0,
        ladder_tx_fail=0, target=z, pos=pos, vel=z, input_mode=(1,) * 6 + (5,),
        axis_state=(CLOSED_LOOP,) * 6 + (IDLE,), result=(0,) * 7)


def _start_activate(node, teensy, axes):
    sent = []
    teensy.on_rpc(int(RpcMethod.ACTIVATE),
                  lambda req_id, args: (sent.append(args) or (int(RpcStatus.OK), b"")))
    result = {}

    def run():
        result['ok'], result['msg'] = node._run_activate(axes, poll_dt=0.02)

    t = threading.Thread(target=run)
    t.start()
    assert _poll(lambda: len(sent) >= 1)
    return t, result


def test_activate_ends_only_when_the_firmware_ladder_ends():
    """The Legs arrive while the ladder still owns the Hand: not done until the bit clears."""
    teensy, client, node = _build_paired_node()
    try:
        _hb(teensy, flags=_ACT, owned=0x43, holding=0x43, phase=3)
        assert _poll(lambda: node._latest_heartbeat is not None)
        t, result = _start_activate(node, teensy, [0, 1])
        _hb(teensy, flags=_ACT, owned=0x40, holding=0x40, phase=3)
        _legs_arrived(teensy, [0, 1])
        for _ in range(3):
            _hb(teensy, flags=_ACT, owned=0x40, holding=0x40, phase=3)
        time.sleep(0.5)
        assert t.is_alive(), f"activate returned on Leg arrival: {result}"
        for _ in range(3):
            _hb(teensy)                                 # the Hand parked: ladder over
        t.join(timeout=5.0)
        assert not t.is_alive()
        assert result['ok'] is True, result['msg']
        assert node._activate_abnormal is None
        assert node._ladder_arm_refusal(node._latest_heartbeat) is None
    finally:
        _teardown(teensy, client, node)


def test_activate_hand_park_timeout_fails_by_name_and_blocks_the_arm():
    """2026-12-07 replayed: HAND_PARK_TIMEOUT -> the Activate fails with the event's text."""
    teensy, client, node = _build_paired_node()
    try:
        _hb(teensy, flags=_ACT, owned=0x43, holding=0x43, phase=3)
        assert _poll(lambda: node._latest_heartbeat is not None)
        t, result = _start_activate(node, teensy, [0, 1])
        _legs_arrived(teensy, [0, 1])
        for _ in range(3):
            _hb(teensy, flags=_ACT, owned=0x40, holding=0x40, phase=3)
        time.sleep(0.3)
        with node._ladder_ev_lock:          # what _fwd_take_ladder_events stores
            node._ladder_ev_logged += 1
            node._ladder_ev_recent.append((node._ladder_ev_logged, _hand_park_timeout_event()))
        for _ in range(3):
            _hb(teensy)
        t.join(timeout=5.0)
        assert not t.is_alive()
        assert result['ok'] is False
        msg = result['msg']
        assert msg.startswith('Activate ended: the Hand did not park (0.061 rev from its park position')
        assert 'the Hand is Idle; Legs are at the Active pose' in msg
        refusal = node._ladder_arm_refusal(node._latest_heartbeat)
        assert refusal is not None and 'ended abnormally' in refusal
    finally:
        _teardown(teensy, client, node)


def test_arm_is_refused_while_a_ladder_runs():
    teensy, client, node = _build_paired_node()
    try:
        _hb(teensy, flags=_ACT, owned=0x40, holding=0x40, phase=3)
        assert _poll(lambda: node._latest_heartbeat is not None)
        ok, msg = node._arm_setpoint_output_locked()
        assert ok is False
        assert 'firmware ladder is running' in msg and 'ACTIVATE' in msg, msg
        assert node._mpc_active is False
    finally:
        _teardown(teensy, client, node)


def test_a_firmware_arm_refusal_disarms_the_node():
    """The firmware refuses on the arm edge and counts it; the host must not stay Armed."""
    teensy, client, node = _build_paired_node()
    try:
        stops = []
        node._stop_setpoint_output = lambda: (stops.append(1), setattr(node, '_mpc_active', False))
        node._check_arm_refused(types.SimpleNamespace(arm_refused_ladder=3, flags=0))
        node._mpc_active = True                         # the node armed
        node._check_arm_refused(types.SimpleNamespace(arm_refused_ladder=3, flags=0))
        assert stops == []
        node._check_arm_refused(types.SimpleNamespace(
            arm_refused_ladder=4, flags=_ACT, ladder_owned_mask=0x40))
        assert stops == [1] and node._mpc_active is False
        node._check_arm_refused(types.SimpleNamespace(arm_refused_ladder=5, flags=0))
        assert stops == [1]                             # disarmed: only rebases
    finally:
        _teardown(teensy, client, node)


def test_err_ladder_active_is_named_and_never_retried():
    teensy, client, node = _build_paired_node()
    try:
        _hb(teensy, flags=_ACT, owned=0x01, holding=0x01, phase=3)
        assert _poll(lambda: node._latest_heartbeat is not None)
        calls = []
        teensy.on_rpc(int(RpcMethod.SET_CONTROLLER_MODE),
                      lambda req_id, args: (calls.append(1)
                                            or (int(RpcStatus.ERR_LADDER_ACTIVE), b"")))
        ok, msg, _ = node.teensy_set_controller_mode(0, 3, 1)
        assert ok is False
        assert 'ERR_LADDER_ACTIVE' in msg and 'ACTIVATE' in msg and 'owns Leg 0' in msg, msg
        time.sleep(0.2)
        assert calls == [1]
    finally:
        _teardown(teensy, client, node)


def _homing_rig(monkeypatch, node, teensy):
    """A firmware model for Homing: HOME(k) owns axis k until its monitor is done; any
    RPC in the refused set on an owned axis is recorded as a would-be ERR_LADDER_ACTIVE."""
    owned, refused, homed = set(), [], []
    for m in (RpcMethod.SET_POS_GAIN, RpcMethod.SET_VEL_GAINS, RpcMethod.SET_VEL_CURR_LIMITS,
              RpcMethod.SET_CONTROLLER_MODE, RpcMethod.SET_ABSOLUTE_POSITION,
              RpcMethod.SDO_WRITE, RpcMethod.SET_AXIS_STATE):
        def h(req_id, args, mi=int(m)):
            state = args[1] if mi == int(RpcMethod.SET_AXIS_STATE) and len(args) > 1 else None
            if args and args[0] in owned and rpc_args.refused_while_ladder(mi, state):
                refused.append((mi, args[0]))
                return int(RpcStatus.ERR_LADDER_ACTIVE), b""
            return int(RpcStatus.OK), b""
        teensy.on_rpc(int(m), h)

    def home(req_id, args):
        owned.add(args[0])
        homed.append(args[0])
        return int(RpcStatus.OK), b""
    teensy.on_rpc(int(RpcMethod.HOME), home)

    class _Mon:
        def __init__(self, axes, **kw):
            self.axes, self.n, self.succeeded, self.failed = list(axes), 0, [], {}

        def step(self, now, st):
            self.n += 1
            done = self.n >= 3
            if done:
                self.succeeded = list(self.axes)
                owned.difference_update(self.axes)   # the firmware result is terminal
            return types.SimpleNamespace(done=done, set_home=False)
    monkeypatch.setattr(tbn, 'HomingMonitor', _Mon)
    return refused, homed


def test_homing_a_leg_meets_no_ladder_refusal(monkeypatch):
    teensy, client, node = _build_paired_node()
    try:
        refused, homed = _homing_rig(monkeypatch, node, teensy)
        ok, msg = node._run_home([0], poll_dt=0.01)
        assert ok, msg
        ok, msg = node._run_configure([0])
        assert ok, msg
        assert homed == [0] and refused == []
    finally:
        _teardown(teensy, client, node)


def test_homing_the_hand_meets_no_ladder_refusal(monkeypatch):
    """The Hand's gains go out before HOME(6), while the previous HOME owns only its Leg."""
    teensy, client, node = _build_paired_node()
    try:
        refused, homed = _homing_rig(monkeypatch, node, teensy)
        ok, msg = node._run_home([5, 6], poll_dt=0.01)
        assert ok, msg
        ok, msg = node._run_configure([5, 6])
        assert ok, msg
        assert homed == [5, 6] and refused == []
    finally:
        _teardown(teensy, client, node)


def test_configure_waits_out_a_ladder_end_edge():
    """A HOME result can read OK one heartbeat before its bit clears: configure waits."""
    teensy, client, node = _build_paired_node()
    try:
        for m in (RpcMethod.SET_POS_GAIN, RpcMethod.SET_VEL_GAINS,
                  RpcMethod.SET_VEL_CURR_LIMITS, RpcMethod.SET_CONTROLLER_MODE):
            teensy.on_rpc(int(m), lambda req_id, args: (int(RpcStatus.OK), b""))
        _hb(teensy, flags=int(gen.HeartbeatT2JFlags.HOMING_ACTIVE), owned=0x01, phase=4)
        assert _poll(lambda: node._latest_heartbeat is not None)
        threading.Timer(0.3, lambda: _hb(teensy)).start()
        t0 = time.monotonic()
        ok, msg = node._run_configure([0])
        assert ok, msg
        assert time.monotonic() - t0 >= 0.25
    finally:
        _teardown(teensy, client, node)
