"""can-bridge FW 57 (I-FW-25): the host twin of the ladder ownership gate.

``teensy_link.rpc_args.refused_while_ladder`` must agree with rpc.cpp's one predicate
and the predicate must sit in ``axis_precheck``, the one enforcement point.
"""
from __future__ import annotations

import pathlib
import re

from teensy_link import rpc_args
from teensy_link.protocol import RpcMethod

_RPC_CPP = (pathlib.Path(__file__).resolve().parents[2]
            / 'ros_ws/src/jugglebot/Teensy_code_canbridge/rpc.cpp')


def test_the_firmware_set_matches_the_twin():
    text = _RPC_CPP.read_text(encoding='utf-8')
    body = re.search(r'static bool refused_while_ladder\([^)]*\) \{(.*?)\n\}\n', text, re.S).group(1)
    always = body.split('return true;')[0]
    fw = {getattr(RpcMethod, n) for n in re.findall(r'case RpcMethod::(\w+):', always)}
    twin = {m for m in RpcMethod if rpc_args.refused_while_ladder(m, 1) and rpc_args.refused_while_ladder(m, 8)
            and rpc_args.refused_while_ladder(m)}
    assert fw == twin == {RpcMethod.SET_CONTROLLER_MODE, RpcMethod.SET_VEL_CURR_LIMITS,
                          RpcMethod.SET_POS_GAIN, RpcMethod.SET_VEL_GAINS,
                          RpcMethod.SET_ABSOLUTE_POSITION, RpcMethod.SDO_WRITE}
    assert 'requested_state == ODriveState::CLOSED_LOOP' in body


def test_set_axis_state_only_closed_loop_is_refused():
    assert rpc_args.refused_while_ladder(RpcMethod.SET_AXIS_STATE, 8)
    assert not rpc_args.refused_while_ladder(RpcMethod.SET_AXIS_STATE, 1)    # IDLE stays I-FW-19's
    assert not rpc_args.refused_while_ladder(RpcMethod.SET_AXIS_STATE)
    for m in (RpcMethod.CLEAR_ERRORS, RpcMethod.SDO_READ, RpcMethod.REBOOT_ODRIVES):
        assert not rpc_args.refused_while_ladder(m)


def test_the_enforcement_point_is_axis_precheck():
    text = _RPC_CPP.read_text(encoding='utf-8')
    pre = re.search(r'static uint16_t axis_precheck\(.*?\n\}\n', text, re.S).group(0)
    assert 'refused_while_ladder(method, requested_state)' in pre
    assert 'ERR_LADDER_ACTIVE' in pre
    assert len(re.findall(r'refused_while_ladder\(', text)) == 2     # the definition and the one call
