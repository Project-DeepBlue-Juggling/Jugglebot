"""The pump's gates and packing over a deep frame (PROTOCOL 15 / FW 54).

Every gate that exists for Knots 1-2 (finite, exact length, the knot set) runs on
the deep Knots u3..u6, a refused frame is counted and not built (and buys no
torque-ramp credit), and one 7/4 frame goes emitter -> msgpack -> pump -> the
generated codec end to end.
"""
from __future__ import annotations

import numpy as np
import pytest

from jugglebot.motion import ipc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.trajectory import HoldPlan, KnotEmitter
from teensy_link import protocol as p
from teensy_link.setpoint_pump import (
    FLAG_HAS_HAND, FLAG_HAS_SCHED, FLAG_HAS_U1, FLAG_HAS_U2, FLAG_HAS_V1,
    FLAG_HAS_V2)
from tests.motion._frame_depth_cases import (
    DT, NEUTRAL, cycle_plan, fresh_pump)

EPOCH = 1_700_000_000_000_000


def _msgpack_roundtrip(frame):
    """The :5557 hop: what the bridge's pump actually receives."""
    return ipc._unpack(ipc._pack(ipc.TOPIC_SETPOINT_CMD, frame))[1]


# ── 3. the pump's gates run on the deep Knots ────────────────────────────────

def _deep_cmd(n=7, c=4, hand=True):
    emit = KnotEmitter(StewartGeometry(), frame_knots=n, committed_knots=c)
    plan = cycle_plan() if hand else HoldPlan(NEUTRAL)
    return _msgpack_roundtrip(emit.frame(plan, 0.1, 3, knot_epoch_us=EPOCH))


def test_pump_packs_the_deep_knots_and_the_flags_from_the_frame():
    cmd = _deep_cmd()
    sp, reason = fresh_pump().build(cmd, t_origin_us=7)
    assert reason is None
    assert (sp.frame_knots, sp.committed_knots) == (7, 4)
    need = (FLAG_HAS_U1 | FLAG_HAS_U2 | FLAG_HAS_V1 | FLAG_HAS_V2
            | FLAG_HAS_HAND | FLAG_HAS_SCHED)
    assert sp.flags & need == need
    mr = np.asarray(StewartGeometry().mm_to_rev)
    for i, (u, v) in enumerate(((sp.u3, sp.v3), (sp.u4, sp.v4),
                                (sp.u5, sp.v5), (sp.u6, sp.v6))):
        assert np.allclose(u[:6], np.asarray(cmd['cmd_deep_mm'][i]) * mr)
        assert np.allclose(v[:6], np.asarray(cmd['vel_deep_mm_s'][i]) * mr)
        assert u[6] == pytest.approx(cmd['hand_deep_rev'][i])
        assert v[6] == pytest.approx(cmd['hand_deep_vel_rps'][i])


def test_a_depth_4_frame_zero_fills_the_rest_and_a_handless_frame_zero_fills_the_hand():
    cmd = _deep_cmd(n=4, c=3, hand=False)
    sp, reason = fresh_pump().build(cmd, t_origin_us=7)
    assert reason is None and sp.frame_knots == 4
    assert any(sp.u3[:6]) and sp.u3[6] == 0.0 and sp.v3[6] == 0.0
    for z in (sp.u4, sp.u5, sp.u6, sp.v4, sp.v5, sp.v6):
        assert z == (0.0,) * 7


@pytest.mark.parametrize('key', ['cmd_deep_mm', 'vel_deep_mm_s'])
@pytest.mark.parametrize('knot', [0, 1, 2, 3])        # u3..u6
@pytest.mark.parametrize('bad,why', [(float('nan'), 'non-finite'),
                                     (float('inf'), 'non-finite')])
def test_a_non_finite_deep_leg_value_is_a_counted_reject(key, knot, bad, why):
    cmd = _deep_cmd()
    cmd[key][knot][2] = bad
    pump = fresh_pump()
    sp, reason = pump.build(cmd, t_origin_us=7)
    assert sp is None and why in reason and f'{key}[{knot}]' in reason
    assert pump.frames_rejected == 1 and pump.frames_built == 0


@pytest.mark.parametrize('key', ['hand_deep_rev', 'hand_deep_vel_rps'])
@pytest.mark.parametrize('knot', [0, 3])
def test_a_non_finite_deep_hand_value_is_a_counted_reject(key, knot):
    cmd = _deep_cmd()
    cmd[key][knot] = float('nan')
    pump = fresh_pump()
    sp, reason = pump.build(cmd, t_origin_us=7)
    assert sp is None and f'{key}[{knot}]' in reason
    assert pump.frames_rejected == 1


@pytest.mark.parametrize('mutate,needle', [
    (lambda c: c['cmd_deep_mm'].pop(), 'deep knot count'),
    (lambda c: c['vel_deep_mm_s'].append(list(c['vel_deep_mm_s'][0])), 'deep knot count'),
    (lambda c: c['cmd_deep_mm'][1].pop(), 'cmd_deep_mm[1]'),
    (lambda c: c.pop('cmd_deep_mm'), 'without cmd_deep_mm'),
    (lambda c: c.pop('vel_deep_mm_s'), 'without cmd_deep_mm'),
    (lambda c: c.pop('hand_deep_rev'), 'hand track but without'),
    (lambda c: c['hand_deep_vel_rps'].pop(), 'hand deep knot count'),
    (lambda c: c.pop('committed_knots'), 'partial frame depth'),
    (lambda c: c.pop('frame_knots'), 'partial frame depth'),
    (lambda c: c.update(frame_knots=8), 'outside [3, 7]'),
    (lambda c: c.update(frame_knots=2), 'outside [3, 7]'),
    (lambda c: c.update(committed_knots=1), 'outside [2, frame_knots=7]'),
    (lambda c: c.update(committed_knots=8), 'outside [2, frame_knots=7]'),
    (lambda c: c.update(frame_knots=7.0), 'non-integer'),
    (lambda c: c.pop('vel_next2_mm_s'), 'HAS_U1|HAS_U2|HAS_V1|HAS_V2'),
    (lambda c: c.pop('cmd_next2_mm'), 'knot set'),
])
def test_a_malformed_deep_frame_is_refused_and_counted(mutate, needle):
    cmd = _deep_cmd()
    mutate(cmd)
    pump = fresh_pump()
    sp, reason = pump.build(cmd, t_origin_us=7)
    assert sp is None and needle in reason, reason
    assert pump.frames_rejected == 1 and pump.frames_built == 0


@pytest.mark.parametrize('drop', ['vel_next_mm_s', 'vel_next2_mm_s'])
def test_a_deep_legs_only_frame_without_the_full_knot_set_is_refused(drop):
    """The firmware drops a frame deeper than 3 without HAS_U1|U2|V1|V2; the
    pump refuses it first (a 3-knot frame would have downgraded instead)."""
    cmd = _deep_cmd(hand=False)
    cmd.pop(drop)
    pump = fresh_pump()
    sp, reason = pump.build(cmd, t_origin_us=7)
    assert sp is None and 'HAS_U1|HAS_U2|HAS_V1|HAS_V2' in reason, reason
    assert pump.frames_rejected == 1


def test_deep_knots_on_a_3_knot_frame_are_refused():
    cmd = _deep_cmd()
    cmd.pop('frame_knots'); cmd.pop('committed_knots')
    sp, reason = fresh_pump().build(cmd, t_origin_us=7)
    assert sp is None and 'deep knots present on a 3-knot frame' in reason


def test_a_refused_deep_frame_buys_no_torque_ramp_credit_and_no_baseline():
    pump = fresh_pump()
    bad = _deep_cmd()
    bad['cmd_deep_mm'][3][0] = float('nan')
    ff0, last0 = pump._ff_frames, pump._last_accept_t
    assert pump.build(bad, t_origin_us=7)[0] is None
    assert (pump._ff_frames, pump._last_accept_t) == (ff0, last0)
    assert pump._prev_pos is None


# ── 4. end to end at 7/4, decoded with the generated codec ───────────────────

def test_emitter_to_pump_to_wire_at_depth_7_4_decodes_with_the_generated_codec():
    plan = cycle_plan()
    emit = KnotEmitter(StewartGeometry(), frame_knots=7, committed_knots=4)
    cmd = _msgpack_roundtrip(emit.frame(plan, 0.1, 9, knot_epoch_us=EPOCH))
    sp, reason = fresh_pump().build(cmd, t_origin_us=7)
    assert reason is None
    datagram = p.encode_frame(p.MsgType.SETPOINT, 9, sp.pack())
    assert len(datagram) == p.HEADER_SIZE + 466 + p.CRC_SIZE
    msg_type, seq, payload = p.decode_frame(datagram)
    assert (msg_type, seq) == (p.MsgType.SETPOINT, 9) and len(payload) == 466
    got = p.Setpoint.unpack(payload)
    assert (got.frame_knots, got.committed_knots) == (7, 4)
    assert got.t_origin_us == EPOCH       # HAS_SCHED: the stamp rode through
    assert got.flags & FLAG_HAS_SCHED
    # The decoded deep Knots are the plan sampled u3..u6 later, in rev.
    one = KnotEmitter(StewartGeometry())
    mr = np.asarray(StewartGeometry().mm_to_rev)
    for i, (u, v) in enumerate(((got.u3, got.v3), (got.u4, got.v4),
                                (got.u5, got.v5), (got.u6, got.v6))):
        later = one.frame(plan, 0.1 + (i + 3) * DT, 0)
        assert np.allclose(u[:6], np.asarray(later['ext_mm']) * mr, atol=1e-5)
        assert np.allclose(v[:6], np.asarray(later['vel_mm_s']) * mr, atol=1e-4)
        assert u[6] == pytest.approx(later['hand_rev'], abs=1e-5)
        assert v[6] == pytest.approx(later['hand_vel_rps'], abs=1e-4)
