"""teensy_link.ladder_event: the host decode of the can-bridge LADDER_EVENT (FW 57, protocol 16, U7a).

The frame is built here BYTE BY BYTE from the layout the firmware's packed struct
documents (offsets in the U5 handoff and ``config/generated/udp_protocol.h``), not
through the Python codec's own packer, so a layout drift on either side fails the
decode of every field. Ladder state readers are checked against the flag values.
"""

from __future__ import annotations

import struct

import pytest

import teensy_link.protocol as p
from teensy_link import ladder_event as le


def _frame(*, ev_seq=7, ladder=1, kind=5, reason=1, phase=3, holding_mask=0x40, holding_axis=6,
           owned_mask=0x7F, t_mono=123456, tx_mono=123999, tx_fail=2, seq=1):
    b = bytearray(137)
    struct.pack_into('<IBBBBBBBB', b, 0, ev_seq, 1, ladder, kind, reason, phase, holding_mask,
                     holding_axis, owned_mask)
    struct.pack_into('<QQI', b, 12, t_mono, tx_mono, tx_fail)
    for i in range(7):
        struct.pack_into('<f', b, 32 + 4 * i, 0.5 * i)          # target
        struct.pack_into('<f', b, 60 + 4 * i, 0.0613 + i)       # pos
        struct.pack_into('<f', b, 88 + 4 * i, -0.25 * i)        # vel
    b[116:123] = bytes([1, 1, 1, 1, 1, 1, 5])                   # input_mode: Hand TRAP_TRAJ
    b[123:130] = bytes([8, 8, 8, 8, 8, 8, 8])                   # axis_state
    b[130:137] = bytes(range(10, 17))                           # result
    return p.encode_frame(int(p.MsgType.LADDER_EVENT), seq, bytes(b)) if hasattr(p, 'encode_frame') \
        else le._gen.encode_frame(int(p.MsgType.LADDER_EVENT), seq, bytes(b))


def test_every_field_is_read_at_the_firmware_offset():
    rec = le.decode_ladder_event_frame(_frame())
    assert (rec.ev_seq, rec.repeat) == (7, 1)
    assert rec.ladder == le.LadderId.ACTIVATE and rec.kind == le.LadderEventKind.HAND_PARK_TIMEOUT
    assert rec.reason == le.LadderReason.TIMEOUT and rec.phase == 3
    assert (rec.holding_mask, rec.holding_axis, rec.owned_mask) == (0x40, 6, 0x7F)
    assert (rec.t_mono_us, rec.tx_mono_us, rec.ladder_tx_fail) == (123456, 123999, 2)
    assert rec.target[6] == pytest.approx(3.0) and rec.pos[0] == pytest.approx(0.0613)
    assert rec.vel[2] == pytest.approx(-0.5)
    assert rec.input_mode == (1, 1, 1, 1, 1, 1, 5)
    assert rec.axis_state == (8,) * 7 and rec.result == tuple(range(10, 17))
    assert le.is_ladder_event_frame(_frame())


def test_the_readable_line_names_ladder_reason_phase_axis_and_per_axis_numbers():
    line = le.describe_ladder_event(le.decode_ladder_event_frame(_frame()))
    for want in ('ACTIVATE', 'HAND_PARK_TIMEOUT', 'reason TIMEOUT', 'phase 3', 'held by Hand',
                 'Hand target 3.0000 pos 6.0613 rev, mode TRAP_TRAJ', 'LADDER_EVENT #7'):
        assert want in line, line
    assert '—' not in line


def test_unknown_enum_values_from_a_newer_board_stay_readable():
    rec = le.decode_ladder_event_frame(_frame(kind=77, reason=88, ladder=9))
    assert rec.kind == 77 and rec.reason == 88 and 'v77' in le.describe_ladder_event(rec)


def test_a_wrong_frame_is_refused():
    with pytest.raises(ValueError):
        le.decode_ladder_event(b'\0' * 136)
    stop_like = le._gen.encode_frame(int(p.MsgType.HEARTBEAT_T2J), 1, b'\0' * le._gen.HEARTBEAT_T2J_SIZE)
    assert not le.is_ladder_event_frame(stop_like)
    with pytest.raises(ValueError):
        le.decode_ladder_event_frame(stop_like)


def test_the_deduper_passes_each_ev_seq_once_and_counts_the_lost():
    d = le.LadderEventDeduper()
    r = lambda s: le.decode_ladder_event_frame(_frame(ev_seq=s))
    assert d.accept(r(1)) and not d.accept(r(1)) and not d.accept(r(1))
    assert d.accept(r(4))
    assert d.missing == 2            # 2 and 3 never arrived


def test_the_deduper_accepts_the_first_events_after_a_bridge_reboot():
    """Audit finding 5 (FW 57): events 1..3, a bridge reboot, then 1 must be accepted
    (an ACTIVATE HAND_PARK_TIMEOUT after a mid-Session power cycle was dropped)."""
    d = le.LadderEventDeduper()
    r = lambda s, t: le.decode_ladder_event_frame(_frame(ev_seq=s, tx_mono=t, t_mono=t - 10))
    for s in (1, 2, 3):
        assert d.accept(r(s, 900_000_000 + s * 1000))
    assert d.accept(r(1, 3_500_000))                   # the reboot: tx_mono went back
    assert not d.accept(r(1, 3_500_000))
    assert d.accept(r(2, 3_600_000))
    assert d.reboots == 1


def test_heartbeat_readers():
    HF = p.HeartbeatT2JFlags
    assert le.ladder_active_bits(0) == 0
    flags = int(HF.ACTIVATE_ACTIVE) | int(HF.HAND_MOVE_ACTIVE) | 0x1
    assert le.active_ladders(flags) == (le.LadderId.ACTIVATE, le.LadderId.HAND_MOVE)
    assert le.active_ladders(int(HF.DEFERRED_STOW_ACTIVE)) == (le.LadderId.DEFERRED_STOW,)
    hb = type('HB', (), {'flags': flags, 'ladder_owned_mask': 0b1000001})()
    assert le.ladder_running(hb) and le.ladder_owns_axis(hb, 6) and le.ladder_owns_axis(hb, 0)
    assert not le.ladder_owns_axis(hb, 3)
    assert le.axes_in_mask(0b1000001) == (0, 6) and le.axes_text(0b1000001) == 'Leg 0, Hand'
    assert le.axes_text(0) == 'none'
    assert not le.busoff_sustained(type('HB', (), {'flags': flags})())
    assert le.busoff_sustained(type('HB', (), {'flags': int(HF.BUSOFF_SUSTAINED)})())


def test_flag_values_and_ids_are_the_wire_values():
    HF = p.HeartbeatT2JFlags
    assert int(HF.ACTIVATE_ACTIVE) == 1 << 23 and int(HF.DEFERRED_STOW_ACTIVE) == 1 << 27
    assert int(HF.BUSOFF_SUSTAINED) == 1 << 28
    assert int(p.RpcStatus.ERR_LADDER_ACTIVE) == 0x000B and int(p.MsgType.LADDER_EVENT) == 0x98
    assert le.LADDER_ACTIVE_MASK == 0x1F << 23


def test_the_decoded_heartbeat_carries_the_safety_block():
    hb = p.HeartbeatT2J.unpack(bytes(p.HeartbeatT2J().pack()))
    for name in ('ladder_phase', 'ladder_holding_mask', 'ladder_owned_mask', 'leg_slew_clamps',
                 'leg_slew_excess_max', 'stream_suppressed_ticks', 'ladder_tx_fail', 'txq_jb_overwrites',
                 'arm_refused_ladder', 'busoff_entries', 'busoff_episodes_sustained',
                 'busoff_episode_max_ms', 'busoff_episode_open_ms'):
        assert hasattr(hb, name), name
