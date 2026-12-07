"""teensy_link.stop_event: the host decode of the can-bridge STOP_EVENT (FW 54, U5).

The golden frame below was produced by the NATIVE C++ side, not by the Python
codec: a probe filled a JbUdp::StopEventPayload field by field through the
generated C++ struct and framed it with the C++ JbUdp::encode_frame (2026-11-29,
g++ on the Jetson, scratchpad probe_u5/golden.cpp). Decoding it here checks that
the Python layout reads every field at the offset the firmware writes it, the
frame header and CRC included; a layout drift on either side fails it.
"""

from __future__ import annotations

import struct

import pytest

import teensy_link.protocol as p
from teensy_link.stop_event import (
    GROUP_HAND,
    StopEventDeduper,
    decode_stop_event,
    decode_stop_event_frame,
)

GOLDEN_FRAME = bytes.fromhex(
    "424a1097ad0bd800040302010105e30240c23f63b6440600780ae30500000000780ae305"
    "00000000e821e305000000000000003d404b3e63b644060038703f63b644060000000000"
    "00000000000000000000000000000000000000000000b040000000000000000000000000"
    "0000000000000000000000000000f2410000000000000000000000000000000000000000"
    "0000000000007ac40000000000000000000000000000000000000000000000000000bf40"
    "07000000020000000b00000003000000040000000100000001000000000000008d13bb9c"
    "020000000000000042ae"
)


def test_golden_frame_from_the_cpp_struct_decodes_every_field():
    rec = decode_stop_event_frame(GOLDEN_FRAME)
    assert len(GOLDEN_FRAME) == 8 + 216 + 2
    assert rec.ev_seq == 0x01020304
    assert rec.group == GROUP_HAND and rec.axes == (6,)
    assert rec.kind == rec.kind.TENT_REFUSAL_STOP
    assert rec.is_stop and rec.is_refusal and not rec.is_resume
    assert rec.latched and rec.output_enabled and rec.time_synced
    assert not rec.c1_curve and not rec.in_hold
    assert rec.repeat == 2
    assert rec.entry_wall_us == 1764400000123456
    assert rec.entry_mono_us == 98765432 and rec.isr_mono_us == 98765432
    assert rec.tx_mono_us == 98771432 and rec.edge_to_send_us == 6000
    assert rec.stop_d_s == 0.03125
    assert rec.play_t_start_wall_us == 1764400000027456
    assert rec.edge_frame_t_start_wall_us == 1764400000102456
    assert rec.entry_p == (0.0,) * 6 + (5.5,)
    assert rec.entry_v[6] == 30.25 and rec.entry_a[6] == -1000.0
    assert rec.final_p[6] == 5.96875 and rec.final_p[:6] == (0.0,) * 6
    assert (rec.sched_stops, rec.sched_hand_c1_stops, rec.sched_refused) == (7, 2, 11)
    assert (rec.g_stops, rec.g_refused, rec.g_resumes, rec.g_tent_refused) == (3, 4, 1, 1)
    assert rec.ev_overflow == 0
    assert rec.dn_port_seq_gaps == {5005: 2, 40123: 0}


def test_frame_header_is_a_stop_event_on_its_own_type():
    msg_type, seq, payload = p.decode_frame(GOLDEN_FRAME)
    assert msg_type == 0x97 and seq == 0x0BAD and len(payload) == 216
    assert p.PORT_STREAM == 5005  # the event port is a new one, not the stream port
    import udp_protocol as gen
    assert gen.PORT_EVENT == 5007
    assert gen.STOP_EVENT_SIZE == 216


def test_invalid_flags_hide_the_stamps():
    import udp_protocol as gen
    payload = bytearray(GOLDEN_FRAME[8:-2])
    payload[6] &= ~(gen.StopEventFlags.PLAY_VALID | gen.StopEventFlags.FRAME_VALID) & 0xFF
    rec = decode_stop_event(bytes(payload))
    assert rec.play_t_start_wall_us is None and rec.edge_frame_t_start_wall_us is None


def test_rejects_wrong_length_wrong_type_and_bad_crc():
    with pytest.raises(ValueError):
        decode_stop_event(GOLDEN_FRAME[8:-3])
    bad = bytearray(GOLDEN_FRAME)
    bad[-1] ^= 0xFF
    with pytest.raises(ValueError):
        decode_stop_event_frame(bytes(bad))
    import udp_protocol as gen
    hb = gen.encode_frame(gen.MsgType.HEARTBEAT_J2T, 1, b"\x00" * gen.HEARTBEAT_J2T_SIZE)
    with pytest.raises(ValueError):
        decode_stop_event_frame(hb)


def _rec(seq: int):
    payload = bytearray(GOLDEN_FRAME[8:-2])
    struct.pack_into("<I", payload, 0, seq)
    return decode_stop_event(bytes(payload))


def test_deduper_passes_each_edge_once_and_tracks_missing_ones():
    d = StopEventDeduper()
    assert d.accept(_rec(5))          # the window opens here: 1..4 are not counted
    assert not d.accept(_rec(5))      # the +2 ms copy
    assert d.accept(_rec(7))          # 6's first copy lost ...
    assert d.missing == 1
    assert d.accept(_rec(6))          # ... its +2 ms copy arrives after 7's first
    assert d.missing == 0
    assert not d.accept(_rec(6)) and not d.accept(_rec(7))
    assert d.accept(_rec(10))         # 8 and 9 never arrive
    assert d.missing == 2
    assert d.duplicates == 3
    assert d.accept(_rec(1))          # a bridge reboot restarts at 1
    assert d.missing == 0 and d.last_seq == 1


def test_deduper_accepts_the_first_edges_after_a_bridge_reboot():
    """Audit finding 5 (FW 57): after a reboot ev_seq restarts at 1; those numbers are
    still in the seen-set, and the duplicate test used to run before the epoch test,
    so the first new edges were dropped. The bridge clock going backwards is a reboot."""
    import dataclasses
    rec = lambda seq, t: dataclasses.replace(_rec(seq), tx_mono_us=t)
    d = StopEventDeduper()
    for k, seq in enumerate((1, 2, 3)):
        assert d.accept(rec(seq, 600_000_000 + 1000 * k))
    assert not d.accept(rec(3, 600_002_500))          # a +2 ms copy is still a duplicate
    assert d.accept(rec(1, 4_000_000))                # rebooted: 1 again, clock 4 s
    assert d.accept(rec(2, 4_001_000))
    assert not d.accept(rec(2, 4_003_000))            # its copy, in the new epoch
    assert d.reboots == 1 and d.last_seq == 2 and d.missing == 0
    assert d.duplicates == 2
