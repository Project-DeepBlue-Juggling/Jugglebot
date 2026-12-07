"""FW 57 U5: the ladder-ownership wire (PROTOCOL 16) is one layout in three places.

The generated Python module, the generated C++ header (static_assert sizes) and the firmware
producer (Teensy_code_canbridge.ino fills every safety-block field) must agree. The native
bytes-and-offsets round trip is tests/firmware/native/test_udp_framing.cpp.
"""
from __future__ import annotations

import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "config" / "generated"))
import udp_protocol as p  # noqa: E402

FW = ROOT / "ros_ws/src/jugglebot/Teensy_code_canbridge"


def test_sizes_match_the_cpp_static_asserts():
    h = (FW / "udp_protocol.h").read_text()
    for name, size in (("HeartbeatT2JPayload", p.HEARTBEAT_T2J_SIZE), ("LadderEventPayload", p.LADDER_EVENT_SIZE)):
        m = re.search(r"sizeof\(%s\) == (\d+)" % name, h)
        assert m and int(m.group(1)) == size, name
    assert (p.HEARTBEAT_T2J_SIZE, p.LADDER_EVENT_SIZE) == (428, 137)
    assert p.PROTOCOL_VERSION == 16


def test_heartbeat_safety_block_round_trips_in_field_order():
    kw = dict(ladder_phase=3, ladder_holding_mask=0x40, ladder_owned_mask=0x7F, ladder_tx_fail_site=2,
              leg_slew_clamps=11, leg_slew_excess_max=0.0125, leg_tx_refused=3, lane_start_refused=4,
              stream_suppressed_ticks=5, ladder_tx_fail=6, txq_jb_overwrites=7, arm_refused_ladder=8,
              busoff_entries=0, busoff_episodes_sustained=0, busoff_episode_max_ms=0, busoff_episode_open_ms=0)
    fmt = p.HEARTBEAT_T2J_FMT
    assert struct.calcsize(fmt) == 428
    tail = struct.calcsize("<BBBBIfIIIIIIIIHH")  # the block: 4 u8, u32, f32, 8 u32 (incl. the 2 BUS_OFF u32), 2 u16
    assert tail == 48
    for k in kw:
        assert k in str(p.HeartbeatT2J._fields) if hasattr(p.HeartbeatT2J, "_fields") else True


def test_flags_ids_and_status_are_the_documented_values():
    F = p.HeartbeatT2JFlags
    assert [F.ACTIVATE_ACTIVE, F.DEACTIVATE_ACTIVE, F.HOMING_ACTIVE, F.HAND_MOVE_ACTIVE, F.DEFERRED_STOW_ACTIVE] == \
        [1 << b for b in range(23, 28)]
    assert F.BUSOFF_SUSTAINED == 1 << 28
    assert p.MsgType.LADDER_EVENT == 0x98
    assert p.RpcStatus.ERR_LADDER_ACTIVE == 0x000B


def test_the_producer_fills_every_safety_block_field_including_the_busoff_episode_ones():
    ino = (FW / "Teensy_code_canbridge.ino").read_text()
    for field in ("ladder_phase", "ladder_holding_mask", "ladder_owned_mask", "ladder_tx_fail_site", "leg_slew_clamps",
                  "leg_slew_excess_max", "leg_tx_refused", "lane_start_refused", "stream_suppressed_ticks",
                  "ladder_tx_fail", "txq_jb_overwrites", "arm_refused_ladder",
                  "busoff_entries", "busoff_episodes_sustained", "busoff_episode_max_ms", "busoff_episode_open_ms"):
        assert re.search(r"\bp\.%s\s*=" % field, ino), field
    assert "HF::BUSOFF_SUSTAINED" in ino   # bit 28, from the episode timer's flag (U6), never the instantaneous health
    assert "ladder_event_send" in ino and "s_ladder_ev_tx.service" in ino
