"""FW 57 (U7a): the bridge node logs a relayed LADDER_EVENT once at ERROR, and the 10 Hz hook
logs ladder transitions (INFO) and safety counter rises (WARN / ERROR)."""
from __future__ import annotations

from types import SimpleNamespace

from tests.ros._bridge_harness import _build_paired_node, _teardown
from teensy_link import ladder_event as le
import udp_protocol as gen


def _frame(seq):
    body = gen.LadderEvent.unpack(bytes(137))
    body.ev_seq, body.ladder, body.kind, body.reason = seq, 1, 5, 1
    body.phase, body.holding_mask, body.holding_axis, body.owned_mask = 3, 0x40, 6, 0x7F
    body.pos = [0.0] * 6 + [0.0613]
    body.input_mode = [1] * 6 + [5]
    return gen.encode_frame(int(gen.MsgType.LADDER_EVENT), seq & 0xFFFF, body.pack())


def _capture(node):
    got = []
    log = node.get_logger()
    for lvl in ('info', 'warning', 'error'):
        setattr(log, lvl, (lambda l: lambda m, *a, **k: got.append((l, str(m))))(lvl))
    node.get_logger = lambda: log
    return got


def test_a_relayed_ladder_event_is_logged_once_at_error():
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        got = _capture(node)
        raw = _frame(7)
        fp = SimpleNamespace(take_ladder_events=lambda: [{'raw': raw}, {'raw': raw}, {'raw': raw},
                                                         {'raw': b'junk'}])
        node._fwd_take_ladder_events(fp)
        assert len(got) == 1                       # three copies, one line; junk skipped quietly
        lvl, txt = got[0]
        assert lvl == 'error'
        for want in ('ACTIVATE', 'HAND_PARK_TIMEOUT', 'TIMEOUT', 'phase 3', 'held by Hand',
                     'Hand target', 'mode TRAP_TRAJ'):
            assert want in txt, txt
        node._fwd_take_ladder_events(SimpleNamespace(take_ladder_events=lambda: [{'raw': raw}]))
        assert len(got) == 1                       # a late copy of a logged event stays quiet
        node._fwd_take_ladder_events(SimpleNamespace())   # an old forwarder build: no relay, no raise
    finally:
        _teardown(teensy, client, node)


def test_the_hook_logs_ladder_transitions_and_counter_rises():
    from jugglebot import can_bus_log as cbl
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        got = _capture(node)
        node._latest_can_errors = None

        def hb(flags=0, phase=0, owned=0, **counters):
            base = {a: 0 for a, _, _ in cbl.SAFETY_COUNTERS}
            base.update(counters)
            return SimpleNamespace(bus1_health=cbl.HEALTH_OK, can_fault_count=0, can_fault_leg=255,
                                   can_fault_age_ms=0, flags=flags, busoff_episodes_sustained=0,
                                   ladder_phase=phase, ladder_owned_mask=owned, ladder_holding_mask=0,
                                   leg_slew_excess_max=0.0, **base)
        node._log_can_bus_edges(hb())
        assert got == []
        node._log_can_bus_edges(hb(flags=1 << 23, phase=1, owned=0x7F))
        node._log_can_bus_edges(hb(flags=1 << 23, phase=1, owned=0x7F, ladder_tx_fail=2))
        assert ('info', ) == (got[0][0],) and 'ACTIVATE started' in got[0][1]
        assert got[1][0] == 'error' and 'ignored' in got[1][1] and '+2' in got[1][1]
    finally:
        _teardown(teensy, client, node)


def test_link_status_rows_for_the_fw57_fields():
    from jugglebot import teensy_bridge_node as tbn
    cls = tbn.TeensyBridgeNode
    assert cls._busoff_row(None) == cls._ladder_row(None) == cls._safety_row(None) == 'absent'
    hb = SimpleNamespace(flags=(1 << 23) | (1 << 28), busoff_entries=9, busoff_episodes_sustained=2,
                         busoff_episode_max_ms=71, busoff_episode_open_ms=63, ladder_phase=3,
                         ladder_owned_mask=0x41, ladder_holding_mask=0x40, leg_slew_excess_max=0.0123,
                         leg_slew_clamps=4, leg_tx_refused=0, lane_start_refused=0, ladder_tx_fail=1,
                         arm_refused_ladder=0, stream_suppressed_ticks=0, txq_jb_overwrites=0)
    assert cls._busoff_row(hb) == 'sustained=1 entries=9 episodes_sustained=2 max_ms=71 open_ms=63'
    assert cls._ladder_row(hb) == 'active=ACTIVATE phase=3 owned=Leg 0, Hand holding=Hand'
    assert 'leg_slew_clamps=4' in cls._safety_row(hb) and 'ladder_tx_fail=1' in cls._safety_row(hb)
