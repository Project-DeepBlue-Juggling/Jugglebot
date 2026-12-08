"""Console text and edge detectors for CAN bus faults (logging only).

Pure helper tests for ``jugglebot.can_bus_log`` (no ROS, no node), plus one node
test that the hot path stays quiet. The fatal ``error[]`` text keeps the historical
prefix; the orchestrator prints it verbatim in its FAULT cause line.
"""
from __future__ import annotations

from types import SimpleNamespace

from jugglebot import can_bus_log as cbl


def ce(**kw):
    base = dict(ack_cnt=0, crc_cnt=0, form_cnt=0, stuff_cnt=0, bit0_cnt=0, bit1_cnt=0,
                err_tx_ctx=0, err_rx_ctx=0, tec_inc_sum=0, rec_inc_sum=0, tx_gated=0,
                tec_live=0, rec_live=0, flt_live=0, flt_sustained=0)
    base.update(kw)
    return SimpleNamespace(**base)


def test_fatal_text_bus_off_names_bus_and_counters():
    t = cbl.fatal_can_text(bus_off_sustained=True, can_bus_down=False, axis_label='leg unknown',
                           silent_ms=0, trip_count=0,
                           ce=ce(bit1_cnt=10815, stuff_cnt=3307, tec_inc_sum=134577))
    assert t.startswith('Fatal CAN bus issue.')
    assert f'sustained BUS_OFF episode on the Jugglebot core bus ({cbl.jugglebot_ctrl()})' in t
    assert 'CAN_BUS_DOWN' not in t
    assert 'bit1=10815' in t and 'stuff=3307' in t and 'tecInc=134577' in t
    assert 'bit0=0' in t and 'ack=0' in t


def test_fatal_text_bus_down_names_leg_age_and_trip():
    t = cbl.fatal_can_text(bus_off_sustained=False, can_bus_down=True, axis_label='leg 2',
                           silent_ms=2003, trip_count=4, ce=None)
    assert t.startswith('Fatal CAN bus issue.')
    assert 'firmware CAN_BUS_DOWN: leg 2 silent 2003 ms (trip #4 since boot)' in t
    assert 'BUS_OFF' not in t
    assert 'counters unavailable' in t


def test_fatal_text_both_conditions():
    t = cbl.fatal_can_text(bus_off_sustained=True, can_bus_down=True, axis_label='hand',
                           silent_ms=5, trip_count=1, ce=ce())
    assert 'BUS_OFF' in t and 'CAN_BUS_DOWN: hand' in t


def test_deltas_are_nonzero_kinds_only_and_handle_reboot():
    a, b = cbl.snapshot(ce(bit1_cnt=5)), cbl.snapshot(ce(bit1_cnt=15, crc_cnt=2))
    assert cbl.deltas_str(a, b) == 'crc+2 bit1+10'
    assert cbl.deltas_str(b, b) == 'no counter change'
    assert cbl.deltas_str(None, b) == 'counters unavailable'
    # counters restarted (bridge reboot): the current value is the increment
    assert cbl.deltas_str(cbl.snapshot(ce(bit1_cnt=100)), cbl.snapshot(ce(bit1_cnt=7))) == 'bit1+7'


def test_onset_summary_throttle_and_recovery_with_deltas():
    tr = cbl.BusHealthTracker(summary_period_s=10.0)
    ok = ce()
    assert tr.update(0.0, cbl.HEALTH_OK, ok) == ()      # boot-ish first OK: quiet
    assert tr.update(0.1, cbl.HEALTH_OK, ok) == ()
    (lvl, txt), = tr.update(1.0, cbl.HEALTH_WARN, ce(bit1_cnt=40, form_cnt=3))
    assert lvl == 'warning'
    assert 'OK -> WARN' in txt and 'bit1+40' in txt and 'form+3' in txt
    assert tr.degraded
    # still WARN: nothing until the summary period passes, then one line
    for t in (2.0, 5.0, 10.9):
        assert tr.update(t, cbl.HEALTH_WARN, ce(bit1_cnt=60)) == ()
    (lvl, txt), = tr.update(11.5, cbl.HEALTH_WARN, ce(bit1_cnt=90))
    assert 'still WARN after 10 s' in txt and 'bit1+90' in txt
    assert tr.update(12.0, cbl.HEALTH_WARN, ce(bit1_cnt=95)) == ()
    (lvl, txt), = tr.update(13.0, cbl.HEALTH_OK, ce(bit1_cnt=100))
    assert lvl == 'info'
    assert 'recovered to OK after 12.0 s degraded (worst WARN)' in txt
    assert 'bit1+100' in txt and 'power-cycled' not in txt
    assert not tr.degraded


def test_bus_off_logged_at_error_level_the_moment_it_is_seen():
    tr = cbl.BusHealthTracker()
    tr.update(0.0, cbl.HEALTH_OK, ce())
    (lvl, txt), = tr.update(1.0, cbl.HEALTH_WARN, ce(bit1_cnt=5))
    assert lvl == 'warning'
    (lvl, txt), = tr.update(1.1, cbl.HEALTH_BUS_OFF, ce(bit1_cnt=900))
    assert lvl == 'error' and 'WARN -> BUS_OFF' in txt and 'bit1+900' in txt
    (lvl, txt), = tr.update(1.2, cbl.HEALTH_OK, ce(bit1_cnt=900))
    assert 'worst BUS_OFF' in txt


def test_direct_ok_to_bus_off_is_an_error_onset():
    tr = cbl.BusHealthTracker()
    tr.update(0.0, cbl.HEALTH_OK, ce())
    (lvl, txt), = tr.update(1.0, cbl.HEALTH_BUS_OFF, ce(tec_inc_sum=256))
    assert lvl == 'error' and 'OK -> BUS_OFF' in txt and 'tecInc+256' in txt


def test_ten_minute_flapping_storm_stays_bounded():
    """Flap every ~4 s for 600 s sampled at 10 Hz: lines scale with flaps, not samples."""
    tr = cbl.BusHealthTracker()
    n_lines, flaps = 0, 0
    c = 0
    for i in range(6000):
        t = i * 0.1
        degraded = (int(t) // 2) % 2 == 1          # 2 s OK, 2 s degraded
        if degraded:
            c += 7
        prev_n = n_lines
        n_lines += len(tr.update(t, cbl.HEALTH_WARN if degraded else cbl.HEALTH_OK,
                                 ce(bit1_cnt=c)))
    flaps = 600 // 4
    assert n_lines <= 2 * flaps + 2                 # onset + recovery per flap, no summaries


def test_long_degraded_stretch_prints_one_summary_per_period():
    tr = cbl.BusHealthTracker(summary_period_s=10.0)
    tr.update(0.0, cbl.HEALTH_OK, ce())
    n = len(tr.update(1.0, cbl.HEALTH_WARN, ce()))
    for i in range(10, 6010):                        # 10 Hz for 600 s
        n += len(tr.update(i * 0.1, cbl.HEALTH_WARN, ce(bit1_cnt=i)))
    assert 55 <= n <= 62


def test_quiet_path_returns_shared_empty_tuple():
    tr, w = cbl.BusHealthTracker(), cbl.CanFaultWatch()
    c = ce()
    tr.update(0.0, cbl.HEALTH_OK, c)
    w.update(0, 'leg unknown', 0, False)
    assert tr.update(0.1, cbl.HEALTH_OK, c) is tr.update(0.2, cbl.HEALTH_OK, c)
    assert w.update(0, 'leg unknown', 0, False) == ()


def test_fault_watch_logs_each_increment_once_and_names_the_leg():
    w = cbl.CanFaultWatch()
    assert w.update(0, 'leg unknown', 0, False) == ()       # baseline
    (lvl, txt), = w.update(1, 'leg 3', 2004, False)
    assert lvl == 'warning' and 'count 0 -> 1' in txt and 'leg 3' in txt and '2004 ms' in txt
    assert w.update(1, 'leg 3', 2004, False) == ()          # once per increment
    (lvl2, txt2), = w.update(1, 'leg 3', 2004, True)        # stow-pending set
    assert 'deferred Stow is pending' in txt2 and 'leg 3' in txt2
    assert w.update(1, 'leg 3', 2004, True) == ()
    both = w.update(2, 'hand', 2100, False)                  # count up, flag cleared
    assert len(both) == 1 and 'count 1 -> 2' in both[0][1] and 'hand' in both[0][1]


def test_fault_watch_baseline_when_already_nonzero_at_first_sample():
    w = cbl.CanFaultWatch()
    assert w.update(5, 'leg 1', 100, False) == ()


def test_node_hook_logs_onset_bus_off_and_recovery():
    """Wiring: _log_can_bus_edges feeds the trackers and routes level to the logger."""
    from tests.ros._bridge_harness import _build_paired_node, _teardown
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        got = []
        log = node.get_logger()
        for lvl in ('info', 'warning', 'error'):
            setattr(log, lvl, (lambda l: lambda m, *a, **k: got.append((l, str(m))))(lvl))
        node.get_logger = lambda: log
        node._latest_can_errors = ce()

        def hb(health, count=0, leg=255, flags=0):
            return SimpleNamespace(bus1_health=health, can_fault_count=count,
                                   can_fault_leg=leg, can_fault_age_ms=2001, flags=flags,
                                   busoff_episodes_sustained=0, ladder_phase=0,
                                   ladder_owned_mask=0, ladder_holding_mask=0,
                                   **{a: 0 for a, _, _ in cbl.SAFETY_COUNTERS},
                                   leg_slew_excess_max=0.0)
        node._log_can_bus_edges(hb(cbl.HEALTH_OK))
        assert got == []
        node._latest_can_errors = ce(bit1_cnt=50)
        node._log_can_bus_edges(hb(cbl.HEALTH_BUS_OFF))
        node._log_can_bus_edges(hb(cbl.HEALTH_OK, count=1, leg=4, flags=0x2))
        levels = [l for l, _ in got]
        assert levels[0] == 'error' and 'OK -> BUS_OFF' in got[0][1]
        assert any('count 0 -> 1' in t and 'leg 4' in t for _, t in got)
        assert any('deferred Stow is pending' in t for _, t in got)
        assert any('recovered to OK' in t for _, t in got)
    finally:
        _teardown(teensy, client, node)


# ── FW 57 (U7a): the sustained BUS_OFF rule, the safety counters, the ladder state ──

def test_fatal_text_for_a_sustained_episode_names_age_and_entries():
    t = cbl.fatal_can_text(bus_off_sustained=True, can_bus_down=False, axis_label='leg unknown',
                           silent_ms=0, trip_count=0, ce=ce(), episode_open_ms=63,
                           episode_max_ms=71, entries=9, episodes_sustained=2)
    assert 'sustained BUS_OFF episode' in t and 'open 63 ms' in t and 'longest 71 ms' in t
    assert '9 entries' in t and '2 sustained episodes' in t and t.startswith('Fatal CAN bus issue.')


def test_there_is_no_way_to_ask_for_an_instantaneous_bus_off_fatal_text():
    import inspect
    assert 'bus_off' not in inspect.signature(cbl.fatal_can_text).parameters
    assert 'bus_off_sustained' in inspect.signature(cbl.fatal_can_text).parameters


def test_busoff_sustain_flag_or_counter_rise_only():
    b = cbl.BusOffSustain(hold_s=2.0)
    assert b.update(0.0, 0, 0) is False                 # baseline
    assert b.update(0.1, 0, 0) is False                 # an isolated instantaneous sample is not an input
    assert b.update(0.2, 1 << 28, 0) is True            # the flag
    assert b.update(0.3, 0, 0) is False                 # flag gone, no rise
    assert b.update(0.4, 0, 1) is True                  # counter rose (flag already cleared)
    assert b.update(1.0, 0, 1) is True                  # held for 2 s
    assert b.update(2.5, 0, 1) is False


def test_busoff_sustain_history_at_connect_and_reboot_are_not_a_rise():
    b = cbl.BusOffSustain()
    assert b.update(0.0, 0, 5) is False                 # 5 episodes before the host connected
    assert b.update(1.0, 0, 2) is False                 # bridge rebooted: counter went down
    assert b.update(1.1, 0, 3) is True                  # a real rise after the reboot


def test_instantaneous_bus_off_line_says_it_did_not_reach_the_50ms_rule():
    tr = cbl.BusHealthTracker()
    tr.update(0.0, cbl.HEALTH_OK, ce())
    (lvl, txt), = tr.update(1.0, cbl.HEALTH_BUS_OFF, ce(bit1_cnt=3))
    assert lvl == 'error' and 'did not reach the 50 ms sustained-episode rule' in txt
    assert 'not a Fault' in txt
    tr2 = cbl.BusHealthTracker()
    tr2.update(0.0, cbl.HEALTH_OK, ce())
    (lvl, txt), = tr2.update(1.0, cbl.HEALTH_BUS_OFF, ce(), True)
    assert 'did not reach' not in txt and 'Fault' in txt


def _hb(**kw):
    base = dict(ladder_phase=0, ladder_owned_mask=0, ladder_holding_mask=0, flags=0,
                leg_slew_excess_max=0.0, **{a: 0 for a, _, _ in cbl.SAFETY_COUNTERS})
    base.update(kw)
    return SimpleNamespace(**base)


def test_safety_counters_quiet_then_one_line_per_rise_with_level_and_delta():
    w = cbl.SafetyCounterWatch(throttle_s=2.0)
    assert w.update(0.0, _hb(leg_slew_clamps=4)) == ()  # baseline
    assert w.update(0.1, _hb(leg_slew_clamps=4)) == ()
    got = w.update(1.0, _hb(leg_slew_clamps=7, leg_slew_excess_max=0.0123, ladder_tx_fail=1,
                            stream_suppressed_ticks=40, txq_jb_overwrites=2, arm_refused_ladder=1,
                            leg_tx_refused=3, lane_start_refused=1))
    byname = {t.split('counter: ')[1].split(' +')[0]: (l, t) for l, t in got}
    assert len(got) == 7
    lv = {k: v[0] for k, v in byname.items()}
    assert lv['ladder sends whose result was ignored (not on the wire)'] == 'error'
    assert lv['stream ticks suppressed while Armed (a ladder owns a Leg)'] == 'error'
    assert lv['Leg stream slew clamps (position choke)'] == 'warning'
    slew = byname['Leg stream slew clamps (position choke)'][1]
    assert '+3 (total 7 since boot)' in slew and '0.0123 rev' in slew


def test_safety_counters_are_throttled_and_the_delta_accumulates():
    w = cbl.SafetyCounterWatch(throttle_s=2.0)
    w.update(0.0, _hb())
    assert len(w.update(1.0, _hb(leg_slew_clamps=1))) == 1
    assert w.update(1.5, _hb(leg_slew_clamps=5)) == ()  # inside the window: not consumed
    (lvl, txt), = w.update(3.5, _hb(leg_slew_clamps=9))
    assert '+8 (total 9' in txt                          # 1 -> 9, nothing lost to the throttle


def test_safety_counter_reboot_reports_the_current_value():
    w = cbl.SafetyCounterWatch(throttle_s=0.0)
    w.update(0.0, _hb(txq_jb_overwrites=50))
    (lvl, txt), = w.update(1.0, _hb(txq_jb_overwrites=3))
    assert '+3 (total 3' in txt


def test_ladder_state_transitions_at_info():
    HF_ACT = 1 << 23
    w = cbl.LadderStateWatch()
    assert w.update(0.0, 0, 0, 0, 0) == ()
    assert w.update(0.1, 0, 0, 0, 0) == ()
    (lvl, txt), = w.update(1.0, HF_ACT, 1, 0x7F, 0)
    assert lvl == 'info' and 'ACTIVATE started' in txt and 'Leg 0' in txt and 'Hand' in txt
    assert w.update(1.1, HF_ACT, 1, 0x7F, 0) == ()
    (lvl, txt), = w.update(2.0, HF_ACT, 3, 0x40, 0x40)
    assert 'phase 1 -> 3' in txt and 'holding [Hand]' in txt
    (lvl, txt), = w.update(4.5, 0, 0, 0, 0)
    assert lvl == 'info' and 'ACTIVATE ended after 3.50 s' in txt


# ── FW 57: the bus role map ────────────────────────────────────────────────────
def _ident(j, b, w):
    return SimpleNamespace(fw_version=57, protocol_version=16,
                           ctrl_jugglebot=j, ctrl_ball_butler=b, ctrl_wave_camera=w)


def test_expected_role_map_is_the_live_table():
    # protocol_config.yaml can_bus.bridge_roles, 2026-12-08 (BUG-193: back on CAN2).
    assert cbl.expected_role_map() == {'jugglebot': 2, 'ball_butler': 1, 'wave_camera': 3}


def test_role_map_decode_and_log_line():
    m = cbl.role_map_from_identity(_ident(1, 2, 3))
    assert m == {'jugglebot': 1, 'ball_butler': 2, 'wave_camera': 3}
    assert cbl.role_map_line(m) == 'can-bridge bus roles: jugglebot=CAN1 ball_butler=CAN2 wave_camera=CAN3'
    # Not reported (zeros, or an identity without the fields) decodes to None.
    assert cbl.role_map_from_identity(_ident(0, 0, 0)) is None
    assert cbl.role_map_from_identity(SimpleNamespace(fw_version=56)) is None


def test_role_map_mismatch_text():
    exp = {'jugglebot': 1, 'ball_butler': 2, 'wave_camera': 3}
    assert cbl.role_map_mismatch(dict(exp), exp) is None
    assert cbl.role_map_mismatch(None, exp) is None
    why = cbl.role_map_mismatch({'jugglebot': 2, 'ball_butler': 1, 'wave_camera': 3}, exp)
    assert 'MISMATCH' in why and 'refuse to arm' in why
    assert 'jugglebot=CAN2' in why and 'jugglebot=CAN1' in why


def test_console_lines_use_the_reported_controller():
    try:
        cbl.set_reported_role_map({'jugglebot': 3, 'ball_butler': 1, 'wave_camera': 2})
        t = cbl.fatal_can_text(bus_off_sustained=True, can_bus_down=False, axis_label='leg unknown',
                               silent_ms=0, trip_count=0, ce=ce())
        assert 'Jugglebot core bus (CAN3)' in t and 'CAN3 counters:' in t
        tr = cbl.BusHealthTracker()
        lines = tr.update(0.0, 2, ce())
        assert lines and all('Jugglebot core bus (CAN3)' in str(x) for x in lines)
        cbl.set_reported_role_map({'jugglebot': 1, 'ball_butler': 2, 'wave_camera': 3})
        t = cbl.fatal_can_text(bus_off_sustained=True, can_bus_down=False, axis_label='leg unknown',
                               silent_ms=0, trip_count=0, ce=ce())
        assert 'Jugglebot core bus (CAN1)' in t and 'CAN1 counters:' in t
    finally:
        cbl.set_reported_role_map(None)
