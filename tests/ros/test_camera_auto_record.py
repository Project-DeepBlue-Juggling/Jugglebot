"""Record each Attempt: the pure policy (jugglebot.can.camera_auto_record).

One test per rule in the module docstring. Time is a plain float (the host's
monotonic seconds); the camera is a CameraView.
"""

from __future__ import annotations

from jugglebot.can import camera_auto_record as car

READY = car.CameraView(connected=True, camera_on=True)
RECORDING = car.CameraView(connected=True, camera_on=True, recording=True)


def _kinds(result):
    decisions, _logs = result
    return [d.kind for d in decisions]


def _logs(result, level=None):
    return [t for lv, t in result[1] if level is None or lv == level]


def _motion(p, now, cam=READY, pattern='columns'):
    return p.on_attempt_event(car.EVENT_MOTION_START, {'pattern': pattern}, now, cam)


def _end(p, now, pattern='columns', outcome='COMPLETED'):
    return p.on_attempt_event(car.EVENT_END, {'pattern': pattern, 'outcome': outcome},
                              now, READY)


def test_default_is_off_and_off_records_nothing():
    p = car.AutoRecordPolicy()
    assert p.enabled is False
    assert _kinds(_motion(p, 0.0)) == []
    assert p.state == car.IDLE


def test_starts_at_motion_start_and_stops_tail_s_after_the_end():
    p = car.AutoRecordPolicy(enabled=True)
    r = _motion(p, 10.0)
    assert _kinds(r) == [car.START] and r[0][0].label == 'columns'
    assert 'START for columns' in _logs(r, 'info')[0]
    assert _kinds(p.on_start_result(True, 'recording started', False)) == []
    assert _kinds(_end(p, 20.0)) == []
    assert p.state == car.TAIL
    assert _kinds(p.tick(20.0 + car.TAIL_S - 0.01)) == []
    r = p.tick(20.0 + car.TAIL_S)
    assert _kinds(r) == [car.STOP]
    assert r[0][0].label == 'columns (COMPLETED)'
    assert p.state == car.STOPPING
    send, logs = p.begin_stop()
    assert send is True
    assert 'STOP for columns (COMPLETED)' in [t for lv, t in logs if lv == 'info'][0]
    assert p.state == car.IDLE


def test_tail_is_two_seconds():
    assert car.TAIL_S == 2.0


def test_juggle_start_alone_does_not_start_a_take():
    p = car.AutoRecordPolicy(enabled=True)
    r = p.on_attempt_event('juggle_start', {'pattern': 'columns'}, 0.0, READY)
    assert _kinds(r) == [] and p.state == car.IDLE


def test_a_refusal_before_motion_records_nothing():
    p = car.AutoRecordPolicy(enabled=True)
    r = p.on_attempt_event(car.EVENT_REFUSED, {'pattern': 'columns'}, 0.0, READY)
    assert _kinds(r) == [] and p.state == car.IDLE
    assert _kinds(p.tick(100.0)) == []


def test_an_end_without_motion_records_nothing():
    p = car.AutoRecordPolicy(enabled=True)
    assert _kinds(_end(p, 0.0)) == []
    assert _kinds(p.tick(5.0)) == [] and p.state == car.IDLE


def test_a_second_goals_refusal_while_one_runs_does_not_end_the_take():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    p.on_attempt_event(car.EVENT_REFUSED, {'pattern': 'hop'}, 1.0, RECORDING)
    assert p.state == car.ACTIVE
    assert _kinds(p.tick(50.0)) == []


def test_a_refusal_after_moving_ends_the_take_with_the_tail():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    p.on_attempt_event(car.EVENT_REFUSED, {'pattern': 'columns', 'moved': '1'}, 1.0, READY)
    assert p.state == car.TAIL
    assert _kinds(p.tick(1.0 + car.TAIL_S)) == [car.STOP]


def test_motion_inside_the_tail_extends_the_take():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    _end(p, 5.0)
    r = _motion(p, 6.0, cam=RECORDING, pattern='hop')
    assert _kinds(r) == []                      # no stop, no restart
    assert 'extended' in _logs(r, 'info')[0]
    assert p.state == car.ACTIVE and p.stop_at is None
    assert _kinds(p.tick(5.0 + car.TAIL_S + 1.0)) == []
    _end(p, 10.0, pattern='hop')
    assert _kinds(p.tick(10.0 + car.TAIL_S)) == [car.STOP]


def test_motion_in_the_tail_after_the_camera_stopped_by_itself_starts_afresh():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    _end(p, 5.0)
    assert _kinds(_motion(p, 6.0, cam=READY)) == [car.START]
    assert p.state == car.ACTIVE


def test_a_manual_take_at_motion_start_is_left_alone_and_not_stopped():
    p = car.AutoRecordPolicy(enabled=True)
    r = _motion(p, 0.0, cam=RECORDING)
    assert _kinds(r) == [] and 'manual take' in _logs(r, 'info')[0]
    _end(p, 5.0)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == []


def test_a_manual_stop_during_an_auto_take_wins_and_is_not_restarted():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    p.on_manual(False)
    assert p.state == car.IDLE
    _end(p, 5.0)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == []
    # The next Attempt is recorded again.
    assert _kinds(_motion(p, 10.0)) == [car.START]


def test_a_manual_rec_during_the_tail_hands_the_take_to_the_operator():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    _end(p, 5.0)
    p.on_manual(True)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == []


def test_unticking_during_a_take_does_not_cut_it():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    p.set_enabled(False)
    assert _kinds(p.tick(1.0)) == [] and p.state == car.ACTIVE
    _end(p, 5.0)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == [car.STOP]
    assert _kinds(_motion(p, 10.0)) == []       # OFF: the next Attempt is not recorded


def test_unticked_motion_inside_the_tail_does_not_extend():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    _end(p, 5.0)
    p.set_enabled(False)
    assert _kinds(_motion(p, 6.0, cam=RECORDING)) == []
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == [car.STOP]


def test_camera_unavailable_skips_with_one_warning():
    for cam, why in ((car.CameraView(), 'not connected'),
                     (car.CameraView(connected=True), 'camera off'),
                     (car.CameraView(connected=True, camera_on=True, console_owns=True),
                      'console'),
                     (car.CameraView(connected=True, camera_on=True, fault_state=True), 'FAULT')):
        p = car.AutoRecordPolicy(enabled=True)
        r = _motion(p, 0.0, cam=cam)
        assert _kinds(r) == [] and p.state == car.IDLE
        warns = _logs(r, 'warn')
        assert len(warns) == 1 and why in warns[0]
        assert _kinds(_end(p, 1.0)) == [] and _kinds(p.tick(9.0)) == []


def test_a_failed_start_releases_and_warns():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    r = p.on_start_result(False, 'no WAVE_REC_EVENT', False)
    assert p.state == car.IDLE and len(_logs(r, 'warn')) == 1
    _end(p, 1.0)
    assert _kinds(p.tick(9.0)) == []
    assert p.enabled is True


def test_clip_missing_finishes_the_take_then_turns_auto_record_off_loudly():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    r = p.on_start_result(True, 'recording started, WARNING: CLIP_MISSING', True)
    warns = _logs(r, 'warn')
    assert len(warns) == 1 and 'CLIP_MISSING' in warns[0] and 'EDGE' in warns[0]
    assert p.warning == car.EDGE_MODE_WARNING
    assert p.state == car.ACTIVE                 # the take is not cut
    _end(p, 5.0)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == [car.STOP]
    send, logs = p.begin_stop()
    assert send is True and p.enabled is False
    assert any('CLIP_MISSING' in t for lv, t in logs if lv == 'warn')
    assert _kinds(_motion(p, 10.0)) == []        # no second inverted take
    assert p.snapshot()['warning'] == car.EDGE_MODE_WARNING
    p.set_enabled(True)                          # re-ticking clears the warning
    assert p.warning == '' and p.snapshot()['enabled'] == '1'


def test_a_take_with_no_end_is_capped():
    p = car.AutoRecordPolicy(enabled=True, max_take_s=30.0)
    _motion(p, 0.0)
    assert _kinds(p.tick(29.0)) == []
    assert _kinds(p.tick(30.0)) == [car.STOP]
    send, logs = p.begin_stop()
    assert send is True and [lv for lv, _ in logs] == ['warn']
    assert p.state == car.IDLE


def test_a_start_result_after_a_manual_takeover_is_ignored():
    p = car.AutoRecordPolicy(enabled=True)
    _motion(p, 0.0)
    p.on_manual(False)
    assert p.on_start_result(True, 'x', True) == ([], [])
    assert p.warning == '' and p.enabled is True


def test_unknown_event_names_are_ignored():
    p = car.AutoRecordPolicy(enabled=True)
    assert p.on_attempt_event('MAGAZINE_MISS', {}, 0.0, READY) == ([], [])
    assert p.on_attempt_event('something_new', {}, 0.0, READY) == ([], [])


# ── Ownership (owner, 2026-12-01): on the EDGE-only adapter every stop is a
#    toggle pulse, so once the take auto started has ended outside auto,
#    NOTHING more may be sent for that Attempt. ──────────────────────────────

LIVE = car.CameraView(connected=True, camera_on=True, recording=True,
                      recording_live=True, cmd_seq_echo=7)


def _owned(p, now=0.0):
    """motion start -> START acked with cmd_seq 7, recording_seq 3."""
    assert _kinds(_motion(p, now)) == [car.START]
    p.on_start_result(True, 'recording started', False, cmd_seq=7, rec_seq=3)
    p.on_rec_event('START', 7, 3)                # auto's own ack: kept
    assert p.owns_live_take()


def _nothing_sent_at_the_end(p):
    """The Attempt ends: no STOP now, after the tail, or ever for it."""
    assert _kinds(_end(p, 5.0)) == []
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == []
    assert _kinds(p.tick(5.0 + car.MAX_TAKE_S + 1.0)) == []
    assert p.begin_stop() == (False, [])
    assert p.state == car.IDLE


def test_case_a_manual_stop_mid_attempt_sends_nothing_at_its_end():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    r = p.on_manual(False)
    assert _kinds(r) == [] and 'ended outside auto' in _logs(r, 'info')[0]
    _nothing_sent_at_the_end(p)


def test_case_a_manual_stop_in_the_tail_sends_nothing():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    _end(p, 5.0)
    p.on_manual(False)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == [] and p.begin_stop() == (False, [])


def test_case_a_manual_stop_after_the_tick_but_before_the_send_wins():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    _end(p, 5.0)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == [car.STOP]
    p.on_manual(False)
    assert p.begin_stop() == (False, [])


def test_case_b_stop_event_not_from_auto_drops_ownership():
    for kind in ('STOP', 'AUTO_STOP'):
        p = car.AutoRecordPolicy(enabled=True)
        _owned(p)
        r = p.on_rec_event(kind, 9, 3)
        assert _kinds(r) == [] and kind in _logs(r, 'info')[0]
        _nothing_sent_at_the_end(p)


def test_case_b_a_start_for_another_take_drops_ownership():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    p.on_rec_event('START', 9, 4)
    _nothing_sent_at_the_end(p)


def test_case_b_refused_events_keep_ownership():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    p.on_rec_event('REFUSED', 7, 3)
    assert p.owns_live_take()


def test_case_b_heartbeat_no_longer_recording_drops_ownership():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    p.observe(LIVE)                              # confirmed: our take is live
    r = p.observe(car.CameraView(connected=True, camera_on=True, cmd_seq_echo=7))
    assert 'no longer RECORDING' in _logs(r, 'info')[0]
    _nothing_sent_at_the_end(p)


def test_case_b_heartbeat_with_another_cmd_seq_drops_ownership():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    p.observe(LIVE)
    p.observe(car.CameraView(connected=True, camera_on=True, recording=True,
                             recording_live=True, cmd_seq_echo=8))
    _nothing_sent_at_the_end(p)


def test_a_heartbeat_before_confirmation_or_from_a_lost_adapter_keeps_ownership():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    p.observe(car.CameraView(connected=True, camera_on=True, recording=True, cmd_seq_echo=6))
    assert p.owns_live_take()                    # STARTING, stale echo: not confirmed yet
    p.observe(LIVE)
    p.observe(car.CameraView())                  # disconnected: says nothing
    assert p.owns_live_take()
    _end(p, 5.0)
    assert _kinds(p.tick(5.0 + car.TAIL_S)) == [car.STOP] and p.begin_stop()[0] is True


def test_events_while_not_owning_are_ignored():
    p = car.AutoRecordPolicy(enabled=True)
    assert p.on_rec_event('STOP', 1, 1) == ([], [])
    assert p.observe(LIVE) == ([], [])


def test_after_a_drop_the_next_attempt_records_again():
    p = car.AutoRecordPolicy(enabled=True)
    _owned(p)
    p.on_rec_event('AUTO_STOP', 7, 3)
    _end(p, 5.0)
    assert _kinds(_motion(p, 10.0)) == [car.START]
