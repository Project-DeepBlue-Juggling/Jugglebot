"""jugglebot.bb_auto_calibrate: the once-per-Ball-Butler-boot calibration trigger
(owner decisions 2026-12-14). Pure module, no ROS."""
from __future__ import annotations

import pytest

from jugglebot import bb_auto_calibrate as m
from jugglebot.protocol_config import BallButlerStates as S

READY = dict(mocap_ready=True, mocap_detail='', service_ready=True, robot_fault=False)


def _step(a, now, **kw):
    args = dict(READY)
    args.update(kw)
    return a.step(now, **args)


def _booted_idle(a, first_state=S.IDLE):
    a.on_heartbeat(True, first_state)
    a.on_heartbeat(True, S.IDLE)


def _fire_and_accept(a, now):
    action, _, _ = _step(a, now)
    assert action == 'fire'
    a.on_dispatched(now)
    assert a.on_response(True, 'Calibrate command sent.', now + 0.1) is None


# ── the boot signal ─────────────────────────────────────────────────────


def test_nothing_owed_before_any_heartbeat():
    a = m.BbAutoCalibrate()
    assert _step(a, 0.0)[0] == 'none'


def test_bb_already_powered_at_launch_counts_as_a_boot():
    a = m.BbAutoCalibrate()
    cause, _ = a.on_heartbeat(True, S.IDLE)
    assert cause == 'BB connected'
    action, reason, _ = _step(a, 0.0)
    assert action == 'fire'
    assert reason == 'BB connected, mocap ready'


def test_reboot_through_boot_is_a_new_boot():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    _fire_and_accept(a, 0.0)
    a.on_heartbeat(True, S.CALIBRATING)
    a.on_heartbeat(True, S.IDLE)
    assert _step(a, 1.0)[0] == 'none'
    a.on_heartbeat(False, S.IDLE)            # power off: heartbeat lost
    cause, _ = a.on_heartbeat(True, S.BOOT)  # power on: homing
    assert cause == 'BB booted'
    assert _step(a, 2.0)[:2] == ('wait', 'Ball Butler in BOOT (homing its axes)')
    a.on_heartbeat(True, S.IDLE)
    assert _step(a, 3.0)[0] == 'fire'


def test_link_flicker_back_in_idle_is_not_a_boot():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    _fire_and_accept(a, 0.0)
    a.on_heartbeat(True, S.CALIBRATING)
    a.on_heartbeat(False, S.IDLE)
    cause, _ = a.on_heartbeat(True, S.IDLE)
    assert cause is None
    assert _step(a, 5.0)[0] == 'none'


def test_boot_held_across_heartbeats_counts_once():
    a = m.BbAutoCalibrate()
    a.on_heartbeat(True, S.BOOT)
    for _ in range(5):
        assert a.on_heartbeat(True, S.BOOT) == (None, None)
    assert a.boot_epoch == 1


# ── never during a goal ──────────────────────────────────────────────────


@pytest.mark.parametrize('busy_state', [S.TRACKING, S.THROWING, S.RELOADING,
                                        S.CHECKING_BALL, S.ERROR])
def test_waits_while_ball_butler_is_busy(busy_state):
    a = m.BbAutoCalibrate()
    a.on_heartbeat(True, busy_state)
    action, reason, _ = _step(a, 0.0)
    assert action == 'wait' and 'busy' in reason
    a.on_heartbeat(True, S.IDLE)
    assert _step(a, 0.1)[0] == 'fire'


def test_waits_for_the_end_of_a_juggle_goal():
    a = m.BbAutoCalibrate()
    a.on_attempt_event(m.ATTEMPT_START)
    _booted_idle(a, S.BOOT)
    assert _step(a, 0.0)[:2] == ('wait', 'a juggle goal is running')
    a.on_attempt_event('motion_start')
    assert _step(a, 0.1)[0] == 'wait'
    a.on_attempt_event(m.ATTEMPT_END)
    assert _step(a, 0.2)[0] == 'fire'


def test_waits_for_the_end_of_an_accuracy_session():
    a = m.BbAutoCalibrate()
    a.accuracy_active = True
    _booted_idle(a)
    assert _step(a, 0.0)[0] == 'wait'
    a.accuracy_active = False
    assert _step(a, 0.1)[0] == 'fire'


@pytest.mark.parametrize('kw, word', [
    (dict(mocap_ready=False, mocap_detail='QTM_STALE: x'), 'mocap not ready'),
    (dict(service_ready=False), 'service not available'),
    (dict(robot_fault=True), 'FAULT'),
])
def test_waits_for_mocap_service_and_fault(kw, word):
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    action, reason, _ = _step(a, 0.0, **kw)
    assert action == 'wait' and word in reason
    assert _step(a, 0.1)[0] == 'fire'


def test_switched_off_owes_nothing():
    a = m.BbAutoCalibrate(enabled=False)
    _booted_idle(a)
    assert _step(a, 0.0)[0] == 'none'


# ── the sweep and its outcome ────────────────────────────────────────────


def test_one_sweep_per_boot_and_its_result_is_reported():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    _fire_and_accept(a, 0.0)
    assert _step(a, 0.2)[0] == 'none'
    _, outcome = a.on_heartbeat(True, S.CALIBRATING)
    assert outcome[0] == m.STARTED
    a.on_heartbeat(True, S.IDLE)
    assert a.on_calibration_attempt(True, 'ok') == (m.SUCCEEDED, 'ok')
    assert a.on_calibration_attempt(True, 'again') is None
    assert _step(a, 60.0)[0] == 'none'


def test_heartbeat_may_beat_the_service_answer():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    assert _step(a, 0.0)[0] == 'fire'
    a.on_dispatched(0.0)
    _, outcome = a.on_heartbeat(True, S.CALIBRATING)
    assert outcome[0] == m.STARTED
    assert a.on_response(True, 'Calibrate command sent.', 0.1) is None
    assert _step(a, 20.0) == ('none', '', None)


def test_failed_sweep_does_not_retry_until_the_next_boot():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    _fire_and_accept(a, 0.0)
    a.on_heartbeat(True, S.CALIBRATING)
    a.on_heartbeat(True, S.IDLE)
    kind, text = a.on_calibration_attempt(False, 'too few frames')
    assert kind == m.FAILED and 'click Calibrate' in text
    for t in range(1, 100, 10):
        assert _step(a, float(t))[0] == 'none'
    a.on_heartbeat(True, S.BOOT)
    a.on_heartbeat(True, S.IDLE)
    assert _step(a, 200.0)[0] == 'fire'


def test_latched_result_at_subscription_is_ignored():
    a = m.BbAutoCalibrate()
    assert a.on_calibration_attempt(False, 'old') is None


def test_accepted_without_a_sweep_warns_and_does_not_retry():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    _fire_and_accept(a, 0.0)
    assert _step(a, 1.0)[2] is None
    _, _, outcome = _step(a, 0.1 + m.SWEEP_START_TIMEOUT_S + 0.1)
    assert outcome[0] == m.NO_SWEEP
    assert _step(a, 100.0)[0] == 'none'


def test_no_answer_consumes_the_boot():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    assert _step(a, 0.0)[0] == 'fire'
    a.on_dispatched(0.0)
    assert _step(a, 1.0)[0] == 'in_flight'
    _, _, outcome = _step(a, m.CALL_TIMEOUT_S + 1.0)
    assert outcome[0] == m.NO_SWEEP
    assert _step(a, 100.0)[0] == 'none'


def test_refusals_retry_spaced_then_give_up():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    t = 0.0
    kinds = []
    for _ in range(m.MAX_REFUSALS):
        assert _step(a, t)[0] == 'fire'
        a.on_dispatched(t)
        kinds.append(a.on_response(False, 'QTM_STALE: x', t + 0.1)[0])
        action, reason, _ = _step(a, t + 1.0)
        if kinds[-1] == m.REFUSED:
            assert (action, reason) == ('wait', 'spacing retries after a refusal')
        t += m.REFUSAL_RETRY_S + 0.5
    assert kinds == [m.REFUSED] * (m.MAX_REFUSALS - 1) + [m.GAVE_UP]
    assert _step(a, t + 100.0)[0] == 'none'
    a.on_heartbeat(True, S.BOOT)            # the next boot starts afresh
    a.on_heartbeat(True, S.IDLE)
    assert _step(a, t + 200.0)[0] == 'fire'


def test_manual_sweep_covers_the_boot():
    a = m.BbAutoCalibrate()
    a.on_heartbeat(True, S.IDLE)
    _step(a, 0.0, mocap_ready=False)
    _, outcome = a.on_heartbeat(True, S.CALIBRATING)
    assert outcome[0] == m.MANUAL
    a.on_heartbeat(True, S.IDLE)
    assert _step(a, 1.0)[0] == 'none'
    assert a.on_calibration_attempt(True, 'ok') is None   # not ours to report


def test_reboot_while_the_call_is_out_starts_afresh():
    a = m.BbAutoCalibrate()
    _booted_idle(a)
    assert _step(a, 0.0)[0] == 'fire'
    a.on_dispatched(0.0)
    a.on_heartbeat(True, S.BOOT)
    assert a.on_response(True, 'Calibrate command sent.', 0.5) is None
    a.on_heartbeat(True, S.IDLE)
    assert _step(a, 1.0)[0] == 'fire'
