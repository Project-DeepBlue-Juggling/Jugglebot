"""I-ACT-1, the Leg current check at Activate (BUG-174, owner decision
2026-12-12): the pure rule and its persistence timer
(``jugglebot/activate_current_check.py``). The bridge enforcement is in
``test_teensy_bridge_node_activate_current.py``; the FAULT hold in
``test_state_machine.py::TestActivateCurrentHold``.

The replay fixture ``tests/fixtures/activate_current/arrivals.csv`` holds,
per Activate and Leg, the ARRIVAL time and |Iq| of each Diagnostic frame (see
``ARRIVAL_ACTIVATES``), so a replay sees the cache the bridge sees: a Leg at
rest or pegged at its clamp sends about once a second. The first fixtures
(10 Hz samples of ``/robot_state``'s held cache, every sample fed as fresh)
hid that, and with it the defect: under the first 0.5 s freshness bound the
check could not trip on the robot (logbook
2026-12-12-activate-current-check-could-not-see).
"""

from __future__ import annotations

import math
import re
from pathlib import Path

import pytest

from jugglebot import activate_current_check as icc
from jugglebot.activate_current_check import (
    ActivateCurrentCheck, IQ_FLOOR_A, IQ_HOLD_S, IQ_RATIO, TRIP_TAG, leg_over,
    over_legs,
)

# Re-cut 2026-12-12 from the bags 2026-12-11_18-36-50 and 2026-12-12_16-22-40.
# Arrival = the first /robot_state whose motor_states[i] Diagnostic tuple
# (state, iq_setpoint, iq_measured, temperatures, bus V and I, errors) changes:
# within about 10 ms of the frame, and it reproduces the launch log's "could not
# read all six Legs for 1.5 / 1.7 / 1.7 / 1.7 s" under the old bound. t is from
# the Activate start t0 (rounded to 10 ms, |Iq| to 0.1 A), with 3 s before t0
# to seed the cache, thinned to the last arrival per Leg per 50 ms poll cell
# (exact for the replay grid below). id -> (t0 local, replay span s, verdict).
ARRIVAL_ACTIVATES = {
    # Leg 0 with about 80 electrical degrees of commutation error; it pegs at
    # its 20 A clamp at +1.43 s and its frames then come only at the refresh.
    'bad_1211_1844': ('2026-12-11 18:44:39.500', 15.5, 'trip'),
    'good_1211_1837': ('2026-12-11 18:37:40.336', 3.3, 'pass'),
    'good_1211_1847': ('2026-12-11 18:47:07.544', 3.3, 'pass'),
    'good_1212_1622': ('2026-12-12 16:22:58.892', 3.2, 'pass'),
    'good_1212_1623': ('2026-12-12 16:23:06.814', 3.3, 'pass'),
    'good_1212_1625': ('2026-12-12 16:25:10.877', 3.3, 'pass'),
    'good_1212_1628': ('2026-12-12 16:28:32.962', 3.2, 'pass'),
}
GOOD = [k for k, v in ARRIVAL_ACTIVATES.items() if v[2] == 'pass']
_FIXTURE = (Path(__file__).resolve().parents[1] / 'fixtures' / 'activate_current'
            / 'arrivals.csv')
_FW_TELEMETRY_CPP = (Path(__file__).resolve().parents[2] / 'ros_ws' / 'src'
                     / 'jugglebot' / 'Teensy_code_canbridge' / 'telemetry.cpp')


def _arrivals():
    out = {}
    for line in _FIXTURE.read_text().splitlines():
        if not line or line.startswith('#'):
            continue
        aid, leg, pairs = line.split(',', 2)
        out.setdefault(aid, {})[int(leg)] = [
            tuple(float(x) for x in pr.split(':')) for pr in pairs.split()]
    return out


ARRIVALS = _arrivals()


def _replay_arrivals(aid, fresh_s, dt=0.05):
    """The bridge's 50 ms poll over the recorded arrivals: each poll reads
    every Leg's latest Diagnostic through ``reading_iq_abs`` (the link live
    throughout: /robot_state was publishing). Returns (check, t_trip)."""
    end_s = ARRIVAL_ACTIVATES[aid][1]
    legs = ARRIVALS[aid]
    check = ActivateCurrentCheck()
    for k in range(int(round(end_s / dt)) + 1):
        t = round(k * dt, 6)
        sample = {}
        for i in range(6):
            seen = [a for a in legs[i] if a[0] <= t + 1e-9]
            sample[i] = (icc.reading_iq_abs(seen[-1][1], t - seen[-1][0], True,
                                            False, fresh_s=fresh_s)
                         if seen else None)
        if check.step(t, sample):
            return check, t
    return check, None


def _sample(row):
    return {i: v for i, v in enumerate(row)}


def _replay(rows, dt=0.1, check=None):
    check = check or ActivateCurrentCheck()
    for k, row in enumerate(rows):
        if check.step(k * dt, _sample(row)):
            return check, k * dt
    return check, None


def test_the_owner_numbers_are_module_constants():
    assert (IQ_RATIO, IQ_FLOOR_A, IQ_HOLD_S) == (3.0, 8.0, 2.0)


def test_fixture_covers_seven_activates_and_every_leg():
    assert set(ARRIVALS) == set(ARRIVAL_ACTIVATES)
    assert all(sorted(ARRIVALS[a]) == list(range(6)) for a in ARRIVALS)


def test_replay_2026_12_11_old_half_second_bound_could_not_trip():
    """THE DEFECT, pinned: under the first freshness bound (0.5 s) the real
    fault of 2026-12-11 never trips. Leg 0's frames stop once it pegs at the
    clamp, every quiet Leg reads unknown 0.5 s after its last frame, and the
    six are never known together at rest: the over run reaches 1.45 s and
    the ladder's return (Leg 0 at 7.9 A, under the floor) breaks it."""
    check, t_trip = _replay_arrivals('bad_1211_1844', fresh_s=0.5)
    assert not check.tripped and t_trip is None
    assert check.max_over_s < IQ_HOLD_S
    assert check.unknown_s > 10.0


def test_replay_2026_12_11_trips_leg_0_with_the_firmware_refresh_bound():
    """The real fault of 2026-12-11 trips Leg 0 one persistence window after
    it goes over (2.00 s on this 50 ms grid; t0 + 3.45 s, 18:44:42.95), with
    Leg 0 still at the clamp, long before the ladder's return at t0 + 11.2 s."""
    check, t_trip = _replay_arrivals('bad_1211_1844', fresh_s=None)
    assert check.tripped and check.trip_leg == 0
    assert IQ_HOLD_S <= check.trip_after_s <= IQ_HOLD_S + 0.1
    assert t_trip == pytest.approx(3.45, abs=0.11)
    assert check.trip_iq_a > 19.0
    assert check.unknown_s == 0.0
    assert check.reason.startswith(f'{TRIP_TAG}: Leg 0 draws ')
    assert 'against a median of' in check.reason
    assert 'recalibrate that drive (encoder offset calibration)' in check.reason


@pytest.mark.parametrize('aid', GOOD)
def test_replay_good_activates_never_trip_and_see_every_leg(aid):
    check, _ = _replay_arrivals(aid, fresh_s=None)
    assert not check.tripped and check.max_over_s == 0.0
    assert check.unknown_s == 0.0


@pytest.mark.parametrize('aid', [a for a in GOOD if a.startswith('good_1212')])
def test_replay_2026_12_12_old_bound_was_blind_as_the_launch_log_said(aid):
    """The launch log of 2026-12-12 printed 1.5 to 1.7 s unknown on all four."""
    check, _ = _replay_arrivals(aid, fresh_s=0.5)
    assert 1.3 <= check.unknown_s <= 2.0


def test_the_freshness_bound_is_derived_from_the_firmware_refresh():
    """The bound must cover a quiet Leg's longest gap: two forced-refresh
    periods (a missed slot slips one). The period is read from the firmware
    source so the two cannot drift."""
    m = re.search(r'DIAG_FORCE_PERIOD_US\s*=\s*(\d+)u?;', _FW_TELEMETRY_CPP.read_text())
    assert m, 'DIAG_FORCE_PERIOD_US not found in telemetry.cpp'
    assert icc.FW_DIAG_REFRESH_S == int(m.group(1)) / 1e6
    assert 2.0 * icc.FW_DIAG_REFRESH_S < icc.DIAG_FRESH_S <= 2.5 * icc.FW_DIAG_REFRESH_S
    assert icc.TELEMETRY_LIVE_S < icc.DIAG_FRESH_S
    assert icc.UNKNOWN_LOUD_S == IQ_HOLD_S / 4.0


def test_reading_is_unknown_on_a_dead_link_a_stale_heartbeat_or_an_old_frame():
    r = icc.reading_iq_abs
    assert r(-2.5, 1.9, True, False) == 2.5
    assert r(-2.5, icc.DIAG_FRESH_S, True, False) == 2.5
    assert r(-2.5, icc.DIAG_FRESH_S + 0.01, True, False) is None
    assert r(-2.5, 0.0, False, False) is None          # the Telemetry stream is not live
    assert r(-2.5, 0.0, True, True) is None            # stale ODrive heartbeat
    assert r(math.nan, 0.0, True, False) is None
    assert r(-2.5, 0.6, True, False, fresh_s=0.5) is None


def test_even_load_never_trips():
    check, _ = _replay([(9.0, 9.5, 8.8, 9.2, 9.1, 9.4)] * 40)
    assert not check.tripped


def test_a_spike_shorter_than_the_hold_does_not_trip():
    spike = [(15.0, 1.0, 1.0, 1.0, 1.0, 1.0)] * 19      # 1.8 s over
    calm = [(1.0, 1.0, 1.0, 1.0, 1.0, 1.0)]
    check, _ = _replay((spike + calm) * 3)
    assert not check.tripped
    assert check.max_over_s == pytest.approx(1.8)


def test_near_zero_median_with_the_leg_under_the_floor_does_not_trip():
    """Ratio is enormous (7.9 / 0.05) but the Leg is under 8 A."""
    row = (7.9, 0.05, 0.0, 0.1, 0.0, 0.05)
    assert leg_over(_sample(row), 0) is False
    check, _ = _replay([row] * 40)
    assert not check.tripped


def test_floor_and_ratio_are_both_strict():
    assert leg_over(_sample((8.0, 1.0, 1.0, 1.0, 1.0, 1.0)), 0) is False
    assert leg_over(_sample((9.0, 3.0, 3.0, 3.0, 3.0, 3.0)), 0) is False
    assert leg_over(_sample((9.1, 3.0, 3.0, 3.0, 3.0, 3.0)), 0) is True
    assert over_legs(_sample((1.0, 1.0, 1.0, 12.0, 1.0, 1.0))) == [3]


def test_unknown_current_never_trips_by_itself():
    check = ActivateCurrentCheck()
    for k in range(60):
        check.step(k * 0.1, {i: None for i in range(6)})
    assert not check.tripped and check.unknown_s == pytest.approx(5.9)
    # Non-finite and missing keys are unknown too.
    assert leg_over({0: math.nan, 1: 1.0}, 0) is None
    check2 = ActivateCurrentCheck()
    check2.step(0.0, {0: math.inf, 1: 1, 2: 1, 3: 1, 4: 1, 5: 1})
    assert not check2.tripped


def test_unknown_current_is_never_read_as_healthy():
    """An unknown sample holds the run (it does not reset it): over, then
    stale for 1.5 s, then over again trips at 2.0 s from the first over."""
    over = _sample((20.0, 1.0, 1.0, 1.0, 1.0, 1.0))
    stale_other = {**over, 3: None}                      # no median of five
    check = ActivateCurrentCheck()
    t = 0.0
    check.step(t, over)
    for _ in range(15):
        t += 0.1
        assert not check.step(t, stale_other)
    t += 0.5
    assert check.step(t, over)                          # 2.0 s after the first over
    assert check.trip_leg == 0


def test_a_fresh_under_sample_breaks_the_run():
    check = ActivateCurrentCheck()
    check.step(0.0, _sample((20.0, 1.0, 1.0, 1.0, 1.0, 1.0)))
    check.step(1.9, _sample((20.0, 1.0, 1.0, 1.0, 1.0, 1.0)))
    check.step(1.95, _sample((2.0, 1.0, 1.0, 1.0, 1.0, 1.0)))
    assert not check.step(2.5, _sample((20.0, 1.0, 1.0, 1.0, 1.0, 1.0)))
    assert check.pending


def test_the_first_trip_is_the_verdict():
    check, _ = _replay_arrivals('bad_1211_1844', fresh_s=None)
    leg, iq = check.trip_leg, check.trip_iq_a
    check.step(100.0, _sample((1.0, 1.0, 1.0, 1.0, 1.0, 30.0)))
    assert (check.trip_leg, check.trip_iq_a) == (leg, iq)


def test_hold_observe_window_is_derived_from_the_hold():
    assert icc.HOLD_OBSERVE_S == IQ_HOLD_S
    assert icc.HOLD_OBSERVE_MAX_S == 2.0 * IQ_HOLD_S
