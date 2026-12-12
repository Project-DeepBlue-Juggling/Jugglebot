"""I-ACT-1, the Leg current check at Activate (BUG-174, owner decision
2026-12-12): the pure rule and its persistence timer
(``jugglebot/activate_current_check.py``). The bridge enforcement is in
``test_teensy_bridge_node_activate_current.py``; the FAULT hold in
``test_state_machine.py::TestActivateCurrentHold``.

The replay literals are measured |Iq| (A) for Legs 0..5 at 10 Hz from the
rosbags ``2026-12-11_18-36-50`` and ``2026-12-10_17-47-13`` (``/robot_state``
``motor_states[i].iq_measured``, the sample at or after each 0.1 s step from
the rise start, rounded to 0.1 A).
"""

from __future__ import annotations

import math

import pytest

from jugglebot import activate_current_check as icc
from jugglebot.activate_current_check import (
    ActivateCurrentCheck, IQ_FLOOR_A, IQ_HOLD_S, IQ_RATIO, TRIP_TAG, leg_over,
    over_legs,
)

# 2026-12-11 18:44:40.84 (+0.0 s = all six Closed-loop at Stow): Leg 0 with
# about 80 electrical degrees of commutation error. The rise took about 1.3 s.
BAD_2026_12_11 = [
    (0.1, 0.3, 0.1, 0.3, 0.0, 0.0), (19.9, 1.8, 3.6, 0.7, 3.3, 3.3),
    (19.9, 2.7, 2.3, 2.5, 2.0, 1.5), (19.9, 1.8, 2.6, 1.7, 3.3, 1.1),
    (19.9, 2.8, 2.6, 3.0, 1.6, 2.7), (19.9, 2.8, 1.9, 1.5, 2.8, 1.2),
    (19.9, 1.8, 4.3, 2.9, 1.7, 2.2), (19.9, 3.0, 2.3, 1.6, 2.1, 1.4),
    (19.9, 2.1, 4.1, 1.2, 2.0, 1.7), (19.9, 3.5, 3.2, 1.7, 1.7, 0.9),
    (19.9, 2.5, 1.3, 0.4, 1.4, 0.6), (19.9, 2.5, 1.7, 1.3, 1.4, 0.1),
    (10.8, 2.5, 1.7, 0.8, 1.4, 0.5), (11.9, 2.5, 1.7, 0.8, 1.4, 0.5),
    (13.4, 2.5, 1.7, 0.8, 1.4, 0.5), (14.4, 2.5, 1.7, 0.8, 1.4, 0.5),
    (15.6, 2.5, 1.1, 0.8, 1.4, 0.5), (17.0, 2.5, 1.1, 0.8, 1.4, 0.5),
    (18.0, 2.5, 1.1, 0.8, 1.4, 0.1), (19.4, 2.5, 1.1, 0.8, 1.4, 0.1),
    (20.0, 2.5, 1.1, 0.8, 1.4, 0.1), (20.0, 2.5, 0.6, 0.8, 1.1, 0.1),
    (20.0, 2.5, 0.6, 0.0, 1.1, 0.1), (20.0, 2.5, 0.6, 0.0, 1.1, 0.1),
    (20.0, 3.0, 0.6, 0.0, 1.1, 0.1), (20.0, 3.0, 0.6, 0.0, 1.1, 0.1),
]

# Good Activates: 2026-12-10 17:48:13.69 and 2026-12-11 18:47:07.64 (after the
# owner's recalibration of Leg 0): rise and 2.4 s of the hold.
GOOD_2026_12_10 = [
    (0.1, 0.0, 0.3, 0.2, 0.2, 0.0), (1.2, 1.9, 2.8, 1.2, 1.8, 2.3),
    (1.7, 2.4, 2.2, 1.6, 1.7, 1.9), (1.8, 3.7, 2.9, 1.5, 2.8, 1.7),
    (3.2, 2.3, 1.9, 1.0, 1.7, 1.5), (1.9, 3.3, 4.7, 1.2, 1.7, 2.4),
    (3.0, 1.7, 3.0, 2.1, 2.9, 1.6), (1.6, 4.1, 3.8, 2.2, 2.6, 2.0),
    (1.8, 1.7, 3.2, 1.6, 3.2, 2.5), (2.6, 2.8, 2.0, 2.0, 0.3, 0.2),
    (0.3, 0.8, 1.2, 1.2, 2.0, 1.1), (0.6, 1.9, 1.3, 0.5, 1.7, 0.4),
] + [(0.3, 2.0, 1.1, 0.3, 1.6, 0.7)] * 24
GOOD_2026_12_11 = [
    (2.6, 1.3, 3.1, 2.7, 1.9, 2.3), (2.8, 2.7, 2.0, 1.9, 2.9, 1.3),
    (1.9, 2.8, 2.2, 1.5, 2.3, 1.4), (2.6, 2.1, 3.0, 1.5, 2.6, 2.0),
    (1.4, 3.3, 3.0, 1.3, 1.8, 1.5), (2.8, 3.1, 3.0, 1.4, 2.1, 1.9),
    (2.7, 1.9, 4.3, 2.8, 1.7, 1.2), (2.4, 3.3, 2.0, 1.3, 3.1, 1.4),
    (1.7, 2.0, 3.9, 3.0, 2.0, 2.4), (1.7, 2.9, 3.0, 2.9, 0.5, 0.5),
    (0.9, 2.7, 1.9, 0.6, 1.3, 1.0), (0.9, 2.0, 1.6, 0.2, 1.4, 0.7),
] + [(1.0, 2.3, 1.6, 0.4, 1.5, 0.6)] * 24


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


def test_replay_2026_12_11_trips_leg_0_after_the_hold():
    check, t_trip = _replay(BAD_2026_12_11)
    assert check.tripped and check.trip_leg == 0
    # Over from the 0.1 s sample on, so the trip lands 2.0 s later.
    assert t_trip == pytest.approx(2.1)
    assert check.trip_after_s == pytest.approx(IQ_HOLD_S)
    assert check.reason.startswith(f'{TRIP_TAG}: Leg 0 draws ')
    assert 'against a median of' in check.reason
    assert 'recalibrate that drive (encoder offset calibration)' in check.reason


@pytest.mark.parametrize('rows', [GOOD_2026_12_10, GOOD_2026_12_11])
def test_replay_good_activates_never_trip(rows):
    check, _ = _replay(rows)
    assert not check.tripped and check.max_over_s == 0.0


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
    check, _ = _replay(BAD_2026_12_11)
    leg, iq = check.trip_leg, check.trip_iq_a
    check.step(100.0, _sample((1.0, 1.0, 1.0, 1.0, 1.0, 30.0)))
    assert (check.trip_leg, check.trip_iq_a) == (leg, iq)


def test_hold_observe_window_is_derived_from_the_hold():
    assert icc.HOLD_OBSERVE_S == IQ_HOLD_S
    assert icc.HOLD_OBSERVE_MAX_S == 2.0 * IQ_HOLD_S
