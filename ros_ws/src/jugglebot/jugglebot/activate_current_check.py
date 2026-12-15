"""The Leg current check at Activate (BUG-174, owner decision 2026-12-12).

A drive whose commutation reference is wrong (its encoder slipped or lost
counts, so the motor's electrical angle is read with an offset) produces about
cos(error) of its torque per amp. At rest every Leg carries a share of the
Platform's static load, so one Leg drawing several times its neighbours'
current while they hold the same Platform is the signature. On 2026-12-11,
after a SPINOUT and a power cycle, Leg 0 Activated with about 80 electrical
degrees of error: it sat at its 20 A clamp for 8 s while Leg 1 held the same
Platform at 1.8 to 3.2 A, and nothing but the can-bridge Activate ladder's own
timeout ended it.

THE RULE (one invariant, I-ACT-1 in ARMING_CONTRACT.md): during an Activate of
the six Legs (the rise to, and a hold at rest at, the Active pose), if one Leg's
measured |Iq| is above ``IQ_RATIO`` times the median |Iq| of the other five AND
above ``IQ_FLOOR_A``, on every fresh sample for ``IQ_HOLD_S``, the Activate
fails and the Platform goes back to Stow; FAULT then holds until the operator's
clear_errors.

The three numbers are the owner's (2026-12-12) and live here, and only here, as
module constants: deliberately NOT launch parameters, so they cannot be changed
casually at a Sitting. Changing one is a code change with its own review.

Replay against the bags (2026-12-12): six good rises on 2026-12-10/11 peak at
5.6 A on any Leg with no sample over, so the 8 A floor is the margin that
matters (the ratio alone exceeds 3 routinely at 1 to 3 A). The bad Activate of
2026-12-11 18:44 trips Leg 0 about 2.05 s after it goes over, replayed by
Diagnostic ARRIVAL time through :func:`reading_iq_abs` (fixture
``tests/fixtures/activate_current/arrivals.csv``).

Pure Python: no ROS, no clock, no I/O. The caller (teensy_bridge_node's
``_run_activate``) feeds it one sample per poll and enforces the outcome.

Reading a Leg's current (:func:`reading_iq_abs`, logbook
2026-12-12-activate-current-check-could-not-see). The only carrier of a Leg's
measured Iq is the can-bridge's Diagnostic frame, and the firmware sends it ON
CHANGE (iq_setpoint moved more than 0.5 A, or the state, errors, temperature or
bus voltage changed) plus a forced refresh once a second per axis, which slips
to two seconds when its slot is missed (``telemetry.cpp``
``DIAG_FORCE_PERIOD_US``). A Leg at rest, or one pegged at its current clamp,
therefore sends about once a second. While the 100 Hz Telemetry stream is live
an unchanged cache means an unchanged setpoint, not an unknown one, so a
reading is accepted up to ``DIAG_FRESH_S`` (two refresh periods plus a margin)
old, and only while the stream is live. The first version of this check accepted 0.5 s, and at rest the six
Legs were then never known together: it could not trip on the robot.

Stale or missing current. A sample is a dict {leg: |Iq| in A, or None}. None
(no Diagnostic yet, one older than ``DIAG_FRESH_S``, the Telemetry stream not
live, a stale ODrive heartbeat, a non-finite value) is UNKNOWN, and unknown is never read as healthy
and never trips by itself:
  * a Leg whose own reading is unknown, or for which any of the other five is
    unknown (no median of five), neither advances to a trip nor resets its
    persistence timer on that sample: the timer HOLDS;
  * a trip needs a fresh sample that is itself over the rule, at least
    ``IQ_HOLD_S`` after the first over sample of an unbroken run, where only a
    fresh sample under the rule breaks the run;
  * the time spent with any Leg unknown is accumulated (``unknown_s``) so the
    caller can say the check could not see every Leg, instead of reporting a
    clean pass it did not observe.
"""

from __future__ import annotations

import math
from statistics import median
from typing import Dict, List, Mapping, Optional

# ── The owner's three numbers (2026-12-12). Not parameters: see the docstring. ──
IQ_RATIO = 3.0        # one Leg's |Iq| above this times the median of the other five
IQ_FLOOR_A = 8.0      # ... AND above this many amps
IQ_HOLD_S = 2.0       # ... on every fresh sample for this long

NUM_LEGS = 6

# The tag every trip reason starts with. The orchestrator matches on this
# constant (never on prose) to hold FAULT until clear_errors.
TRIP_TAG = 'LEG_CURRENT_IMBALANCE'

def firmware_trip_axes(failed: Mapping[int, str]) -> List[int]:
    """The Legs the can-bridge FIRMWARE named as ending the ladder (Diagnostic flags
    bit6 LEG_IQ_TRIP, FW 58): the ActivateMonitor reasons that start with TRIP_TAG.
    The other Legs' HELD / IDLE reasons are collateral and are not listed."""
    return sorted(int(a) for a, r in failed.items() if str(r).startswith(TRIP_TAG))


def firmware_trip_message(failed: Mapping[int, str],
                          host_reason: Optional[str] = None,
                          host_after_s: Optional[float] = None) -> Optional[str]:
    """ONE end name when the firmware ended the Activate on a Leg current trip, else None.

    Two checks watch the same rule and can fire together: the firmware at 2.0 s into its
    run, and this host check (an independent clock over a slower Diagnostic read) at about
    the same moment. The operator must get one name, LEG_CURRENT_IMBALANCE, with the
    FIRMWARE named as the party that ended the ladder (the Platform is already returning to
    Stow or held, by the firmware's own abort). The host's own verdict, if it also tripped,
    is a clause of the same line, never a second headline. Bit6 is the authority: it says
    the ladder ended; the host check stays the reporter for the rest-window case.
    """
    axes = firmware_trip_axes(failed)
    if not axes:
        return None
    which = "; ".join(f"axis {a}: {failed[a]}" for a in axes)
    msg = (f"activate FAILED by the Leg current check ({TRIP_TAG}): the can-bridge "
           f"FIRMWARE ended the ladder - {which}")
    if host_reason:
        after = f" after {host_after_s:.1f} s" if host_after_s is not None else ""
        msg += f" | the host check agrees{after}: {host_reason}"
    return msg


# After the Legs reach the Active pose the check keeps watching the Platform at
# rest for one full persistence window, so a Leg whose current climbs only once
# the position loop's integrator takes the static load is still timed out. A
# run still pending at that moment is followed to its verdict, up to a second
# window. Derived from IQ_HOLD_S, not a new tunable.
HOLD_OBSERVE_S = IQ_HOLD_S
HOLD_OBSERVE_MAX_S = 2.0 * IQ_HOLD_S

# ── Reading a Leg's |Iq|: plumbing, not one of the rule's numbers. ──
# The can-bridge's forced Diagnostic refresh period per axis:
# Teensy_code_canbridge/telemetry.cpp DIAG_FORCE_PERIOD_US = 1000000u (not in
# generated config; tests/ros/test_activate_current_check.py reads the .cpp so
# the two cannot drift). A slot missed by jitter slips one period, so the
# longest gap between two Diagnostics of a quiet Leg is two periods (measured
# on 2026-12-11: 2.00 to 2.02 s on every Leg).
FW_DIAG_REFRESH_S = 1.0
# Accept a Diagnostic up to two refresh periods plus 0.2 s of UDP and scheduling
# margin old (2.2 s). 1.1 s is not enough: good Activates still read 0.3 to
# 3.1 s unknown.
DIAG_FRESH_S = 2.0 * FW_DIAG_REFRESH_S + 0.2
# The 100 Hz Telemetry stream counts as live while its last frame is at most
# this old (20 frame periods). Without it a dead link would freeze the cache
# and read as current for DIAG_FRESH_S.
TELEMETRY_LIVE_S = 0.2
# A passing Activate whose check could not read all six Legs for longer than
# this says so as an ERROR ("BLIND"), not a WARN: log wording only, never a
# Fault. A quarter of the persistence window.
UNKNOWN_LOUD_S = IQ_HOLD_S / 4.0


def reading_iq_abs(iq_measured: float, diag_age_s: float, link_live: bool,
                   hb_stale: bool, fresh_s: Optional[float] = None
                   ) -> Optional[float]:
    """One Leg's |Iq| (A) from its cached Diagnostic, or None (unknown).

    ``diag_age_s``: now minus the frame's arrival. ``link_live``: the last
    Telemetry frame is at most ``TELEMETRY_LIVE_S`` old. ``fresh_s`` defaults
    to ``DIAG_FRESH_S``, read at call time. Unknown when the link is not live,
    the frame is older than ``fresh_s``, the drive's heartbeat is stale, or the
    value is not finite. Accepted risk: a change frame lost on UDP leaves the
    previous value cached until the next change or forced refresh (at most
    ``fresh_s``); a false trip would need that AND over 8 A AND over 3 times
    the median of five for 2.0 s.
    """
    bound = DIAG_FRESH_S if fresh_s is None else fresh_s
    if not link_live or hb_stale or diag_age_s > bound:
        return None
    iq = float(iq_measured)
    return abs(iq) if math.isfinite(iq) else None


def leg_over(iq_abs: Mapping[int, Optional[float]], leg: int) -> Optional[bool]:
    """The rule for one Leg on one sample: True (over), False (under) or None
    (unknown: its own or any other Leg's |Iq| is missing).

    ``iq_abs`` maps every Leg 0..5 to its |Iq| in A, or None when unknown.
    """
    own = iq_abs.get(leg)
    others = [iq_abs.get(j) for j in range(NUM_LEGS) if j != leg]
    if own is None or any(v is None for v in others):
        return None
    med = median(others)
    return own > IQ_RATIO * med and own > IQ_FLOOR_A


def trip_reason(leg: int, iq_a: float, median_a: float) -> str:
    """The one operator line for a trip (the FAULT cause line carries it)."""
    return (f'{TRIP_TAG}: Leg {leg} draws {iq_a:.1f} A against a median of '
            f'{median_a:.1f} A: its commutation reference is suspect; recalibrate '
            f'that drive (encoder offset calibration) before activating again')


class ActivateCurrentCheck:
    """The persistence timer around :func:`leg_over`, across the six Legs.

    Call :meth:`step` once per poll with a monotonic time and a sample. Once
    :attr:`tripped` it stays tripped (the first trip is the verdict) and further
    samples are ignored.
    """

    def __init__(self) -> None:
        self._run_start: Dict[int, Optional[float]] = {i: None for i in range(NUM_LEGS)}
        self._last_t: Optional[float] = None
        self.unknown_s = 0.0
        self.tripped = False
        self.trip_leg: Optional[int] = None
        self.trip_iq_a = 0.0
        self.trip_median_a = 0.0
        self.trip_after_s = 0.0
        self.max_over_s = 0.0

    @property
    def reason(self) -> str:
        """The trip reason, or '' when not tripped."""
        if not self.tripped:
            return ''
        return trip_reason(self.trip_leg, self.trip_iq_a, self.trip_median_a)

    @property
    def pending(self) -> bool:
        """True while some Leg is in an unbroken over run that has not tripped."""
        return not self.tripped and any(
            s is not None for s in self._run_start.values())

    def step(self, now_s: float, iq_abs: Mapping[int, Optional[float]]) -> bool:
        """Advance by one sample; returns :attr:`tripped`."""
        if self.tripped:
            return True
        sample: Dict[int, Optional[float]] = {}
        for i in range(NUM_LEGS):
            v = iq_abs.get(i)
            sample[i] = (abs(float(v)) if v is not None and math.isfinite(float(v))
                         else None)
        if self._last_t is not None and any(v is None for v in sample.values()):
            self.unknown_s += max(0.0, now_s - self._last_t)
        self._last_t = now_s
        for i in range(NUM_LEGS):
            verdict = leg_over(sample, i)
            if verdict is None:
                continue                      # unknown: the run HOLDS
            if not verdict:
                self._run_start[i] = None     # a fresh sample under the rule breaks the run
                continue
            if self._run_start[i] is None:
                self._run_start[i] = now_s
            run = now_s - self._run_start[i]
            self.max_over_s = max(self.max_over_s, run)
            if run >= IQ_HOLD_S:
                self.tripped = True
                self.trip_leg = i
                self.trip_iq_a = float(sample[i])
                self.trip_median_a = float(median(
                    [sample[j] for j in range(NUM_LEGS) if j != i]))
                self.trip_after_s = run
                return True
        return False


def over_legs(iq_abs: Mapping[int, Optional[float]]) -> List[int]:
    """The Legs over the rule on this one sample (diagnostics and tests)."""
    return [i for i in range(NUM_LEGS) if leg_over(iq_abs, i)]
