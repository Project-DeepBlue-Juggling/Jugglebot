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

Replay against the bags (scratchpad report iqcheck.md, 2026-12-12): the bad
Activate of 2026-12-11 18:44:40 trips Leg 0 2.07 s after the rise starts (it was
over from 0.07 s); six good rises on 2026-12-10/11 peak at 5.6 A on any Leg
with no sample over, so the 8 A floor is the margin that matters (the ratio
alone exceeds 3 routinely at 1 to 3 A).

Pure Python: no ROS, no clock, no I/O. The caller (teensy_bridge_node's
``_run_activate``) feeds it one sample per poll and enforces the outcome.

Stale or missing current. A sample is a dict {leg: |Iq| in A, or None}. None
(no Diagnostic yet, one older than the caller's freshness bound, a stale ODrive
heartbeat, a non-finite value) is UNKNOWN, and unknown is never read as healthy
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

# After the Legs reach the Active pose the check keeps watching the Platform at
# rest for one full persistence window, so a Leg whose current climbs only once
# the position loop's integrator takes the static load is still timed out. A
# run still pending at that moment is followed to its verdict, up to a second
# window. Derived from IQ_HOLD_S, not a new tunable.
HOLD_OBSERVE_S = IQ_HOLD_S
HOLD_OBSERVE_MAX_S = 2.0 * IQ_HOLD_S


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
