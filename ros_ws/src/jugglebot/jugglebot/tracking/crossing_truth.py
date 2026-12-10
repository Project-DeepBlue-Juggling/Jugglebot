"""The true Catch-plane crossing of one ball flight, from the Tracker's samples.

The teaching signal of the learned human Catch (I-LEARN-3): a human Throw's
true crossing, measured whether or not it was caught.  Mocap loses the ball
about 40 mm above the Catch plane and a ball that enters the Cup decelerates,
so the crossing is extrapolated: keep the samples of the free flight (stop at
the first DESCENDING sample under ``plane + cut_above_mm``), fit the last
``window_s`` of them with gravity fixed (vertical ``g``, horizontal
``gravity_xy_mmps2`` as the Tracker's Fit uses) and solve for the plane.

Gates (a gated result has ``reason`` set and is not to be learned from):

* ``SAMPLES``: fewer than ``min_samples`` samples in the window;
* ``NO_CROSSING``: the fitted path does not reach the plane;
* ``EXTRAP``: the crossing is more than ``max_extrap_ms`` after (or before)
  the last kept sample.

Method and numbers: the offline probe of 2026-12-06 (median extrapolation 9
ms on 2026-12-06, 5 ms on 2026-12-02; one Throw per Sitting at 148 or 166 ms,
which the 30 ms gate drops).  Pure Python (numpy), no ROS imports.
"""

from __future__ import annotations

import collections
import dataclasses
import math
from typing import Dict, List, Optional, Tuple

import numpy as np

__all__ = ['CrossingResult', 'CrossingTruth', 'FinishedTruth',
           'TruthCollector', 'G_MMPS2', 'NO_SAMPLES']

#: Vertical gravity (mm/s^2), the probe's value.
G_MMPS2 = 9810.0
#: A flight that ended with no raw sample at all (:class:`TruthCollector`).
NO_SAMPLES = 'NO_SAMPLES'


@dataclasses.dataclass(frozen=True)
class CrossingResult:
    """``xy`` (mm, the samples' frame) and ``t_s`` of the crossing,
    ``extrap_s`` from the last kept sample to it, ``n_window`` the samples
    fitted; ``reason`` '' when usable, else the gate's name."""

    xy: Tuple[float, float]
    t_s: float
    extrap_s: float
    n_window: int
    reason: str = ''

    @property
    def ok(self) -> bool:
        return self.reason == ''


class CrossingTruth:
    """Fed ``add(t, xyz)`` in time order for ONE flight; ``result()`` any
    time after.  Samples after the cut are ignored.  Only the last
    ``window_s`` of samples is kept (``result`` reads nothing older), so a
    Ball held above the plane for minutes costs a bounded window, not a
    list that grows at Mocap rate; ``len()`` is the count of every sample
    accepted, kept separately."""

    def __init__(self, plane_z_mm: float, gravity_xy_mmps2=(0.0, 0.0), *,
                 window_s: float = 0.15, cut_above_mm: float = 45.0,
                 min_samples: int = 20, max_extrap_ms: float = 30.0):
        self.plane_z_mm = float(plane_z_mm)
        self.gxy = np.asarray(gravity_xy_mmps2, dtype=float)[:2].copy()
        self.window_s = float(window_s)
        self.cut_above_mm = float(cut_above_mm)
        self.min_samples = int(min_samples)
        self.max_extrap_ms = float(max_extrap_ms)
        self._t: 'collections.deque[float]' = collections.deque()
        self._p: 'collections.deque[Tuple[float, float, float]]' = (
            collections.deque())
        self.n_total = 0
        self.cut = False

    def __len__(self) -> int:
        return self.n_total

    def add(self, t_s: float, xyz) -> None:
        if self.cut:
            return
        t = float(t_s)
        p = tuple(float(v) for v in xyz[:3])
        if not (math.isfinite(t) and all(math.isfinite(v) for v in p)):
            return
        if self._t and t <= self._t[-1]:
            return
        if (self._p and p[2] < self._p[-1][2]
                and p[2] < self.plane_z_mm + self.cut_above_mm):
            self.cut = True
            return
        self._t.append(t)
        self._p.append(p)
        self.n_total += 1
        # drop what `result`'s window (T >= T[-1] - window_s) never reads
        while self._t[0] < t - self.window_s:
            self._t.popleft()
            self._p.popleft()

    def result(self) -> Optional[CrossingResult]:
        """The crossing, or None with no samples at all."""
        if not self._t:
            return None
        T = np.asarray(self._t)
        P = np.asarray(self._p)
        m = T >= T[-1] - self.window_s
        n = int(m.sum())
        t0 = float(T[-1])
        if n < max(3, self.min_samples):
            return CrossingResult((float('nan'), float('nan')), float('nan'),
                                  float('nan'), n, 'SAMPLES')
        tau = T[m] - t0
        A = np.c_[np.ones_like(tau), tau]
        cz = np.linalg.lstsq(A, P[m, 2] + 0.5 * G_MMPS2 * tau ** 2,
                             rcond=None)[0]
        cx = np.linalg.lstsq(A, P[m, 0] - 0.5 * self.gxy[0] * tau ** 2,
                             rcond=None)[0]
        cy = np.linalg.lstsq(A, P[m, 1] - 0.5 * self.gxy[1] * tau ** 2,
                             rcond=None)[0]
        # z(tc) = cz0 + cz1 tc - G/2 tc^2 = plane: the descending root
        a, b, c = -0.5 * G_MMPS2, float(cz[1]), float(cz[0]) - self.plane_z_mm
        disc = b * b - 4.0 * a * c
        if not disc >= 0.0:
            return CrossingResult((float('nan'), float('nan')), float('nan'),
                                  float('nan'), n, 'NO_CROSSING')
        sq = math.sqrt(disc)
        roots = [r for r in ((-b + sq) / (2 * a), (-b - sq) / (2 * a))
                 if r > -0.2]
        if not roots:
            return CrossingResult((float('nan'), float('nan')), float('nan'),
                                  float('nan'), n, 'NO_CROSSING')
        tc = min(roots)
        x = cx[0] + cx[1] * tc + 0.5 * self.gxy[0] * tc * tc
        y = cy[0] + cy[1] * tc + 0.5 * self.gxy[1] * tc * tc
        reason = ''
        if abs(tc) * 1000.0 > self.max_extrap_ms:
            reason = 'EXTRAP'
        return CrossingResult((float(x), float(y)), t0 + tc, tc, n, reason)


@dataclasses.dataclass(frozen=True)
class FinishedTruth:
    """One flight's truth, handed out ONCE by :meth:`TruthCollector.step`:
    ``result`` None when the flight had no raw sample (``reason``
    :data:`NO_SAMPLES`); ``plane_z_mm`` the plane it was solved for;
    ``n_samples`` the raw samples kept; ``t_s`` the frame time it ended."""

    key: Tuple[int, int]
    result: Optional[CrossingResult]
    plane_z_mm: float
    n_samples: int
    t_s: float

    @property
    def reason(self) -> str:
        return NO_SAMPLES if self.result is None else self.result.reason


class TruthCollector:
    """The live truth of every human Throw the Tracker served (Unit 2 of the
    learned human Catch): one :class:`CrossingTruth` per ``(track_id,
    flight_seq)`` key, opened by :meth:`open` when the key's first event is
    published, fed the track's RAW matched marker each frame
    (:meth:`sample`), and finished ONCE by :meth:`step` when its samples end:

    * the cut (the first descending sample under plane + ``cut_above_mm``);
    * the track gone from ``live`` or on a later flight (``live[id] > seq``);
    * no new sample for ``timeout_s`` (Mocap lost the ball high).

    At most ``max_keys`` keys are open; opening one more finishes the oldest
    first.  Pure, no ROS; the Tracker node owns one and publishes what
    :meth:`step` returns."""

    def __init__(self, *, timeout_s: float = 0.3, max_keys: int = 8,
                 **truth_kw):
        self.timeout_s = float(timeout_s)
        self.max_keys = int(max_keys)
        self._kw = dict(truth_kw)
        self._open: Dict[Tuple[int, int], Tuple[CrossingTruth, float]] = {}
        self._last_t: Dict[Tuple[int, int], float] = {}
        self._overflow: List[FinishedTruth] = []

    def __contains__(self, key) -> bool:
        return tuple(key) in self._open

    @property
    def open_keys(self) -> List[Tuple[int, int]]:
        return list(self._open)

    def open(self, key, plane_z_mm: float, gravity_xy_mmps2, now_s: float
             ) -> None:
        """Start collecting ``key`` (idempotent)."""
        key = (int(key[0]), int(key[1]))
        if key in self._open:
            return
        if len(self._open) >= self.max_keys:
            oldest = next(iter(self._open))
            self._overflow.append(self._finish(oldest, now_s))
        self._open[key] = (CrossingTruth(plane_z_mm, gravity_xy_mmps2,
                                         **self._kw), float(plane_z_mm))
        self._last_t[key] = float(now_s)

    def sample(self, track_id: int, flight_seq: int, t_s: float, xyz
               ) -> None:
        """One raw matched marker of ``track_id`` on flight ``flight_seq``;
        ignored unless that key is open."""
        key = (int(track_id), int(flight_seq))
        entry = self._open.get(key)
        if entry is None:
            return
        entry[0].add(t_s, xyz)
        self._last_t[key] = float(t_s)

    def step(self, now_s: float, live) -> List[FinishedTruth]:
        """The keys whose samples ended by ``now_s``; ``live`` maps each
        track id still tracked to its current flight_seq."""
        out, self._overflow = self._overflow, []
        for key in list(self._open):
            truth = self._open[key][0]
            seq = live.get(key[0])
            if (truth.cut or seq is None or seq > key[1]
                    or now_s - self._last_t[key] > self.timeout_s):
                out.append(self._finish(key, now_s))
        return out

    def _finish(self, key, now_s: float) -> FinishedTruth:
        truth, plane = self._open.pop(key)
        self._last_t.pop(key, None)
        return FinishedTruth(key, truth.result(), plane, len(truth),
                             float(now_s))
