"""Gravity-fixed batch least-squares fit of one ball's free-flight — pure Python.

Why this exists (measured 2026-09-17, two sittings, 37 throws): the tracker's
`landing_time` — the Kalman filter's state extrapolated through
`predict_landing_state` — runs late against the physical flight, and the
lateness GROWS through the descent (0.06-0.10 s late near the apex, 0.10-0.20 s
late at the last in-flight sample). A recursive filter is the wrong tool for a
quantity gravity fixes exactly: with g known, a flight is TWO numbers per axis
(position and velocity at some reference time), and a batch least-squares fit
over the free-flight samples recovers the plane crossing to a few ms from
~20 samples. See `matcher.BallTracker` for how one `FlightFit` per CONFIRMED
ball is wired in alongside (not instead of) the Kalman filter — the KF still
owns the published position/velocity; only the LANDING estimate changes.

No ROS2 dependency, so this can be tested standalone and reached from
`tools/probes/tracker_bag_replay.py` without importing rclpy.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .ballistics import GRAVITY_MMPS2, predict_landing_state


@dataclass
class FitResult:
    """One gravity-fixed fit of a ball's free flight, evaluated at `t_ref`."""
    pos_ref: np.ndarray   # [x, y, z] mm at t_ref
    vel_ref: np.ndarray   # [vx, vy, vz] mm/s at t_ref
    t_ref: float          # absolute seconds (the fit's reference instant)
    n: int                # surviving sample count after outlier rejection
    rms_mm: float         # 3D residual RMS over the surviving samples
    span_s: float = 0.0   # time span of the surviving samples


class FlightFit:
    """Accumulates raw `(t, pos)` samples for ONE ball's free flight and
    produces, on demand, a gravity-fixed least-squares fit:

        x = x0 + vx*tau + gx*tau^2/2
        y = y0 + vy*tau + gy*tau^2/2
        z = z0 + vz*tau - g*tau^2/2      (tau = t - t_ref)

    (gx, gy) = `gravity_xy_mmps2`, gravity's horizontal part in the Mocap
    world frame the fit works in (FEAT-27, 2026-11-26). That frame is tilted
    0.55 deg from gravity: 1,139 free flights over six Sittings measured
    (+43, +83) mm/s^2, which with (0, 0) put the landing (-8, -21) mm off
    (Robot frame) for an early fit and (-3, -11) mm for the final one
    (`temp/probes/feat27-gravity/`). The default (0, 0) is the pre-FEAT-27
    fit bit for bit; the value comes from `ball_tracking.
    gravity_world_xy_mmps2` through `matcher.BallTracker`.

    Admission rules applied in `add()` (see there for the reasoning):
      1. samples strictly before the ball's announced `throw_time` are
         dropped — they ride the cup, not free flight.
      2. samples at or below `landing_z + freeze_above_plane_mm` are dropped
         on BOTH legs of the flight. Descending: the cup catches the ball
         well above the landing plane (marker ~1000-1010 mm on 2026-09-17,
         plane 830), and in-cup deceleration samples are exactly what drags
         a recursive estimate late. Ascending: the announced `throw_time`
         precedes the physical release by 5-55 ms (the ball is still being
         PUSHED at > g by the cup — 2026-09-17, both sittings), and those
         pushed samples bias the fitted launch speed low, i.e. the crossing
         EARLY; the first bag validation measured -53 ms at the catch
         dispatch instant with ascending samples admitted from the release.
         The floor is the same on both legs because the cup is: the ball
         leaves it and re-enters it at the same height band.

    `fit()` then applies a robust two-pass residual gate on top: any sample
    whose 3D residual against the current fit exceeds `residual_mm` is
    dropped and the fit re-run once. A fit is valid only with at least
    `min_samples` surviving samples spanning at least `min_span_s`.

    One fit holds ONE flight. An announced ball gets that by construction (a
    new ball id, so a new fit, per throw). A human-thrown ball does not: the
    tracker keeps one ball through catch and re-throw, so its fit would
    otherwise pool every flight's samples, and the stale flight dominated the
    fit. On the 2026-11-02 human-throw bags (`tools/probes/human_throw_bench.py`), a fit
    with samples from the ball's previous flight gave a usable landing at the
    0.3 s deadline for 5 of 34 throws, a clean fit for 56 of 57. Pass
    `new_flight_rise_mm` to segment: the flight CLOSES when a sample is at
    least that far below the freeze floor (back in a hand: a margin so marker
    jitter at the floor can't close it), and a NEW flight starts, clearing
    the samples, when the ball then rises that far above its lowest point
    since. The old fit stays readable while the ball is in the hand, as an
    announced ball's frozen fit does after the catch. None (the default)
    keeps the pre-2026-11-03 behaviour exactly.
    """

    def __init__(
        self,
        throw_time: float,
        landing_z: float,
        min_samples: int = 12,
        residual_mm: float = 12.0,
        freeze_above_plane_mm: float = 250.0,
        min_span_s: float = 0.050,
        max_samples: int = 400,
        new_flight_rise_mm: Optional[float] = None,
        gravity_xy_mmps2: Tuple[float, float] = (0.0, 0.0),
    ):
        self.throw_time = float(throw_time)
        self.landing_z = float(landing_z)
        self.min_samples = int(min_samples)
        self.residual_mm = float(residual_mm)
        self.freeze_floor_z = float(landing_z) + float(freeze_above_plane_mm)
        self.min_span_s = float(min_span_s)
        self.max_samples = int(max_samples)
        self.new_flight_rise_mm = (None if new_flight_rise_mm is None
                                   else float(new_flight_rise_mm))
        #: Gravity's horizontal part (gx, gy), mm/s^2, Mocap world frame (see
        #: the class doc). Read at every `fit()` / `landing()`, so the owner
        #: (`BallTracker.set_gravity_world_xy`) may change it between calls.
        self.gravity_xy_mmps2: Tuple[float, float] = (
            float(gravity_xy_mmps2[0]), float(gravity_xy_mmps2[1]))

        self._t: List[float] = []
        self._pos: List[np.ndarray] = []
        # Flight segmentation (only with `new_flight_rise_mm`): lowest z seen
        # since this flight closed, None while it is open.
        self._closed_min_z: Optional[float] = None

        # --- Human Throw event bookkeeping (PWAY-11 P1, 2026-11-18) ---
        # Read-only facts for human_throw_event.HumanThrowEventEmitter;
        # nothing here feeds fit() or landing().
        #: Index of the current flight on this fit: 0 for the first flight,
        #: +1 each time the segmentation above starts a new one. Only the
        #: segmentation path advances it (a plain reset() does not), so a
        #: (track id, flight_seq) pair names one flight exactly.
        self.flight_seq: int = 0
        #: Time of the current flight's first admitted sample (None until one).
        self.flight_start_t: Optional[float] = None
        #: |v| (mm/s) at the flight's start, set by the owner (the tracker):
        #: the promotion state for flight 0, the Kalman velocity at the first
        #: admitted sample for a later flight. None = not yet known.
        self.start_speed_mm_s: Optional[float] = None
        #: The same start state as a vector (mm/s, world frame, z up), set with
        #: `start_speed_mm_s` (BUG-199: the human Throw shape test reads its
        #: vertical and horizontal parts). None = not yet known.
        self.start_velocity_mm_s: Optional[np.ndarray] = None
        #: True from the moment a later flight begins until the owner has
        #: recorded its start speed (the tracker polls this after add()).
        self.start_speed_pending: bool = False
        # z of the latest sample seen after release (admitted or not).
        self._last_z: Optional[float] = None

    @property
    def frozen(self) -> bool:
        """True once the flight has samples and the ball is back at or below
        the freeze floor: no further sample can be admitted this flight, so
        the fit no longer changes."""
        return (len(self._t) > 0 and self._last_z is not None
                and self._last_z <= self.freeze_floor_z)

    @property
    def last_sample_t(self) -> Optional[float]:
        return self._t[-1] if self._t else None

    def reset(self, throw_time: Optional[float] = None) -> None:
        """Clear all accumulated samples — a fresh flight starts clean.

        Called by `matcher.BallTracker` when a ball is re-announced /
        re-thrown (a chained self-toss re-uses the same fit lifecycle: a new
        FlightFit is normally just created for the new track, but `reset` is
        exposed so a caller than wants to reuse one instance in place can, and
        the tracker uses it defensively at the CAUGHT -> IN_FLIGHT hook).
        """
        if throw_time is not None:
            self.throw_time = float(throw_time)
        self._t = []
        self._pos = []
        self._closed_min_z = None
        self.flight_start_t = None
        self._last_z = None

    def add(self, t: float, pos) -> None:
        """Feed one raw (unfiltered) marker sample.

        Silently drops samples that fail the admission rules — most frames of
        a flight are good data; the ones filtered out are pre-release or
        in-cup. Not an error path.
        """
        t = float(t)
        pos = np.asarray(pos, dtype=np.float64).reshape(3)

        if t < self.throw_time:
            return  # pre-release: still riding the cup/thrower

        z = float(pos[2])
        if self.new_flight_rise_mm is not None:
            self._segment(z)
        self._last_z = z
        if z <= self.freeze_floor_z:
            return  # in/near the cup: pushed on the way up, caught on the way down

        if not self._t:
            self.flight_start_t = t
        self._t.append(t)
        self._pos.append(pos)
        if len(self._t) > self.max_samples:
            self._t.pop(0)
            self._pos.pop(0)

    def _segment(self, z: float) -> None:
        """Close the flight on a landing, start a new one on the next rise
        (see the class doc). Called for every sample, admitted or not."""
        rise = self.new_flight_rise_mm
        if self._closed_min_z is None:
            if self._t and z <= self.freeze_floor_z - rise:
                self._closed_min_z = z
            return
        self._closed_min_z = min(self._closed_min_z, z)
        if z >= self._closed_min_z + rise:
            self.reset()
            self.flight_seq += 1
            self.start_speed_mm_s = None
            self.start_velocity_mm_s = None
            self.start_speed_pending = True

    def __len__(self) -> int:
        return len(self._t)

    def fit(self) -> Optional[FitResult]:
        """Gravity-fixed batch least-squares fit over the admitted samples.

        Returns None if fewer than `min_samples` samples survive (including
        after outlier rejection) or they don't span `min_span_s`.
        """
        if len(self._t) < self.min_samples:
            return None

        t_arr = np.asarray(self._t, dtype=np.float64)
        pos_arr = np.asarray(self._pos, dtype=np.float64)  # (N, 3)
        # t_ref = the MOST RECENT sample, not the first (found 2026-09-17
        # validating against real bags). A real ball has aerodynamic drag,
        # so a batch fit spanning the WHOLE flight from near-release (its
        # highest-speed, highest-drag-curvature point) is measurably biased
        # (~18 mm rms on a 0.4 s window in one bag) — algebraically that bias
        # doesn't change which parabola gets fitted, but it CAN put the
        # evaluated position at t_ref slightly on the wrong side of
        # `landing_z` when t_ref is far from most of the data (as the first
        # sample is once a flight has run for a while). `predict_landing_state`
        # then sees two positive roots (a spurious near-zero one plus the
        # real future one) and picks the SMALLEST — the spurious one — which
        # is exactly the "landing_time snaps to ~throw_time" failure this
        # fixes. Anchoring at the last sample keeps the evaluated position
        # solidly above the landing plane (the freeze rule guarantees the
        # last DESCENDING sample stays `freeze_above_plane_mm` above it), so
        # there is only ever one positive root to find.
        t_ref = float(t_arr[-1])

        gx, gy = self.gravity_xy_mmps2
        tilted = gx != 0.0 or gy != 0.0   # (0, 0): the pre-FEAT-27 arithmetic exactly
        mask = np.ones(len(t_arr), dtype=bool)
        result = None
        for _pass in range(2):
            idx = np.nonzero(mask)[0]
            if idx.size < self.min_samples:
                return None
            tau = t_arr[idx] - t_ref
            if (tau.max() - tau.min()) < self.min_span_s:
                return None

            A = np.vstack([np.ones_like(tau), tau]).T  # (n, 2)
            targets = pos_arr[idx].copy()
            targets[:, 2] = targets[:, 2] + 0.5 * GRAVITY_MMPS2 * tau ** 2
            if tilted:
                targets[:, 0] = targets[:, 0] - 0.5 * gx * tau ** 2
                targets[:, 1] = targets[:, 1] - 0.5 * gy * tau ** 2

            coeffs, *_ = np.linalg.lstsq(A, targets, rcond=None)  # (2, 3)
            pos0 = coeffs[0].copy()
            vel0 = coeffs[1].copy()

            pred = (pos0[None, :] + vel0[None, :] * tau[:, None])
            pred[:, 2] = pred[:, 2] - 0.5 * GRAVITY_MMPS2 * tau ** 2
            if tilted:
                pred[:, 0] = pred[:, 0] + 0.5 * gx * tau ** 2
                pred[:, 1] = pred[:, 1] + 0.5 * gy * tau ** 2
            residuals = np.linalg.norm(pos_arr[idx] - pred, axis=1)

            result = (pos0, vel0, idx, residuals)

            keep = residuals <= self.residual_mm
            if keep.all():
                break
            new_mask = np.zeros(len(t_arr), dtype=bool)
            new_mask[idx[keep]] = True
            mask = new_mask

        pos0, vel0, idx, residuals = result
        n = int(idx.size)
        if n < self.min_samples:
            return None
        tau_final = t_arr[idx] - t_ref
        if (tau_final.max() - tau_final.min()) < self.min_span_s:
            return None

        rms_mm = float(np.sqrt(np.mean(residuals ** 2)))
        return FitResult(
            pos_ref=pos0,
            vel_ref=vel0,
            t_ref=t_ref,
            n=n,
            rms_mm=rms_mm,
            span_s=float(tau_final.max() - tau_final.min()),
        )

    def landing(
        self, landing_z: float
    ) -> Optional[Tuple[np.ndarray, np.ndarray, float]]:
        """Landing (position, velocity, absolute_time) at `landing_z`, or None.

        Reuses `ballistics.predict_landing_state` on the fitted state at
        `t_ref` — the crossing arithmetic has exactly one definition, shared
        with the Kalman-filter landing path — and the same horizontal gravity
        the fit used (`gravity_xy_mmps2`).
        """
        fr = self.fit()
        if fr is None:
            return None
        result = predict_landing_state(fr.pos_ref, fr.vel_ref, landing_z,
                                       g_xy_mmps2=self.gravity_xy_mmps2)
        if result is None:
            return None
        landing_pos, landing_vel, time_to_land = result
        return landing_pos, landing_vel, fr.t_ref + time_to_land
