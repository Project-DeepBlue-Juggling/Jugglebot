"""Ball Butler's online aim learner (BUG-160): pure state and rules, no ROS.

Ball Butler's Feed error is a drifting RANGE error along the throw line that
moves between launches and within one (design report, 2026-11-30: launch
means -18..+17 mm along the line; the 2026-10-09 affine table now ADDS about
30 mm of shortfall). This module learns one offset ``c`` (mm, Ball Butler's
local frame) per target key, Feed by Feed, from the Tracker's converged Fit:

    command      T_cmd = T + c                 (T = the announced landing, BB-local)
    observe      r = fit_landing - T           (BB-local; the announcement stays T)
    update       c <- clip(c - g * r, cap)     only when the Feed passes the gates

An integral controller on the residual: with a stationary plant error ``p``
it converges geometrically, ``c -> -p`` at ``(1 - g)`` per Feed (g = 0.3: a
step is 83 % absorbed after 5 Feeds, < 1 mm of a 30 mm error left after 15).

THE CAP INVARIANT: ``|correction(key)| <= cap_mm`` on every path. The one
enforcement point is :func:`clip_to_cap`; :meth:`BBAimLearner.correction`
(the only value ``ball_butler_node`` commands with) applies it on every read,
so a stored value that somehow exceeds the cap (a hand-edited state file, a
NaN, a cap lowered between launches) can never reach the command. A
non-finite stored vector reads as zero.

Gates (``c`` unchanged bit for bit, ``n_skipped`` counted, no decay):
``NO_FIT`` (no converged Fit, or a non-finite residual), ``FIT_POOR``
(< ``min_fit_samples`` samples, spread of the last 8 landings above
``max_fit_spread_mm``, or the last sample older than ``max_fit_age_s``
before the landing) and ``OUTLIER`` (``|r| > reject_mm``).

Persistence: one JSON file (schema 1, :func:`save_atomic` writes a temp file
then ``os.replace``); a key whose last update is older than
``stale_after_s`` starts at zero (:meth:`BBAimLearner.expire_stale`). A
malformed file raises ``ValueError`` from :meth:`BBAimLearner.from_json`;
the node logs it and starts at zero.

Reference implementation: the offline prototype ``bb_aim_learner_proto.py``
(design unit, 2026-11-30), replayed on 153 Feeds (11-27..11-30).
"""
from __future__ import annotations

import json
import math
import os
import tempfile
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

SCHEMA = 1

LEARNED = 'LEARNED'
NO_FIT = 'NO_FIT'
FIT_POOR = 'FIT_POOR'
OUTLIER = 'OUTLIER'

#: Number of trailing converged landings the spread gate looks at.
SPREAD_TAIL = 8

#: Where the state lives under the runtime base (``runtime_paths.runtime_base``).
STATE_RELPATH = os.path.join('bb_aim', 'bb_aim_state.json')

Vec2 = Tuple[float, float]

#: Gravity for carrying a Fit landing between planes, mm/s^2.
G_MM_S2 = 9810.0


def state_path(runtime_base: str) -> str:
    """``<runtime base>/bb_aim/bb_aim_state.json``."""
    return os.path.join(runtime_base, STATE_RELPATH)


def clip_to_cap(c: Sequence[float], cap_mm: float) -> Vec2:
    """THE cap enforcement point: ``c`` scaled to norm ``cap_mm`` when longer
    (direction kept); ``(0, 0)`` for a non-finite ``c``, a cap of 0 or a
    non-finite / negative cap."""
    try:
        cx, cy = float(c[0]), float(c[1])
    except (TypeError, ValueError, IndexError):
        return (0.0, 0.0)
    if not (math.isfinite(cx) and math.isfinite(cy)):
        return (0.0, 0.0)
    if not (math.isfinite(cap_mm) and cap_mm > 0.0):
        return (0.0, 0.0)
    n = math.hypot(cx, cy)
    if n > cap_mm:
        k = cap_mm / n
        return (cx * k, cy * k)
    return (cx, cy)


@dataclass
class BBAimLearnerConfig:
    gain: float = 0.3                  # g: fraction of the residual removed per Feed
    cap_mm: float = 40.0               # |c| ceiling (vector norm), BB-local mm
    reject_mm: float = 60.0            # residual norm above which a Feed is not learned from
    min_fit_samples: int = 20          # converged-Fit samples seen in flight
    max_fit_spread_mm: float = 15.0    # spread of the last 8 converged landings
    max_fit_age_s: float = 0.15        # last converged Fit no older than this before the landing
    stale_after_s: float = 12 * 3600.0  # a key older than this starts at zero
    outlier_reset_count: int = 3       # this many OUTLIERs in a row reset c to zero

    def __post_init__(self):
        for name in ('gain', 'cap_mm', 'reject_mm', 'max_fit_spread_mm',
                     'max_fit_age_s', 'stale_after_s'):
            v = getattr(self, name)
            try:
                fv = float(v)
            except (TypeError, ValueError):
                raise ValueError('%s must be a number, got %r' % (name, v))
            if not math.isfinite(fv):
                raise ValueError('%s must be finite, got %r' % (name, v))
            setattr(self, name, fv)
        if not (0.0 < self.gain <= 1.0):
            raise ValueError('gain must be in (0, 1], got %r' % (self.gain,))
        if self.cap_mm < 0.0:
            raise ValueError('cap_mm must be >= 0, got %r' % (self.cap_mm,))
        for name in ('reject_mm', 'max_fit_spread_mm', 'max_fit_age_s', 'stale_after_s'):
            if getattr(self, name) <= 0.0:
                raise ValueError('%s must be > 0, got %r' % (name, getattr(self, name)))
        try:
            n = int(self.min_fit_samples)
        except (TypeError, ValueError):
            raise ValueError('min_fit_samples must be an integer, got %r'
                             % (self.min_fit_samples,))
        if n < 0 or n != self.min_fit_samples:
            raise ValueError('min_fit_samples must be a non-negative integer, got %r'
                             % (self.min_fit_samples,))
        self.min_fit_samples = n
        try:
            m = int(self.outlier_reset_count)
        except (TypeError, ValueError):
            raise ValueError('outlier_reset_count must be an integer, got %r'
                             % (self.outlier_reset_count,))
        if m < 1 or m != self.outlier_reset_count:
            raise ValueError('outlier_reset_count must be an integer >= 1, got %r'
                             % (self.outlier_reset_count,))
        self.outlier_reset_count = m


@dataclass
class KeyState:
    c_mm: Vec2 = (0.0, 0.0)
    n_learned: int = 0
    n_skipped: int = 0
    updated_wall_s: float = 0.0      # 0 = never learned
    last: dict = field(default_factory=dict)
    outlier_streak: int = 0          # consecutive OUTLIERs (NO_FIT / FIT_POOR do not count)


@dataclass
class Observation:
    """What one :meth:`BBAimLearner.observe` did, for the node's log line."""
    key: str
    verdict: str
    residual_mm: Optional[Vec2]
    c_before: Vec2
    c_after: Vec2
    asked_norm_mm: float      # |c - g r| before the cap (== |c_after| unless capped)
    capped: bool
    n_learned: int
    n_skipped: int
    outlier_reset: bool = False   # this OUTLIER completed a streak: c was reset to zero


class BBAimLearner(object):
    """Per-key offsets and the update rule. The node owns timing, I/O and logs."""

    def __init__(self, config: Optional[BBAimLearnerConfig] = None,
                 states: Optional[Dict[str, KeyState]] = None):
        self.cfg = config if config is not None else BBAimLearnerConfig()
        self.states: Dict[str, KeyState] = {}
        for key, st in (states or {}).items():
            st.c_mm = clip_to_cap(st.c_mm, self.cfg.cap_mm)
            self.states[str(key)] = st

    # -- query (read-only) ---------------------------------------------------
    def correction(self, key: str) -> Vec2:
        """The offset to ADD to the BB-local target for ``key``; always within
        the cap (see the module docstring). An unknown key reads zero."""
        st = self.states.get(key)
        if st is None:
            return (0.0, 0.0)
        return clip_to_cap(st.c_mm, self.cfg.cap_mm)

    def state(self, key: str) -> Optional[KeyState]:
        return self.states.get(key)

    # -- update --------------------------------------------------------------
    def observe(self, key: str, residual_mm: Optional[Sequence[float]], *,
                n_fit: int = 0, spread_mm: float = math.inf,
                fit_age_s: float = math.inf, wall_s: float = 0.0,
                last: Optional[dict] = None) -> Observation:
        """Learn from one Feed for ``key``. Only ``LEARNED`` changes ``c``; a
        gated Feed leaves it bit for bit and counts ``n_skipped``."""
        st = self.states.get(key)
        if st is None:
            st = self.states[key] = KeyState()
        c0 = self.correction(key)
        r: Optional[Vec2] = None
        verdict = LEARNED
        try:
            if residual_mm is not None:
                r = (float(residual_mm[0]), float(residual_mm[1]))
        except (TypeError, ValueError, IndexError):
            r = None
        if r is None or not (math.isfinite(r[0]) and math.isfinite(r[1])):
            verdict = NO_FIT
        elif (not (n_fit >= self.cfg.min_fit_samples)
              or not (spread_mm <= self.cfg.max_fit_spread_mm)
              or not (fit_age_s <= self.cfg.max_fit_age_s)):
            verdict = FIT_POOR
        elif math.hypot(r[0], r[1]) > self.cfg.reject_mm:
            verdict = OUTLIER
        rec = dict(last or {})
        rec.update(verdict=verdict, wall_s=float(wall_s),
                   residual_mm=list(r) if r is not None and verdict != NO_FIT else None)
        st.last = rec
        if verdict != LEARNED:
            st.n_skipped += 1
            if verdict == OUTLIER:
                st.outlier_streak += 1
                if st.outlier_streak >= self.cfg.outlier_reset_count:
                    # The plant moved past what one gated Feed can tell, or
                    # c itself is wrong: stop steering on it.
                    st.c_mm = (0.0, 0.0)
                    st.outlier_streak = 0
                    st.updated_wall_s = float(wall_s)
                    return Observation(key, verdict, r, c0, (0.0, 0.0), 0.0, False,
                                       st.n_learned, st.n_skipped, outlier_reset=True)
            return Observation(key, verdict, r, c0, c0, math.hypot(*c0), False,
                               st.n_learned, st.n_skipped)
        st.outlier_streak = 0
        asked = (c0[0] - self.cfg.gain * r[0], c0[1] - self.cfg.gain * r[1])
        asked_n = math.hypot(*asked)
        c1 = clip_to_cap(asked, self.cfg.cap_mm)
        st.c_mm = c1
        st.n_learned += 1
        st.updated_wall_s = float(wall_s)
        capped = asked_n > self.cfg.cap_mm
        return Observation(key, verdict, r, c0, c1, asked_n, capped,
                           st.n_learned, st.n_skipped)

    def expire_stale(self, now_wall_s: float) -> List[Tuple[str, float]]:
        """Reset every key whose last update is older than ``stale_after_s``
        to a fresh zero state. Returns ``[(key, age_s), ...]`` reset; the
        age is ``inf`` for a non-zero ``c`` with no update time (a
        hand-edited file). A never-learned key (``updated_wall_s == 0``)
        whose ``c`` is zero has nothing to expire and is left alone."""
        out = []
        for key, st in list(self.states.items()):
            if st.updated_wall_s <= 0.0:
                if st.c_mm == (0.0, 0.0):
                    continue
                age = math.inf
            else:
                age = float(now_wall_s) - float(st.updated_wall_s)
            if not (age <= self.cfg.stale_after_s):
                self.states[key] = KeyState()
                out.append((key, age))
        return out

    def reset(self) -> None:
        self.states = {}

    # -- persistence ---------------------------------------------------------
    def to_json(self) -> dict:
        return dict(schema=SCHEMA, keys={
            k: dict(c_mm=[float(s.c_mm[0]), float(s.c_mm[1])],
                    n_learned=int(s.n_learned), n_skipped=int(s.n_skipped),
                    updated_wall_s=float(s.updated_wall_s), last=dict(s.last),
                    outlier_streak=int(s.outlier_streak))
            for k, s in sorted(self.states.items())})

    @classmethod
    def from_json(cls, d: dict, config: Optional[BBAimLearnerConfig] = None
                  ) -> 'BBAimLearner':
        """Build a learner from :meth:`to_json`'s dict. ``ValueError`` on any
        malformation (wrong schema, a non-finite or malformed ``c_mm``, a
        non-dict entry): the whole file is refused, never half-loaded."""
        if not isinstance(d, dict) or d.get('schema') != SCHEMA:
            raise ValueError('unknown schema %r' % (
                d.get('schema') if isinstance(d, dict) else type(d).__name__,))
        keys = d.get('keys')
        if not isinstance(keys, dict):
            raise ValueError("'keys' is not an object")
        states = {}
        for k, e in keys.items():
            if not isinstance(e, dict):
                raise ValueError('key %r is not an object' % (k,))
            try:
                c = e['c_mm']
                if len(c) != 2:
                    raise ValueError('c_mm needs 2 elements')
                cx, cy = float(c[0]), float(c[1])
                st = KeyState(c_mm=(cx, cy), n_learned=int(e.get('n_learned', 0)),
                              n_skipped=int(e.get('n_skipped', 0)),
                              updated_wall_s=float(e.get('updated_wall_s', 0.0)),
                              last=dict(e.get('last') or {}),
                              outlier_streak=int(e.get('outlier_streak', 0)))
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError('key %r: %s' % (k, exc))
            if not (math.isfinite(cx) and math.isfinite(cy)
                    and math.isfinite(st.updated_wall_s)):
                raise ValueError('key %r: non-finite c_mm or updated_wall_s' % (k,))
            states[str(k)] = st
        return cls(config, states)


def load_state(path: str) -> Optional[dict]:
    """The state file's dict, or ``None`` when it does not exist. A file that
    is not JSON raises ``ValueError``."""
    if not os.path.isfile(path):
        return None
    with open(path, 'r') as fh:
        try:
            return json.load(fh)
        except ValueError as exc:
            raise ValueError('not JSON: %s' % (exc,))


def save_atomic(path: str, payload: dict) -> None:
    """Write ``payload`` as JSON to ``path`` via a temp file + ``os.replace``:
    a crash mid-write leaves the previous file, never a short one."""
    d = os.path.dirname(path) or '.'
    os.makedirs(d, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=d, prefix='.bb_aim_', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w') as fh:
            # No fsync: os.replace alone keeps the file whole, and an fsync on
            # the node's one executor thread (beside the bag recorder) can stall
            # heartbeats and bb/cancel_throw.
            json.dump(payload, fh, indent=1, sort_keys=True, allow_nan=False)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def residual_bb_local(fit_landing_mm: Sequence[float],
                      fit_velocity_mm_s: Sequence[float],
                      announced_mm: Sequence[float],
                      yaw_offset_rad: float) -> Vec2:
    """``r`` in Ball Butler's frame: the Fit's landing, carried ballistically
    (gravity ``G_MM_S2``) from its own plane to the announced plane ``z``,
    minus the announced landing, rotated world -> BB-local
    (``global_to_bb_local``'s rotation). Non-finite inputs give a non-finite
    result (the gate reads NO_FIT).

    ``za = z + vz t - g t^2 / 2`` has roots ``t = (vz +- sqrt(vz^2 - 2 g (za -
    z))) / g``; the ``+`` root is the crossing on the DESCENDING leg nearest
    the Fit's point (t > 0 when the plane is below it, t < 0 when above).
    A negative discriminant (the plane is above the apex) falls back to the
    linear form."""
    x, y, z = (float(v) for v in fit_landing_mm[:3])
    vx, vy, vz = (float(v) for v in fit_velocity_mm_s[:3])
    za = float(announced_mm[2])
    if abs(z - za) > 0.5:
        disc = vz * vz - 2.0 * G_MM_S2 * (za - z)
        dt = None
        if disc >= 0.0:
            dt = (vz + math.sqrt(disc)) / G_MM_S2
        elif abs(vz) > 1.0:
            dt = (za - z) / vz
        if dt is not None:
            x, y = x + vx * dt, y + vy * dt
    ex, ey = x - float(announced_mm[0]), y - float(announced_mm[1])
    co, si = math.cos(yaw_offset_rad), math.sin(yaw_offset_rad)
    return (ex * co + ey * si, -ex * si + ey * co)


class FitLatch(object):
    """The converged Fit of one Feed, latched sample by sample from /balls:
    count, the last sample (landing, velocity, receive time) and the spread
    of the last :data:`SPREAD_TAIL` landings (max distance from their mean,
    xy, mm: the offline dataset's ``trk_spread_mm``)."""

    def __init__(self):
        self.n = 0
        self.last_landing: Optional[Tuple[float, float, float]] = None
        self.last_velocity: Optional[Tuple[float, float, float]] = None
        self.last_t_s: Optional[float] = None
        self._tail: List[Vec2] = []

    def offer(self, t_s: float, landing_mm: Sequence[float],
              velocity_mm_s: Sequence[float]) -> None:
        self.n += 1
        self.last_landing = tuple(float(v) for v in landing_mm[:3])
        self.last_velocity = tuple(float(v) for v in velocity_mm_s[:3])
        self.last_t_s = float(t_s)
        self._tail.append((self.last_landing[0], self.last_landing[1]))
        if len(self._tail) > SPREAD_TAIL:
            self._tail.pop(0)

    def spread_mm(self) -> float:
        if not self._tail:
            return math.inf
        mx = sum(p[0] for p in self._tail) / len(self._tail)
        my = sum(p[1] for p in self._tail) / len(self._tail)
        return max(math.hypot(p[0] - mx, p[1] - my) for p in self._tail)
