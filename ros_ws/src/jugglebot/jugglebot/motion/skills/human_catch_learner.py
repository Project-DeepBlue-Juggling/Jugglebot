"""The learned Landing correction for human Throws (I-LEARN-3).

The Tracker's Fit of a human Throw is made with gravity fixed and no other
horizontal acceleration, so its Landing misses the true Catch-plane crossing
by an amount that grows with how far ahead of the crossing it was made.  This
module learns that error as a law of the Fit revision alone and turns it into
a correction of the Landing the human Catch aims at.

**The law.**  Per component, along and across the revision's heading (the
direction of its horizontal arrival velocity), the predicted error of a Fit
revision is::

    e = c2 * q + c3 * lg^3,    q = lg^2 + span * lg + span^2 / 6

with ``lg`` the time from the Fit's last sample to its Landing time and
``span`` the Fit window's span (s).  ``q`` is exactly what a constant
horizontal acceleration does to a gravity-fixed straight-line fit over its
window; the ``lg^3`` term takes the part that changes through the flight.
The correction is ``-e`` turned back from heading axes into the frame of the
velocity it was given (the schedule frame, live).  Evidence: the offline
back-test of 2026-12-06 (``logbook/2026-12-06-learned-human-catch.md``).

**The rows** (:class:`HumanCatchRow`): one per Fit revision of a past human
Throw, its ``lg``, ``span``, heading and error (Landing minus the true
crossing, ``tracking.crossing_truth``) along and across the heading.  Every
human Throw teaches, caught or not.  Rows live in an append-only CSV per
plant, ``temp/learn/<plant_id>/human_catch_v1.csv`` (:func:`memory_path`),
with an exact header; a malformed row is dropped and counted.

**The fit** (:meth:`HumanCatchLaw.fit`): ridge least squares on the four
numbers, each Throw weighted as about one unit (``1 / max(1, rows per
Throw)``), the ridge pulling toward zero (today's Fit).  Rows whose truth
was extrapolated more than ``truth_max_extrap_ms``, or whose error is above
``row_gate_mm``, are dropped; a Throw with fewer than
:data:`MIN_ROWS_PER_THROW` surviving rows does not count.

**The correction** (:meth:`HumanCatchLaw.correction`): zero below
``min_throws`` learned Throws or for any non-finite input; otherwise ``-e``
scaled by the heading evidence ``w / (w + HEADING_W0)``, then capped at
``cap_mm`` as the LAST operation.  An empty file gives an empty law, whose
correction is exactly zero: the uncorrected Fit, bit for bit.

Pure Python (numpy), no ROS imports.  Human Throws only: the Ball Butler and
robot-Throw Fits never reach this module.
"""

from __future__ import annotations

import csv
import dataclasses
import math
import os
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from jugglebot.motion.skills.memory import _check_plant_id

__all__ = ['SCHEMA', 'HEADER', 'MIN_ROWS_PER_THROW', 'HEADING_W0',
           'MAX_LG_S', 'MAX_SPAN_S',
           'HumanCatchRow', 'HumanCatchMemory', 'LawConfig', 'HumanCatchLaw',
           'memory_path', 'error_features', 'heading_axes', 'make_row',
           'ThrowRecorder', 'ThrowEnd', 'format_truth_line']

SCHEMA = 'human_catch_v1'
#: The file's exact header.  ``t_abs_s`` is the true crossing's time (the
#: same on every row of one Throw: with ``track_id`` and ``flight_seq`` it
#: names the Throw); ``head_x``/``head_y`` the unit heading in the schedule
#: frame; ``source`` is ``live`` or ``bag``.
HEADER = ['schema', 't_abs_s', 'track_id', 'flight_seq', 'revision', 'lg_s',
          'span_s', 'head_x', 'head_y', 'err_along_mm', 'err_across_mm',
          'truth_extrap_ms', 'outcome', 'source']
#: A Throw counts only with at least this many rows inside the row gate
#: (the offline back-test's rule).
MIN_ROWS_PER_THROW = 3
#: The heading evidence's half-point, in Throws: one well-aligned past Throw
#: gives half the law, many give nearly all of it.
HEADING_W0 = 1.0
#: The longest ``lg_s`` and ``span_s`` (s) a row may hold; a row outside
#: [0, these] is dropped and counted like any malformed row.  Why 5 s: both
#: are parts of ONE human lob's flight (``lg`` from the Fit's last sample to
#: its Landing, ``span`` the Fit window), and a 5 s flight is a lob to about
#: 30 m apex (g t^2 / 8), far past anything thrown indoors to the Platform
#: (the 999 bag rows of ``tests/motion/data/human_catch_rows_2026-12.csv``
#: peak at lg 0.93 s and span 0.92 s), so no real row is lost; and ``lg^3`` stays at most 125, so a hostile file cannot overflow
#: the fit.
MAX_LG_S = 5.0
MAX_SPAN_S = 5.0


def memory_path(root: str, plant_id: str) -> str:
    """``<root>/temp/learn/<plant_id>/human_catch_v1.csv``.  ``plant_id``
    must be one safe path segment (the Throw Memory's rule)."""
    _check_plant_id(plant_id)
    return os.path.join(root, 'temp', 'learn', plant_id, 'human_catch_v1.csv')


def error_features(lg_s: float, span_s: float) -> np.ndarray:
    """``(q, lg^3)``: the law's two regressors for one revision."""
    lg = float(lg_s)
    s = float(span_s)
    # float multiply, never ``**``: ``lg ** 3`` RAISES OverflowError past
    # about 5.6e102, a product overflows to inf and the fit's finite check
    # then refuses it (audit 2026-12-07)
    return np.array([lg * lg + s * lg + s * s / 6.0, lg * lg * lg])


def heading_axes(vel_xy) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    """``(h, hp)``: the unit heading of ``vel_xy`` (a velocity in mm/s, or
    already a unit vector) and its left normal, or None when it is not
    finite or its length is under 1e-6."""
    v = np.asarray(vel_xy, dtype=float)[:2]
    if not np.all(np.isfinite(v)):
        return None
    n = float(np.hypot(v[0], v[1]))
    if not n >= 1e-6:
        return None
    h = v / n
    return h, np.array([-h[1], h[0]])


@dataclasses.dataclass(frozen=True)
class HumanCatchRow:
    """One Fit revision of one past human Throw (the file's columns)."""

    t_abs_s: float
    track_id: int
    flight_seq: int
    revision: int
    lg_s: float
    span_s: float
    head_x: float
    head_y: float
    err_along_mm: float
    err_across_mm: float
    truth_extrap_ms: float
    outcome: str = ''
    source: str = 'live'

    def __post_init__(self):
        for name in ('t_abs_s', 'lg_s', 'span_s', 'head_x', 'head_y',
                     'err_along_mm', 'err_across_mm', 'truth_extrap_ms'):
            if not math.isfinite(float(getattr(self, name))):
                raise ValueError('%s must be finite' % name)
        if not (0.0 <= self.lg_s <= MAX_LG_S
                and 0.0 <= self.span_s <= MAX_SPAN_S):
            raise ValueError('lg_s must be in [0, %g] s and span_s in '
                             '[0, %g] s' % (MAX_LG_S, MAX_SPAN_S))
        if abs(math.hypot(self.head_x, self.head_y) - 1.0) > 1e-3:
            raise ValueError('heading must be a unit vector')
        for name in ('outcome', 'source'):
            v = str(getattr(self, name))
            if ',' in v or '\n' in v or '"' in v:
                raise ValueError('%s must not hold a comma, quote or newline'
                                 % name)

    @property
    def throw_key(self) -> Tuple[int, int, float]:
        return (int(self.track_id), int(self.flight_seq),
                round(float(self.t_abs_s), 3))

    def fields(self) -> List[str]:
        return [SCHEMA, '%.4f' % self.t_abs_s, '%d' % self.track_id,
                '%d' % self.flight_seq, '%d' % self.revision,
                '%.5f' % self.lg_s, '%.5f' % self.span_s,
                '%.6f' % self.head_x, '%.6f' % self.head_y,
                '%.2f' % self.err_along_mm, '%.2f' % self.err_across_mm,
                '%.2f' % self.truth_extrap_ms, str(self.outcome),
                str(self.source)]


def make_row(*, fit_xy, truth_xy, vel_xy, lg_s, span_s, t_abs_s, track_id,
             flight_seq, revision, truth_extrap_ms, outcome='',
             source='live') -> Optional[HumanCatchRow]:
    """The row of one revision: its Landing ``fit_xy`` minus the true
    crossing ``truth_xy`` along and across the heading of ``vel_xy`` (all in
    one frame, the schedule frame by convention).  None when the heading or
    any number is not usable."""
    ax = heading_axes(vel_xy)
    if ax is None:
        return None
    h, hp = ax
    e = np.asarray(fit_xy, dtype=float)[:2] - np.asarray(truth_xy, float)[:2]
    try:
        return HumanCatchRow(
            t_abs_s=float(t_abs_s), track_id=int(track_id),
            flight_seq=int(flight_seq), revision=int(revision),
            lg_s=float(lg_s), span_s=float(span_s), head_x=float(h[0]),
            head_y=float(h[1]), err_along_mm=float(e @ h),
            err_across_mm=float(e @ hp),
            truth_extrap_ms=float(truth_extrap_ms), outcome=str(outcome),
            source=str(source))
    except ValueError:
        return None


class HumanCatchMemory:
    """The rows of one file.  Absent or empty file: no rows.  A header that
    is not exactly :data:`HEADER` raises ``ValueError`` (the goal is
    refused, never started on a misread file); a malformed data row is
    dropped and counted in :attr:`n_dropped`."""

    def __init__(self, path: str):
        self.path = path
        self.rows: List[HumanCatchRow] = []
        self.n_dropped = 0
        self._load()

    def __len__(self) -> int:
        return len(self.rows)

    def _load(self) -> None:
        if not os.path.exists(self.path):
            return
        with open(self.path, 'r', newline='') as f:
            rd = csv.reader(f)
            header = next(rd, None)
            if header is None:
                return
            if [c.strip() for c in header] != HEADER:
                raise ValueError('%s: header %r is not the %s header %r'
                                 % (self.path, header, SCHEMA, HEADER))
            for rec in rd:
                if not rec or all(not c.strip() for c in rec):
                    continue
                row = self._parse(rec)
                if row is None:
                    self.n_dropped += 1
                else:
                    self.rows.append(row)

    @staticmethod
    def _parse(rec) -> Optional[HumanCatchRow]:
        if len(rec) != len(HEADER) or rec[0] != SCHEMA:
            return None
        try:
            return HumanCatchRow(
                t_abs_s=float(rec[1]), track_id=int(rec[2]),
                flight_seq=int(rec[3]), revision=int(rec[4]),
                lg_s=float(rec[5]), span_s=float(rec[6]),
                head_x=float(rec[7]), head_y=float(rec[8]),
                err_along_mm=float(rec[9]), err_across_mm=float(rec[10]),
                truth_extrap_ms=float(rec[11]), outcome=rec[12],
                source=rec[13])
        except ValueError:
            return None

    def append(self, rows: Iterable[HumanCatchRow]) -> int:
        """Append ``rows`` (a header first when the file is absent or
        empty; a newline first when its last byte is not one).  Returns the
        count written.  Used by the seeding tool now and by the live writer
        in Unit 2."""
        rows = list(rows)
        d = os.path.dirname(self.path)
        if d:
            os.makedirs(d, exist_ok=True)
        fresh = (not os.path.exists(self.path)
                 or os.path.getsize(self.path) == 0)
        lead = ''
        if not fresh:
            with open(self.path, 'rb') as f:
                f.seek(-1, os.SEEK_END)
                if f.read(1) != b'\n':
                    lead = '\n'
        with open(self.path, 'a', newline='') as f:
            if lead:
                f.write(lead)
            w = csv.writer(f, lineterminator='\n')
            if fresh:
                w.writerow(HEADER)
            for r in rows:
                w.writerow(r.fields())
        self.rows.extend(rows)
        return len(rows)


@dataclasses.dataclass(frozen=True)
class LawConfig:
    """The six owner limits (2026-12-06), each a node parameter
    ``human_catch_learn_<name>`` defaulting to these values.

    ``ridge`` is the prior strength toward zero (today's Fit), added to
    BOTH diagonal entries of the per-Throw weighted normal matrix (the
    back-test's lambda).  It is NOT "worth 2 Throws" as the design note
    put it: on the 2026-12 rows one Throw adds about 0.29 to the ``c2``
    (``q``) diagonal and 0.08 to the ``c3`` (``lg^3``) one, so ridge 2
    weighs as much as about 7 Throws on ``c2`` and about 25 on ``c3``
    (measured on ``tests/motion/data/human_catch_rows_2026-12.csv``, 60
    Throws, 942 rows after the gates).  So the ``c2`` term is at about half
    strength after 7 learned Throws and the late-flight ``c3`` term after
    about 25.  Value kept at 2 because the back-test that set it ran with
    it; whether to rescale is the owner's.  ``heading_bw_deg`` 0 turns the
    heading scale off (full law at every heading; the back-test's
    configuration)."""

    cap_mm: float = 60.0
    min_throws: int = 3
    ridge: float = 2.0
    heading_bw_deg: float = 30.0
    truth_max_extrap_ms: float = 30.0
    row_gate_mm: float = 150.0

    def __post_init__(self):
        for name in ('cap_mm', 'ridge', 'heading_bw_deg',
                     'truth_max_extrap_ms', 'row_gate_mm'):
            v = float(getattr(self, name))
            if not (v >= 0.0 and not math.isnan(v)):
                raise ValueError('human_catch_learn_%s must be >= 0, got %r'
                                 % (name, v))
        if not math.isfinite(float(self.cap_mm)):
            raise ValueError('human_catch_learn_cap_mm must be finite')
        if int(self.min_throws) < 0:
            raise ValueError('human_catch_learn_min_throws must be >= 0')


class HumanCatchLaw:
    """The fitted law.  Build with :meth:`fit`; an empty law (no rows, or
    none surviving the gates) has ``coef`` all zero and corrects nothing."""

    def __init__(self, config: Optional[LawConfig] = None):
        self.config = config if config is not None else LawConfig()
        #: (2 regressors (q, lg^3), 2 components (along, across)), mm/s^2
        #: and mm/s^3 equivalents
        self.coef = np.zeros((2, 2))
        self.n_rows = 0
        self.n_throws = 0
        self.n_rows_gated = 0
        #: the unit heading of each learned Throw (mean of its rows)
        self.throw_headings = np.zeros((0, 2))

    @classmethod
    def fit(cls, rows: Sequence[HumanCatchRow],
            config: Optional[LawConfig] = None) -> 'HumanCatchLaw':
        law = cls(config)
        cfg = law.config
        by_throw: Dict[Tuple[int, int, float], List[HumanCatchRow]] = {}
        order: List[Tuple[int, int, float]] = []
        for r in rows:
            k = r.throw_key
            if k not in by_throw:
                by_throw[k] = []
                order.append(k)
            by_throw[k].append(r)
        X, Y, heads = [], [], []
        gated = 0
        for k in order:
            kept = [r for r in by_throw[k]
                    if r.truth_extrap_ms <= cfg.truth_max_extrap_ms
                    and math.hypot(r.err_along_mm, r.err_across_mm)
                    < cfg.row_gate_mm]
            gated += len(by_throw[k]) - len(kept)
            if len(kept) < MIN_ROWS_PER_THROW:
                continue
            for r in kept:
                X.append(error_features(r.lg_s, r.span_s))
                Y.append((r.err_along_mm, r.err_across_mm))
            hm = np.mean([(r.head_x, r.head_y) for r in kept], axis=0)
            n = float(np.hypot(hm[0], hm[1]))
            if n > 0.0:
                heads.append(hm / n)
        law.n_rows_gated = gated
        if not X:
            return law
        X = np.asarray(X)
        Y = np.asarray(Y)
        n_throws = len(heads)
        w = 1.0 / max(1.0, len(X) / max(1, n_throws))
        A = w * X.T @ X + float(cfg.ridge) * np.eye(2)
        B = w * X.T @ Y
        try:
            coef = np.linalg.solve(A, B)
        except np.linalg.LinAlgError:
            return law
        if not np.all(np.isfinite(coef)):
            return law
        law.coef = coef
        law.n_rows = int(len(X))
        law.n_throws = int(n_throws)
        law.throw_headings = np.asarray(heads).reshape(-1, 2)
        return law

    @property
    def active(self) -> bool:
        """True when :meth:`correction` can be non-zero: at least
        ``min_throws`` (and at least one) learned Throws."""
        return self.n_throws > 0 and self.n_throws >= int(
            self.config.min_throws)

    def heading_evidence(self, h) -> float:
        """``w``: the summed Gaussian weight (bandwidth ``heading_bw_deg``)
        of the learned Throws' headings around the unit heading ``h``."""
        if self.throw_headings.shape[0] == 0:
            return 0.0
        c = np.clip(self.throw_headings @ np.asarray(h, float)[:2], -1.0, 1.0)
        dth = np.degrees(np.arccos(c))
        bw = float(self.config.heading_bw_deg)
        return float(np.sum(np.exp(-0.5 * (dth / bw) ** 2)))

    def heading_scale(self, h) -> float:
        """``w / (w + HEADING_W0)``; exactly 1.0 with the scale off."""
        if float(self.config.heading_bw_deg) <= 0.0:
            return 1.0
        w = self.heading_evidence(h)
        return w / (w + HEADING_W0)

    def predicted_error(self, lg_s: float, span_s: float) -> np.ndarray:
        """``(along, across)`` mm: the law's error for one revision."""
        return error_features(lg_s, span_s) @ self.coef

    def correction(self, lg_s: float, span_s: float, vel_xy
                   ) -> Tuple[float, float, float]:
        """``(dx, dy, scale)``: the correction to ADD to the revision's
        Landing xy (the frame of ``vel_xy``) and the heading scale applied.
        Exactly ``(0.0, 0.0, 0.0)`` for an empty law, below ``min_throws``,
        or for any non-finite or negative input.  Capped at ``cap_mm`` last."""
        zero = (0.0, 0.0, 0.0)
        if self.n_throws == 0 or self.n_throws < int(self.config.min_throws):
            return zero
        lg = float(lg_s)
        s = float(span_s)
        if not (math.isfinite(lg) and math.isfinite(s)
                and lg >= 0.0 and s >= 0.0):
            return zero
        ax = heading_axes(vel_xy)
        if ax is None:
            return zero
        h, hp = ax
        scale = self.heading_scale(h)
        e = self.predicted_error(lg, s)
        d = -scale * (e[0] * h + e[1] * hp)
        if not np.all(np.isfinite(d)):
            return zero
        n = float(np.hypot(d[0], d[1]))
        cap = float(self.config.cap_mm)
        if n > cap:
            d = d * (cap / n) if n > 0.0 else np.zeros(2)
        return float(d[0]), float(d[1]), float(scale)

    def summary(self, path: str = '', n_dropped: int = 0) -> str:
        """The ``HUMAN-CATCH-LAW`` goal-start line."""
        c = self.coef
        cfg = self.config
        return ('HUMAN-CATCH-LAW rows=%d throws=%d along=(%.1f,%.1f) '
                'across=(%.1f,%.1f) gated=%d dropped=%d cap=%.0fmm '
                'min_throws=%d ridge=%g heading_bw=%gdeg file=%s'
                % (self.n_rows, self.n_throws, c[0, 0], c[1, 0], c[0, 1],
                   c[1, 1], self.n_rows_gated, int(n_dropped), cfg.cap_mm,
                   cfg.min_throws, cfg.ridge, cfg.heading_bw_deg, path))


# -- the live rows (Unit 2): revisions kept until the Throw's truth ----------

@dataclasses.dataclass(frozen=True)
class ThrowEnd:
    """What the node knew when the claimed Throw's Catch ended: the aim the
    Catch held (schedule frame), the lob line's outcome word and the
    learned correction ``(dx, dy, scale)`` of its last corrected revision
    (None when none was applied)."""

    aim_xy: Tuple[float, float]
    outcome: str
    corr: Optional[Tuple[float, float, float]] = None


class ThrowRecorder:
    """Each human Throw's Fit revisions (schedule frame, UNCORRECTED: the
    Fit as published, the thing the law corrects), kept by key until the
    Tracker's truth for that key arrives; :meth:`rows` then turns them into
    rows ONCE and forgets the key.  Bounded (``max_keys`` keys,
    ``max_revisions`` per key, oldest dropped).  Not thread safe: the node
    calls it under one lock."""

    def __init__(self, max_keys: int = 16, max_revisions: int = 200):
        self.max_keys = int(max_keys)
        self.max_revisions = int(max_revisions)
        self._revs: Dict[Tuple[int, int], list] = {}
        self._ends: Dict[Tuple[int, int], ThrowEnd] = {}

    def __contains__(self, key) -> bool:
        return tuple(key) in self._revs

    def revision(self, evt) -> None:
        """One revision (a ``HumanThrowEvt``: key, revision, landing_mm,
        landing_vel_mm_s, landing_time_s, t_last_s, span_s)."""
        key = tuple(evt.key)
        revs = self._revs.get(key)
        if revs is None:
            while len(self._revs) >= self.max_keys:
                old = next(iter(self._revs))
                self._revs.pop(old)
                self._ends.pop(old, None)
            revs = self._revs[key] = []
        revs.append((int(evt.revision),
                     (float(evt.landing_mm[0]), float(evt.landing_mm[1])),
                     (float(evt.landing_vel_mm_s[0]),
                      float(evt.landing_vel_mm_s[1])),
                     float(evt.landing_time_s) - float(evt.t_last_s),
                     float(evt.span_s)))
        if len(revs) > self.max_revisions:
            del revs[0]

    def note_end(self, key, end: ThrowEnd) -> None:
        """The claimed Throw's Catch ended (kept until its truth)."""
        key = tuple(key)
        if key in self._revs:
            self._ends[key] = end

    def end_of(self, key) -> Optional[ThrowEnd]:
        return self._ends.get(tuple(key))

    def rows(self, key, truth_xy, t_abs_s: float, truth_extrap_ms: float,
             outcome: str = '', source: str = 'live'
             ) -> List[HumanCatchRow]:
        """The rows of ``key`` against its true crossing ``truth_xy``
        (schedule frame), one per kept revision that gives a valid row; the
        key is forgotten.  Empty for an unknown key."""
        key = tuple(key)
        revs = self._revs.pop(key, None) or []
        self._ends.pop(key, None)
        out = []
        for rev, fit_xy, vel_xy, lg, span in revs:
            row = make_row(fit_xy=fit_xy, truth_xy=truth_xy, vel_xy=vel_xy,
                           lg_s=lg, span_s=span, t_abs_s=t_abs_s,
                           track_id=key[0], flight_seq=key[1], revision=rev,
                           truth_extrap_ms=truth_extrap_ms, outcome=outcome,
                           source=source)
            if row is not None:
                out.append(row)
        return out

    def forget(self, key) -> None:
        key = tuple(key)
        self._revs.pop(key, None)
        self._ends.pop(key, None)


def format_truth_line(key, *, truth_xy=None, extrap_ms=None, reason='',
                      aim_xy=None, corr=None, rows_new=0, rows_total=None,
                      law=None, mode='') -> str:
    """The ``HUMAN-CATCH-TRUTH`` line, once per human Throw after its truth
    (I-LEARN-3, Unit 2): the true crossing (schedule frame), the aim the
    Catch held and its error against the truth (aim minus truth, mm, and
    its length), the correction that aim carried, the rows written and the
    law after the refit.  A gated truth names its reason instead."""
    head = 'HUMAN-CATCH-TRUTH id %d seq %d' % (int(key[0]), int(key[1]))
    if truth_xy is None or not all(math.isfinite(float(v))
                                   for v in truth_xy[:2]):
        return head + ' none reason=%s (no rows)%s' % (
            reason or '?', (' ' + mode) if mode else '')
    parts = [head + ' crossing=(%.0f,%.0f) extrap_ms=%.0f' % (
        float(truth_xy[0]), float(truth_xy[1]),
        float('nan') if extrap_ms is None else float(extrap_ms))]
    if reason:
        parts.append('gated=%s' % reason)
    if aim_xy is not None:
        ex, ey = (float(aim_xy[0]) - float(truth_xy[0]),
                  float(aim_xy[1]) - float(truth_xy[1]))
        parts.append('aim=(%.0f,%.0f) err_aim=(%+.0f,%+.0f) |e|=%.0f'
                     % (float(aim_xy[0]), float(aim_xy[1]), ex, ey,
                        math.hypot(ex, ey)))
    else:
        parts.append('aim=none')
    if corr is not None:
        parts.append('corr=(%+.1f,%+.1f) w=%.2f' % tuple(
            float(v) for v in corr[:3]))
    parts.append('rows=+%d' % int(rows_new)
                 + ('' if rows_total is None else '/%d' % int(rows_total)))
    if law is not None:
        parts.append('law_throws=%d active=%s' % (
            int(law.n_throws), 'yes' if law.active else 'no'))
    if mode:
        parts.append(mode)
    return ' '.join(parts)
