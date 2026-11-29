"""The plumb line's per-launch state machine (pure Python, no ROS).

``mocap_node`` is a thin wrapper around :class:`PlumbLineMonitor`: it hands over
the Mocap frames (labelled and unlabelled markers together) and acts on the
returned :class:`PlumbEvent` list (log lines, a latched publish). All the policy
lives here so it is testable without ROS:

* feed the finder at ~30 Hz (``FEED_PERIOD_S``), hinted by the previous
  observation, unhinted about once a second (the hinted path cannot report a
  second bracket); keep a rolling ``WINDOW_S`` window;
* every ``EVALUATE_PERIOD_S`` (once ``plumb_line.MIN_WINDOW_S`` of frames has
  been seen) ``decide`` the window's measurement against the reference;
* FIRST ADOPT of the launch needs ``ADOPT_CONSECUTIVE`` consecutive ADOPT
  evaluations whose vectors agree pairwise within ``ADOPT_AGREE_MRAD`` (a line
  still settling or creeping never agrees); a non-ADOPT evaluation resets the
  run; the LATEST vector is adopted. Then: record it (``how='auto'``), persist, publish, then
  MONITOR for the rest of the launch: the published vector never changes
  again by itself (the Fit must not shift mid-Sitting; the Learner's Memory
  absorbs the vector). A later quality-passing measurement outside the band, or
  a moved suspension point / changed line length, is a DRIFT: one WARN per
  distinct reason set, NOT applied;
* PENDING (a bigger change than the band): one WARN per distinct reason set
  with the exact accept command; never applied by itself. The ONLY path that
  applies a change bigger than the band is :meth:`PlumbLineMonitor.accept`
  (the owner's ``plumb_line/accept`` service call, ``how='owner'``), which
  also re-anchors a slow ratchet (see ``anchor`` in plumb_line.PlumbReference).

The plumb line never gates a skill: this module returns no verdict that
anything else reads. See plumb_line.py for the finder, estimator and ``decide``.
"""

from __future__ import annotations

import datetime
import math
import os
import threading
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

import numpy as np

from . import plumb_line as pl

#: The finder runs at this period on the Mocap frame time (~30 Hz): the
#: pendulum period is ~2.7 s, so this is ample and keeps the cost off the
#: 300 Hz frame path.
FEED_PERIOD_S = 1.0 / 30.0
#: An unhinted find (which can report a second bracket) this often.
UNHINTED_PERIOD_S = 1.0
#: Rolling window kept for the estimator (s): a little over
#: ``plumb_line.MIN_WINDOW_S`` so the window is always long enough.
WINDOW_S = 12.0
#: How often (frame time, s) the window is measured and decided.
EVALUATE_PERIOD_S = 2.0
#: ``accept`` refuses a decision older than this (monotonic s): the window is
#: re-evaluated every EVALUATE_PERIOD_S, so a decision this old means the frame
#: stream stopped or the line is no longer being seen.
ACCEPT_MAX_AGE_S = 6.0

#: The command the PENDING / DRIFTED line tells the owner to run.
ACCEPT_COMMAND = 'ros2 service call /plumb_line/accept std_srvs/srv/Trigger'

# Per-launch states (``plumb_line_state`` of mocap/status).
S_DISABLED = 'DISABLED'
S_NOT_SEEN = 'NOT_SEEN'
S_REFUSED = 'REFUSED'
S_PENDING = 'PENDING'
S_ADOPTED = 'ADOPTED'
S_DRIFTED = 'DRIFTED'


@dataclass
class PlumbEvent:
    """``kind`` is 'info' / 'warn' / 'error' (``text`` is the log line) or
    'publish' (``vector`` is the (gx, gy) mm/s^2 to publish, latched)."""
    kind: str
    text: str = ''
    vector: Optional[Tuple[float, float]] = None


def _now_iso() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def points_from_frame(labelled, unlabelled) -> np.ndarray:
    """(n, 3) float array of EVERY marker of a Mocap frame: ``labelled`` rows
    are ``(label, x, y, z, residual)``, ``unlabelled`` rows ``(x, y, z, residual)``
    (``mocap_interface.MocapFrame``). The plumb line's markers are unlabelled,
    but QTM may label any of them, so none is dropped."""
    rows = [(r[1], r[2], r[3]) for r in labelled] + [(r[0], r[1], r[2]) for r in unlabelled]
    if not rows:
        return np.empty((0, 3))
    return np.asarray(rows, dtype=float)


class PlumbLineMonitor:
    def __init__(self, template: Optional[pl.PlumbTemplate], reference: pl.PlumbReference,
                 state_path: str, *, clock: Callable[[], float] = time.monotonic,
                 now_iso: Callable[[], str] = _now_iso, load_reasons=()):
        self.template = template
        self.reference = reference
        self.state_path = state_path
        self._clock = clock
        self._now_iso = now_iso
        self.load_reasons = list(load_reasons)
        self._lock = threading.Lock()
        self._est = pl.PlumbLineEstimator(template) if template is not None else None
        self._state = S_DISABLED if template is None else S_NOT_SEEN
        self._adopted = False                 # an ADOPT (auto or owner) happened this launch
        self._ever_found = False
        self._hint: Optional[pl.PlumbObservation] = None
        self._last_miss_codes: List[str] = []
        self._start_t: Optional[float] = None
        self._last_t: Optional[float] = None
        self._last_feed_t: Optional[float] = None
        self._last_unhinted_t: Optional[float] = None
        self._last_prune_t: Optional[float] = None
        self._last_eval_t: Optional[float] = None
        self._latest: Optional[pl.PlumbDecision] = None
        self._latest_mono: Optional[float] = None
        self._latest_meas: Optional[pl.PlumbLineMeasurement] = None      # latest quality-passing
        self._latest_meas_mono: Optional[float] = None
        self._last_numbers: Optional[pl.PlumbLineMeasurement] = None     # latest with numbers
        self._reason = ''
        self._logged_key = None               # (state, reason codes) of the last line logged
        self._adopt_run: List[pl.PlumbDecision] = []     # consecutive ADOPT decisions (pre-adoption)
        self._anchor_warned = False

    # -- read-only ---------------------------------------------------------

    @property
    def state(self) -> str:
        return self._state

    @property
    def vector_in_force(self) -> Tuple[float, float]:
        return (self.reference.gx_mmps2, self.reference.gy_mmps2)

    def startup_line(self) -> str:
        r = self.reference
        if r.source == 'plumb':
            src = (f'last accepted plumb record ({r.when_iso[:10] or "unknown date"}, {r.how or "?"}, '
                   f'{self._age_text(r.when_iso)}); it supersedes the Tracker launch value until a '
                   f'fresh measurement is adopted')
        else:
            why = '; '.join(str(x) for x in self.load_reasons)
            src = 'config' + (f' ({why})' if why else '')
        return (f'Plumb line: gravity_world_xy=({r.gx_mmps2:.1f}, {r.gy_mmps2:.1f}) mm/s^2 in force '
                f'from {src}')

    def _age_text(self, when_iso: str) -> str:
        try:
            then = datetime.datetime.strptime(when_iso, '%Y-%m-%dT%H:%M:%SZ')
            now = datetime.datetime.strptime(self._now_iso(), '%Y-%m-%dT%H:%M:%SZ')
            return f'{(now - then).total_seconds() / 86400.0:.0f} days old'
        except (ValueError, TypeError):
            return 'age unknown'

    def initial_events(self) -> List[PlumbEvent]:
        """At start-up: publish the last accepted plumb vector right away so the
        Tracker runs on it even before (or without) a fresh measurement."""
        if self.template is not None and self.reference.source == 'plumb':
            return [PlumbEvent('publish', vector=self.vector_in_force)]
        return []

    # -- the feed ----------------------------------------------------------

    def feed_due(self, t_s: float) -> bool:
        return (self._est is not None
                and (self._last_feed_t is None or t_s - self._last_feed_t >= FEED_PERIOD_S
                     or t_s < self._last_feed_t))

    def feed(self, t_s: float, points) -> List[PlumbEvent]:
        """One Mocap frame (``points``: (n, 3) mm, every marker) at frame time
        ``t_s`` (s). Runs the finder, adds the result, and evaluates when due."""
        if self._est is None:
            return []
        with self._lock:
            if self._last_t is not None and t_s < self._last_t - 1.0:
                # The frame clock jumped back (QTM restart): the window is meaningless.
                self._est.clear()
                self._hint = None
                self._start_t = self._last_unhinted_t = self._last_prune_t = self._last_eval_t = None
            self._last_t = t_s
            self._last_feed_t = t_s
            if self._start_t is None:
                self._start_t = t_s
            unhinted = (self._hint is None or self._last_unhinted_t is None
                        or t_s - self._last_unhinted_t >= UNHINTED_PERIOD_S)
            if unhinted:
                self._last_unhinted_t = t_s
            res = pl.find_plumb_line(points, self.template, None if unhinted else self._hint)
            if res.ok:
                self._ever_found = True
                self._hint = res
            else:
                self._hint = None
                self._last_miss_codes = list(res.codes)
            self._est.add(t_s, res)
            if self._last_prune_t is None or t_s - self._last_prune_t >= 1.0:
                self._last_prune_t = t_s
                self._est.prune_before(t_s - WINDOW_S)
            if (t_s - self._start_t >= pl.MIN_WINDOW_S
                    and (self._last_eval_t is None or t_s - self._last_eval_t >= EVALUATE_PERIOD_S)):
                self._last_eval_t = t_s
                return self._evaluate()
        return []

    # -- the decision ------------------------------------------------------

    def _evaluate(self) -> List[PlumbEvent]:
        m = self._est.measure()
        d = pl.decide(m, self.reference)
        self._latest, self._latest_mono = d, self._clock()
        if isinstance(m, pl.PlumbLineMeasurement):
            self._last_numbers = m
            if m.ok:
                self._latest_meas, self._latest_meas_mono = m, self._latest_mono
        codes = tuple(sorted({r.code for r in d.reasons}))
        events: List[PlumbEvent] = []
        if d.outcome != pl.ADOPT:
            self._adopt_run = []                    # the settling run is broken
        if d.outcome == pl.ADOPT:
            self._reason = ''
            if not self._adopted:
                self._adopt_run = (self._adopt_run + [d])[-pl.ADOPT_CONSECUTIVE:]
                if self._run_agrees():
                    run_len = len(self._adopt_run)
                    self._adopt_run = []
                    events += self._adopt(m, 'auto', pl.format_summary(d) +
                                          f' [{run_len} consecutive agreeing windows]')
                else:
                    self._reason = (f'ADOPT_PENDING_CONFIRM: {len(self._adopt_run)} of '
                                    f'{pl.ADOPT_CONSECUTIVE} consecutive windows within the band; they must '
                                    f'agree within {pl.ADOPT_AGREE_MRAD:g} mrad (line still settling?)')
                    key = ('SETTLING', ())
                    if self._logged_key != key:
                        self._logged_key = key
                        events.append(PlumbEvent(
                            'info', f'Plumb line within the band but not yet confirmed: waiting for '
                                    f'{pl.ADOPT_CONSECUTIVE} consecutive windows that agree within '
                                    f'{pl.ADOPT_AGREE_MRAD:g} mrad before adopting'))
            else:
                self._state = S_ADOPTED
                # Hysteresis: a measurement hugging the band edge must not re-arm the drift WARN.
                if d.delta_mrad is not None and d.delta_mrad < pl.DRIFT_HYSTERESIS_FRAC * pl.ADOPT_BAND_MRAD:
                    self._logged_key = None         # a later drift may warn again
        elif d.outcome == pl.PENDING:
            self._reason = '; '.join(str(r) for r in d.reasons)
            key = (S_DRIFTED if self._adopted else S_PENDING, codes)
            self._state = key[0]
            if key != self._logged_key:
                self._logged_key = key
                summary = pl.format_summary(d)
                if self._adopted:
                    body = summary.replace('Plumb line PENDING owner acceptance (not applied): ', '')
                    events.append(PlumbEvent(
                        'warn', f'Plumb line has moved or drifted since adoption (NOT applied; the '
                                f'adopted vector stays in force for this launch): {body}. To apply '
                                f'it: {ACCEPT_COMMAND}'))
                else:
                    events.append(PlumbEvent('warn', f'{summary}. To accept it: {ACCEPT_COMMAND}'))
        else:                                       # REFUSED
            self._reason = '; '.join(str(r) for r in d.reasons)
            if not self._adopted:
                # (MONITOR, after adoption: a refusal changes nothing in force, is not a
                # drift and logs nothing; the state stays and ``reason`` shows why.)
                never = not self._ever_found
                self._state = S_NOT_SEEN if never else S_REFUSED
                key = (self._state, codes)
                if key != self._logged_key:
                    self._logged_key = key
                    if never:
                        miss = ', '.join(self._last_miss_codes) or 'no frame fed'
                        r = self.reference
                        events.append(PlumbEvent(
                            'info', f'Plumb line not seen yet ({miss}); keeping {r.source} '
                                    f'gravity_world_xy=({r.gx_mmps2:.1f}, {r.gy_mmps2:.1f}) mm/s^2'))
                    else:
                        events.append(PlumbEvent('warn', pl.format_summary(d)))
        return events

    def _run_agrees(self) -> bool:
        run = self._adopt_run
        if len(run) < pl.ADOPT_CONSECUTIVE:
            return False
        for i in range(len(run)):
            for j in range(i + 1, len(run)):
                a, b = run[i].measurement, run[j].measurement
                dg = math.hypot(a.gx_mmps2 - b.gx_mmps2, a.gy_mmps2 - b.gy_mmps2)
                if 1000.0 * dg / pl.GRAVITY_MMPS2 > pl.ADOPT_AGREE_MRAD:
                    return False
        return True

    def _adopt(self, m: pl.PlumbLineMeasurement, how: str, summary: str) -> List[PlumbEvent]:
        """Record ``m`` as the reference (persist, publish). A state-file write
        failure is an ERROR line; the vector is still applied for this launch."""
        events: List[PlumbEvent] = []
        rec = pl.accepted_record(m, self._now_iso(), how, previous=self.reference)
        try:
            os.makedirs(os.path.dirname(self.state_path) or '.', exist_ok=True)
            pl.dump_reference(self.state_path, rec)
        except OSError as e:
            events.append(PlumbEvent(
                'error', f'Could not persist the plumb line record to {self.state_path}: {e!r}; '
                         f'the vector is still used for this launch'))
        self.reference = rec
        self._adopted = True
        self._state = S_ADOPTED
        self._reason = ''
        self._logged_key = None
        events.append(PlumbEvent('info', summary))
        walked = pl.anchor_distance_mrad(rec)
        if how == 'auto' and walked > pl.ANCHOR_WARN_MRAD and not self._anchor_warned:
            self._anchor_warned = True
            a = rec.anchor
            events.append(PlumbEvent(
                'warn', f'Plumb line has walked {walked:.1f} mrad since the anchor '
                        f'({a.when_iso[:10] or "unknown date"}, {a.how or "?"}) across automatic adoptions '
                        f'(each within the {pl.ADOPT_BAND_MRAD:g} mrad band). If the new vector is right, '
                        f're-anchor it with the accept service: {ACCEPT_COMMAND}'))
        events.append(PlumbEvent('publish', vector=(rec.gx_mmps2, rec.gy_mmps2)))
        return events

    def accept(self) -> Tuple[bool, str, List[PlumbEvent]]:
        """The owner's explicit acceptance (``plumb_line/accept``). Applies the
        latest quality-passing measurement when the latest decision is PENDING
        (before adoption) or a drift (after), no older than ``ACCEPT_MAX_AGE_S``.
        Otherwise (False, why-there-is-nothing-to-accept, [])."""
        with self._lock:
            if self._est is None:
                return False, 'plumb line is DISABLED (no usable template); nothing to accept', []
            d, mono = self._latest, self._latest_mono
            if d is None:
                return (False, f'plumb line is {self._state}: no evaluation yet (a window of '
                               f'{pl.MIN_WINDOW_S:g} s is needed); nothing to accept', [])
            age = self._clock() - mono
            if age > ACCEPT_MAX_AGE_S:
                return (False, f'plumb line is {self._state}: the latest evaluation is {age:.1f} s old '
                               f'(max {ACCEPT_MAX_AGE_S:g} s), the line is not being seen now; '
                               f'nothing to accept', [])
            walked = pl.anchor_distance_mrad(self.reference)
            reanchor = (d.outcome == pl.ADOPT and self._adopted and walked > pl.ANCHOR_WARN_MRAD)
            if d.outcome != pl.PENDING and not reanchor:
                why = self._reason or ('the measurement is within the band of the vector in force'
                                       if d.outcome == pl.ADOPT else 'no measurement')
                return False, f'plumb line is {self._state}: {why}; nothing to accept', []
            m = d.measurement
            summary = pl.format_summary(d)
            self._latest = None
            events = self._adopt(m, 'owner', summary.replace('PENDING owner acceptance (not applied)',
                                                             'accepted by the owner (applied)'))
            gx, gy = self.vector_in_force
            what = ('re-anchored on the latest measurement' if reanchor else
                    summary.replace('PENDING owner acceptance (not applied)', 'accepted by the owner (applied)'))
            return True, (f'{what}. The Tracker Fit gravity vector changed mid-launch to '
                          f'({gx:.1f}, {gy:.1f}) mm/s^2 (applied at the next frame with no flight in '
                          f'progress)'), events

    # -- status ------------------------------------------------------------

    def status_values(self) -> dict:
        """The plumb_line_* values of mocap/status (strings), without keys' prefix
        handling: the node maps these onto the KEY_PLUMB_LINE_* names."""
        def f(v, spec):
            return '' if v is None or (isinstance(v, float) and not math.isfinite(v)) else format(v, spec)
        r = self.reference
        num = self._last_numbers
        good = self._latest_meas
        delta = self._latest.delta_mrad if self._latest is not None else None
        age = None
        if self._latest_mono is not None:
            age = self._clock() - self._latest_mono
        def xyz(v):
            if v is None or not np.all(np.isfinite(v)):
                return ''
            return ','.join(f'{float(c):.1f}' for c in v)
        susp = num.suspension_mm if num else None
        tip = (num.suspension_mm + num.direction * num.line_length_mm) if num else None
        return {
            'suspension_mm': xyz(susp), 'tip_mm': xyz(tip),
            'state': self._state,
            'gx': f(r.gx_mmps2, '.2f'), 'gy': f(r.gy_mmps2, '.2f'),
            'measured_gx': f(good.gx_mmps2 if good else None, '.2f'),
            'measured_gy': f(good.gy_mmps2 if good else None, '.2f'),
            'tilt_mrad': f(num.tilt_mrad if num else None, '.2f'),
            'delta_mrad': f(delta, '.2f'),
            'length_mm': f(num.line_length_mm if num else None, '.1f'),
            'swing_mm': f(num.swing_halfrange_mm if num else None, '.2f'),
            'reason': self._reason,
            'age_s': f(age, '.1f'),
        }
