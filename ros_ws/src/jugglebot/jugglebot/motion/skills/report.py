"""What the operator reads about an attempt: one line as it starts, one per
throw, one as it ends.

The executor's ``tick()`` lines (dispatches, splices, catch aims, re-aim
decisions, OUTCOME rows) are the RECORD — ``skill_node`` logs them at DEBUG,
which the launch console keeps off the screen while ``launch.log``, the
per-process log file and ``/rosout`` in the bag keep every one. This module
is the SCREEN: the executor fills a :class:`ThrowReport` per finalised
release, and the functions below turn those into the few lines an operator
reads live.

Timing words, all in the wall-clock seconds the schedule runs on:

- **release** — when the ball's flight actually began, minus when it was
  commanded to (:func:`release_error_s`): the fitted parabola traced back
  to the RELEASE HEIGHT on the way up, minus the THROW's release instant.
  The planner commands exactly that flight — release at the site's throw
  height (860 mm), land on the catch plane (830 mm -- R5 sitting 6's
  catch-high decision, 2026-10-05, briefly raised this to 930; the owner
  returned it to 830 on 2026-10-06, restoring the original contact speed)
  ``schedule.flight_s`` later (the ``|v| 4.166 m/s`` a 0.9 m skill announces
  today is that 860 -> 830 ballistic, not a same-height one; during the
  catch-high window it was 4.283 m/s for 860 -> 930) — so a throw that
  leaves on time reads 0 ms. It
  is read where the flight is known best (the tracker's converged
  ballistic fit), not from a telemetry sample; a 1 % error in the fitted
  arrival speed moves it about 9 ms at a 0.9 m apex.
- **arrival** — when the ball reached the catch plane, minus when the catch
  that met it was aimed to (its final aim, after any re-aims): how well the
  catch was timed.
- **seat** — the first SEATED possession reading, minus the TRACKER'S
  crossing of the catch plane (the fit's ``t_land``; since 2026-10-22 -- it
  was the SCHEDULED landing, whose zero used the COMMANDED apex and so carried
  the learner's ~40 ms low-apex bias on every self-throw).  The OUTCOME
  DEBUG line's ``seat=`` keeps the scheduled zero.  ``--`` with no fit.
- **contact** — when the cup was struck (the hand's measured velocity kicked
  below its feedforward, ``skill_node._contact_time``) minus the same
  crossing; + = the ball met the cup after the tracker's crossing time.
- **settle** — contact to the first SEATED reading: how long the ball
  bounces or rattles before it rests on the sensor (2026-10-21: BB feeds
  119 ms in the PLA cup, 252 ms in the ASA one at the same closing speed).
  ``--`` when either end is unobserved.

Pure Python: no ROS, no config imports.
"""

from __future__ import annotations

import dataclasses
import math
import re
from typing import List, Optional, Sequence, Tuple

from jugglebot.motion.trajectory.ballistics_bc import GRAVITY_MMS2


@dataclasses.dataclass(frozen=True)
class ThrowReport:
    """One finalised release, as the operator's throw line reports it.

    Every ``Optional`` is ``None`` when the thing was not observed (no
    converged fit, no possession observer wired, no catch aimed at this
    flight) — the line then leaves that field out rather than print a
    guess."""

    throw_no: int                    # 1-based release order in the attempt
    n_throws: int                    # releases the attempt's schedule plans
    ball_id: int
    caught: Optional[bool]           # the possession verdict latch
    row: bool                        # a learner row was written
    no_row_reason: str               # why not, when ``row`` is False
    apex_m: Optional[float]          # observed, above the catch plane
    landing_err_mm: Optional[Tuple[float, float]]   # landing - target (x, y)
    release_err_s: Optional[float]
    arrival_err_s: Optional[float]
    seat_s: Optional[float]          # seat - the tracker's crossing
    reaims: int = 0                  # accepted re-aims of the catch
    reaim_refused: str = ''          # code of the re-aim that was refused
    contact_s: Optional[float] = None   # cup struck - the tracker's crossing
    settle_s: Optional[float] = None    # first SEATED - cup struck
    #: The two-ball columns Stop (D2): the last throw is aimed at the ball the
    #: cup already holds, BY DESIGN, so it is not a catch attempt -- it is
    #: excluded from the operator's tally (:func:`end_line`, :func:`summarise`)
    #: and its line says so (2026-10-23, owner: the 47/48 read of the 48-run).
    stop: bool = False
    #: The goal ended on a Stop and this flight's FINAL Catch could not be
    #: verified (BUG-67, owner option 4 of TKT-38): ``caught`` is ``None``
    #: and the row is in neither side of the tally -- not a catch, not a
    #: miss -- like the Stop it ended beside. A real final miss is booked
    #: here, never as a catch. The operator's tally (:func:`summarise`) leaves
    #: it out; the records ledger counts it as thrown AND caught, but only
    #: on a COMPLETED goal whose row has a landing, i.e. a Memory row was
    #: written (:func:`record_counts`; owner's decisions in TKT-42 option 2
    #: and TKT-44).
    unverified: bool = False


@dataclasses.dataclass(frozen=True)
class FeedCatchReport:
    """One Ball Butler feed catch that seated (the feed has no THROW row of
    its own, so no :class:`ThrowReport`).  Same zero as the throw line: the
    tracker's crossing.  ``None`` fields print ``--``."""

    ball_id: int
    arrival_err_s: Optional[float]   # crossing - the catch's dispatched aim
    seat_s: Optional[float]
    contact_s: Optional[float]
    settle_s: Optional[float]
    #: The Feed's landing minus the point its thrower was aimed at (x, y),
    #: mm (the announced landing for both Feed paths, before any Catch-side
    #: bias walk; TKT-66): ``None`` without a converged Fit (IDEA-21;
    #: :func:`landing_score_mm`).
    landing_err_mm: Optional[Tuple[float, float]] = None


def release_error_s(t_land_s: float, z_land_mm: float, vz_land_mm_s: float,
                    z_release_mm: float,
                    t_release_cmd_s: float) -> Optional[float]:
    """The fitted flight's release instant minus the commanded one.

    The flight is the parabola through the catch-plane crossing
    ``(t_land_s, z_land_mm)`` arriving at ``vz_land_mm_s`` (< 0), under the
    planner's own gravity (``ballistics_bc.GRAVITY_MMS2``); it passed
    ``z_release_mm`` on the way up at ``t_land_s + tau``, ``tau`` the earlier
    root of ``z_land + vz·tau - g·tau²/2 = z_release``. ``None`` for a
    non-descending or non-physical estimate (one that never reached the
    release height)."""
    v = float(vz_land_mm_s)
    disc = v * v + 2.0 * GRAVITY_MMS2 * (float(z_land_mm) - float(z_release_mm))
    if not (v < 0.0) or not math.isfinite(disc) or disc < 0.0:
        return None
    tau = (v - math.sqrt(disc)) / GRAVITY_MMS2
    return float(t_land_s) + tau - float(t_release_cmd_s)


def _signed(fmt: str, value: float) -> str:
    """``fmt % value`` with a value that ROUNDS to zero printed as ``+0``,
    never the ``-0`` a tiny negative formats as."""
    text = fmt % (value,)
    return fmt % (0.0,) if float(text) == 0.0 else text


def _ms(seconds: float) -> str:
    return _signed('%+.0f', seconds * 1000.0) + ' ms'


def _seat_text(seat_s: Optional[float]) -> str:
    return ('--' if seat_s is None
            else '%s s (vs crossing)' % (_signed('%+.2f', seat_s),))


def _contact_text(contact_s: Optional[float]) -> str:
    return '--' if contact_s is None else _ms(contact_s)


def _settle_text(settle_s: Optional[float]) -> str:
    return ('--' if settle_s is None
            else '%s ms' % (_signed('%.0f', settle_s * 1000.0),))


def feed_line(r: FeedCatchReport) -> str:
    """``feed Ball 2 CAUGHT  arrival +12 ms  seat +0.26 s (vs crossing)
    contact +14 ms  settle 252 ms`` (INFO)."""
    parts = ['feed ball %d CAUGHT' % (r.ball_id,)]
    parts.append('arrival %s' % ('--' if r.arrival_err_s is None
                                 else _ms(r.arrival_err_s),))
    parts.append('seat %s' % (_seat_text(r.seat_s),))
    parts.append('contact %s' % (_contact_text(r.contact_s),))
    parts.append('settle %s' % (_settle_text(r.settle_s),))
    return '  '.join(parts)


def throw_line(r: ThrowReport) -> Tuple[str, str]:
    """``(severity, text)`` — WARN for a miss, INFO otherwise.

    ``throw 3/5 CAUGHT  apex 0.917 m  landed -4, +9 mm  release +15 ms
    arrival -8 ms  seat +0.08 s (vs crossing)  contact +14 ms  settle 82 ms
    re-aimed 1x``.  ``seat`` is referenced to the tracker's crossing time
    (not the scheduled landing); ``--`` marks a field with no evidence."""
    verdict = {True: 'CAUGHT', False: 'MISSED', None: 'released'}[r.caught]
    if r.stop:
        verdict = 'STOP (landed on the held ball, by design; not counted)'
    elif r.unverified:
        verdict = ('FINAL CATCH UNVERIFIABLE (the goal ended on a Stop; '
                   'not counted)')
    parts = ['throw %d/%d %s' % (r.throw_no, r.n_throws, verdict)]
    if r.apex_m is not None:
        parts.append('apex %.3f m' % (r.apex_m,))
    if r.landing_err_mm is not None:
        parts.append('landed %s, %s mm' % (_signed('%+.0f', r.landing_err_mm[0]),
                                           _signed('%+.0f', r.landing_err_mm[1])))
    if r.release_err_s is not None:
        parts.append('release %s' % (_ms(r.release_err_s),))
    if r.arrival_err_s is not None:
        parts.append('arrival %s' % (_ms(r.arrival_err_s),))
    parts.append('seat %s' % (_seat_text(r.seat_s),))
    parts.append('contact %s' % (_contact_text(r.contact_s),))
    parts.append('settle %s' % (_settle_text(r.settle_s),))
    if r.reaims or r.reaim_refused:
        text = 're-aimed %dx' % (r.reaims,)
        if r.reaim_refused:
            text += ', then refused (%s)' % (r.reaim_refused,)
        parts.append(text)
    if not r.row:
        parts.append('no learner row: %s' % (r.no_row_reason,))
    return (('WARN' if (r.caught is False and not r.stop) else 'INFO'),
            '  '.join(parts))


_PEAK = re.compile(r'peak ([a-z ]+?) ([-+\d.eE]+) ?(\S+) > ([-+\d.eE]+)')
# Appended by feasibility._where_suffix AFTER the peak/limit prefix (2026-10-11):
# "(leg 4 at t=0.200 s on the gated plan's clock)". Leg numbering is 0-based.
_WHERE = re.compile(r'\(leg (\d+) at t=([-+\d.]+) s')
_REJECTED = re.compile(r'^REJECTED_CYCLE_INFEASIBLE\((\w+): (.*)\)$', re.S)


def _compact(value: float) -> str:
    """``257921`` -> ``258k``; small values unchanged."""
    if abs(value) >= 10000.0:
        return '%.0fk' % (value / 1000.0,)
    return ('%.2f' % (value,)).rstrip('0').rstrip('.')


def short_refusal(message: str, limit: int = 90) -> str:
    """A planner refusal in a few words: its code and the number that broke.

    ``REJECTED_CYCLE_INFEASIBLE(LIMIT_JERK: <clock preamble>; peak leg jerk
    257921 mm/s³ > 150000 (leg 4 at t=0.200 s on the gated plan's clock))`` ->
    ``LIMIT_JERK: leg jerk 258k > 150k mm/s³ (leg 4 @ +0.200 s)``.
    The whole message stays in the DEBUG record; this is the screen's copy."""
    text = str(message).strip()
    m = _REJECTED.match(text)
    code, detail = (m.group(1), m.group(2)) if m else ('', text)
    detail_full = detail
    peak = _PEAK.search(detail)
    if peak is not None:
        what, value, unit, limit_v = peak.groups()
        try:
            detail = '%s %s > %s %s' % (what, _compact(float(value)),
                                        _compact(float(limit_v)), unit)
            where = _WHERE.search(detail_full)
            if where is not None:
                detail += ' (leg %s @ +%.3f s)' % (where.group(1),
                                                   float(where.group(2)))
        except ValueError:
            pass
    elif len(detail) > limit:
        detail = detail[:limit - 1].rstrip() + '…'
    return '%s: %s' % (code, detail) if code else detail


def start_line(label: str, n_throws: int, apex_m: float, *,
               memory_rows: Optional[int] = None,
               frame_offset_mm: Optional[float] = None,
               catch_time_offset_ms: float = 0.0,
               extra: str = '') -> str:
    """``self_toss started: 5 throws at apex 0.90 m · memory 4 rows ·
    mocap frame offset 1.5 mm``"""
    parts = ['%s started: %d throw%s at apex %.2f m%s'
             % (label, n_throws, '' if n_throws == 1 else 's', apex_m,
                (' ' + extra) if extra else '')]
    if memory_rows is not None:
        parts.append('memory %d rows' % (memory_rows,))
    if frame_offset_mm is not None:
        parts.append('mocap frame offset %.1f mm' % (frame_offset_mm,))
    if catch_time_offset_ms:
        parts.append('DEBUG catch_time_offset %s ms'
                     % (_signed('%+.0f', catch_time_offset_ms),))
    return ' · '.join(parts)


def end_line(label: str, end_code: str, end_message: str,
             reports: Sequence[ThrowReport],
             end_kind: str = '',
             shadow_landing_stop: bool = False,
             final_catch_unverifiable: bool = False,
             fed: bool = False,
             missed_catches: int = 0,
             human_tally: Optional[Tuple[int, int]] = None
             ) -> Tuple[str, str]:
    """``(severity, text)`` for the attempt's last line.

    ``final_catch_unverifiable`` (BUG-67): the goal ended on a Stop and its
    final Catch was booked unverifiable; the line says so and the tally
    leaves that Catch out.

    ``fed`` (BUG-77): the goal opened as an Empty start (Ball Butler's Feed of Ball 1 first). The line then starts
    with the bare pattern (so ``<pattern> ENDED`` / ``<pattern> done`` finds
    it) and carries `` · Empty start`` at the very end, after the
    tally; the start line keeps its ``(reload)`` label.

    ``missed_catches`` (FEAT-48): the Throws lost to an EMPTY Cup
    (``SkillExecutor.missed_catch_drops``, the same value :func:`drop_count`
    takes). They have no ThrowReport, so they are added to the Throws figure
    only (caught unchanged) and the tally says so in a few words; zero leaves
    the text exactly as before.

    ``human_tally`` (BUG-169): ``(human Throws claimed, caught)`` of a
    ``human_catch`` goal. Its Throws are a person's and have no ThrowReport,
    so the generic tally read ``0/0 caught`` ahead of the real ``human_catch
    result:`` line; with this the figure is that goal's own ``C/N caught``
    (same ``N/M caught`` shape the line parsers read). ``None`` leaves the
    text exactly as before.

    INFO when it completed or the operator stopped it, ERROR when anything
    else ended it — with the reason in a few words (:func:`short_refusal`).
    Always the catch count, and the spread of what flew.

    ``shadow_landing_stop`` (owner decision D2, 2026-09-30): the columns
    pattern's own end state — the schedule's last throw was aimed at the
    ball already held at the OTHER site (:func:`~jugglebot.motion.skills.
    schedule.compile_columns`'s docstring), so a CLEAN finish (``end_code``
    empty — nothing refused, every skill dispatched) leaves the platform
    holding both balls, not at an ordinary rest. Only meaningful when
    ``end_code`` is empty: a D3 drop or any other refusal already has its
    own, more specific, reason and takes priority."""
    # The Stop throw is not a catch attempt (ThrowReport.stop): the tally is
    # over the throws the cup was asked to catch.  The end code below still
    # rides beside it, so a run that ENDED on a real miss says so.
    suffix = ' · Empty start' if fed else ''
    thrown, caught = summarise(reports, missed_catches)
    if human_tally is not None:
        thrown, caught = int(human_tally[0]), int(human_tally[1])
        missed_catches = 0
    tally = '%d/%d caught' % (caught, thrown)
    lost = max(0, int(missed_catches))
    if lost:
        tally += ' (%d lost to an empty Cup)' % (lost,)
    if final_catch_unverifiable or any(r.unverified for r in reports):
        # BUG-67: the goal ended on a Stop and its final Catch is in neither
        # side of the count above.
        tally += ' · ended on a Stop, final Catch unverifiable'
    # The ranges share the count's base: the Stop's "landing" is a ball
    # striking the held ball by design, so its landing and release errors
    # would otherwise set the worst figure of a clean run (audit 2026-10-23).
    counted = [r for r in reports if not r.stop and not r.unverified]
    apexes = [r.apex_m for r in counted if r.apex_m is not None]
    if apexes:
        tally += ' · apex %.2f–%.2f m' % (min(apexes), max(apexes))
    worst = [max(abs(r.landing_err_mm[0]), abs(r.landing_err_mm[1]))
             for r in counted if r.landing_err_mm is not None]
    if worst:
        tally += ' · worst landing %.0f mm' % (max(worst),)
    scores, no_fit = landing_scores(reports)
    # TKT-66: a Throw lost to an EMPTY Cup has no Fit either, so scored plus
    # without-a-Fit equals the Throws figure above.
    no_fit += lost
    if scores:
        tally += ' · landing median %.0f mm over %d' % (
            median_mm(scores), len(scores))
        if no_fit:
            tally += ' (%d without a Fit)' % (no_fit,)
    releases = [r.release_err_s for r in counted
                if r.release_err_s is not None]
    if releases:
        tally += ' · release %s..%s' % (_ms(min(releases)), _ms(max(releases)))
    if not end_code:
        if shadow_landing_stop:
            return ('INFO',
                    '%s done (one ball held, the last ball rests on the '
                    'platform — not resumable, cone delivery is a later '
                    'rung): %s%s' % (label, tally, suffix))
        return 'INFO', '%s done: %s%s' % (label, tally, suffix)
    if end_code == 'STOPPED':
        return 'INFO', '%s stopped by the operator: %s%s' % (label, tally,
                                                           suffix)
    at = ' at the %s' % (end_kind,) if end_kind else ''
    reason = short_refusal(end_message) if end_message else ''
    if reason.startswith(end_code + ': '):
        reason = reason[len(end_code) + 2:]      # the code is already said
    if not reason or reason == end_code:
        return 'ERROR', '%s ENDED (%s)%s · %s%s' % (label, end_code, at, tally,
                                                     suffix)
    return 'ERROR', '%s ENDED (%s)%s: %s · %s%s' % (label, end_code, at, reason,
                                                    tally, suffix)


def landing_score_mm(err: Optional[Tuple[float, float]]) -> Optional[float]:
    """The landing score of one Throw (or Feed), in mm: the distance from the
    Fit's landing to the target Site, ``hypot`` of ``landing_err_mm``.
    ``None`` when there is no Fit (no landing, so no score; IDEA-21, owner's
    decision in TKT-63). Reads what the Throw report already carries."""
    if err is None:
        return None
    return float(math.hypot(float(err[0]), float(err[1])))


def landing_scores(reports: Sequence[ThrowReport]
                   ) -> Tuple[List[float], int]:
    """``(scores in Throw order, Throws without a Fit)`` over the Throws the
    Cup was asked to Catch (the same base as :func:`summarise`: the columns
    Stop and an ``unverified`` final Catch are left out). A Throw with no
    landing has no score and is counted in the second figure."""
    scores: List[float] = []
    no_fit = 0
    for r in reports:
        if r.stop or r.unverified:
            continue
        sc = landing_score_mm(r.landing_err_mm)
        if sc is None:
            no_fit += 1
        else:
            scores.append(sc)
    return scores, no_fit


def median_mm(values: Sequence[float]) -> float:
    """The median of a non-empty list (mean of the middle two when even)."""
    v = sorted(float(x) for x in values)
    n = len(v)
    if n == 0:
        raise ValueError('median of no scores')
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def summarise(reports: List[ThrowReport],
              missed_catches: int = 0) -> Tuple[int, int]:
    """``(throws, caught)`` for the Juggle result — from the reports, never
    from log text. ``missed_catches`` (FEAT-48, owner 2026-11-11) adds the
    Throws lost to an EMPTY Cup (no ThrowReport; ``SkillExecutor.
    missed_catch_drops``) to the Throws figure only: 9 caught of 10 Throws
    reads 9/10. Negative values are ignored. A missed Ball Butler Feed is
    not passed here (M counts Jugglebot's Throws).  The columns Stop (:attr:`ThrowReport.stop`) is neither a
    throw nor a catch here: it was never a catch attempt. An ``unverified``
    final Catch (BUG-67) is in neither side either; the records ledger counts
    it instead (:func:`record_counts`, owner's decision in TKT-42)."""
    counted = [r for r in reports if not r.stop and not r.unverified]
    return (len(counted) + max(0, int(missed_catches)),
            sum(1 for r in counted if r.caught))


def record_counts(reports: List[ThrowReport],
                  end_code: str = 'COMPLETED',
                  missed_catches: int = 0) -> Tuple[int, int]:
    """``(throws, caught)`` for the records ledger: :func:`summarise`'s count
    with an ``unverified`` final Catch added to BOTH sides. Owner's decision
    in TKT-42 (option 2), narrowed by TKT-44: a goal that ended on a Stop
    whose final Catch the bag cannot verify reads N/N in the ledger, but only
    when (1) the goal ended ``COMPLETED`` (``end_code``; an abort in the 0.5 s
    before the row finalised keeps the plain count) and (2) the row carries a
    landing: ``row`` is True (a Memory row was written, which needs a landing
    estimate, an Apex inside the band and BUG-76's admission) and
    ``landing_err_mm`` is set. The Juggle result, feedback and end line keep
    :func:`summarise`."""
    throws, caught = summarise(reports, missed_catches)
    if end_code != 'COMPLETED':
        return throws, caught
    n = sum(1 for r in reports
            if r.unverified and not r.stop and r.row
            and r.landing_err_mm is not None)
    return throws + n, caught + n


def record_landing_scores(reports: List[ThrowReport],
                          end_code: str = 'COMPLETED',
                          missed_catches: int = 0) -> Tuple[List[float], int]:
    """``(scores, without a Fit)`` for the records ledger, on the same base as
    :func:`record_counts`' Throws, so ``len(scores) + no_fit`` equals them
    (owner's answer in TKT-66 (b)). :func:`landing_scores`, plus each Throw
    lost to an EMPTY Cup (``missed_catches``; no ThrowReport, no Fit) as
    without a Fit, plus the ``unverified`` final Catch that
    :func:`record_counts` adds (a ``COMPLETED`` goal, a row with a landing):
    it has a landing, so it is scored."""
    scores, no_fit = landing_scores(reports)
    no_fit += max(0, int(missed_catches))
    if end_code == 'COMPLETED':
        for r in reports:
            if (r.unverified and not r.stop and r.row
                    and r.landing_err_mm is not None):
                sc = landing_score_mm(r.landing_err_mm)
                if sc is not None:
                    scores.append(sc)
    return scores, no_fit


def drop_count(reports: List[ThrowReport], feed_missed: int = 0,
               missed_catches: int = 0) -> int:
    """Drops in one Attempt, for the records ledger's "Drops to date" (FEAT-47).

    A drop is a ball thrown to be caught by Jugglebot that was not caught
    (owner's answers, TKT-55). Per :class:`ThrowReport`: a drop unless it is
    the columns Stop (``stop``: never a catch attempt) or an ``unverified``
    final Catch (BUG-67: neither caught nor missed). ``caught`` False is a
    miss; ``None`` is a ball still in the air, or with no verdict, when the
    Attempt ended -- also a drop (a Fault, a refused Segment, a Stop).
    ``feed_missed`` adds the Ball Butler Feeds that missed the Cup (thrown by
    the Ball Butler to be caught by Jugglebot). ``missed_catches`` adds the
    Throws lost to an EMPTY Cup, which end the Attempt MISSED_CATCH with no
    ThrowReport (``SkillExecutor.missed_catch_drops``). Negative values are
    ignored. The same ``missed_catches`` also adds to the Throws figure of
    :func:`summarise` (FEAT-48); the drops count is unaffected by that.

    Shares one base with :func:`caught_count` (the same balls, the same
    exclusions): ``drop_count + caught_count`` is the Attempt's balls thrown
    to be caught by Jugglebot, the denominator of the records ledger's
    percentage caught."""
    n = sum(1 for r in reports
            if not r.stop and not r.unverified and r.caught is not True)
    return n + max(0, int(feed_missed)) + max(0, int(missed_catches))


def caught_count(reports: List[ThrowReport], feeds_caught: int = 0) -> int:
    """Catches in one Attempt that pair with :func:`drop_count`, for the
    records ledger's "caught" figure (owner, 2026-11-11).

    Shares one base with :func:`drop_count`: a ball thrown to be caught by
    Jugglebot is either counted there (not caught) or here (caught), never
    both and never neither. Per :class:`ThrowReport`: ``caught`` True, unless
    it is the columns Stop (never a catch attempt) or an ``unverified`` final
    Catch (neither caught nor missed). ``feeds_caught`` adds the Ball Butler
    Feeds that seated in the Cup (``SkillExecutor.feed_reports``, one
    :class:`FeedCatchReport` each; a Feed has no ThrowReport of its own, so
    nothing is counted twice); a missed Feed is a drop there. A negative
    value is ignored."""
    n = sum(1 for r in reports
            if not r.stop and not r.unverified and r.caught is True)
    return n + max(0, int(feeds_caught))
