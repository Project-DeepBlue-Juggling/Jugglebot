#!/usr/bin/env python3
"""Mocap plumb line over a recorded bag: measure, inspect and (explicitly) accept the
horizontal gravity vector the Tracker's Fit uses, without the live nodes.

Runs ``jugglebot.plumb_line`` (the same module the node uses) over ``/mocap_data``:

    python tools/plumb_line_gravity.py <bag dir or .mcap> [--start S --end S]
        [--window 12] [--step 2] [--state-file PATH] [--write-state PATH [--accept-pending]] [--out DIR]

* every frame (labelled and unlabelled markers) goes to ``find_plumb_line``, hinted with
  the last good observation, plus an UNHINTED pass about once a second (the hinted path
  cannot report a second bracket);
* a window slides over the recording; each window's measurement and EVERY gate reason is
  recorded. The result is the best quality-passing window (smallest swing, then smallest
  sigma). If none passes the report says so and counts how often each reason occurred;
* whole-recording context for a first sighting: bracket match counts, bracket position,
  line length and scatter, the tip's swing over time (still damping?), and the pendulum
  period against 2*pi*sqrt(L/g) (a mismatch suggests the tip marker is not the plumb bob);
* ``decide()`` against the reference (``--state-file`` via ``load_reference``, else the
  config vector), the delta in mrad, and the FEAT-27 expectation check;
* writes ``report.md`` and ``result.json`` under ``temp/reports/plumb_line/<bag stem>/``
  (or ``--out``). It NEVER writes config. An accepted-state file is written ONLY with an
  explicit ``--write-state PATH``, only when the chosen window passed quality AND
  ``decide()`` says ADOPT (``how='offline'``). A PENDING decision (bigger than the band,
  or a moved suspension point / changed line length) is written only with the extra
  explicit ``--accept-pending`` (``how='offline-owner'``: an owner acceptance, which also
  re-anchors); REFUSED never writes. Otherwise the tool refuses and says which (exit 2).

Exit status: 0 a quality-passing window was found, 1 none passed, 2 ``--write-state``
refused or bad input.

Bag reading needs ``mcap`` + ``mcap_ros2`` (the PDJ venv); imported lazily, so the core
(:func:`analyse_frames`) works on any iterable of ``(t_s, points Nx3)``.
"""
from __future__ import annotations

import argparse
import collections
import datetime
import json
import math
import os
import sys
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(REPO, 'ros_ws', 'src', 'jugglebot')
if PKG not in sys.path:
    sys.path.insert(0, PKG)

from jugglebot import plumb_line as pl  # noqa: E402
from jugglebot.tracking.ballistics import GRAVITY_MMPS2  # noqa: E402

TOPIC = '/mocap_data'
DEFAULT_WINDOW_S = 12.0
DEFAULT_STEP_S = 2.0
#: Seconds of recording between unhinted finder passes.
UNHINTED_EVERY_S = 1.0
#: Bucket length (s) of the swing-over-time table.
SWING_BUCKET_S = 5.0
#: Fallback config vector when jugglebot.hardware_config is not importable.
FALLBACK_CONFIG_XY = (43.0, 83.0)

#: FEAT-27 Sitting pass criterion: the ball-flight estimate (mrad toward +x, +y) and the
#: per-axis pass band.
FEAT27_EXPECT_MRAD = (4.4, 8.5)
FEAT27_BAND_MRAD = 1.5

#: Pendulum period check: the horizontal tip motion must be at least this large (RMS, mm)
#: to have a measurable period (Mocap noise is ~0.2-0.3 mm per axis), and the measured
#: period must be within this fraction of 2*pi*sqrt(L/g).
PERIOD_MIN_RMS_MM = 0.6
PERIOD_TOL_FRAC = 0.15
#: Search band (Hz) for the swing frequency; a 1-3 m line swings at 0.29-0.5 Hz.
PERIOD_BAND_HZ = (0.1, 2.0)
PERIOD_GRID_HZ = 50.0


# ---------------------------------------------------------------------------
#  Bag reading (lazy mcap)
# ---------------------------------------------------------------------------

def find_mcap(bag: str) -> str:
    if os.path.isfile(bag):
        return bag
    import glob
    cands = sorted(glob.glob(os.path.join(bag, '*.mcap')))
    if not cands:
        raise SystemExit(f'no .mcap under {bag}')
    return cands[0]


def bag_stem(bag: str) -> str:
    b = os.path.abspath(bag)
    if os.path.isfile(b):
        return os.path.splitext(os.path.basename(b))[0]
    return os.path.basename(b.rstrip('/\\'))


def frame_time(msg, t_bag: float) -> float:
    """msg.stamp when non-zero, else the bag log time (as tools/probes/tracker_bag_replay.py)."""
    s = float(msg.stamp.sec) + float(msg.stamp.nanosec) * 1e-9
    return s if s != 0.0 else t_bag


def iter_bag_frames(bag: str):
    """Yield (t_s, (n, 3) float array of every marker, mm, Mocap frame) per /mocap_data."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    with open(find_mcap(bag), 'rb') as fh:
        reader = make_reader(fh, decoder_factories=[DecoderFactory()])
        for _schema, channel, message, msg in reader.iter_decoded_messages(topics=[TOPIC]):
            pts = np.array([(m.position.x, m.position.y, m.position.z) for m in msg.markers],
                           dtype=float).reshape(-1, 3)
            yield frame_time(msg, message.log_time * 1e-9), pts


def slice_frames(frames: Iterable, start_s: Optional[float], end_s: Optional[float]):
    """Frames within [start, end] seconds RELATIVE to the first frame (lazy; stops at end)."""
    t0 = None
    for t, pts in frames:
        if t0 is None:
            t0 = t
        rel = t - t0
        if end_s is not None and rel > end_s:
            break
        if start_s is not None and rel < start_s:
            continue
        yield t, pts


# ---------------------------------------------------------------------------
#  Core
# ---------------------------------------------------------------------------

@dataclass
class WindowResult:
    t_start: float                  # seconds relative to the first frame
    t_end: float
    meas: object                    # PlumbLineMeasurement or PlumbLineRefusal
    codes: List[str]

    @property
    def ok(self) -> bool:
        return bool(getattr(self.meas, 'ok', False))

    @property
    def has_numbers(self) -> bool:
        return hasattr(self.meas, 'gx_mmps2')


@dataclass
class Analysis:
    n_frames: int = 0
    t0: float = 0.0
    duration_s: float = 0.0
    counts: Dict[str, int] = field(default_factory=dict)
    n_unhinted: int = 0
    n_unhinted_ambiguous: int = 0
    reason_frames: Dict[str, int] = field(default_factory=dict)
    windows: List[WindowResult] = field(default_factory=list)
    best: Optional[WindowResult] = None
    reason_windows: Dict[str, int] = field(default_factory=dict)
    context: dict = field(default_factory=dict)
    decision: object = None
    reference_reasons: list = field(default_factory=list)


def find_over_frames(frames: Iterable, template) -> Tuple[List[Tuple[float, object]], Analysis, list, list]:
    """Run the finder over every frame. Returns (samples [(t_rel, result)], Analysis with
    frame counts, tips [(t_rel, tip xyz)], brackets [(3,3)])."""
    a = Analysis(counts=collections.OrderedDict(one_bracket=0, no_bracket=0, ambiguous=0))
    samples: List[Tuple[float, object]] = []
    tips, brackets = [], []
    hint = None
    next_unhinted = None
    reason_frames: collections.Counter = collections.Counter()
    t0 = None
    t_last = 0.0
    for t, pts in frames:
        if t0 is None:
            t0 = t
            a.t0 = t
        rel = t - t0
        t_last = rel
        a.n_frames += 1
        res = pl.find_plumb_line(pts, template, hint=hint)
        if next_unhinted is None or rel >= next_unhinted:
            next_unhinted = rel + UNHINTED_EVERY_S
            a.n_unhinted += 1
            un = pl.find_plumb_line(pts, template, hint=None)
            if not un.ok and pl.R_BRACKET_AMBIGUOUS in un.codes:
                a.n_unhinted_ambiguous += 1
                a.counts['ambiguous'] += 1
                reason_frames[pl.R_BRACKET_AMBIGUOUS] += 1
                samples.append((rel, un))
                hint = None
                continue
            if not res.ok and un.ok:
                res = un
        samples.append((rel, res))
        if res.ok:
            hint = res
            a.counts['one_bracket'] += 1
            tips.append((rel, res.tip_mm))
            brackets.append(res.bracket_mm)
        else:
            codes = res.codes
            for c in codes:
                reason_frames[c] += 1
            if pl.R_NO_BRACKET in codes or pl.R_TOO_FEW_POINTS in codes:
                a.counts['no_bracket'] += 1
            elif pl.R_BRACKET_AMBIGUOUS in codes:
                a.counts['ambiguous'] += 1
            else:                                   # a bracket was found, the tip was not
                a.counts['one_bracket'] += 1
    a.duration_s = t_last
    a.reason_frames = dict(reason_frames)
    return samples, a, tips, brackets


def slide_windows(samples: Sequence[Tuple[float, object]], template, window_s: float,
                  step_s: float) -> List[WindowResult]:
    """Measure every window [t, t + window_s] stepped by step_s. A recording shorter than
    one window gives a single window over all of it (which will fail WINDOW_TOO_SHORT or
    pass, as the module decides)."""
    if not samples:
        return []
    ts = np.array([s[0] for s in samples])
    t_first, t_last = float(ts[0]), float(ts[-1])
    starts = []
    t = t_first
    while t + window_s <= t_last + 1e-9:
        starts.append(t)
        t += step_s
    if not starts:
        starts = [t_first]
    out = []
    for s in starts:
        lo = int(np.searchsorted(ts, s, side='left'))
        hi = int(np.searchsorted(ts, s + window_s, side='right'))
        est = pl.PlumbLineEstimator(template)
        for rel, res in samples[lo:hi]:
            est.add(rel, res)
        m = est.measure()
        out.append(WindowResult(s, min(s + window_s, t_last), m, [r.code for r in m.reasons]))
    return out


def pick_best(windows: Sequence[WindowResult]) -> Tuple[Optional[WindowResult], bool]:
    """(best window, passed). Passing windows rank by (swing, sigma); with none passing the
    least-bad window with numbers (smallest swing) is returned with passed=False."""
    good = [w for w in windows if w.ok]
    if good:
        return min(good, key=lambda w: (w.meas.swing_halfrange_mm, w.meas.sigma_mrad)), True
    numbered = [w for w in windows if w.has_numbers]
    if numbered:
        return min(numbered, key=lambda w: (len(w.codes), w.meas.swing_halfrange_mm)), False
    return (windows[0] if windows else None), False


def swing_over_time(tips: Sequence[Tuple[float, np.ndarray]], bucket_s: float = SWING_BUCKET_S) -> List[dict]:
    """Tip swing half-range (mm, larger of x / y at the module's percentiles) per bucket."""
    if not tips:
        return []
    t = np.array([x[0] for x in tips])
    P = np.array([x[1] for x in tips])
    out = []
    b0 = float(t[0])
    n = int(math.floor((t[-1] - b0) / bucket_s)) + 1
    for k in range(n):
        sel = (t >= b0 + k * bucket_s) & (t < b0 + (k + 1) * bucket_s)
        if sel.sum() < 10:
            continue
        lo, hi = np.percentile(P[sel][:, :2], pl.SWING_PERCENTILES, axis=0)
        out.append({'t_s': float(b0 + k * bucket_s), 'swing_halfrange_mm': float(np.max((hi - lo) / 2.0)),
                    'frames': int(sel.sum())})
    return out


def estimate_period(tips: Sequence[Tuple[float, np.ndarray]]) -> dict:
    """Dominant swing period (s) of the tip's horizontal motion, by the peak of the FFT of
    the complex signal x + iy (so a circular or elliptical swing is one peak), zero-padded
    and parabola-refined. ``period_s`` is None when the motion is too small to measure."""
    if len(tips) < 50:
        return {'period_s': None, 'rms_mm': None, 'note': 'too few tip frames'}
    t = np.array([x[0] for x in tips])
    P = np.array([x[1] for x in tips])
    span = float(t[-1] - t[0])
    if span < 4.0:
        return {'period_s': None, 'rms_mm': None, 'note': f'recording of {span:.1f} s is too short'}
    grid = np.arange(t[0], t[-1], 1.0 / PERIOD_GRID_HZ)
    x = np.interp(grid, t, P[:, 0])
    y = np.interp(grid, t, P[:, 1])
    z = (x - x.mean()) + 1j * (y - y.mean())
    rms = float(np.sqrt(np.mean(np.abs(z) ** 2)))
    if rms < PERIOD_MIN_RMS_MM:
        return {'period_s': None, 'rms_mm': rms,
                'note': f'tip motion {rms:.2f} mm RMS is below {PERIOD_MIN_RMS_MM:g} mm: no measurable period'}
    n = len(z)
    nfft = 1 << int(math.ceil(math.log2(n * 8)))
    spec = np.abs(np.fft.fft(z * np.hanning(n), nfft))
    f = np.fft.fftfreq(nfft, d=1.0 / PERIOD_GRID_HZ)
    band = (np.abs(f) >= PERIOD_BAND_HZ[0]) & (np.abs(f) <= PERIOD_BAND_HZ[1])
    if not band.any():
        return {'period_s': None, 'rms_mm': rms, 'note': 'no spectral band'}
    idx = int(np.argmax(np.where(band, spec, 0.0)))
    if 0 < idx < nfft - 1:
        a, b, c = spec[idx - 1], spec[idx], spec[idx + 1]
        den = a - 2 * b + c
        off = 0.5 * (a - c) / den if den != 0 else 0.0
    else:
        off = 0.0
    df = PERIOD_GRID_HZ / nfft
    freq = abs(float(f[idx]) + off * df * (1 if f[idx] >= 0 else -1))
    if freq <= 0:
        return {'period_s': None, 'rms_mm': rms, 'note': 'zero frequency peak'}
    return {'period_s': 1.0 / freq, 'rms_mm': rms, 'note': ''}


def context_summary(a: Analysis, tips, brackets) -> dict:
    ctx: dict = {}
    if brackets:
        B = np.array(brackets)
        Bm = B.mean(axis=0)
        ctx['bracket_markers_mm'] = Bm.tolist()
        ctx['bracket_centroid_mm'] = Bm.mean(axis=0).tolist()
        ctx['bracket_scatter_mm'] = float(np.max(np.sqrt(np.mean(np.sum((B - Bm) ** 2, axis=2), axis=0))))
    if tips:
        P = np.array([x[1] for x in tips])
        # The line length needs the suspension point: use the best window's if present,
        # else the length from the per-frame observations is unavailable here.
        ctx['tip_mean_mm'] = P.mean(axis=0).tolist()
    ctx['swing_over_time'] = swing_over_time(tips)
    ctx['pendulum'] = estimate_period(tips)
    return ctx


def attach_lengths(ctx: dict, samples) -> None:
    """Line length mean/SD over every valid frame, and the period comparison."""
    lens = np.array([r.line_length_mm for _t, r in samples if getattr(r, 'ok', False)])
    if len(lens):
        ctx['line_length_mm'] = float(lens.mean())
        ctx['line_length_sd_mm'] = float(lens.std())
        L = float(lens.mean())
        expect = 2.0 * math.pi * math.sqrt(L / GRAVITY_MMPS2)
        p = ctx.get('pendulum', {})
        p['expected_period_s'] = expect
        got = p.get('period_s')
        if got is None:
            p['period_ok'] = None
        else:
            p['period_ok'] = bool(abs(got - expect) / expect <= PERIOD_TOL_FRAC)
            p['period_error_frac'] = float((got - expect) / expect)


def feat27_check(tilt_x_mrad: float, tilt_y_mrad: float) -> List[dict]:
    out = []
    for axis, got, exp in (('x', tilt_x_mrad, FEAT27_EXPECT_MRAD[0]), ('y', tilt_y_mrad, FEAT27_EXPECT_MRAD[1])):
        out.append({'axis': axis, 'measured_mrad': float(got), 'expected_mrad': exp,
                    'delta_mrad': float(got - exp), 'band_mrad': FEAT27_BAND_MRAD,
                    'pass': bool(abs(got - exp) <= FEAT27_BAND_MRAD)})
    return out


def analyse_frames(frames: Iterable, template, reference, window_s: float = DEFAULT_WINDOW_S,
                   step_s: float = DEFAULT_STEP_S) -> Analysis:
    """The whole analysis over an iterable of (t_s, points Nx3)."""
    samples, a, tips, brackets = find_over_frames(frames, template)
    a.windows = slide_windows(samples, template, window_s, step_s)
    a.best, passed = pick_best(a.windows)
    rc: collections.Counter = collections.Counter()
    for w in a.windows:
        rc.update(set(w.codes))
    a.reason_windows = dict(rc)
    a.context = context_summary(a, tips, brackets)
    attach_lengths(a.context, samples)
    a.context['passed'] = passed
    if a.best is not None:
        a.decision = pl.decide(a.best.meas, reference)
    return a


# ---------------------------------------------------------------------------
#  Reporting
# ---------------------------------------------------------------------------

def _f(v):
    if isinstance(v, (np.floating, np.integer)):
        return v.item()
    if isinstance(v, np.ndarray):
        return v.tolist()
    return v


def meas_to_dict(m) -> dict:
    if not hasattr(m, 'gx_mmps2'):
        return {'numbers': False, 'frames_used': m.frames_used, 'frames_offered': m.frames_offered,
                'window_s': m.window_s}
    d = {'numbers': True}
    for k in ('gx_mmps2', 'gy_mmps2', 'tilt_x_mrad', 'tilt_y_mrad', 'tilt_mrad', 'line_length_mm',
              'bracket_rms_mm', 'bracket_scatter_mm', 'length_sd_mm', 'window_s', 'frames_used',
              'frames_offered', 'swing_halfrange_mm', 'sigma_x_mrad', 'sigma_y_mrad', 'sigma_mrad',
              'sigma_method', 't_start', 't_end'):
        d[k] = _f(getattr(m, k))
    d['suspension_mm'] = _f(m.suspension_mm)
    d['bracket_mm'] = _f(m.bracket_mm)
    d['direction'] = _f(m.direction)
    return d


def result_dict(a: Analysis, meta: dict) -> dict:
    best = a.best
    dec = a.decision
    out = dict(meta)
    out.update({
        'passed_quality': bool(a.context.get('passed')),
        'frames': a.n_frames, 'duration_s': a.duration_s,
        'bracket_frames': dict(a.counts), 'unhinted_passes': a.n_unhinted,
        'unhinted_ambiguous': a.n_unhinted_ambiguous,
        'frame_reason_counts': a.reason_frames,
        'windows': [{'t_start': w.t_start, 't_end': w.t_end, 'ok': w.ok, 'codes': w.codes,
                     'swing_halfrange_mm': getattr(w.meas, 'swing_halfrange_mm', None),
                     'sigma_mrad': getattr(w.meas, 'sigma_mrad', None)} for w in a.windows],
        'window_reason_counts': a.reason_windows,
        'context': a.context,
        'chosen': None if best is None else {'t_start': best.t_start, 't_end': best.t_end, 'ok': best.ok,
                                             'codes': best.codes, 'measurement': meas_to_dict(best.meas)},
    })
    if dec is not None:
        out['decision'] = {'outcome': dec.outcome, 'reasons': [str(r) for r in dec.reasons],
                           'delta_mrad': dec.delta_mrad, 'delta_suspension_mm': dec.delta_suspension_mm,
                           'delta_length_mm': dec.delta_length_mm,
                           'reference': pl.reference_to_dict(dec.reference),
                           'summary': pl.format_summary(dec)}
        m = best.meas
        if hasattr(m, 'tilt_x_mrad'):
            gx, gy = dec.reference.gx_mmps2, dec.reference.gy_mmps2
            out['decision']['delta_x_mrad'] = 1000.0 * (m.gx_mmps2 - gx) / GRAVITY_MMPS2
            out['decision']['delta_y_mrad'] = 1000.0 * (m.gy_mmps2 - gy) / GRAVITY_MMPS2
            out['feat27'] = feat27_check(m.tilt_x_mrad, m.tilt_y_mrad)
    return _jsonable(out)


def _jsonable(o):
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    return _f(o)


def render_table(res: dict) -> str:
    """The short table printed to the console and placed in the report."""
    ch = res.get('chosen')
    dec = res.get('decision')
    if ch is None or not ch['measurement'].get('numbers'):
        return 'No measurement could be computed.'
    m = ch['measurement']
    lines = []
    lines.append(f"chosen window  t = {ch['t_start']:.1f} .. {ch['t_end']:.1f} s"
                 f"   quality {'PASS' if ch['ok'] else 'FAIL ' + ','.join(ch['codes'])}")
    lines.append(f"gravity_world_xy  ({m['gx_mmps2']:.2f}, {m['gy_mmps2']:.2f}) mm/s^2")
    lines.append(f"tilt  x {m['tilt_x_mrad']:+.2f}  y {m['tilt_y_mrad']:+.2f}  total {m['tilt_mrad']:.2f} mrad"
                 f"   1-sigma x {m['sigma_x_mrad']:.2f} y {m['sigma_y_mrad']:.2f} total {m['sigma_mrad']:.2f} mrad"
                 f" ({m['sigma_method']}; gate {pl.MAX_SIGMA_MRAD:g} mrad, blocks only: "
                 f"{'PASS' if m['sigma_method'] != 'blocks' or m['sigma_mrad'] <= pl.MAX_SIGMA_MRAD else 'FAIL'})")
    if dec is not None:
        ref = dec['reference']
        lines.append(f"reference ({ref['source']}, {ref.get('when') or 'no date'})  "
                     f"({ref['gx_mmps2']:.2f}, {ref['gy_mmps2']:.2f}) mm/s^2")
        lines.append(f"delta to reference  x {dec['delta_x_mrad']:+.2f}  y {dec['delta_y_mrad']:+.2f}  "
                     f"total {dec['delta_mrad'] if dec['delta_mrad'] is not None else float('nan'):.2f} mrad")
    for c in res.get('feat27', []):
        lines.append(f"FEAT-27 {c['axis']}: measured {c['measured_mrad']:+.2f} mrad vs expected "
                     f"{c['expected_mrad']:+.1f} (delta {c['delta_mrad']:+.2f}, band {c['band_mrad']:g})  "
                     f"{'PASS' if c['pass'] else 'FAIL'}")
    return '\n'.join(lines)


def render_report(res: dict) -> str:
    ctx = res['context']
    L = []
    L.append(f"# Plumb line over bag `{res['bag']}`\n")
    L.append(f"- date: {res['date']}; time range {res['time_range_s'][0]} .. {res['time_range_s'][1]} s "
             f"(relative to the first frame); window {res['args']['window']:g} s, step {res['args']['step']:g} s")
    L.append(f"- template: `{res['template_source']}`")
    L.append(f"- frames {res['frames']} over {res['duration_s']:.1f} s; quality-passing window found: "
             f"**{'yes' if res['passed_quality'] else 'NO'}**\n")
    dec = res.get('decision')
    if dec:
        L.append(f"**{dec['summary']}**\n")
    L.append('```\n' + render_table(res) + '\n```\n')
    if res['reference_reasons']:
        L.append('Reference notes: ' + '; '.join(res['reference_reasons']) + '\n')
    L.append('## Bracket frames\n')
    bf = res['bracket_frames']
    L.append(f"- exactly one bracket match: {bf.get('one_bracket', 0)}; none: {bf.get('no_bracket', 0)}; "
             f"ambiguous: {bf.get('ambiguous', 0)} (of {res['unhinted_passes']} unhinted passes, "
             f"{res['unhinted_ambiguous']} ambiguous)")
    if res['frame_reason_counts']:
        L.append('- per-frame reasons: ' + ', '.join(f'{k} x{v}' for k, v in sorted(res['frame_reason_counts'].items())))
    if 'bracket_centroid_mm' in ctx:
        c = ctx['bracket_centroid_mm']
        L.append(f"- bracket centroid ({c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f}) mm, marker scatter {ctx['bracket_scatter_mm']:.2f} mm")
    if 'line_length_mm' in ctx:
        L.append(f"- line length {ctx['line_length_mm']:.1f} mm, per-frame SD {ctx['line_length_sd_mm']:.2f} mm")
    L.append('\n## Pendulum\n')
    p = ctx.get('pendulum', {})
    if p.get('period_s') is not None and 'expected_period_s' in p:
        verdict = 'consistent' if p.get('period_ok') else 'MISMATCH: the tip marker may not be the plumb bob'
        L.append(f"- measured period {p['period_s']:.3f} s vs 2*pi*sqrt(L/g) = {p['expected_period_s']:.3f} s "
                 f"({100 * p['period_error_frac']:+.1f} %): {verdict}")
    else:
        L.append(f"- period not measured: {p.get('note', 'no tip frames')}"
                 + (f" (expected {p['expected_period_s']:.3f} s)" if 'expected_period_s' in p else ''))
    L.append('\n## Swing over time\n')
    L.append('| t (s) | swing half-range (mm) | frames |\n|---:|---:|---:|')
    for s in ctx.get('swing_over_time', []):
        L.append(f"| {s['t_s']:.0f} | {s['swing_halfrange_mm']:.2f} | {s['frames']} |")
    sw = ctx.get('swing_over_time', [])
    if len(sw) >= 2:
        first, last = sw[0]['swing_halfrange_mm'], sw[-1]['swing_halfrange_mm']
        L.append(f"\nFirst bucket {first:.2f} mm, last {last:.2f} mm: "
                 + ('still damping' if last < 0.9 * first else 'not damping') + '.')
    L.append('\n## Windows\n')
    nwin = len(res['windows'])
    npass = sum(1 for w in res['windows'] if w['ok'])
    L.append(f"{npass} of {nwin} windows passed quality.")
    if res['window_reason_counts']:
        L.append('\nGate reasons (windows in which each occurred):\n')
        for k, v in sorted(res['window_reason_counts'].items(), key=lambda kv: -kv[1]):
            L.append(f"- {k}: {v} of {nwin}")
    L.append('\n| start (s) | end (s) | ok | swing (mm) | sigma (mrad) | reasons |\n|---:|---:|:--:|---:|---:|---|')
    for w in res['windows']:
        sw_ = '' if w['swing_halfrange_mm'] is None else f"{w['swing_halfrange_mm']:.2f}"
        sg = '' if w['sigma_mrad'] is None else f"{w['sigma_mrad']:.2f}"
        L.append(f"| {w['t_start']:.1f} | {w['t_end']:.1f} | {'yes' if w['ok'] else 'no'} | {sw_} | {sg} | "
                 f"{', '.join(w['codes'])} |")
    L.append('\nThis tool never writes config. To adopt the vector, use `--write-state PATH` (a passed '
             'window with an ADOPT decision; PENDING needs `--accept-pending`) and then the Tracker reads that record; changing the config constant is a '
             'separate, explicit step.')
    return '\n'.join(L) + '\n'


# ---------------------------------------------------------------------------
#  CLI
# ---------------------------------------------------------------------------

def config_xy() -> Tuple[float, float]:
    try:
        import jugglebot.hardware_config as hw
        v = hw.TRACKING_GRAVITY_WORLD_XY_MMPS2
        return float(v[0]), float(v[1])
    except Exception:
        return FALLBACK_CONFIG_XY


def run(frames: Iterable, args, bag_name: str, now: Optional[datetime.datetime] = None) -> int:
    """Everything after the frames are in hand; separate from main() so tests need no bag."""
    now = now or datetime.datetime.now()
    template = pl.load_plumb_template()
    ref_reasons: list = []
    if args.state_file:
        reference, ref_reasons = pl.load_reference(args.state_file, config_xy())
    else:
        reference = pl.config_reference(config_xy())
    a = analyse_frames(slice_frames(frames, args.start, args.end), template, reference,
                       window_s=args.window, step_s=args.step)
    meta = {'bag': bag_name, 'date': now.date().isoformat(), 'generated': now.isoformat(timespec='seconds'),
            'time_range_s': [args.start if args.start is not None else 0.0,
                             args.end if args.end is not None else round(a.duration_s, 3)],
            'args': {'window': args.window, 'step': args.step, 'start': args.start, 'end': args.end,
                     'state_file': args.state_file, 'write_state': args.write_state},
            'template_source': template.source, 'reference_reasons': [str(r) for r in ref_reasons]}
    res = result_dict(a, meta)
    out_dir = args.out or os.path.join(REPO, 'temp', 'reports', 'plumb_line', bag_name)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'result.json'), 'w') as f:
        json.dump(res, f, indent=1)
    with open(os.path.join(out_dir, 'report.md'), 'w', encoding='utf-8') as f:
        f.write(render_report(res))

    if a.decision is not None:
        print(pl.format_summary(a.decision))
    else:
        print('Plumb line: no frames.')
    print(render_table(res))
    ctx = res['context']
    p = ctx.get('pendulum', {})
    if p.get('period_s') is not None and 'expected_period_s' in p:
        print(f"pendulum period {p['period_s']:.3f} s vs expected {p['expected_period_s']:.3f} s "
              f"({'ok' if p.get('period_ok') else 'MISMATCH'})")
    if not res['passed_quality']:
        print('NO window passed quality. Gate reasons (windows): '
              + (', '.join(f'{k} x{v}' for k, v in sorted(res['window_reason_counts'].items(),
                                                          key=lambda kv: -kv[1])) or 'none (no windows)'))
    print(f'report: {out_dir}')

    rc = 0 if res['passed_quality'] else 1
    if args.write_state:
        dec = a.decision
        if not res['passed_quality'] or a.best is None or not a.best.ok or dec is None \
                or dec.outcome == pl.REFUSED:
            print(f'REFUSED --write-state {args.write_state}: the chosen window did not pass quality '
                  f"({', '.join(a.best.codes) if a.best else 'no window'}); nothing written", file=sys.stderr)
            return 2
        if dec.outcome == pl.PENDING:
            if not getattr(args, 'accept_pending', False):
                print(f'NOT WRITTEN --write-state {args.write_state}: the decision is PENDING '
                      f"({'; '.join(str(r) for r in dec.reasons)}): a bigger change than the adopt "
                      f'band is an owner decision. Re-run with --accept-pending to record it as an '
                      f'owner acceptance (how=offline-owner)', file=sys.stderr)
                return 2
            how = 'offline-owner'
        else:
            how = 'offline'
        prev, _why = pl.load_reference(args.write_state, config_xy())    # keeps the anchor of an existing record
        if prev.source != 'plumb':
            prev = reference
        rec = pl.accepted_record(a.best.meas, now.isoformat(timespec='seconds'), how=how, previous=prev)
        pl.dump_reference(args.write_state, rec)
        print(f'wrote accepted state {args.write_state} (how={how})')
    return rc


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('bag', help='bag directory or .mcap file')
    ap.add_argument('--start', type=float, default=None, help='seconds after the first frame')
    ap.add_argument('--end', type=float, default=None, help='seconds after the first frame')
    ap.add_argument('--window', type=float, default=DEFAULT_WINDOW_S)
    ap.add_argument('--step', type=float, default=DEFAULT_STEP_S)
    ap.add_argument('--state-file', default=None, help='accepted record to compare against (else the config vector)')
    ap.add_argument('--write-state', default=None,
                    help='write the accepted record here (only when the decision is ADOPT)')
    ap.add_argument('--accept-pending', action='store_true',
                    help='with --write-state: also write a PENDING decision (an owner acceptance, '
                         "how='offline-owner')")
    ap.add_argument('--out', default=None, help='output directory (default temp/reports/plumb_line/<bag stem>)')
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.window <= 0 or args.step <= 0:
        print('--window and --step must be positive', file=sys.stderr)
        return 2
    try:
        import mcap  # noqa: F401
        import mcap_ros2  # noqa: F401
    except ImportError as e:
        print(f'needs mcap + mcap_ros2 (the PDJ venv): {e}', file=sys.stderr)
        return 2
    return run(iter_bag_frames(args.bag), args, bag_stem(args.bag))


if __name__ == '__main__':
    sys.exit(main())
