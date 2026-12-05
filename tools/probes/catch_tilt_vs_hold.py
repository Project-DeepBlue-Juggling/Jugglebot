#!/usr/bin/env python3
"""Per-Catch Platform tilt against the planned receive hold, and Leg acceleration
planned vs realised, from one Sitting launch's bag + launch log (BUG-78's pass line).

WHY THIS EXISTS
---------------
BUG-78's criterion (map/bug-two-ball-columns-runs-end-on-a-missed-catch-of-ball-2-with.md,
``## Sitting``) reads "the realized Leg acceleration per Catch (bar: no planned Leg
acceleration above 5200 mm/s^2 per installed Catch) and the Platform tilt (none more than
3.5 deg above the planned receive hold, the angle the launch log prints as ``hold tilt N
deg``)". The 2026-12-02 debrief could not judge the tilt half: nothing read the Platform
tilt out of the bag against the hold. This probe does, in one command, and prints the
verdict line (the Base-joint half is the owner's note; a bag cannot say it).

USAGE (repo root, project venv; ROS 2 need not be sourced, mcap_ros2 decodes the schemas)
    python -I tools/probes/catch_tilt_vs_hold.py BAG_DIR LAUNCH_LOG [--out DIR] [--force]
First run decodes the bag (minutes; cached to temp/probes/catch_tilt_vs_hold/cache/<bag>.npz).
Writes <out>/<bag>_rows.csv and <bag>_report.txt (default out temp/probes/catch_tilt_vs_hold).

WHAT "TILT" MEANS HERE (the number that is compared with the log's hold)
    The log's ``hold tilt N deg`` is ``degrees(hypot(rx, ry))`` of ``CATCH.hold_tilt``
    (skill_node.py ~8097), the rotation vector (rx, ry, 0) of the cup axis. For a rotation
    vector (rx, ry, 0) the cup axis n satisfies n_z = cos(theta), theta = hypot(rx, ry), so
    the hold angle is exactly the angle between the Platform's z-axis and vertical:
    ``acos(n_z)`` (:func:`tilt_deg_from_axis`). The hold is GRAVITY-referenced (contract
    C-LEVEL-1/C-CATCH-1: the planner works in the levelled frame, the Teensy inclinometer
    offset is removed from every command), not Base-referenced.
    Measured with the mocap ``Platform`` rigid body on ``/rigid_body_poses`` (the independent
    measure), body z-axis in the QTM world frame, which this probe takes as gravity-level
    (QTM is levelled by its L-frame; the Robot frame, ``/robot_frame``, is a YAW-ONLY fit, so
    tilt magnitude is identical in the Robot frame and QTM). Direction components are given
    in the Robot frame by a yaw rotation. A static body-definition offset (the Platform body
    is not exactly level when the Platform is commanded level) is removed as a per-bag
    BASELINE tilt vector, the median of the tilt vector over the quiet seconds before each
    Attempt (see :func:`baseline_vector`); ``--no-baseline`` turns it off. The excess is the
    magnitude of the baseline-corrected tilt vector minus the hold.
    Beside it, the tilt from the Legs' measured positions (``/robot_state`` motor_states
    pos_estimate -> mm via GEOM_MM_TO_REV -> production ``leg_lengths_to_pose``), in the
    BASE frame (not gravity-level: the Base's own lean is in it), with ITS median offset
    removed, and the departure |FK tilt vector - mocap tilt vector| (both Base/Robot frame
    components; a Leg lifting off its Base joint breaks the FK, which assumes the six
    anchors are on the Base).

REFERENCE HOLD PER CATCH
    The launch log prints ONE hold per Attempt, on the reload (Feed) catch of Ball Butler's
    ball (``reload: ... hold tilt N deg`` INFO line, and the DEBUG ``resulting hold
    X.XXX deg`` line used here: three decimals). Body Catches of the Columns Pattern are
    banked, with no hold line. Every Catch of an Attempt is therefore compared with that
    Attempt's one hold (lenient for the banked ones). An Attempt with no hold line (a hop
    entry) has hold NaN: its excess is reported against NaN and the raw peak is printed.

WINDOW
    Per installed Catch: from the Catch's first ``install_segment CATCH Ball k`` line to its
    landing (``CATCH-AIM skill N ... t_land``) plus SETTLE_S = 0.40 s (the time the Cup takes
    to take the ball and the Platform to settle; windows of consecutive Catches overlap
    near the landing, which is stated, not hidden). Times: Jetson wall clock, the same as
    the launch log; bag log time for mocap, the /robot_state bridge stamp (jitter-free)
    shifted to Jetson time by its rolling median offset for the Legs.

LEG ACCELERATION
    planned: the install line's ``leg ... acc Y%`` is the plan BUFFER MAXIMUM of the six
    Legs, percent of the 5200 mm/s^2 live limit; it is an UPPER BOUND for each Catch after
    it (inherited until the buffer rolls). The max over the Catch's installs is reported.
    realised: second derivative of the measured Leg extension by a local quadratic least
    squares fit (Savitzky-Golay) over +-ACC_HALF samples of the bridge-stamped /robot_state
    (about 100 Hz), max |a| over the six Legs in the window. Honest limit: the encoder
    quantum is 8.6e-3 mm; with the window used the noise floor of this estimator is printed
    in the report (quasi-static samples), and it low-passes the true peak (a 5 ms jerk spike
    reads low), so realised is a LOWER-bound-ish estimate beside the planned upper bound.

Offline, read-only, never touches hardware.
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import re
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
OUT_DEFAULT = os.path.join(REPO, 'temp', 'probes', 'catch_tilt_vs_hold')

SETTLE_S = 0.40
TILT_BAR_DEG = 3.5
ACC_BAR_MM_S2 = 5200.0
ACC_LIMIT_MM_S2 = 5200.0
ACC_HALF = 3                 # Savitzky-Golay half window, samples
QUIET_BEFORE_S = (1.5, 0.3)  # baseline window, seconds before an Attempt's start
REGROUP_S = 0.6              # same-ball installs closer than this belong to one Catch

TOPICS = ['/rigid_body_poses', '/robot_frame', '/robot_state']

# --------------------------------------------------------------------------- pure functions


def body_z_axis(w, x, y, z):
    """Body z-axis in the parent frame from a unit quaternion (w, x, y, z)."""
    return np.array([2.0 * (x * z + w * y), 2.0 * (y * z - w * x),
                     1.0 - 2.0 * (x * x + y * y)])


def tilt_deg_from_axis(n):
    """Angle (deg) between the body z-axis ``n`` and vertical: the hold's own definition."""
    n = np.asarray(n, float)
    nz = n[..., 2] / np.linalg.norm(n, axis=-1)
    return np.degrees(np.arccos(np.clip(nz, -1.0, 1.0)))


def tilt_vector_deg(n):
    """(rx, ry) deg of the rotation vector (rx, ry, 0) whose rotated z is ``n``.

    R(rx,ry,0) z = (ky sin t, -kx sin t, cos t), k = (rx, ry)/t, so
    rx = -n_y t / sin t, ry = n_x t / sin t, t = acos(n_z); hypot(rx, ry) == t.
    """
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n, axis=-1, keepdims=True)
    t = np.arccos(np.clip(n[..., 2], -1.0, 1.0))
    s = np.sin(t)
    scale = np.where(s > 1e-9, t / np.where(s > 1e-9, s, 1.0), 1.0)
    return np.degrees(np.stack([-n[..., 1] * scale, n[..., 0] * scale], axis=-1))


def rotate_yaw(vec_xy, yaw_rad):
    """Components of a 2-vector in a frame yawed by ``yaw_rad`` (frame^T v)."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    v = np.asarray(vec_xy, float)
    return np.stack([c * v[..., 0] + s * v[..., 1], -s * v[..., 0] + c * v[..., 1]], axis=-1)


def baseline_vector(t, tilt_vec, starts, lo_hi=QUIET_BEFORE_S, max_spread_deg=0.5):
    """Median tilt vector over the windows [start - lo, start - hi] before each Attempt.

    A window is used only if its samples spread less than ``max_spread_deg`` (quiet).
    Returns (vector, n_windows_used); (zeros, 0) when none qualifies.
    """
    pieces = []
    for s0 in starts:
        m = (t >= s0 - lo_hi[0]) & (t <= s0 - lo_hi[1])
        if m.sum() < 5:
            continue
        v = tilt_vec[m]
        if float(np.max(np.ptp(v, axis=0))) <= max_spread_deg:
            pieces.append(np.median(v, axis=0))
    if not pieces:
        return np.zeros(2), 0
    return np.median(np.asarray(pieces), axis=0), len(pieces)


def window_slice(t, t0, t1):
    """Boolean mask of samples with t0 <= t <= t1."""
    t = np.asarray(t, float)
    return (t >= t0) & (t <= t1)


def excess_vs_hold(t, tilt_vec, baseline, hold_deg, t0, t1, t_land):
    """-> dict(peak, excess, t_peak_rel_land, n) for one window.

    ``tilt_vec`` (N,2) deg, ``baseline`` (2,) removed first; ``excess`` = peak magnitude
    minus the hold (NaN hold -> NaN); ``t_peak_rel_land`` seconds from the landing (negative
    = before).
    """
    m = window_slice(t, t0, t1)
    if not m.any():
        return dict(peak=float('nan'), excess=float('nan'), t_peak_rel_land=float('nan'), n=0)
    mag = np.hypot(*(tilt_vec[m] - baseline).T)
    i = int(np.argmax(mag))
    tp = float(np.asarray(t)[m][i])
    peak = float(mag[i])
    return dict(peak=peak, excess=peak - hold_deg if np.isfinite(hold_deg) else float('nan'),
                t_peak_rel_land=tp - t_land, n=int(m.sum()))


def sg_second_derivative(t, y, half=ACC_HALF):
    """Local quadratic LSQ second derivative of y(t) at every sample (NaN at the ends).

    Uses the true timestamps. y (N,) or (N,K).
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    n = len(t)
    out = np.full(y.shape, np.nan)
    for i in range(half, n - half):
        tt = t[i - half:i + half + 1] - t[i]
        A = np.stack([np.ones_like(tt), tt, 0.5 * tt * tt], axis=1)
        coef, *_ = np.linalg.lstsq(A, y[i - half:i + half + 1], rcond=None)
        out[i] = coef[2]
    return out


def to_jetson_time(bridge_t, log_t, block=400):
    """Bridge stamps -> Jetson time by the rolling median of (log - bridge)."""
    bridge_t = np.asarray(bridge_t, float)
    d = np.asarray(log_t, float) - bridge_t
    off = np.empty_like(d)
    for a in range(0, len(d), block):
        lo, hi = max(0, a - block), min(len(d), a + 2 * block)
        off[a:a + block] = np.median(d[lo:hi])
    return bridge_t + off


# --------------------------------------------------------------------------- launch log

_TS = re.compile(r'^(\d+\.\d+) ')
_INSTALL = re.compile(r'install_segment CATCH Ball (\d+): splice_k=(\d+).*?leg vel ([\d.]+)% acc ([\d.]+)%')
_AIM = re.compile(r'(\d+\.\d+) CATCH-AIM skill (\d+): .*?t_land=(\d+\.\d+)')
_HOLD = re.compile(r'resulting hold (\d+\.\d+) deg')
_START = re.compile(r'columns (?:\(reload\) )?started')
_END = re.compile(r'columns (ENDED|done)')
_LATCH = re.compile(r'Teensy guard FAULT LATCHED: fault_state=(\w+)(?: \(([^)]*)\))?')


def parse_launch_log(lines):
    """-> list of Attempt dicts: t0, t1, end (ENDED code or 'done'), hold_deg (NaN if none),
    catches [dict(ball, skill, t_first_install, t_land, plan_acc_pct, installs)], latches."""
    attempts, cur = [], None
    aims, installs = [], []
    for ln in lines:
        m = _TS.match(ln)
        if not m:
            continue
        t = float(m.group(1))
        if _START.search(ln):
            cur = dict(t0=t, t1=None, end='', hold_deg=float('nan'), catches=[], latches=[],
                       _aims=[], _inst=[])
            attempts.append(cur)
            continue
        if cur is None:
            continue
        if cur['t1'] is None:
            h = _HOLD.search(ln)
            if h and math.isnan(cur['hold_deg']):
                cur['hold_deg'] = float(h.group(1))
            a = _AIM.search(ln)
            if a:
                cur['_aims'].append((t, int(a.group(2)), float(a.group(3))))
            i = _INSTALL.search(ln)
            if i:
                cur['_inst'].append((t, int(i.group(1)), int(i.group(2)), float(i.group(4))))
            e = _END.search(ln)
            if e and 'skill_node' in ln:
                cur['t1'] = t
                cur['end'] = e.group(1) if e.group(1) == 'done' else (
                    re.search(r'ENDED \((\w+)\)', ln).group(1) if re.search(r'ENDED \((\w+)\)', ln)
                    else 'ENDED')
        lt = _LATCH.search(ln)
        if lt:
            cur['latches'].append((t, lt.group(1), lt.group(2) or ''))
    for a in attempts:
        a['catches'] = group_catches(a.pop('_inst'), a.pop('_aims'))
        if a['t1'] is None:
            a['t1'] = max([c['t_land'] for c in a['catches']] + [a['t0']]) + 1.0
            a['end'] = a['end'] or 'OPEN'
    return attempts


def group_catches(installs, aims):
    """Group install lines into Catches (same ball, installed within REGROUP_S of the last
    install of the group) and attach each group's landing = the first CATCH-AIM t_land at or
    after the group's first install."""
    groups = []
    for t, ball, k, acc in installs:
        g = groups[-1] if groups else None
        for cand in reversed(groups[-3:]):
            if cand['ball'] == ball and t - cand['t_last'] < REGROUP_S:
                g = cand
                break
        else:
            g = None
        if g is None:
            groups.append(dict(ball=ball, t_first_install=t, t_last=t, plan_acc_pct=acc,
                               installs=1, splice_k=k))
        else:
            g['t_last'] = t
            g['plan_acc_pct'] = max(g['plan_acc_pct'], acc)
            g['installs'] += 1
    aims = sorted(aims)
    out = []
    for g in groups:
        land = next(((s, tl) for (_, s, tl) in aims if tl >= g['t_first_install'] - 0.05), None)
        if land is None:
            continue
        g['skill'], g['t_land'] = land
        out.append(g)
    return out


# --------------------------------------------------------------------------- bag decode


def _stamp(s):
    return float(s.sec) + 1e-9 * float(s.nanosec)


def attempt_spans(attempts, pre=2.0, post=1.0):
    """Merged [t0 - pre, t1 + post] spans (Jetson seconds) of the Attempts: the only bag
    time the analysis reads, so the (slow) decode skips the rest of the bag."""
    spans = []
    for a in sorted(attempts, key=lambda x: x['t0']):
        lo, hi = a['t0'] - pre, a['t1'] + post
        if spans and lo <= spans[-1][1]:
            spans[-1][1] = max(spans[-1][1], hi)
        else:
            spans.append([lo, hi])
    return spans


def decode_bag(bag_dir, cache_dir, force=False, spans=None):
    """-> dict of arrays: plat (t, w, x, y, z), frame (t, qw, qx, qy, qz), rs_t, rs_pos
    (N,6 rev), rs_bridge. ``spans`` limits the decode to those Jetson-time spans (the
    cache key then carries a hash of them). Cached to npz."""
    key = os.path.basename(os.path.normpath(bag_dir))
    if spans:
        key += '_s%08x' % (hash(tuple(round(v) for sp in spans for v in sp)) & 0xffffffff)
    os.makedirs(cache_dir, exist_ok=True)
    cache = os.path.join(cache_dir, key + '.npz')
    if os.path.exists(cache) and not force:
        d = np.load(cache)
        return {k: d[k] for k in d.files}
    from mcap_ros2.reader import read_ros2_messages
    plat, frame, rs_t, rs_pos, rs_b = [], [], [], [], []
    ranges = ([(int(lo * 1e9), int(hi * 1e9)) for lo, hi in spans] if spans
              else [(None, None)])
    streams = ((path, lo, hi) for path in sorted(glob.glob(os.path.join(bag_dir, '*.mcap')))
               for lo, hi in ranges)
    for path, lo, hi in streams:
        for m in read_ros2_messages(path, topics=TOPICS, start_time=lo, end_time=hi):
            tp, r, tl = m.channel.topic, m.ros_msg, m.log_time_ns * 1e-9
            if tp == '/rigid_body_poses':
                for b in r.bodies:
                    if b.name == 'Platform':
                        q = b.pose.pose.orientation
                        plat.append((tl, q.w, q.x, q.y, q.z))
            elif tp == '/robot_frame':
                q = r.pose.orientation
                frame.append((tl, q.w, q.x, q.y, q.z))
            else:
                ms = r.motor_states
                if len(ms) >= 6:
                    rs_t.append(tl)
                    rs_pos.append([float(ms[i].pos_estimate) for i in range(6)])
                    rs_b.append(_stamp(r.bridge_stamp) if r.bridge_stamp_valid else float('nan'))
    d = dict(plat=np.array(plat), frame=np.array(frame), rs_t=np.array(rs_t),
             rs_pos=np.array(rs_pos), rs_bridge=np.array(rs_b))
    np.savez(cache, **d)
    return d


# --------------------------------------------------------------------------- analysis


def _fk_tilt(rs_pos_rev, geom, leg_lengths_to_pose):
    """Base-frame tilt vector (deg) of the FK pose per row; NaN where FK fails."""
    out = np.full((len(rs_pos_rev), 2), np.nan)
    guess = None
    for i, rev in enumerate(rs_pos_rev):
        try:
            pos, rot, _ = leg_lengths_to_pose(rev / geom.mm_to_rev, geom, guess)
            guess = (pos, rot)
            out[i] = tilt_vector_deg(rot @ np.array([0.0, 0.0, 1.0]))
        except Exception:                                          # noqa: BLE001
            guess = None
    return out


def analyse(d, attempts, use_baseline=True, with_fk=True):
    """-> (rows, info). Rows: one dict per installed Catch."""
    plat = d['plat']
    plat = plat[np.argsort(plat[:, 0])]
    tp = plat[:, 0]
    n_world = np.array([body_z_axis(*q) for q in plat[:, 1:5]])
    fq = np.median(d['frame'][:, 1:5], axis=0) if len(d['frame']) else np.array([1., 0, 0, 0])
    fq = fq / np.linalg.norm(fq)
    yaw = math.atan2(2 * (fq[0] * fq[3] + fq[1] * fq[2]), 1 - 2 * (fq[2] ** 2 + fq[3] ** 2))
    tv_world = tilt_vector_deg(n_world)
    tv = rotate_yaw(tv_world, yaw)                       # Robot-frame components
    base, n_base = (baseline_vector(tp, tv, [a['t0'] for a in attempts])
                    if use_baseline else (np.zeros(2), 0))
    # legs
    ok = np.isfinite(d['rs_bridge'])
    rs_t = d['rs_t']
    tleg = to_jetson_time(d['rs_bridge'][ok], rs_t[ok]) if ok.any() else rs_t
    pos = d['rs_pos'][ok] if ok.any() else d['rs_pos']
    o = np.argsort(tleg)
    tleg, pos = tleg[o], pos[o]
    geom = fkf = None
    if with_fk:
        sys.path.insert(0, os.path.join(REPO, 'ros_ws', 'src', 'jugglebot'))
        from jugglebot.motion.geometry import StewartGeometry
        from jugglebot.motion.ik_solver import leg_lengths_to_pose
        geom, fkf = StewartGeometry(), leg_lengths_to_pose
    mm = pos / (geom.mm_to_rev if geom is not None else _mm_to_rev())
    acc = sg_second_derivative(tleg, mm)
    # noise floor of the acc estimator: samples where the platform is quasi-static
    vel = np.gradient(mm, tleg, axis=0)
    quiet = np.all(np.abs(vel) < 2.0, axis=1) & np.all(np.isfinite(acc), axis=1)
    noise = float(np.percentile(np.max(np.abs(acc[quiet]), axis=1), 99)) if quiet.sum() > 50 else float('nan')
    fk_tv = None
    rows = []
    for ai, a in enumerate(attempts):
        for ci, c in enumerate(a['catches']):
            t0, t1 = c['t_first_install'], c['t_land'] + SETTLE_S
            ex = excess_vs_hold(tp, tv, base, a['hold_deg'], t0, t1, c['t_land'])
            ml = window_slice(tleg, t0, t1)
            real_acc = (float(np.nanmax(np.abs(acc[ml]))) if ml.any() and np.isfinite(acc[ml]).any()
                        else float('nan'))
            leg_at = int(np.nanargmax(np.nanmax(np.abs(acc[ml]), axis=0))) if np.isfinite(real_acc) else -1
            row = dict(attempt=ai + 1, end=a['end'], catch=ci + 1, skill=c['skill'], ball=c['ball'],
                       hold_deg=a['hold_deg'], t_install=t0, t_land=c['t_land'],
                       tilt_peak_deg=ex['peak'], tilt_excess_deg=ex['excess'],
                       t_peak_rel_land_s=ex['t_peak_rel_land'], plan_acc_pct=c['plan_acc_pct'],
                       plan_acc_mm_s2=c['plan_acc_pct'] / 100.0 * ACC_LIMIT_MM_S2,
                       real_acc_mm_s2=real_acc, real_acc_leg=leg_at, installs=c['installs'])
            rows.append(row)
    if with_fk and rows:
        # FK tilt only over the Catch windows (Newton per sample)
        mfk = np.zeros(len(tleg), bool)
        for r in rows:
            mfk |= window_slice(tleg, r['t_install'], r['t_land'] + SETTLE_S)
        idx = np.where(mfk)[0]
        fk_part = _fk_tilt(pos[idx], geom, fkf)
        fk_tv = (tleg[idx], fk_part)
        # Base-frame mocap tilt: Robot-frame components `tv`. Static offset (median over the
        # windows) removed from the FK-minus-mocap difference.
        mt = np.column_stack([np.interp(fk_tv[0], tp, tv[:, k]) for k in range(2)])
        diff = fk_part - mt
        med = np.nanmedian(diff, axis=0)
        dep = np.hypot(*(diff - med).T)
        for r in rows:
            m = window_slice(fk_tv[0], r['t_install'], r['t_land'] + SETTLE_S)
            r['fk_tilt_peak_deg'] = float(np.nanmax(np.hypot(*(fk_part[m] - med * 0).T))) if m.any() else float('nan')
            r['fk_minus_mocap_peak_deg'] = float(np.nanmax(dep[m])) if m.any() and np.isfinite(dep[m]).any() else float('nan')
    info = dict(baseline_deg=[float(base[0]), float(base[1])], baseline_windows=n_base,
                acc_noise_p99=noise, yaw_deg=math.degrees(yaw))
    return rows, info


def _mm_to_rev():                                                  # pragma: no cover
    sys.path.insert(0, os.path.join(REPO, 'ros_ws', 'src', 'jugglebot'))
    from jugglebot.motion.geometry import StewartGeometry
    return StewartGeometry().mm_to_rev


def summarise(rows, attempts, info):
    """-> (summary dict, verdict line)."""
    fin = [r for r in rows if np.isfinite(r['tilt_excess_deg'])]
    worst = max(fin, key=lambda r: r['tilt_excess_deg']) if fin else None
    above = [r for r in fin if r['tilt_excess_deg'] > TILT_BAR_DEG]
    nohold = [r for r in rows if not np.isfinite(r['hold_deg'])]
    acc_max = max((r['plan_acc_mm_s2'] for r in rows), default=float('nan'))
    acc_over = [r for r in rows if r['plan_acc_mm_s2'] > ACC_BAR_MM_S2]
    latch_atts = [i + 1 for i, a in enumerate(attempts) if a['latches']]
    leg_first = [i + 1 for i, a in enumerate(attempts)
                 if any('hand first' not in (x[2] or '') for x in a['latches'])]
    s = dict(n_attempts=len(attempts), n_catches=len(rows), worst=worst, n_above=len(above),
             n_nohold=len(nohold), acc_max=acc_max, n_acc_over=len(acc_over),
             latch_attempts=latch_atts, latch_not_hand_first=leg_first)
    tilt_ok = not above
    acc_ok = not acc_over
    latch_ok = not leg_first
    verdict = ('BUG-78 criterion: tilt %s (%d of %d Catches above %.1f deg over the hold%s), '
               'planned Leg acc %s (max %.0f mm/s^2, %d over %.0f), '
               'Leg-guard latch Attempts: %s (%d Attempts latched; non-"hand first": %s). '
               'Base joints: owner\'s note needed.'
               % ('PASS' if tilt_ok else 'FAIL', len(above), len(fin), TILT_BAR_DEG,
                  '; %d Catches had no hold line' % len(nohold) if nohold else '',
                  'PASS' if acc_ok else 'FAIL', acc_max, len(acc_over), ACC_BAR_MM_S2,
                  'none' if latch_ok else 'PRESENT', len(latch_atts),
                  leg_first or 'none'))
    return s, verdict


COLS = ['attempt', 'end', 'catch', 'skill', 'ball', 'hold_deg', 't_install', 't_land',
        'tilt_peak_deg', 'tilt_excess_deg', 't_peak_rel_land_s', 'plan_acc_pct',
        'plan_acc_mm_s2', 'real_acc_mm_s2', 'real_acc_leg', 'installs',
        'fk_tilt_peak_deg', 'fk_minus_mocap_peak_deg']


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('log')
    ap.add_argument('--out', default=OUT_DEFAULT)
    ap.add_argument('--force', action='store_true', help='re-decode the bag')
    ap.add_argument('--no-baseline', action='store_true')
    ap.add_argument('--no-fk', action='store_true')
    ap.add_argument('--full-bag', action='store_true', help='decode the whole bag, not just the Attempt spans')
    a = ap.parse_args(argv)
    with open(a.log, errors='replace') as fh:
        attempts = parse_launch_log(fh.read().splitlines())
    d = decode_bag(a.bag, os.path.join(a.out, 'cache'), a.force,
                   None if a.full_bag else attempt_spans(attempts))
    rows, info = analyse(d, attempts, not a.no_baseline, not a.no_fk)
    summ, verdict = summarise(rows, attempts, info)
    key = os.path.basename(os.path.normpath(a.bag))
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, key + '_rows.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=COLS, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow(r)
    lines = ['bag %s  log %s' % (a.bag, a.log),
             'Platform tilt: mocap /rigid_body_poses Platform body z-axis, QTM frame taken as gravity-level;'
             ' baseline (Robot-frame deg) %s from %d quiet pre-Attempt windows; yaw of /robot_frame %.1f deg'
             % (info['baseline_deg'], info['baseline_windows'], info['yaw_deg']),
             'realised Leg acc: SG quadratic +-%d samples on /robot_state (bridge stamp); noise floor p99 on quiet '
             'samples %.0f mm/s^2; window install..land+%.2f s' % (ACC_HALF, info['acc_noise_p99'], SETTLE_S), '']
    lines.append(' '.join('%8s' % c[:8] for c in COLS))
    for r in rows:
        lines.append(' '.join('%8s' % (('%.2f' % r[c]) if isinstance(r.get(c), float) else r.get(c, ''))
                              for c in COLS))
    w = summ['worst']
    lines += ['', 'Attempts %d, installed Catches %d' % (summ['n_attempts'], summ['n_catches']),
              'worst tilt excess: %s' % ('none' if w is None else
                                         '%.2f deg at Attempt %d Catch %d (skill %d), peak %.2f vs hold %.2f, %.2f s %s landing'
                                         % (w['tilt_excess_deg'], w['attempt'], w['catch'], w['skill'],
                                            w['tilt_peak_deg'], w['hold_deg'], abs(w['t_peak_rel_land_s']),
                                            'after' if w['t_peak_rel_land_s'] > 0 else 'before')),
              'Catches above %.1f deg: %d ; Catches with no hold line: %d' % (TILT_BAR_DEG, summ['n_above'], summ['n_nohold']),
              'max planned Leg acc: %.0f mm/s^2 (%d Catches over %.0f)' % (summ['acc_max'], summ['n_acc_over'], ACC_BAR_MM_S2),
              'Attempts with a guard latch: %s' % summ['latch_attempts'],
              verdict]
    text = '\n'.join(lines)
    with open(os.path.join(a.out, key + '_report.txt'), 'w') as fh:
        fh.write(text + '\n')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
