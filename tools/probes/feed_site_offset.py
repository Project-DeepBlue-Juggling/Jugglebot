#!/usr/bin/env python3
"""Where Ball Butler's Feed of Ball 2 crosses the Catch plane, against the
schedule Site -- the measure BUG-160's pass line asks for.

BUG-160 pass line: "from the fourth Feed of the launch on, median |dx| of
Ball 2's Feed at the Catch plane, measured from the bag against the schedule
Site (not against the Cup, which follows the ball), is 10 mm or less, and no
more than 1 of 8 Attempts is lost to Ball 2's Feed."

WHAT IT MEASURES (per Ball Butler Feed of Ball 2 in a Columns Attempt)
----------------------------------------------------------------------
1. The ball's free flight, fitted from the raw `label==''` `/mocap_data`
   markers (`feed_lateral_miss.track_ball`, the same disjoint tracker), is
   intersected with the Catch plane in the Mocap (world) frame: world z of
   the plane = z of ``frame.to_world((0, 0, Site z))`` (the robot frame is
   yaw-only plus a translation, so this is 830 mm + t_z, ~833 mm).
2. The crossing is carried into the SCHEDULE frame exactly as the stack's own
   `SkillNode._world_to_schedule` does it: ``p_robot = R.T (p_world - t)``
   with the Attempt's frozen Robot frame, then the Attempt's Platform
   offset subtracted from x/y (``p_sched = p_robot_xy - offset``).
3. The schedule Site of the Feed is subtracted: ``dx, dy = p_sched - Site``.

THE PER-ATTEMPT FRAME, exactly what is used
  * Robot frame (R yaw-only, t): the last `/robot_frame` message (PoseStamped
    latched by mocap_node; position = robot origin in world mm, orientation =
    R robot->world) in the BAG at or before the Attempt's `columns ...
    started` log line -- the frame `skill_node._snapshot_robot_frame` froze
    for that Attempt. Cross-checked against the log's own `BB aim: robot
    frame (..) -> world (..)` DEBUG line (the aim the stack carried
    robot->world with the same snapshot); the max disagreement is printed.
  * Platform offset (the "mocap frame offset N mm" of the start line, but as
    a VECTOR): the value in force at the Feed, i.e. the latest `tracker
    landings are now corrected by (x X, y Y) mm` DEBUG line at or before the
    Feed's `columns feed bias` line (offset = -(X, Y); the stack persists
    the last value when it cannot update it). Cross-checked against the
    `BB aim` line, which is ``request + offset - bias`` (= Site + offset) in the robot frame.
  * Site: the schedule landing of the Feed -- the `corrected prior (x, y)`
    of the Attempt's `columns feed bias ... for Ball 2` line (the schedule's
    own Feed landing; ``request - bias``, and with `columns_feed_bb_bias_mm`
    = [0, 0] the request point itself). NOT the Cup's realised position and
    NOT Ball Butler's announced aim.
  Axes of the output: dx, dy are in the SCHEDULE frame (robot-frame x, y;
  the axes the Sites are written in, +x toward Site A, schedule P1/P2 at
  x = -/+62.5 mm), positive = the ball crossed past the Site in that
  direction.

THE OTHER MEASURES, printed beside it (and why they all differ)
  * ``fit``: the executor's own Fit, from the log: the Feed Catch's first
    `CATCH-AIM skill 1` landing (schedule frame, absolute; its `source=` is
    `schedule` or, when the tracker already had a Fit at dispatch,
    `tracker`) + every applied `RESEND` re-aim + every applied `BUMP` + the
    last un-applied `RESEND-SKIPPED` residual, minus the Site. It is the
    tracker's Kalman/Fit of `/balls` (smoothed, a few ms stale, constrained
    by its own gate), not the raw markers, so it differs from the bag by
    the Fit's own error. (The 2026-12-02 debrief's "A" summed only the
    re-aims and left out the initial aim; where that aim was
    `source=tracker` its value was missing -- it is included here.)
  * ``ann``: the same raw bag crossing against Ball Butler's ANNOUNCED aim
    (`/throw_announcements` `landing_position`), in WORLD axes. The
    announcement is exactly the aim the stack sent: ``to_world(Site + offset
    - bias)`` (checked 2026-12-03 on launch 2: bit-equal to the `BB aim`
    line's world point; it does NOT contain Ball Butler's learner term,
    which is applied inside Ball Butler afterwards). So ``ann`` is
    mathematically the same measure as ``dx, dy`` rotated by the Robot
    frame's yaw (about -37 to -43 degrees on 2026-12-02): its |dx| is the
    world-x component, ours the robot-x component, and the two medians
    differ only through that rotation. Neither is "wrong"; the Site is
    written in robot-frame axes, so ``dx, dy`` is the one the criterion
    names.
  * ``bb``: Ball Butler's own learner line (`BB aim learner ... landed
    (dx, dy) mm from the announcement`), in BB-LOCAL axes (rotated by BB's
    yaw against the others) and from the tracker Fit, not the raw bag.
  The tracker Fit (``fit``, ``bb``) also differs from the raw bag by a
  roughly constant world vector of ~10 mm (2026-12-02: launch 1 world
  (+6, -14), launch 2 (+1, -10), sd 4-5 mm; the bag's `/plumb_line/
  gravity_world_xy` is (12..17, 20) mm/s^2, which over the ~0.8 s the tracker
  extrapolates would move a landing by several mm in that direction -- a
  hypothesis, not tested here). The raw crossing is a short extrapolation
  from observed markers, so it is the reference of the three.

THE CRITERION LINE
  Median |dx| and |dy| from Feed 4 on (Feeds are counted in launch order,
  one per Columns Attempt that reached Ball Butler's throw); the count of
  Attempts whose first loss was `END MISSED_CATCH ... CATCH of Ball 2 (skill
  1)` (the Feed's own Catch), taken from Feed 4 on and over the launch, and
  the worst such count in any 8 consecutive Attempts; the verdict is PASS
  iff median |dx| <= 10 mm AND lost/N <= 1/8 (N >= 8) AND no 8 consecutive
  Attempts hold more than 1 loss; if only the last (strict) test fails the
  line says "PASS pro rata / FAIL strict 8-window" -- the owner's call;
  FAIL otherwise,
  INCONCLUSIVE with fewer than 8 measured Feeds. A Feed whose ball track
  could not be fitted is listed and excluded from the median, and counted in
  the line.

LIMITS: a Feed whose track is lost (occlusion, rim hit before the plane) has
no bag measure; the plane crossing is an extrapolation of a free-fall fit
over the last ~0.3 s of flight (z > 900 mm to the plane), so a drag/spin
curve the fit does not model is inside the number; the Robot frame is taken
at the Attempt's start (a mid-Attempt move is not tracked); a launch whose
log lacks the DEBUG lines (no `corrected by`, no `BB aim`) falls back to a
zero offset and says so.

USAGE
    python tools/probes/feed_site_offset.py \\
        --run L1 ~/.ros/log/<dir>/launch.log ~/Desktop/rosbags/<bag> \\
        [--run L2 LOG BAG] [--out-dir temp/probes/feed_site_offset]
Offline and read-only (`mcap_ros2` decode only; no ROS2 node, no hardware).
Output: a table per run on stdout, and `<out-dir>/<TAG>.txt` + `<TAG>.csv`.
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import re
import sys
from collections import Counter

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.dirname(os.path.dirname(_HERE))
for _p in (_HERE, os.path.join(_REPO, 'ros_ws', 'src', 'jugglebot'), _REPO):
    if _p not in sys.path:
        sys.path.insert(0, _p)

G_MM_S2 = 9810.0
CRITERION_DX_MM = 10.0
CRITERION_LOST_PER_8 = 1
FIRST_JUDGED_FEED = 4          # "from the fourth Feed of the launch on"


# ── pure geometry (pinned by tests/sim/test_feed_site_offset.py) ───────────

def to_robot(p_world, R, t):
    """Robot frame of a world point: ``R.T @ (p - t)`` (RobotFrame.to_robot)."""
    return (np.asarray(p_world, dtype=float) - np.asarray(t, dtype=float)) @ np.asarray(R, dtype=float)


def to_world(p_robot, R, t):
    """``R @ p + t`` (RobotFrame.to_world)."""
    return np.asarray(p_robot, dtype=float) @ np.asarray(R, dtype=float).T + np.asarray(t, dtype=float)


def world_plane_z(site_z_mm, R, t):
    """World z of the Catch plane: the z of the robot-frame plane point."""
    return float(to_world((0.0, 0.0, site_z_mm), R, t)[2])


def fit_plane_crossing(ts, ps, plane_z_world, t_land=None, g=G_MM_S2):
    """Free-fall fit of a track's descending leg and its crossing of a world
    z plane. ``ts`` (n,), ``ps`` (n, 3) mm. Samples later than ``t_land +
    0.1 s`` (the Cup's own rebound / lift) are not used. Returns ``(t_cross, x, y)`` or
    ``None`` if the fit has too few points or never reaches the plane."""
    ts = np.asarray(ts, dtype=float)
    ps = np.asarray(ps, dtype=float)
    pre = ps[:, 2] > plane_z_world + 70.0
    if t_land is not None:
        pre &= ts < t_land + 0.1
    if pre.sum() < 5:
        return None
    k = int(np.argmax(np.where(pre, ps[:, 2], -1e9)))
    sel = pre & (ts >= ts[k])
    if sel.sum() < 5:
        return None
    tp = ts[sel]
    t0 = tp[-1]
    z = ps[sel, 2] + 0.5 * g * (tp - t0) ** 2
    cz = np.polyfit(tp - t0, z, 1)
    cx = np.polyfit(tp - t0, ps[sel, 0], 1)
    cy = np.polyfit(tp - t0, ps[sel, 1], 1)
    disc = cz[0] ** 2 + 2 * g * (cz[1] - plane_z_world)
    if disc <= 0:
        return None
    ta = t0 + (cz[0] + math.sqrt(disc)) / g
    return (float(ta), float(np.polyval(cx, ta - t0)), float(np.polyval(cy, ta - t0)))


def schedule_xy(cross_world_xy, plane_z_world, R, t, offset_xy):
    """The crossing in the SCHEDULE frame: world -> robot frame with the
    Attempt's snapshot, then the Platform offset subtracted from x/y."""
    p = to_robot((cross_world_xy[0], cross_world_xy[1], plane_z_world), R, t)
    return (float(p[0] - offset_xy[0]), float(p[1] - offset_xy[1]))


def site_error(cross_world_xy, plane_z_world, R, t, offset_xy, site_xy):
    """``(dx, dy)`` = crossing (schedule frame) minus the schedule Site;
    positive = the ball crossed past the Site in +x / +y."""
    sx, sy = schedule_xy(cross_world_xy, plane_z_world, R, t, offset_xy)
    return (sx - float(site_xy[0]), sy - float(site_xy[1]))


# ── log parsing ────────────────────────────────────────────────────────────

_RE_TS = re.compile(r'^(\d+\.\d+) \[(\w+)-\d+\] \[(\w+)\] \[[\d.]+\] \[\w+\]: (.*)$')
_RE_OFFSET = re.compile(r'tracker landings are now corrected by \(x ([+-]?[\d.]+), y ([+-]?[\d.]+)\) mm')
_RE_BIAS = re.compile(r'columns feed bias: request \(([+-]?[\d.]+), ([+-]?[\d.]+)\) mm, bias '
                      r'\[([+-][\d.]+), ([+-][\d.]+)\] mm, corrected prior \(([+-]?[\d.]+), '
                      r'([+-]?[\d.]+)\) mm .* for Ball 2')
_RE_BBAIM = re.compile(r'BB aim: robot frame \(([+-]?[\d.]+), ([+-]?[\d.]+), ([+-]?[\d.]+)\) mm -> world '
                       r'\(([+-]?[\d.]+), ([+-]?[\d.]+), ([+-]?[\d.]+)\) mm')
_RE_CAIM = re.compile(r'CATCH-AIM skill (\d+): source=(\S+) landing=\(([+-]?[\d.]+), ([+-]?[\d.]+), '
                      r'([+-]?[\d.]+)\) mm t_land=([\d.]+)')
_RE_RESEND = re.compile(r'RESEND skill (\d+): .* dx=([+-][\d.]+) dy=([+-][\d.]+)\s*$')
_RE_SKIP = re.compile(r'RESEND-SKIPPED \S+ skill (\d+): .* dx=([+-][\d.]+) dy=([+-][\d.]+)\s*$')
_RE_BUMP = re.compile(r'\d+\.\d+ BUMP skill (\d+): .* bump \(([+-]?[\d.]+), ([+-]?[\d.]+)\) mm')
_RE_END_FEED = re.compile(r'END MISSED_CATCH: the CATCH of Ball 2 \(skill 1\) produced no ball')
_RE_LEARNER = re.compile(r'BB aim learner .*landed \(([+-]?\d+), ([+-]?\d+)\) mm from the announcement')
_RE_START = re.compile(r'^(columns|self_toss)( \(reload\))? started')


def parse_log(path):
    """One dict per Columns Attempt: start ts, the Feed facts (or None)."""
    lines = []
    for raw in open(path, errors='replace'):
        m = _RE_TS.match(raw.rstrip('\n'))
        if m:
            lines.append((float(m.group(1)), m.group(2), m.group(4)))
    starts = [i for i, (_t, node, txt) in enumerate(lines)
              if node == 'skill_node' and _RE_START.match(txt)]
    offset = None            # latest vector, persists like _mocap_to_schedule_mm
    off_at = {}              # line index -> offset in force
    for i, (_t, node, txt) in enumerate(lines):
        m = _RE_OFFSET.search(txt)
        if m and node == 'skill_node':
            offset = (-float(m.group(1)), -float(m.group(2)))
        off_at[i] = offset
    attempts = []
    n_col = 0
    for si, i0 in enumerate(starts):
        t0, _n, txt0 = lines[i0]
        if not txt0.startswith('columns'):
            continue
        n_col += 1
        i1 = starts[si + 1] if si + 1 < len(starts) else len(lines)
        att = dict(n=n_col, t_start=t0, entry='reload' if '(reload)' in txt0.split(':')[0] else 'hop',
                   feed=None, lost_to_feed=False, ended_ok=False)
        ib = None
        for i in range(i0, i1):
            t, node, txt = lines[i]
            if node == 'skill_node' and ib is None and _RE_BIAS.search(txt):
                ib = i
        if ib is not None:
            mb = _RE_BIAS.search(lines[ib][2])
            f = dict(t_bias=lines[ib][0],
                     request=(float(mb.group(1)), float(mb.group(2))),
                     bias=(float(mb.group(3)), float(mb.group(4))),
                     site=(float(mb.group(5)), float(mb.group(6))),
                     offset=off_at.get(ib), bb_aim=None, aim0=None, fit_adj=(0.0, 0.0),
                     caught=None, learner=None)
            for j in range(ib, max(i0, ib - 6), -1):      # the BB aim line just before
                mm = _RE_BBAIM.search(lines[j][2])
                if mm and lines[ib][0] - lines[j][0] < 0.5:
                    f['bb_aim'] = tuple(float(mm.group(k)) for k in range(1, 7))
                    break
            acc = np.zeros(2)
            resid = np.zeros(2)
            progressed = False
            for i in range(ib, i1):
                t, node, txt = lines[i]
                if node == 'ball_butler_node' and f['learner'] is None:
                    ml = _RE_LEARNER.search(txt)
                    if ml:
                        f['learner'] = (int(ml.group(1)), int(ml.group(2)))
                if node != 'skill_node':
                    continue
                ma = _RE_CAIM.search(txt)
                if ma:
                    if int(ma.group(1)) == 1 and f['aim0'] is None:
                        f['aim0'] = (float(ma.group(3)), float(ma.group(4)), ma.group(2), float(ma.group(6)))
                    elif int(ma.group(1)) >= 2:
                        progressed = True
                    continue
                if f['aim0'] is None:
                    continue
                mr = _RE_RESEND.search(txt)
                if mr and int(mr.group(1)) == 1:
                    acc += (float(mr.group(2)), float(mr.group(3)))
                    resid[:] = 0.0
                    continue
                mu = _RE_BUMP.search(txt)
                if mu and int(mu.group(1)) == 1:
                    acc += (float(mu.group(2)), float(mu.group(3)))
                    resid[:] = 0.0
                    continue
                ms = _RE_SKIP.search(txt)
                if ms and int(ms.group(1)) == 1:
                    resid = np.array([float(ms.group(2)), float(ms.group(3))])
                if _RE_END_FEED.search(txt):
                    att['lost_to_feed'] = True
            f['fit_adj'] = (float(acc[0] + resid[0]), float(acc[1] + resid[1]))
            f['caught'] = (False if att['lost_to_feed']
                           else (True if progressed else None))
            att['feed'] = f
        attempts.append(att)
    return attempts


# ── bag access ──────────────────────────────────────────────────────────────

def _sec(t):
    return t.sec + 1e-9 * t.nanosec


def _readers(bag_dir):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    for path in sorted(glob.glob(os.path.join(bag_dir, '*.mcap'))):
        yield make_reader(open(path, 'rb'), decoder_factories=[DecoderFactory()])


def read_robot_frames(bag_dir):
    """``[(t, RobotFrame)]`` sorted, every `/robot_frame` message."""
    from jugglebot.robot_frame import RobotFrame
    out = []
    for r in _readers(bag_dir):
        for _s, _ch, msg, ros in r.iter_decoded_messages(topics=['/robot_frame']):
            p, q = ros.pose.position, ros.pose.orientation
            try:
                fr = RobotFrame.from_pose((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
            except ValueError:
                continue
            out.append((msg.log_time * 1e-9, fr))
    out.sort(key=lambda row: row[0])
    return out


def read_announcements(bag_dir):
    out = []
    for r in _readers(bag_dir):
        for _s, _ch, msg, ros in r.iter_decoded_messages(topics=['/throw_announcements']):
            if ros.thrower_name == 'ball_butler':
                out.append((_sec(ros.header.stamp), _sec(ros.landing_time),
                            (ros.landing_position.x, ros.landing_position.y, ros.landing_position.z)))
    out.sort(key=lambda row: row[0])
    return out


def read_mocap(bag_dir, lo, hi):
    mocap = []
    for r in _readers(bag_dir):
        for _s, ch, msg, ros in r.iter_decoded_messages(
                topics=['/mocap_data'], start_time=int(lo * 1e9), end_time=int(hi * 1e9)):
            t = _sec(ros.stamp) or msg.log_time * 1e-9
            pts = [(mk.position.x, mk.position.y, mk.position.z)
                   for mk in ros.markers if mk.label == '']
            mocap.append((t, np.array(pts).reshape(-1, 3)))
    mocap.sort(key=lambda row: row[0])
    return mocap


def drop_fixtures(mocap):
    """Markers present in > 40 % of the window's frames are fixtures."""
    cnt = Counter()
    for _t, pts in mocap:
        for c in set(map(tuple, np.round(pts / 10).astype(int))):
            cnt[c] += 1
    fix = {c for c, n in cnt.items() if n > 0.4 * len(mocap)}
    out = []
    for t, pts in mocap:
        if len(pts):
            keep = np.array([tuple(np.round(p / 10).astype(int)) not in fix for p in pts])
            pts = pts[keep]
        out.append((t, pts))
    return out


# ── per-run measurement ──────────────────────────────────────────────────────

def measure_run(log_path, bag_dir, progress=print):
    import feed_lateral_miss as F
    attempts = parse_log(log_path)
    frames = read_robot_frames(bag_dir)
    anns = read_announcements(bag_dir)
    rows = []
    feed_idx = 0
    for att in attempts:
        f = att['feed']
        row = dict(attempt=att['n'], entry=att['entry'], feed=None, lost=att['lost_to_feed'])
        if f is None:
            row['note'] = 'no Ball 2 Feed (Attempt ended before Ball Butler threw it)'
            rows.append(row)
            continue
        feed_idx += 1
        row['feed'] = feed_idx
        fr = None
        for t, cand in frames:
            if t <= att['t_start']:
                fr = cand
            else:
                break
        if fr is None and frames:
            fr = frames[0][1]
        if fr is None:
            row['note'] = 'no /robot_frame in the bag'
            rows.append(row)
            continue
        R, tt = fr.R, fr.t
        off = f['offset'] if f['offset'] is not None else (0.0, 0.0)
        site = f['site']
        row.update(site_x=site[0], site_y=site[1], off_x=off[0], off_y=off[1],
                   yaw_deg=math.degrees(math.atan2(R[1, 0], R[0, 0])),
                   caught=f['caught'], offset_known=f['offset'] is not None)
        if f['bb_aim'] is not None:                      # frame / offset cross-check
            rx, ry, rz, wx, wy, wz = f['bb_aim']
            w = to_world((rx, ry, rz), R, tt)
            row['chk_frame_mm'] = float(np.hypot(w[0] - wx, w[1] - wy))
            row['chk_off_mm'] = float(np.hypot(rx - (f['request'][0] + off[0] - f['bias'][0]),
                                               ry - (f['request'][1] + off[1] - f['bias'][1])))
        cand = [a for a in anns if a[0] >= f['t_bias'] - 0.3]
        if not cand:
            row['note'] = 'no Ball Butler announcement'
            rows.append(row)
            continue
        _st, t_land, ann_w = cand[0]
        plane_z = world_plane_z(830.0, R, tt)
        seed_w = to_world((site[0] + off[0], site[1] + off[1], 830.0), R, tt)
        mocap = drop_fixtures(read_mocap(bag_dir, t_land - 1.4, t_land + 0.6))
        tr = F.track_ball(mocap, t_land, (seed_w[0], seed_w[1]), 220.0)
        cross = None
        if tr is not None and len(tr[0]) >= 8:
            cross = fit_plane_crossing(tr[0], tr[1], plane_z, t_land)
        if f['aim0'] is not None:
            ax, ay = f['aim0'][0] + f['fit_adj'][0], f['aim0'][1] + f['fit_adj'][1]
            row.update(fit_dx=ax - site[0], fit_dy=ay - site[1], aim0_source=f['aim0'][2])
        if f['learner'] is not None:
            row.update(bb_dx=f['learner'][0], bb_dy=f['learner'][1])
        if cross is None:
            row['note'] = 'no ball track / free-fall fit'
        else:
            ta, xw, yw = cross
            dx, dy = site_error((xw, yw), plane_z, R, tt, off, site)
            row.update(dx=dx, dy=dy, t_cross_minus_ann=ta - t_land,
                       ann_dx=xw - ann_w[0], ann_dy=yw - ann_w[1])
        rows.append(row)
        progress('  Feed %2d (Attempt %2d): %s' % (feed_idx, att['n'],
                 'dx %+6.1f dy %+6.1f' % (row['dx'], row['dy']) if 'dx' in row else row.get('note')))
    return rows


def _med(vals):
    return float(np.median(vals)) if len(vals) else float('nan')


def summarize(tag, rows):
    """``(text lines, verdict dict)``."""
    judged = [r for r in rows if r.get('feed') and r['feed'] >= FIRST_JUDGED_FEED]
    meas = [r for r in judged if 'dx' in r]
    md = _med([abs(r['dx']) for r in meas])
    mdy = _med([abs(r['dy']) for r in meas])
    lost_judged = sum(1 for r in judged if r['lost'])
    lost_all = sum(1 for r in rows if r['lost'])
    seq = [1 if r['lost'] else 0 for r in rows]
    worst8 = max([sum(seq[i:i + 8]) for i in range(max(1, len(seq) - 7))] or [0])
    n = len(judged)
    if len(meas) < 8:
        verdict = 'INCONCLUSIVE (only %d measured Feeds from Feed %d on; need 8)' % (len(meas), FIRST_JUDGED_FEED)
    else:
        ok1 = md <= CRITERION_DX_MM
        ok2 = lost_judged * 8 <= n * CRITERION_LOST_PER_8      # pro rata
        ok2s = worst8 <= CRITERION_LOST_PER_8                  # strict: any 8 in a row
        word = 'PASS' if ok1 and ok2 and ok2s else (
            'FAIL' if not ok1 or not ok2 else 'PASS pro rata / FAIL strict 8-window')
        verdict = ('%s (clause 1 median |dx| %.1f vs %.0f mm: %s; clause 2 lost %d/%d pro rata vs 1/8: %s, '
                   'worst 8 in a row %d vs 1: %s)' % (
                       word, md, CRITERION_DX_MM, 'ok' if ok1 else 'FAIL', lost_judged, n,
                       'ok' if ok2 else 'FAIL', worst8, 'ok' if ok2s else 'FAIL'))
    out = ['%s SUMMARY from Feed %d on: %d Feeds, %d measured from the bag (%d without a track)'
           % (tag, FIRST_JUDGED_FEED, n, len(meas), n - len(meas)),
           '%s median |dx| %.1f mm, median |dy| %.1f mm (schedule frame, bag vs schedule Site)' % (tag, md, mdy),
           '%s Attempts lost to Ball 2\'s Feed: %d from Feed %d on, %d over the launch (%d Attempts), '
           'worst in any 8 consecutive Attempts %d' % (tag, lost_judged, FIRST_JUDGED_FEED, lost_all, len(rows), worst8)]
    for key, label in (('fit_dx', 'fit (executor Fit vs Site)'), ('ann_dx', 'ann (bag vs announced aim, world axes)'),
                       ('bb_dx', 'bb (BB learner line, BB-local axes)')):
        v = [abs(r[key]) for r in judged if key in r]
        out.append('%s older measure %s: median |dx| %.1f mm over %d Feeds' % (tag, label, _med(v), len(v)))
    both = [(r['dx'], r['fit_dx']) for r in judged if 'dx' in r and 'fit_dx' in r]
    if both:
        diffs = [abs(a - b) for a, b in both]
        out.append('%s bag vs executor Fit, |dx difference|: median %.1f mm, max %.1f mm over %d Feeds'
                   % (tag, _med(diffs), max(diffs), len(diffs)))
    chk = [r['chk_frame_mm'] for r in rows if 'chk_frame_mm' in r]
    chk2 = [r['chk_off_mm'] for r in rows if 'chk_off_mm' in r]
    if chk:
        out.append('%s frame check vs the log\'s BB aim lines: max %.2f mm (robot frame -> world), '
                   'max %.2f mm (offset)' % (tag, max(chk), max(chk2) if chk2 else float('nan')))
    out.append('%s VERDICT BUG-160: %s' % (tag, verdict))
    return out, dict(median_dx=md, median_dy=mdy, lost=lost_judged, verdict=verdict)


COLS = ('attempt', 'feed', 'entry', 'caught', 'dx', 'dy', 'fit_dx', 'fit_dy', 'ann_dx', 'ann_dy',
        'bb_dx', 'bb_dy', 'site_x', 'site_y', 'off_x', 'off_y', 'yaw_deg', 'lost', 'note')


def format_table(tag, rows):
    head = ['%s: dx, dy = Ball 2 Feed crossing of the Catch plane (bag raw Mocap fit, carried into the '
            'schedule frame with the Attempt\'s Robot frame and Platform offset) MINUS the schedule Site; '
            'schedule frame = robot-frame x, y; positive = past the Site in +x / +y. fit_* = executor Fit '
            'vs Site (log); ann_* = bag vs Ball Butler\'s announced aim (world axes); bb_* = BB learner '
            '"landed" line (BB-local axes). mm.' % (tag,),
            '%-3s %-4s %-6s %-6s | %7s %7s | %7s %7s | %7s %7s | %5s %5s | %s' % (
                'att', 'feed', 'entry', 'caught', 'dx', 'dy', 'fit_dx', 'fit_dy', 'ann_dx', 'ann_dy',
                'bb_dx', 'bb_dy', 'note')]

    def f(r, k, w=7):
        return ('%+*.1f' % (w, r[k])) if k in r else ' ' * (w - 1) + '-'
    lines = list(head)
    for r in rows:
        c = {True: 'yes', False: 'LOST', None: '?'}[r.get('caught')] if r.get('feed') else '-'
        lines.append('%-3d %-4s %-6s %-6s | %s %s | %s %s | %s %s | %s %s | %s' % (
            r['attempt'], r.get('feed') or '-', r['entry'], c, f(r, 'dx'), f(r, 'dy'), f(r, 'fit_dx'),
            f(r, 'fit_dy'), f(r, 'ann_dx'), f(r, 'ann_dy'), f(r, 'bb_dx', 5), f(r, 'bb_dy', 5),
            r.get('note', '')))
    return lines


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run', nargs=3, action='append', metavar=('TAG', 'LOG', 'BAG'), required=True)
    ap.add_argument('--out-dir', default=os.path.join(_REPO, 'temp', 'probes', 'feed_site_offset'))
    args = ap.parse_args(argv)
    os.makedirs(args.out_dir, exist_ok=True)
    for tag, log, bag in args.run:
        print('%s: measuring %s' % (tag, bag), flush=True)
        rows = measure_run(os.path.expanduser(log), os.path.expanduser(bag))
        text = format_table(tag, rows)
        summ, _v = summarize(tag, rows)
        text += [''] + summ
        print('\n'.join(text))
        with open(os.path.join(args.out_dir, tag + '.txt'), 'w') as fh:
            fh.write('\n'.join(text) + '\n')
        with open(os.path.join(args.out_dir, tag + '.csv'), 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=COLS, extrasaction='ignore')
            w.writeheader()
            for r in rows:
                w.writerow(r)
        print('wrote', os.path.join(args.out_dir, tag + '.txt'), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
