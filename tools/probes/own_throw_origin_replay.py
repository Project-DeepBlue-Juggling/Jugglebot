#!/usr/bin/env python3
"""Replay a bag's /human_throws events through the flight-origin identity rule
(I-HX-OWN-1, `exchange.flight_origin`, 2026-12-12) and report the separation
between the robot's own Throws and genuine human lobs.

For every (track_id, flight_seq) key the FIRST revision (the one the policy
decides on) is put in the Robot frame (from the bag's own /robot_frame) and
passed to the SAME pure function the policy calls, so the probe and the robot
cannot drift apart. Reported per key: the origin (the Fit's rising Catch-plane
crossing), its distance from the wait Site and its excess over the Cup box,
the Fit's height at the flight's first sample, and the class.

Ground truth: `--own-ids` names the track ids that were the robot's Throws
(on 2026-12-12 the 14 ids the OWN_THROW window declined, launch log
HUMAN-CATCH-DECLINED ... own Throw window). Every other key is a human lob.

Usage (venv):
  python tools/probes/own_throw_origin_replay.py BAG.mcap [--own-ids 15,32,...]
      [--t0 EPOCH --t1 EPOCH]
Writes temp/probes/own_throw_origin/<bag stem>.csv and prints a summary.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'ros_ws', 'src', 'jugglebot'))

from jugglebot.motion.skills import exchange as xc  # noqa: E402


def _ts(s):
    return s.sec + s.nanosec * 1e-9


def _rz(q):
    """Rotation matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main(argv=None) -> int:
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--own-ids', default='')
    ap.add_argument('--t0', type=float, default=None)
    ap.add_argument('--t1', type=float, default=None)
    ap.add_argument('--wait-x', type=float, default=-50.0)
    ap.add_argument('--wait-y', type=float, default=0.0)
    ap.add_argument('--plane-z', type=float, default=830.0)
    a = ap.parse_args(argv)
    own_ids = {int(s) for s in a.own_ids.split(',') if s.strip()}
    cfg = xc.ExchangeConfig()
    wait = np.array([a.wait_x, a.wait_y])

    rf = None
    first = {}
    with open(a.bag, 'rb') as f:
        rd = make_reader(f)
        df = DecoderFactory()
        dec = {}
        kw = {}
        if a.t0 is not None:
            kw['start_time'] = int(a.t0 * 1e9)
        if a.t1 is not None:
            kw['end_time'] = int(a.t1 * 1e9)
        for schema, ch, msg in rd.iter_messages(
                topics=['/robot_frame', '/human_throws'], **kw):
            fn = dec.get(schema.id) or dec.setdefault(
                schema.id, df.decoder_for(ch.message_encoding, schema))
            m = fn(msg.data)
            if ch.topic == '/robot_frame':
                p, o = m.pose.position, m.pose.orientation
                rf = (np.array([p.x, p.y, p.z]), _rz((o.x, o.y, o.z, o.w)))
                continue
            key = (int(m.track_id), int(m.flight_seq))
            if key in first or rf is None:
                continue
            t, R = rf
            pos = (np.array([m.landing_position.x, m.landing_position.y,
                             m.landing_position.z]) - t) @ R
            vel = np.array([m.landing_velocity.x, m.landing_velocity.y,
                            m.landing_velocity.z]) @ R
            first[key] = dict(stamp=_ts(m.header.stamp), rev=int(m.revision),
                              pos=pos, vel=vel, t_land=_ts(m.landing_time),
                              t_start=_ts(m.flight_start))

    out_dir = os.path.join(REPO, 'temp', 'probes', 'own_throw_origin')
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(a.bag))[0]
    rows = []
    for key, e in sorted(first.items(), key=lambda kv: kv[1]['stamp']):
        o = xc.flight_origin(e['pos'], e['vel'], e['t_land'], e['t_start'],
                             cfg.own_origin_margin_mm, cfg.own_floor_z_mm,
                             workspace_half_mm=cfg.bounds.workspace_half_mm)
        truth = 'own' if key[0] in own_ids else 'human'
        d_w = (float(np.linalg.norm(np.asarray(o.origin_mm[:2]) - wait))
               if o.origin_mm is not None else float('nan'))
        rows.append(dict(
            track_id=key[0], flight_seq=key[1], stamp=round(e['stamp'], 3),
            truth=truth, cls=o.kind,
            origin_x=round(o.origin_mm[0], 1) if o.origin_mm else '',
            origin_y=round(o.origin_mm[1], 1) if o.origin_mm else '',
            dist_wait_mm=round(d_w, 1), box_excess_mm=round(o.box_excess_mm, 1),
            start_z_mm=round(o.start_z_mm, 1),
            vz_land=round(float(e['vel'][2]), 0)))
    path = os.path.join(out_dir, stem + '.csv')
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ['none'])
        w.writeheader()
        w.writerows(rows)
    print('wrote %s (%d keys)' % (path, len(rows)))
    for truth in ('own', 'human'):
        sel = [r for r in rows if r['truth'] == truth]
        if not sel:
            continue
        cls = {}
        for r in sel:
            cls[r['cls']] = cls.get(r['cls'], 0) + 1
        dw = np.array([r['dist_wait_mm'] for r in sel], dtype=float)
        ex = np.array([r['box_excess_mm'] for r in sel], dtype=float)
        sz = np.array([r['start_z_mm'] for r in sel], dtype=float)
        print('%-5s n=%3d classes=%s' % (truth, len(sel), cls))
        print('      origin dist from W mm: min %.0f med %.0f max %.0f'
              % (np.nanmin(dw), np.nanmedian(dw), np.nanmax(dw)))
        print('      origin excess over the Cup box mm: min %.0f med %.0f max %.0f'
              % (np.nanmin(ex), np.nanmedian(ex), np.nanmax(ex)))
        print('      Fit z at the first sample mm: min %.0f med %.0f max %.0f'
              % (np.nanmin(sz), np.nanmedian(sz), np.nanmax(sz)))
    bad = [r for r in rows if (r['truth'] == 'own') != (r['cls'] != xc.ORIGIN_PERSON)]
    for r in bad:
        print('MISCLASSIFIED', r)
    return 0


if __name__ == '__main__':
    sys.exit(main())
