#!/usr/bin/env python
"""Stow (the firmware's DEACTIVATE descent) started from a tilted Platform, offline.

FEAT-74 step P5 (``plans/active/tilted-frame-cup-solver.md`` § 4, § 6 P5, owner decision D4).
If a human_catch Attempt ends on a Lane or Guard fault, or the node shuts down, while the
Platform holds a Tilt, Stow runs from that Tilt: what does the Platform do on the way down?

Model (from ``Teensy_code_canbridge/leg_deactivate.cpp``, verified, not assumed):
  * SETUP configures every Leg one per tick (``input_mode`` TRAP_TRAJ, ``traj_vel_limit``
    ``GENTLE_MOVE_VEL_LIMIT_RPS`` 2.5 rev/s, ``traj_acc/dec_limits`` ``TRAP_ACC/DEC_LIMIT_RPS2``
    30 rev/s^2, all from ``config/hardware_config.yaml``), each Leg seeded at its own present
    position so it holds; COMMAND then sends ``STOW_OFF_POSE_REV`` (0.0) to ALL Legs in one tick,
    only after every Leg's heartbeat confirms CLOSED_LOOP (U8). So the Legs START TOGETHER.
  * Nothing scales the profiles: each Leg runs its own ODrive trapezoid, per-Leg time-optimal
    at those limits, NOT synchronised. A Leg that is 0.5 rev shorter arrives 0.2 s earlier.
  * The Hand is de-energised first (``idle_hand_now``); the model has no Hand.
  * Start velocity zero (the Attempt ended at a rest terminal, or the lane is held).

Pipeline: start pose -> IK (``ik_solver.pose_to_leg_lengths``) -> per-Leg trapezoid in rev ->
mm via ``mm_to_rev`` -> numeric FK (``ik_solver.leg_lengths_to_pose``, warm-started) at every
dt. Reported per start: peak Tilt and when, peak Tilt rate, the Platform centre's lateral
excursion, the Leg spread of arrival times, the Leg stroke margin and Jacobian condition
against the repo's own ``workspace`` limits. ``--sync`` adds a HYPOTHETICAL synchronised
profile (every Leg scaled to the slowest Leg's time) for comparison; the firmware does not
fly that.

Not modelled: Leg loads at the Base joints, a Leg unloading or lifting, the Hand's mass offset,
the drives' real tracking (position gain 40 1/s, current limit 20 A), friction, foam.

Usage (repo root; ``source ~/Desktop/PDJ_venv/venv/bin/activate``)::

    python tools/probes/stow_from_tilt.py                       # 0, 4, 8, 10, 12 deg, az +36
    python tools/probes/stow_from_tilt.py --tilts 4,8 --sync

Outputs: a table on stdout, ``temp/probes/stow_from_tilt_<timestamp>/summary.json`` and one
``<tilt>_<site>.csv`` time series per start. No hardware, no ROS.

Logbook: ``logbook/2026-12-01-stow-from-tilt-probe.md``. Test: ``tests/motion/test_stow_from_tilt_probe.py``.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import sys
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'config' / 'generated'))
sys.path.insert(0, str(_REPO / 'ros_ws' / 'src' / 'jugglebot'))

from jugglebot import hardware_config as hw  # noqa: E402
from jugglebot.motion.geometry import StewartGeometry  # noqa: E402
from jugglebot.motion.ik_solver import (  # noqa: E402
    compute_leg_vectors, leg_lengths_to_pose, pose_to_leg_lengths, rotvec_to_rot_matrix)
from jugglebot.motion.trajectory.shaping import cup_lateral_shift_mm  # noqa: E402
from jugglebot.motion.workspace import (  # noqa: E402
    LEG_HARD_MARGIN_MM, WorkspaceLimits, compute_condition_number)

# Firmware constants, read from the generated config (the same source the firmware's headers
# are generated from): leg_deactivate.cpp SETUP sets exactly these.
VEL_RPS = float(hw.JB_OP_GENTLE_MOVE_VEL_LIMIT_RPS)      # JBOp::GENTLE_MOVE_VEL_LIMIT_RPS
ACC_RPS2 = float(hw.ODRIVE_TRAP_ACC_LIMIT_RPS2)          # ODriveDefaults::TRAP_ACC_LIMIT_RPS2
DEC_RPS2 = float(hw.ODRIVE_TRAP_DEC_LIMIT_RPS2)          # ODriveDefaults::TRAP_DEC_LIMIT_RPS2
STOW_REV = 0.0                                           # canbridge_config.h STOW_OFF_POSE_REV
ACTIVE_Z_MM = float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM)        # the pinned centroid height
REST_CUP_Z_MM = 685.5                                    # sites.REST_CUP_Z_MM (the wait Site's cup z)
WAIT_SITE_MM = (-50.0, 0.0)                              # HumanCatchPolicy.home_xy_mm
BOX_HALF_MM = 150.0                                      # HumanCatchPolicy.workspace_half_mm


# ---------------------------------------------------------------------------
# Start pose
# ---------------------------------------------------------------------------

def tilt_rotvec(tilt_deg: float, az_deg: float) -> np.ndarray:
    """``(rx, ry, 0)`` rad leaning the Cup axis ``tilt_deg`` toward azimuth ``az_deg``
    (``tilt_geometry.tilt_to_receive``'s convention: axis = z x lean)."""
    th = math.radians(tilt_deg)
    az = math.radians(az_deg)
    return np.array([-math.sin(az) * th, math.cos(az) * th, 0.0])


def start_pose(geom: StewartGeometry, tilt_deg: float, az_deg: float,
               cup_xy_mm, cup_z_mm: float = REST_CUP_Z_MM,
               z_mm: float = ACTIVE_Z_MM):
    """``(pos, R)``: Platform centre (offset from the Stow pose, mm) and attitude holding the
    Cup opening at ``cup_xy_mm`` under the Tilt (centroid = cup - lever swing, the planner's
    ``realize_tilted`` rule)."""
    rv = tilt_rotvec(tilt_deg, az_deg)
    shift = cup_lateral_shift_mm(rv[0], rv[1], cup_z_mm)
    pos = np.array([cup_xy_mm[0] - shift[0], cup_xy_mm[1] - shift[1], z_mm], dtype=float)
    return pos, rotvec_to_rot_matrix(rv)


def tilt_of(R: np.ndarray) -> float:
    """Angle (deg) of the Platform normal from vertical."""
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


# ---------------------------------------------------------------------------
# Leg profile: the ODrive trapezoidal trajectory, one per Leg, zero start velocity
# ---------------------------------------------------------------------------

def trap_profile(p0: float, p1: float, t: np.ndarray, vmax: float = VEL_RPS,
                 acc: float = ACC_RPS2, dec: float = DEC_RPS2):
    """Position (rev) at times ``t`` of a trapezoid from ``p0`` to ``p1``, rest to rest,
    cruise ``vmax``, accel ``acc``, decel ``dec`` (triangular when too short to cruise).
    Returns ``(pos, duration_s)``."""
    d = abs(p1 - p0)
    sgn = 1.0 if p1 >= p0 else -1.0
    if d <= 0.0:
        return np.full_like(t, p0, dtype=float), 0.0
    d_acc = vmax * vmax / (2.0 * acc)
    d_dec = vmax * vmax / (2.0 * dec)
    if d >= d_acc + d_dec:
        v = vmax
        ta, td = v / acc, v / dec
        tc = (d - d_acc - d_dec) / v
    else:
        v = math.sqrt(2.0 * d * acc * dec / (acc + dec))
        ta, td, tc = v / acc, v / dec, 0.0
    T = ta + tc + td
    s = np.empty_like(t, dtype=float)
    for k, tk in enumerate(t):
        if tk <= 0.0:
            s[k] = 0.0
        elif tk < ta:
            s[k] = 0.5 * acc * tk * tk
        elif tk < ta + tc:
            s[k] = 0.5 * acc * ta * ta + v * (tk - ta)
        elif tk < T:
            r = T - tk
            s[k] = d - 0.5 * dec * r * r
        else:
            s[k] = d
    return p0 + sgn * s, T


def descent(ext0_mm: np.ndarray, geom: StewartGeometry, dt: float = 0.005,
            sync: bool = False):
    """Per-Leg descent from ``ext0_mm`` to Stow. Returns ``(t, ext_mm (n,6), T_i (6,))``.
    ``sync=True`` is the HYPOTHETICAL time-scaled profile (not firmware)."""
    p0 = ext0_mm * geom.mm_to_rev
    T_i = np.array([trap_profile(p, STOW_REV, np.zeros(1))[1] for p in p0])
    t = np.arange(0.0, float(T_i.max()) + 2 * dt, dt)
    rev = np.empty((t.size, 6))
    if sync:
        i_long = int(np.argmax(p0))
        prog, _ = trap_profile(0.0, 1.0, t, vmax=VEL_RPS / p0[i_long],
                               acc=ACC_RPS2 / p0[i_long], dec=DEC_RPS2 / p0[i_long])
        for i in range(6):
            rev[:, i] = p0[i] * (1.0 - prog)
        T_i = np.full(6, T_i.max())
    else:
        for i in range(6):
            rev[:, i] = trap_profile(p0[i], STOW_REV, t)[0]
    return t, rev / geom.mm_to_rev, T_i


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------

def analyse(geom: StewartGeometry, limits: WorkspaceLimits, tilt_deg: float, az_deg: float,
            cup_xy_mm, dt: float = 0.005, sync: bool = False,
            cup_z_mm: float = REST_CUP_Z_MM, z_mm: float = ACTIVE_Z_MM) -> dict:
    pos0, R0 = start_pose(geom, tilt_deg, az_deg, cup_xy_mm, cup_z_mm, z_mm)
    ext0 = pose_to_leg_lengths(pos0, R0, geom)
    t, ext, T_i = descent(ext0, geom, dt, sync)
    n = t.size
    tilt = np.empty(n)
    cen = np.empty((n, 3))
    cond = np.empty(n)
    incl = np.empty(n)
    guess = (pos0.copy(), R0.copy())
    fk_fail = 0
    for k in range(n):
        e = ext[k]
        try:
            p, R, J = leg_lengths_to_pose(e, geom, initial_guess=guess)
            guess = (p.copy(), R.copy())
        except RuntimeError:
            fk_fail += 1
            p, R = guess
            J = None
        cen[k] = p
        tilt[k] = tilt_of(R)
        cond[k] = compute_condition_number(p, R, geom, J) if J is not None else float('nan')
        lv = compute_leg_vectors(p, R, geom)
        incl[k] = float(np.max(np.degrees(np.arccos(np.clip(lv[:, 2] / np.linalg.norm(lv, axis=1), -1, 1)))))
    rate = np.gradient(tilt, t)
    kpk = int(np.argmax(tilt))
    kr = int(np.argmax(np.abs(rate)))
    xy = cen[:, :2]
    top_margin = limits.leg_hard_max_mm - ext.max(axis=1)         # per instant, top stroke side
    lo_viol = ext < (LEG_HARD_MARGIN_MM - 1e-9)                   # below the lower hard margin
    return {
        'tilt_deg': tilt_deg, 'az_deg': az_deg, 'cup_xy_mm': [float(cup_xy_mm[0]), float(cup_xy_mm[1])],
        'sync': sync, 'fk_failures': fk_fail,
        'start_tilt_deg': float(tilt[0]), 'end_tilt_deg': float(tilt[-1]),
        'start_centre_mm': [float(c) for c in cen[0]], 'end_centre_mm': [float(c) for c in cen[-1]],
        'start_ext_mm': [float(e) for e in ext0],
        'leg_T_s': [float(x) for x in T_i], 'descent_s': float(T_i.max()),
        'arrival_spread_s': float(T_i.max() - T_i.min()),
        'peak_tilt_deg': float(tilt[kpk]), 'peak_tilt_t_s': float(t[kpk]),
        'peak_tilt_over_start': float(tilt[kpk] - tilt[0]),
        'peak_tilt_rate_dps': float(abs(rate[kr])), 'peak_tilt_rate_t_s': float(t[kr]),
        'lateral_excursion_mm': float(np.max(np.linalg.norm(xy - xy[0], axis=1))),
        'lateral_to_end_mm': float(np.linalg.norm(xy[0] - xy[-1])),
        'min_top_margin_mm': float(top_margin.min()),
        'top_gate_refuses': bool(np.any(top_margin < 0.0)),
        'cond_max': float(np.nanmax(cond)), 'cond_start': float(cond[0]),
        'cond_hard': float(limits.cond_hard), 'cond_gate_refuses': bool(np.nanmax(cond) > limits.cond_hard),
        'max_leg_incl_deg': float(incl.max()), 'max_leg_incl_start_deg': float(incl[0]),
        'legs_below_hard_min_at_end': bool(np.all(lo_viol[-1])),
        '_series': {'t': t, 'tilt': tilt, 'rate': rate, 'cen': cen, 'ext': ext, 'cond': cond},
    }


def sites(cup_z_mm: float = REST_CUP_Z_MM):
    h = BOX_HALF_MM
    out = {'wait': WAIT_SITE_MM}
    for sx in (-1, 1):
        for sy in (-1, 1):
            out['box(%+d,%+d)' % (sx * h, sy * h)] = (sx * h, sy * h)
    return out


def pick_sites(spec: str) -> dict:
    allsites = sites()
    if spec == 'all':
        return allsites
    out = {}
    for tok in spec.split(','):
        if tok in allsites:
            out[tok] = allsites[tok]
        else:
            x, y = tok.split(':')
            out[tok] = (float(x), float(y))
    return out


def _fmt_table(rows: list) -> str:
    cols = ['tilt', 'site', 'peak tilt (deg @ s)', 'over start', 'peak rate (deg/s)',
            'excursion (mm)', 'arrival spread (s)', 'descent (s)', 'top margin (mm)',
            'cond max/hard', 'leg incl (deg)']
    lines = ['| ' + ' | '.join(cols) + ' |', '|' + '---|' * len(cols)]
    for r, name in rows:
        lines.append('| %.0f%s | %s | %.2f @ %.2f | %+.2f | %.1f | %.1f | %.2f | %.2f | %.1f | %.1f/%.1f | %.1f |' % (
            r['tilt_deg'], ' sync' if r['sync'] else '', name, r['peak_tilt_deg'], r['peak_tilt_t_s'],
            r['peak_tilt_over_start'], r['peak_tilt_rate_dps'], r['lateral_excursion_mm'],
            r['arrival_spread_s'], r['descent_s'], r['min_top_margin_mm'], r['cond_max'],
            r['cond_hard'], r['max_leg_incl_deg']))
    return '\n'.join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--tilts', default='0,4,8,10,12', help='Tilts in deg, comma separated')
    ap.add_argument('--az', type=float, default=36.0, help='lean azimuth, deg (schedule frame)')
    ap.add_argument('--dt', type=float, default=0.005)
    ap.add_argument('--sites', default='all', help="'all', 'wait', or comma-separated names / x:y pairs, e.g. wait,60:-60")
    ap.add_argument('--sync', action='store_true', help='also the hypothetical synchronised profile')
    ap.add_argument('--z', type=float, default=ACTIVE_Z_MM, help='Platform centre z (offset from Stow), mm')
    ap.add_argument('--out', default=None, help='output dir (default temp/probes/stow_from_tilt_<ts>)')
    args = ap.parse_args(argv)

    geom = StewartGeometry()
    limits = WorkspaceLimits.from_geometry(geom)
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = Path(args.out) if args.out else _REPO / 'temp' / 'probes' / ('stow_from_tilt_' + stamp)
    out.mkdir(parents=True, exist_ok=True)
    print('firmware constants: vel %.2f rev/s, acc %.1f, dec %.1f rev/s^2, Stow %.1f rev; '
          'Leg hard margin %.1f mm, stroke %.0f mm; centre z %.0f mm; lean az %+.0f deg'
          % (VEL_RPS, ACC_RPS2, DEC_RPS2, STOW_REV, LEG_HARD_MARGIN_MM, geom.leg_stroke_mm, args.z, args.az))
    rows, summary = [], []
    for tilt in [float(x) for x in args.tilts.split(',')]:
        for name, xy in pick_sites(args.sites).items():
            for sync in ([False, True] if args.sync else [False]):
                r = analyse(geom, limits, tilt, args.az, xy, args.dt, sync, z_mm=args.z)
                ser = r.pop('_series')
                tag = '%g%s_%s' % (tilt, '_sync' if sync else '', name.replace(',', '_').replace('(', '').replace(')', ''))
                np.savetxt(out / (tag + '.csv'),
                           np.column_stack([ser['t'], ser['tilt'], ser['rate'], ser['cen'], ser['ext'], ser['cond']]),
                           delimiter=',', header='t_s,tilt_deg,tilt_rate_dps,cx,cy,cz,e0,e1,e2,e3,e4,e5,cond', comments='')
                rows.append((r, name))
                r['site'] = name
                summary.append(r)
    print(_fmt_table(rows))
    (out / 'summary.json').write_text(json.dumps(summary, indent=1))
    print('wrote %s' % out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
