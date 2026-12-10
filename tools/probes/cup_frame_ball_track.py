"""Cup-frame ball track: did a failed human Catch enter the Cup and come back out?

Question (IDEA-34, map/idea-owner-design-view-orient-each-human-catch-per-throw-so-the.md):
orienting the Cup axis colinear with the incoming Ball only helps BOUNCE-OUTS (the Ball
entered the Cup and left). It does nothing for a RIM STRIKE (the Ball hits the rim from
outside). The 2026-12-09 debrief could not separate them: the /balls z is not in the
Platform frame, so the raw Mocap markers are used here instead.

Method. For each human Throw (a ``HUMAN-CATCH-LOB id=.. outcome=..`` line in the launch log;
landing time from the last /human_throws revision of that track id):
  1. read the unlabelled Mocap markers over landing -0.3..+0.6 s at FULL rate (no stride),
  2. Platform frame via the /rigid_body_poses Platform pose (tracking.trapped_ball.to_platform_frame),
  3. Cup frame = Platform frame minus the Cup seat centre, whose z rides the Hand:
     ``seat = (8, 23, -25 + 32.567 * hand_rev)`` mm (config tracking.trapped_cup_seat_*,
     geometry.hand_mm_per_rev; hand rev from /hand_telemetry pos_meas, interpolated).
     The Cup axis is the Platform z axis (the Hand slides along it); z up, origin at the
     Ball CENTRE when seated. The Cup is therefore a SHALLOW seat: the seated centre
     sits about 4.4 mm ABOVE the rim plane (sim/model/generate_mjcf.py hand_opening), so
     "inside the Cup" is judged by the Ball centre reaching the seated level inside the
     rim radius, not by passing below the rim plane (it never does, even when seated),
  4. link the Ball marker through the frames by ballistic prediction (gate), excluding
     the Hand's own marker,
  5. classify (see :func:`classify_track`).

Frame validation (revised 2026-12-10). Two findings from the bags of 2026-12-09 and 2026-12-10:
  * The seated Ball is OCCLUDED: once it is in the Cup the only marker at the seat is the Hand's own marker
    (within 1-2 mm of its configured point, excluded from the Ball search). A "resting" caught Ball is the last
    visible position of a Ball that is still rolling and carries its marker on its SURFACE, so its position scatters
    by up to a Ball radius (24 mm RMS on 2026-12-10) and the old "within radial 20 / axial 22 mm of the median rest"
    test could not pass; the 1-2 mm scatter seen on 2026-12-09 was five Balls that had settled (last 0.05 s within
    SETTLED_EXTENT_MM) before their marker disappeared. The Platform Tilt was NOT the cause: the Cup frame is built
    from the full Platform pose, and the Hand-marker check below passes for tilted goals as well as Level ones.
  * The linker lost every caught Ball at the Catch (the Hand brakes from 1.3 m/s, so the ballistic prediction fails
    there): below SEAT_STATIC_Z_MM it now also tries a static Cup-frame prediction.
Validation is therefore (1) the HAND-MARKER FRAME CHECK: with the Hand parked, the Hand marker's measured offset
from its configured point in the Platform frame, median and RMS over throws, <= HM_TOL_MM (10 mm), separately for Level
(< 3 deg) and Tilted (>= 3 deg) Platform; this tests the Platform pose including Tilt, the Hand rev, its lag and the
Robot frame, with no Ball in the loop; and (2) the seat-rest test (fraction of SETTLED resting caught Balls within the
trapped_ball seat tolerance, radial 20, axial 22 mm, of their median; >= --min-valid-frac, default 0.8), applied only when
at least 3 Balls settled (otherwise reported "n/a"). The seat offset applied to the classification is still the median of the
visible resting Balls, and its RMS scatter (reported) is the seat uncertainty, so a class within that of a boundary is soft.
Exit 2 and no trusted classification when the check fails. Hand telemetry is shifted by HAND_LAG_S (its stamp lags
Mocap) because the Hand dives at 1.3 m/s during the Catch.

Not a gate and commands nothing. Outputs: temp/probes/cup_frame_ball_track/<bag>.csv and
<bag>.md. Run (venv):
    python tools/probes/cup_frame_ball_track.py BAG_DIR LAUNCH_LOG [--window T0 T1] [--rim-r 35] [--date YYYY-MM-DD] [--utc-offset-h H]
LAUNCH_LOG is the launch log as written (ANSI colours and wall-clock HH:MM:SS.mmm first column); the date comes from the
bag directory name and the zone is this box's local zone unless --date / --utc-offset-h say otherwise (a bare epoch first
column is still accepted; --window is in epoch seconds).
Logbook entry that motivated it: the orchestrator's 2026-12-10 IDEA-34 unit (see the
scratchpad report); no test gates a threshold here beyond tests/sim/test_cup_frame_ball_track.py.
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import re
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "jugglebot"))

from jugglebot.tracking.trapped_ball import (  # noqa: E402
    CUP_SEAT_AXIAL_TOL_MM, CUP_SEAT_RADIAL_TOL_MM, CUP_SEAT_XY_MM, CUP_SEAT_Z0_MM,
    HAND_MARKER_XY_MM, HAND_MM_PER_REV, hand_marker_local_z, to_platform_frame)

# ---- geometry / classifier parameters (Cup frame, mm) -----------------------
BALL_R_MM = 37.0          # hardware_config juggling_ball_radius_mm
RIM_R_MM = 35.0           # the Cup's capture radius (generate_mjcf.py comment; NOT a measured rim radius,
                          # so --rim-r is a sensitivity knob and the summary reports 35 and 45)
RIM_Z_MM = -4.4           # rim plane relative to the seated Ball centre (generate_mjcf.py hand_opening)
IN_Z_MM = 15.0            # centre this close to (or below) the seated level, inside the rim radius = IN
OUT_RISE_MM = 40.0        # after IN: centre rises this far above its minimum = left upward
RIM_CONTACT_TOL_MM = 8.0  # rim contact when centre-to-rim-circle distance <= BALL_R + this
MIN_SAMPLES = 8
WIN_PRE_S, WIN_POST_S = 0.3, 0.6
LINK_GATE_MM = 45.0
SEAT_STATIC_Z_MM = 80.0   # below this Cup-frame height the linker also tries a static Cup-frame prediction
HAND_LAG_S = 0.020        # Hand telemetry stamp vs Mocap stamp: the lag that minimises the cup-frame z spread of
                          # seated balls (6 caught Throws of 2026-12-09 22:35, scan -40..+80 ms, minimum 17 mm at +20 ms)
SETTLED_EXTENT_MM = 8.0   # last 0.05 s of a track spanning less than this = the Ball has stopped rolling
HM_TOL_MM = 10.0          # Hand-marker frame check: median offset and RMS scatter must be within this, per Tilt group.
                          # Half the trapped_ball seat radial tolerance (20 mm). Measured: Level 0-2 mm, Tilted (8 deg) 5-7 mm, the
                          # tilted shift being a +y offset of about sin(tilt) * 45 mm (a Platform-pose pivot lever, not corrected here)
HM_TILT_SPLIT_DEG = 3.0   # Level vs Tilted groups of the frame check
SEAT_REST_MIN_T_S = 0.20  # a caught track extending past landing + this is a resting (seated) Ball
ACC_Z_MMPS2 = -9810.0     # world gravity along the Platform axis (Level Platform; tilt <= 8 deg ignored for the gate)


# ---- pure geometry ----------------------------------------------------------
def seat_centre(rev: float) -> np.ndarray:
    """Cup seat centre in the Platform frame at Hand position ``rev`` (mm)."""
    return np.array([CUP_SEAT_XY_MM[0], CUP_SEAT_XY_MM[1], CUP_SEAT_Z0_MM + HAND_MM_PER_REV * rev])


def to_cup_frame(plat_pts: np.ndarray, rev: float) -> np.ndarray:
    return np.asarray(plat_pts, float) - seat_centre(rev)


def rim_distance(r: np.ndarray, z: np.ndarray, rim_r: float = RIM_R_MM) -> np.ndarray:
    """Distance from a Ball centre (radial r, axial z) to the rim circle."""
    return np.hypot(np.asarray(r, float) - rim_r, np.asarray(z, float) - RIM_Z_MM)


def densify(t: np.ndarray, P: np.ndarray, step_s: float = 0.0005) -> Tuple[np.ndarray, np.ndarray]:
    """Linear interpolation of a track at 0.5 ms (positions are 7-20 mm apart at 5.9 m/s)."""
    tt = np.arange(t[0], t[-1] + step_s, step_s)
    return tt, np.stack([np.interp(tt, t, P[:, k]) for k in range(3)], axis=1)


def classify_track(t: Sequence[float], P: Sequence[Sequence[float]], rim_r: float = RIM_R_MM,
                   t_land: Optional[float] = None) -> dict:
    """Classify one Ball track in the Cup frame (columns x, y, z; z up the Cup axis).

    Returns a dict with ``cls`` in {IN_STAYED, IN_THEN_OUT, RIM_STRIKE, CLEAN_MISS, UNKNOWN}
    plus closest-approach geometry. A track that stays inside is IN_STAYED (a Catch the
    caller should have flagged as CAUGHT). Order of tests: (1) never sampled below
    z = IN_Z + 120 mm, or too few samples -> UNKNOWN; (2) IN: some densified point has
    r < rim_r and z <= IN_Z_MM; if afterwards z rises OUT_RISE_MM above its minimum ->
    IN_THEN_OUT else IN_STAYED; (3) otherwise min distance of the centre to the rim circle
    <= BALL_R + RIM_CONTACT_TOL -> RIM_STRIKE; else CLEAN_MISS.
    """
    t = np.asarray(t, float)
    P = np.asarray(P, float)
    out = {"cls": "UNKNOWN", "n": int(len(t)), "min_d_rim_mm": float("nan"), "r_at_zmin_mm": float("nan"),
           "z_min_mm": float("nan"), "r_cross_mm": float("nan"), "t_cross_s": float("nan"),
           "max_gap_mm": float("nan"), "reason": ""}
    if len(t) < MIN_SAMPLES:
        out["reason"] = "fewer than %d samples" % MIN_SAMPLES
        return out
    steps = np.linalg.norm(np.diff(P, axis=0), axis=1)
    out["max_gap_mm"] = float(steps.max())
    r = np.hypot(P[:, 0], P[:, 1])
    iz = int(np.argmin(P[:, 2]))
    out["z_min_mm"], out["r_at_zmin_mm"] = float(P[iz, 2]), float(r[iz])
    if P[:, 2].min() > IN_Z_MM + 120.0:
        out["reason"] = "track never descended to the Cup (lowest sample %.0f mm above seat)" % P[:, 2].min()
        return out
    tt, D = densify(t, P)
    dr = np.hypot(D[:, 0], D[:, 1])
    below = np.nonzero(D[:, 2] <= 0.0)[0]
    if len(below):
        out["r_cross_mm"], out["t_cross_s"] = float(dr[below[0]]), float(tt[below[0]] - (t_land or 0.0))
    dd = rim_distance(dr, D[:, 2], rim_r)
    out["min_d_rim_mm"] = float(dd.min())
    inside = np.nonzero((dr < rim_r) & (D[:, 2] <= IN_Z_MM))[0]
    if len(inside):
        zmin_after = float(D[inside[0]:, 2].min())
        rose = float(D[-1, 2] - zmin_after) >= OUT_RISE_MM or float(D[:, 2][inside[0]:].max() - zmin_after) >= OUT_RISE_MM
        out["cls"] = "IN_THEN_OUT" if rose else "IN_STAYED"
        return out
    out["cls"] = "RIM_STRIKE" if dd.min() <= BALL_R_MM + RIM_CONTACT_TOL_MM else "CLEAN_MISS"
    return out


def end_inside_seat(P_last: Sequence[float]) -> bool:
    """Caught-frame validation: the track's last point inside the seat tolerance (trapped_ball)."""
    x, y, z = P_last
    return math.hypot(x, y) <= CUP_SEAT_RADIAL_TOL_MM and abs(z) <= CUP_SEAT_AXIAL_TOL_MM


def link_track(frames: List[Tuple[float, np.ndarray, np.ndarray]], seed_t: float, gate: float = LINK_GATE_MM,
               max_miss: int = 4) -> Tuple[np.ndarray, np.ndarray]:
    """Chain one marker through ``frames`` [(t, pts_link (K,3), pts_cup (K,3))] by ballistic prediction.

    Gating runs in ``pts_link`` (the Platform frame: the Cup frame translates with the Hand at up to
    1.3 m/s and breaks the constant-acceleration prediction); the seed test and the returned
    points use ``pts_cup`` (same row order).

    Seed: at the frame nearest ``seed_t`` the candidate with the smallest radial offset among
    those above the seat (z > 40 mm, r < 250 mm). Forward, then backward from the seed. The
    prediction is last + v*dt + 0.5*g*dt^2 (z only); the gate widens with the missed frames.
    Returns (t, P) sorted by t, possibly empty.
    """
    if not frames:
        return np.zeros(0), np.zeros((0, 3))
    ts = np.array([f[0] for f in frames])
    i0 = int(np.argmin(abs(ts - seed_t)))
    best = None
    for off in range(0, 12):
        for i in (i0 + off, i0 - off):
            if 0 <= i < len(frames):
                pts = frames[i][2]
                if len(pts):
                    rr = np.hypot(pts[:, 0], pts[:, 1])
                    ok = np.nonzero((pts[:, 2] > 40.0) & (rr < 250.0))[0]
                    if len(ok):
                        k = ok[np.argmin(rr[ok])]
                        best = (i, k)
                        break
        if best:
            break
    if best is None:
        return np.zeros(0), np.zeros((0, 3))
    i_seed, k_seed = best
    p_seed = frames[i_seed][1][k_seed]
    chain = {i_seed: k_seed}

    def walk(idx: range) -> None:
        hist = [(frames[i_seed][0], p_seed)]
        last_cup = frames[i_seed][2][k_seed]
        miss = 0
        for i in idx:
            t, pts = frames[i][0], frames[i][1]
            if not len(pts):
                miss += 1
                if miss > max_miss:
                    return
                continue
            tl, pl = hist[-1]
            dt = t - tl
            vs = [h for h in hist[:-1] if 0.005 <= abs(tl - h[0]) <= 0.05]
            if vs:
                t2, p2 = vs[-1]
                v = (pl - p2) / (tl - t2)
            else:
                v = np.array([0.0, 0.0, -5900.0 if dt > 0 else 5900.0])
            pred = pl + v * dt
            pred[2] += 0.5 * ACC_Z_MMPS2 * dt * dt
            dist = np.linalg.norm(pts - pred, axis=1)
            if last_cup[2] < SEAT_STATIC_Z_MM and math.hypot(last_cup[0], last_cup[1]) < 150.0:
                # near the seat the Ball is carried by the Cup (the Hand brakes from 1.3 m/s and the Ball then rolls
                # and settles): the ballistic prediction is wrong there, a static Cup-frame prediction is right
                dist = np.minimum(dist, np.linalg.norm(frames[i][2] - last_cup, axis=1))
            k = int(np.argmin(dist))
            if dist[k] <= gate * (1 + 0.5 * miss):
                chain[i] = k
                hist.append((t, pts[k]))
                last_cup = frames[i][2][k]
                miss = 0
            else:
                miss += 1
                if miss > max_miss:
                    return

    walk(range(i_seed + 1, len(frames)))
    walk(range(i_seed - 1, -1, -1))
    idx = sorted(chain)
    return np.array([frames[i][0] for i in idx]), np.array([frames[i][2][chain[i]] for i in idx])


# ---- log + bag I/O ----------------------------------------------------------
LOB_RE = re.compile(r"HUMAN-CATCH-LOB id=(\d+) seq=\d+ outcome=(\S+)(.*)")


ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")
CLOCK_RE = re.compile(r"^(\d{1,2}):(\d{2}):(\d{2}(?:\.\d+)?)$")


def bag_date(bag: str) -> Optional[str]:
    """``YYYY-MM-DD`` from a bag directory name such as ``2026-12-10_17-47-13`` (its local start time)."""
    m = re.match(r"(\d{4}-\d{2}-\d{2})_\d{2}-\d{2}-\d{2}", os.path.basename(os.path.normpath(bag)))
    return m.group(1) if m else None


def log_stamp_to_epoch(tok: str, date: Optional[str], utc_offset_h: Optional[float] = None) -> float:
    """Epoch seconds of a launch-log first column.

    Accepts a bare epoch float (the old input format) or the launch log's own wall-clock ``HH:MM:SS.mmm``
    (ANSI colour codes stripped by the caller). The clock needs ``date`` (``YYYY-MM-DD``) and a zone:
    ``utc_offset_h`` hours east of UTC (e.g. 11 for AEDT), or None for this machine's local zone (the
    launch log is written in the zone of the box that ran it, which is also the bag directory's zone).
    A launch past local midnight is not handled (the date would roll over); split the log or pass --window.
    """
    m = CLOCK_RE.match(tok)
    if not m:
        return float(tok)
    if not date:
        raise SystemExit("log timestamps are wall-clock (%s): pass --date YYYY-MM-DD (default: from the bag name)" % tok)
    import calendar
    import time
    y, mo, d = (int(x) for x in date.split("-"))
    sec = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + float(m.group(3))
    if utc_offset_h is None:
        base = time.mktime((y, mo, d, 0, 0, 0, 0, 0, -1))  # local midnight (DST-aware)
    else:
        base = calendar.timegm((y, mo, d, 0, 0, 0)) - utc_offset_h * 3600.0
    return base + sec


def parse_log(path: str, date: Optional[str] = None, utc_offset_h: Optional[float] = None) -> List[dict]:
    rows = []
    for line in open(os.path.expanduser(path), errors="replace"):
        m = LOB_RE.search(line)
        if m:
            aim = re.search(r"arrival_deg=([\d.]+)", m.group(3))
            first = ANSI_RE.sub("", line).split()[0]
            rows.append({"id": int(m.group(1)), "outcome": m.group(2),
                         "log_t": log_stamp_to_epoch(first, date, utc_offset_h),
                         "arrival_deg": float(aim.group(1)) if aim else float("nan")})
    return rows


def _bag_file(bag: str) -> str:
    fs = sorted(glob.glob(os.path.join(os.path.expanduser(bag), "*.mcap")))
    if not fs:
        raise SystemExit("no .mcap under %s" % bag)
    return fs[0]


def _open(bag: str):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    return make_reader(open(_bag_file(bag), "rb")), DecoderFactory(), {}


def read_landings(bag: str, t0: float, t1: float) -> Dict[int, float]:
    """track id -> landing time of the LAST /human_throws revision in [t0, t1]."""
    rd, df, dec = _open(bag)
    out: Dict[int, float] = {}
    for schema, ch, msg in rd.iter_messages(topics=["/human_throws"], start_time=int(t0 * 1e9), end_time=int(t1 * 1e9)):
        f = dec.get(schema.id) or dec.setdefault(schema.id, df.decoder_for(ch.message_encoding, schema))
        d = f(msg.data)
        out[int(d.track_id)] = d.landing_time.sec + d.landing_time.nanosec * 1e-9
    return out


def read_throw(bag: str, tl: float):
    """(hand (n,5) [t, pos_meas, vel, held, valid], frames [(t, world markers, pose)]) for one landing.

    Full Mocap rate (no stride); memory stays bounded because only landing -0.35..+0.6 s is decoded
    (a whole-launch read at full rate was OOM-killed on the Jetson). Times are the messages' own
    stamps (Mocap ``stamp``, Hand ``timestamp``), not bag log_time.
    """
    rd, df, dec = _open(bag)
    hand: List[tuple] = []
    frames: List[tuple] = []
    pose = None
    for schema, ch, msg in rd.iter_messages(topics=["/mocap_data", "/rigid_body_poses", "/hand_telemetry"],
                                            start_time=int((tl - 1.0) * 1e9), end_time=int((tl + WIN_POST_S + 0.05) * 1e9)):
        t = msg.log_time / 1e9
        if ch.topic == "/mocap_data" and t < tl - WIN_PRE_S - 0.1:
            continue
        f = dec.get(schema.id) or dec.setdefault(schema.id, df.decoder_for(ch.message_encoding, schema))
        d = f(msg.data)
        if ch.topic == "/hand_telemetry":
            hand.append((d.timestamp.sec + d.timestamp.nanosec * 1e-9, d.pos_meas, d.vel_meas, float(bool(d.ball_held)), float(bool(d.ball_held_valid))))
        elif ch.topic == "/rigid_body_poses":
            for b in d.bodies:
                if b.name == "Platform":
                    p = b.pose.pose
                    cand = (p.position.x, p.position.y, p.position.z,
                            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                    if np.all(np.isfinite(cand)):
                        pose = cand
        elif pose is not None:
            w = np.array([[m.position.x, m.position.y, m.position.z] for m in d.markers if not m.label]).reshape(-1, 3)
            if len(w):
                w = w[np.all(np.isfinite(w), axis=1)]
            # bag log_time is bursty (up to ~30 ms); the Mocap frame's own stamp is regular 300 Hz
            frames.append((d.stamp.sec + d.stamp.nanosec * 1e-9, w, pose))
    frames.sort(key=lambda f: f[0])
    return np.array(hand, float), [f for f in frames if tl - WIN_PRE_S - 0.05 <= f[0] <= tl + WIN_POST_S + 0.02]


def tilt_deg(pose: Sequence[float]) -> float:
    """Platform tilt from its quaternion (x, y, z, w at pose[3:7]): angle between the Platform z axis and world z."""
    x, y = pose[3], pose[4]
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


def hand_marker_residuals(seg, revs: np.ndarray, hand: np.ndarray, tl: float) -> List[Tuple[float, np.ndarray]]:
    """[(platform tilt deg, measured - configured Hand marker, Platform frame mm)] over a settled stretch.

    The Hand's own marker is a rigid point the config places at (0, -5, -47 + 32.567 rev). While the Hand is
    parked (|vel| < 0.5 rev/s) after the Catch (landing +0.30 s on) the nearest unlabelled marker within 25 mm
    of that point is it; its offset tests the whole chain that builds the Cup frame (Platform pose including Tilt,
    Hand rev, time alignment, Robot frame) without depending on the Ball, whose marker sits on the surface of a
    Ball that is occluded once seated. Returns [] when the Hand is not parked in the window.
    """
    out = []
    if not len(hand):
        return out
    for (t, w, pose), rev in zip(seg, revs):
        if t < tl + 0.30 or not len(w):
            continue
        if abs(float(np.interp(t, hand[:, 0], hand[:, 2]))) > 0.5:
            continue
        plat = to_platform_frame(w, pose)
        hm = np.array([HAND_MARKER_XY_MM[0], HAND_MARKER_XY_MM[1], hand_marker_local_z(rev)])
        d = plat - hm
        k = int(np.argmin(np.linalg.norm(d, axis=1)))
        if np.linalg.norm(d[k]) <= 25.0:
            out.append((tilt_deg(pose), d[k]))
    return out


def median_rest(tt: np.ndarray, P: np.ndarray, tl: float, min_t: float = SEAT_REST_MIN_T_S) -> Optional[np.ndarray]:
    """Resting (seated) Ball position: median of the last 0.05 s of a track that runs to landing + SEAT_REST_MIN_T_S."""
    if len(tt) < 10 or tt[-1] < tl + min_t:
        return None
    m = tt >= tt[-1] - 0.05
    return np.median(P[m], axis=0)


def is_settled(tt: np.ndarray, P: np.ndarray, max_extent_mm: float = SETTLED_EXTENT_MM) -> bool:
    """True when the last 0.05 s of a track spans at most ``max_extent_mm`` (the Ball has stopped rolling)."""
    m = tt >= tt[-1] - 0.05
    return bool(m.sum() >= 5 and np.linalg.norm(P[m].max(axis=0) - P[m].min(axis=0)) <= max_extent_mm)


def analyse(bag: str, log: str, window: Optional[Tuple[float, float]], rim_r: float,
            hand_lag_s: float = HAND_LAG_S, rest_min_t: float = SEAT_REST_MIN_T_S,
            date: Optional[str] = None, utc_offset_h: Optional[float] = None) -> Tuple[List[dict], dict]:
    lobs = [r for r in parse_log(log, date or bag_date(bag), utc_offset_h) if not r["outcome"].startswith("REFUSED")]
    if window:
        lobs = [r for r in lobs if window[0] <= r["log_t"] <= window[1]]
    if not lobs:
        raise SystemExit("no (non-refused) HUMAN-CATCH-LOB lines in the window")
    landings = read_landings(bag, min(r["log_t"] for r in lobs) - 6.0, max(r["log_t"] for r in lobs) + 2.0)
    rows = []
    for r in lobs:
        tl = landings.get(r["id"])
        if tl is None:
            rows.append(dict(r, t_land=float("nan"), cls="UNKNOWN", reason="no /human_throws landing", n=0))
            continue
        hand, seg = read_throw(bag, tl)
        ft = np.array([f[0] for f in seg])
        revs = np.interp(ft + hand_lag_s, hand[:, 0], hand[:, 1]) if len(hand) and len(ft) else np.zeros(len(seg))
        cf = []
        for (t, w, pose), rev in zip(seg, revs):
            plat = to_platform_frame(w, pose) if len(w) else np.zeros((0, 3))
            if len(plat):  # drop the Hand's own marker
                hm = np.array([HAND_MARKER_XY_MM[0], HAND_MARKER_XY_MM[1], hand_marker_local_z(rev)])
                plat = plat[np.linalg.norm(plat - hm, axis=1) > 25.0]
            cf.append((t, plat, to_cup_frame(plat, rev) if len(plat) else plat))
        hmr = hand_marker_residuals(seg, revs, hand, tl)
        tt, P = link_track(cf, tl - 0.12)
        keep = (tt >= tl - WIN_PRE_S) & (tt <= tl + WIN_POST_S) if len(tt) else np.zeros(0, bool)
        tt, P = tt[keep], P[keep]
        win = hand[(hand[:, 0] >= tl - 0.6) & (hand[:, 0] <= tl + 0.5)]
        seated = int(win[:, 3].sum()) if len(win) else 0
        fr = np.diff(ft) if len(ft) > 1 else np.array([float("nan")])
        speed = float(np.median(np.linalg.norm(np.diff(P, axis=0), axis=1) / np.diff(tt))) if len(tt) > 2 else float("nan")
        hv = float(np.abs(win[:, 2]).max()) if len(win) else float("nan")
        rows.append(dict(r, t_land=tl, caught=(r["outcome"] == "CAUGHT" or seated >= 5), seated_samples=seated,
                         frame_dt_ms=float(np.median(fr) * 1e3), speed_mmps=speed,
                         step_mm=speed * float(np.median(fr)), hand_rev_unc_mm=hv * 0.01 * HAND_MM_PER_REV,
                         hm_res=hmr, _tt=tt, _P=P))
    # calibrate the seat centre from caught, resting Balls (translation of the Cup frame only)
    rests = [(r, median_rest(r["_tt"], r["_P"], r["t_land"], rest_min_t)) for r in rows if r.get("caught") and "_tt" in r]
    rests = [(r, x) for r, x in rests if x is not None]
    cal = {"n_rest": len(rests), "offset": np.zeros(3), "scatter_mm": float("nan"), "frac_in_tol": 0.0}
    if len(rests) >= 3:
        R = np.array([x for _, x in rests])
        off = np.median(R, axis=0)
        d = R - off
        cal.update(offset=off, scatter_mm=float(np.sqrt((d ** 2).sum(axis=1).mean())),
                   frac_in_tol=float(np.mean((np.hypot(d[:, 0], d[:, 1]) <= CUP_SEAT_RADIAL_TOL_MM) & (abs(d[:, 2]) <= CUP_SEAT_AXIAL_TOL_MM))))
    settled = [(r, x) for r, x in rests if is_settled(r["_tt"], r["_P"])]
    cal["n_settled"] = len(settled)
    cal["frac_settled_in_tol"] = float("nan")
    if len(settled) >= 3:
        Rs = np.array([x for _, x in settled])
        ds = Rs - np.median(Rs, axis=0)
        cal["frac_settled_in_tol"] = float(np.mean((np.hypot(ds[:, 0], ds[:, 1]) <= CUP_SEAT_RADIAL_TOL_MM) & (abs(ds[:, 2]) <= CUP_SEAT_AXIAL_TOL_MM)))
    # Frame check on the Hand's own marker, split by Platform tilt (does the Cup frame follow the Tilt?)
    frame = {}
    for name, sel in (("level", lambda tl_: tl_ < HM_TILT_SPLIT_DEG), ("tilted", lambda tl_: tl_ >= HM_TILT_SPLIT_DEG)):
        per = [np.median(np.array([d for tlt, d in r["hm_res"] if sel(tlt)]), axis=0) for r in rows
               if any(sel(tlt) for tlt, _ in r.get("hm_res", []))]
        if len(per) >= 3:
            A = np.array(per)
            med = np.median(A, axis=0)
            frame[name] = dict(n=len(per), median=med, rms=float(np.sqrt(((A - med) ** 2).sum(axis=1).mean())),
                               ok=bool(np.linalg.norm(med) <= HM_TOL_MM and np.sqrt(((A - med) ** 2).sum(axis=1).mean()) <= HM_TOL_MM))
    cal["frame"] = frame
    cal["frame_ok"] = bool(frame) and all(v["ok"] for v in frame.values())
    for r in rows:
        if "_tt" not in r:
            continue
        tt, P = r.pop("_tt"), r.pop("_P") - cal["offset"]
        res = classify_track(tt, P, rim_r, r["t_land"])
        res.update({k: v for k, v in r.items()})
        res["geom_cls"] = res["cls"]
        if r.get("caught"):
            # a caught Ball's marker is occluded by the Cup as it seats, so its track ends at the rim and the
            # geometry alone calls it a RIM_STRIKE (ids 32, 143, 216 of 2026-12-10): the log/Cup sensor decides
            res["cls"] = "CAUGHT"
        res["t_end_s"] = float(tt[-1] - r["t_land"]) if len(tt) else float("nan")
        r.clear()
        r.update({k: v for k, v in res.items() if k != "hm_res"})
    return rows, cal


def write_outputs(rows: List[dict], cal: dict, bag: str, outdir: str, min_frac: float, rim_r: float) -> Tuple[str, int]:
    os.makedirs(outdir, exist_ok=True)
    name = os.path.basename(os.path.normpath(bag))
    cols = ["id", "outcome", "caught", "seated_samples", "t_land", "cls", "n", "min_d_rim_mm", "r_cross_mm",
            "t_cross_s", "z_min_mm", "r_at_zmin_mm", "max_gap_mm", "frame_dt_ms", "step_mm", "hand_rev_unc_mm",
            "t_end_s", "arrival_deg", "geom_cls", "reason"]
    with open(os.path.join(outdir, name + ".csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(r[k], 3) if isinstance(r.get(k), float) else r.get(k, "")) for k in cols})
    c = [r for r in rows if r.get("caught")]
    frac = cal["frac_in_tol"]
    fs = cal["frac_settled_in_tol"]
    seat_ok = fs != fs or fs >= min_frac  # unmeasurable (fewer than 3 settled Balls) does not fail; see header
    valid = cal["frame_ok"] and seat_ok and cal["n_rest"] >= 3
    fails = [r for r in rows if not r.get("caught")]
    counts: Dict[str, int] = {}
    for r in fails:
        counts[r["cls"]] = counts.get(r["cls"], 0) + 1
    lines = ["# cup_frame_ball_track: %s (rim_r %.0f mm)" % (name, rim_r), "",
             "Seat calibration from %d resting caught Balls: Cup-frame offset (config seat -> measured rest) = (%.1f, %.1f, %.1f) mm, RMS scatter %.1f mm" % (
                 cal["n_rest"], cal["offset"][0], cal["offset"][1], cal["offset"][2], cal["scatter_mm"]),
             "Frame validation: %.0f %% of resting caught Balls within radial %.0f / axial %.0f mm of the median rest (need %.0f %%): %s" % (
                 100 * frac, CUP_SEAT_RADIAL_TOL_MM, CUP_SEAT_AXIAL_TOL_MM, 100 * min_frac,
                 "VALID" if valid else "FAILED, no classification trusted") + " (all visible resting Balls, informational)",
             "Hand-marker frame check (measured - configured, Platform frame, parked Hand; tolerance %.0f mm median and RMS): %s" % (
                 HM_TOL_MM, "; ".join("%s: %d throws, median (%.1f, %.1f, %.1f) mm, RMS %.1f mm %s" % (
                     k, v["n"], v["median"][0], v["median"][1], v["median"][2], v["rms"], "OK" if v["ok"] else "FAIL")
                     for k, v in cal["frame"].items()) or "no parked-Hand samples: FAIL"),
             "Resting Balls: %d visible to landing +%.2f s, %d of them settled (last 0.05 s within %.0f mm); settled within tolerance: %s. "
             "The seated Ball is occluded, so the seat offset is the last visible marker position and its scatter is the seat uncertainty." % (
                 cal["n_rest"], SEAT_REST_MIN_T_S, cal["n_settled"], SETTLED_EXTENT_MM,
                 "n/a" if fs != fs else "%.0f %%" % (100 * fs)),
             "Throws: %d caught (log CAUGHT or Cup sensor SEATED), %d failed. Failed by class: %s" % (len(c), len(fails), counts or "none"), "",
             "| id | log | cls | n | min d_rim | r at z=0 | z min | step mm | rev unc mm | end t | reason |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in fails:
        f = lambda k, p=1: ("%.*f" % (p, r[k])) if isinstance(r.get(k), float) and r[k] == r[k] else "-"
        lines.append("| %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            r["id"], r["outcome"], r["cls"], r.get("n", 0), f("min_d_rim_mm"), f("r_cross_mm"), f("z_min_mm"),
            f("step_mm"), f("hand_rev_unc_mm"), f("t_end_s", 2), r.get("reason", "")))
    with open(os.path.join(outdir, name + ".md"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    return os.path.join(outdir, name + ".md"), (0 if valid else 2)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("log")
    ap.add_argument("--window", nargs=2, type=float, metavar=("T0", "T1"), help="epoch seconds of the LOB log lines")
    ap.add_argument("--date", help="YYYY-MM-DD of the launch log's wall-clock stamps (default: from the bag directory name)")
    ap.add_argument("--utc-offset-h", type=float, help="zone of the log stamps, hours east of UTC (default: this box's local zone)")
    ap.add_argument("--rim-r", type=float, default=RIM_R_MM)
    ap.add_argument("--rest-min-t", type=float, default=SEAT_REST_MIN_T_S,
                    help="a caught track must reach landing + this (s) to count as a resting Ball for the seat fit")
    ap.add_argument("--hand-lag-ms", type=float, default=HAND_LAG_S * 1e3)
    ap.add_argument("--min-valid-frac", type=float, default=0.8)
    ap.add_argument("--outdir", default=os.path.join(REPO, "temp", "probes", "cup_frame_ball_track"))
    a = ap.parse_args(argv)
    rows, cal = analyse(a.bag, a.log, tuple(a.window) if a.window else None, a.rim_r, a.hand_lag_ms * 1e-3, a.rest_min_t,
                        a.date, a.utc_offset_h)
    return write_outputs(rows, cal, a.bag, a.outdir, a.min_valid_frac, a.rim_r)[1]


if __name__ == "__main__":
    sys.exit(main())
