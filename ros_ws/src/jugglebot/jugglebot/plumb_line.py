"""Mocap plumb line: the direction of true gravity in the Mocap frame, from a hanging weight.

Why. The ball Tracker's flight Fit takes the HORIZONTAL acceleration of a free
body in the Mocap frame (``ball_tracking.gravity_world_xy_mmps2``, mm/s^2) with
the vertical part fixed at ``GRAVITY_MMPS2``. The Mocap frame is not exactly
level, and that vector has been a hand-measured constant. A plumb line measures
it: a fixed bracket carries three 14 mm markers, a string runs through a 1.5 mm
hole in the bracket, and a weight 1.5-2 m below carries one 14 mm marker at its
tip, on the string axis. All four arrive UNLABELLED in the Mocap frame (mm,
~300 Hz) mixed with every other marker in the room.

Three layers, all pure functions and dataclasses (no ROS, numpy only):

1. :func:`find_plumb_line` -- one frame. The bracket is the one marker triple
   whose three side lengths match the template (the sides differ by >= 6.3 mm,
   so side length fixes which marker is M1/M2/M3 and with it the rigid fit and
   its handedness). The suspension point is reconstructed from the fit. The tip
   is the single other marker within a cone of Mocap -z below the suspension
   point and within the line-length range. Every reason a frame fails is
   listed, not just the first.
2. :class:`PlumbLineEstimator` -- a window. The bracket is static (average its
   three markers, reconstruct the suspension point once from the averages); the
   tip swings as a pendulum (mean over the window; the swing half-range is
   reported and gated). Quality gates are ALL evaluated and all failures listed.
3. :func:`decide` -- ADOPT / PENDING / REFUSED against the last accepted record
   (or the config vector with no geometry). Nothing here touches a file except
   the pure path-taking :func:`load_reference` / :func:`dump_reference`.

ACCURACY BUDGET (absolute bias, not noise). A 0.3 / 0.5 / 0.9 mm bias on one
bracket marker moves the reconstructed suspension point by up to 0.28 / 0.47 /
0.84 mm, i.e. up to 0.19 / 0.31 / 0.56 mrad at a 1.5 m line. The 1.5 mm hole
lets the string sit up to 0.75 mm off the modelled exit point: 0.4 mrad at
1.75 m, 0.75 mrad at 1.0 m. Both are fixed by the hardware and repeat between
launches, so they never trip the adopt band, but they ARE an absolute bias of
the vector. Prefer the longest line.

SIGN CONVENTION (pinned by ``test_sign_pin_*`` -- this repo has had this exact
sign backwards once, see tools/probes/level_vs_ballfit.py): the string hangs
along the gravity vector, so ``u = unit(mean_tip - suspension)`` points down
and a bob displaced toward +x from its suspension point gives
``gx = +G * u_x / (-u_z) > 0``. ``gy`` likewise. These are the components of the
acceleration of a free body, ``(gx, gy, -G)``.

All distances mm, times s, accelerations mm/s^2, angles mrad unless named _deg.
See the Mocap, Tracker and Fit entries of GLOSSARY.md.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

from .tracking.ballistics import GRAVITY_MMPS2

# ---------------------------------------------------------------------------
#  Thresholds (every one named, with its reason)
# ---------------------------------------------------------------------------

#: Side-length tolerance (mm) of the bracket triple match. The smallest
#: difference between two template sides is 6.3 mm (84.491 vs 90.812). At 0.3 mm
#: per-axis scatter a side (difference of two markers) has sigma ~0.42 mm, so
#: 1.5 mm is ~3.5 sigma (a true side is missed only on a rare outlier frame),
#: while the nearest wrong side is 6.3 mm away (a quarter of the gap is 1.5 mm).
SIDE_TOL_MM = 1.5
#: Tip cone half-angle about Mocap -z (deg). The frame's known tilt is ~0.55 deg
#: and the plumb line hangs along true gravity, so 3 deg leaves a factor ~5.
TIP_CONE_DEG = 3.0
#: Largest angle (deg) between the measured suspension->tip direction, in the
#: bracket local frame, and the template's design "down" (the hole axis). The
#: string need not follow the hole axis exactly (the bracket is hung roughly
#: vertical by hand); 15 deg is generous but rejects a flipped bracket (design
#: down is 34.8 deg from the bracket normal, i.e. 55.2 deg out of the plane, and
#: its mirror through the plane is 110.4 deg away) and a wrong triple.
ORIENTATION_MAX_DEG = 15.0
#: Fewest finite markers in a frame to attempt the finder (3 bracket + tip).
MIN_POINTS = 4
#: Hint reuse radius (mm): a previous bracket marker is looked up within this
#: of its old position (the bracket is static; Mocap scatter is ~1 mm).
HINT_RADIUS_MM = 5.0

#: Shortest window (s). The pendulum period is ~2.5-2.8 s, so 10 s is ~4
#: periods; a plain mean over N periods plus a partial one leaves a bias of at
#: most amplitude / (4 pi) when N >= 4 (|integral of A sin| <= 2A/omega over a
#: window of 4 periods).
MIN_WINDOW_S = 10.0
#: Smallest fraction of offered frames with a valid observation. Dropouts bias
#: nothing by themselves (the bracket is static), but a lower fraction means
#: the identification was unstable (decoy swaps, occlusion).
MIN_VALID_FRACTION = 0.8
#: Largest swing half-range (mm). The window-mean bias is <= swing/(4 pi), so
#: 3 mm gives <= 0.24 mm, i.e. <= 0.16 mrad at 1.5 m: well inside the 1 mrad
#: acceptance band of :func:`decide`. A larger swing is also a sign something
#: is bumping the line.
MAX_SWING_MM = 3.0
#: Largest FULL range (mm, max-min of the retained frames, larger of x / y). The
#: percentile half-range above ignores a stray 5 % of frames; the full range does
#: not. A true 3 mm half-range swing spans 6 mm plus ~2 mm of Mocap noise at the
#: extremes (+-3 sigma of 0.3 mm per axis on each edge), so 8 mm passes every
#: window the half-range gate passes and refuses a burst of stray frames that
#: slipped inside the lateral outlier cut below.
MAX_SWING_RANGE_MM = 8.0
#: A frame whose tip is farther than this many MAX_SWING_MM laterally (x, y) from
#: the window's median tip is a stray marker, not the bob: it is dropped and
#: counts as an invalid frame (a stray 85 mm away at 2 % of frames would bias a
#: plain mean by 1 mrad).
STRAY_TIP_SWING_MULT = 3.0
#: Largest bracket rigid-fit RMS (mm), from the averaged markers. A 14 mm
#: marker triple's fit RMS is ~0.1-0.3 mm when the template is right; 1 mm
#: means a wrong triple or a distorted bracket.
MAX_BRACKET_RMS_MM = 1.0
#: Largest RMS scatter (mm, 3D) of any bracket marker about its window mean.
#: Mocap scatter of 0.3 mm per axis gives 0.5 mm 3D; 1.0 mm means the bracket
#: moved or was bumped during the window.
MAX_BRACKET_SCATTER_MM = 1.0
#: Largest SD (mm) of the per-frame suspension->tip distance. Noise gives
#: ~0.4 mm; a bouncing weight or a sliding string gives more.
MAX_LENGTH_SD_MM = 2.0
#: Total tilt sanity cap (mrad): the frame's known tilt is ~10 mrad; 20 mrad
#: is twice that, and anything beyond is a mis-identification, not a tilt.
MAX_TILT_MRAD = 20.0
#: Fewest valid frames for :meth:`PlumbLineEstimator.measure` to compute
#: numbers at all (below it the result is a refusal with no numbers).
MIN_VALID_FRAMES = 10
#: Largest direction standard error (mrad, from the BLOCK method only). A line
#: still creeping or settling gives block means that walk, so the SD of the block
#: means over sqrt(n) exceeds this although the swing gate passes; 0.2 mrad is
#: 4x below the 1 mrad adopt band and ~2x a quiet window's 0.05-0.1 mrad. With
#: fewer than 3 blocks the window is shorter than MIN_WINDOW_S and fails anyway.
MAX_SIGMA_MRAD = 0.2
#: Block length (s) of the direction standard error: ~one pendulum period, so
#: a block mean is nearly bias-free and block means are independent.
SIGMA_BLOCK_S = 2.7
#: Percentiles (%) of the swing half-range: robust to a stray frame.
SWING_PERCENTILES = (2.5, 97.5)

#: decide(): adopt band, total angular difference (mrad) to the reference
#: vector (1 mrad = 9.8 mm/s^2 of horizontal acceleration).
ADOPT_BAND_MRAD = 1.0
#: A first adoption needs this many consecutive ADOPT evaluations whose vectors
#: agree pairwise within ADOPT_AGREE_MRAD (monitor policy; the windows overlap,
#: so this is a settling check, not three independent measurements).
ADOPT_CONSECUTIVE = 3
ADOPT_AGREE_MRAD = 0.3
#: After adoption an ADOPT evaluation re-arms the drift WARN only below this
#: fraction of the band (hysteresis: a measurement sitting on the band edge must
#: not warn on every crossing).
DRIFT_HYSTERESIS_FRAC = 0.8
#: One WARN per launch when an auto-adopted vector is this far (mrad) from the
#: anchor (the last owner-accepted record, else the first ever written): a slow
#: ratchet of sub-band automatic adoptions across launches.
ANCHOR_WARN_MRAD = 2.0
OWNER_HOWS = ('owner', 'offline-owner')
#: decide(): largest suspension-point move (mm) vs a reference with geometry.
MAX_SUSPENSION_MOVE_MM = 5.0
#: decide(): largest line length change (mm) vs a reference with geometry.
MAX_LENGTH_CHANGE_MM = 5.0

STATE_SCHEMA = 1

# Outcomes of decide().
ADOPT = 'ADOPT'
PENDING = 'PENDING'
REFUSED = 'REFUSED'

# Reason codes (UPPER_SNAKE; detail strings are for humans).
R_TOO_FEW_POINTS = 'TOO_FEW_POINTS'
R_NO_BRACKET = 'NO_BRACKET'
R_BRACKET_AMBIGUOUS = 'BRACKET_AMBIGUOUS'
R_TIP_NOT_FOUND = 'TIP_NOT_FOUND'
R_TIP_AMBIGUOUS = 'TIP_AMBIGUOUS'
R_ORIENTATION_MISMATCH = 'ORIENTATION_MISMATCH'
R_NO_VALID_FRAMES = 'NO_VALID_FRAMES'
R_WINDOW_TOO_SHORT = 'WINDOW_TOO_SHORT'
R_VALID_FRACTION_LOW = 'VALID_FRACTION_LOW'
R_SWING_TOO_LARGE = 'SWING_TOO_LARGE'
R_BRACKET_RMS_HIGH = 'BRACKET_RMS_HIGH'
R_BRACKET_MOVED = 'BRACKET_MOVED'
R_LENGTH_UNSTABLE = 'LENGTH_UNSTABLE'
R_TILT_TOO_LARGE = 'TILT_TOO_LARGE'
R_DIRECTION_UNSTABLE = 'DIRECTION_UNSTABLE'
R_DIRECTION_MOVED = 'DIRECTION_MOVED'
R_SUSPENSION_MOVED = 'SUSPENSION_MOVED'
R_LENGTH_CHANGED = 'LENGTH_CHANGED'
R_STATE_MISSING = 'STATE_MISSING'
R_STATE_MALFORMED = 'STATE_MALFORMED'
R_STATE_SCHEMA_UNKNOWN = 'STATE_SCHEMA_UNKNOWN'


@dataclass(frozen=True)
class Reason:
    """A stable UPPER_SNAKE ``code`` and a human ``detail``."""
    code: str
    detail: str = ''

    def __str__(self) -> str:
        return f'{self.code}: {self.detail}' if self.detail else self.code


# ---------------------------------------------------------------------------
#  Template (resources/plumb_line.json)
# ---------------------------------------------------------------------------

@dataclass(eq=False)
class PlumbTemplate:
    """The bracket geometry in its local frame (see the resource's ``frame``)."""
    markers_mm: np.ndarray          # (3, 3) M1, M2, M3
    suspension_mm: np.ndarray       # (3,) bottom exit of the string hole
    design_down: np.ndarray         # (3,) unit, hole axis toward the weight
    line_min_mm: float
    line_max_mm: float
    source: str = ''

    @property
    def sides_mm(self) -> Tuple[float, float, float]:
        """(|M1M2|, |M1M3|, |M2M3|)."""
        M = self.markers_mm
        return (float(np.linalg.norm(M[1] - M[0])), float(np.linalg.norm(M[2] - M[0])),
                float(np.linalg.norm(M[2] - M[1])))


DEFAULT_RESOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                                'resources', 'plumb_line.json')


def load_plumb_template(path: str = DEFAULT_RESOURCE) -> PlumbTemplate:
    """Load the plumb-line resource. Raises ValueError if malformed."""
    with open(path, 'r') as f:
        data = json.load(f)
    if data.get('schema') != 1:
        raise ValueError(f'plumb line {path}: schema {data.get("schema")!r}, need 1')
    try:
        names = [m['id'] for m in data['markers']]
        M = np.array([m['xyz_mm'] for m in data['markers']], dtype=float)
        susp = np.array(data['suspension_mm'], dtype=float)
        down = np.array(data['design_down'], dtype=float)
        lo = float(data['line_length_mm']['min'])
        hi = float(data['line_length_mm']['max'])
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError(f'malformed plumb line {path}: {e!r}')
    if names != ['M1', 'M2', 'M3'] or M.shape != (3, 3) or susp.shape != (3,) \
            or down.shape != (3,) or not np.all(np.isfinite(M)) \
            or not np.all(np.isfinite(susp)) or not np.all(np.isfinite(down)):
        raise ValueError(f'plumb line {path}: need markers M1, M2, M3 with xyz, suspension, design_down')
    n = float(np.linalg.norm(down))
    if not (0.99 < n < 1.01) or not (0.0 < lo < hi):
        raise ValueError(f'plumb line {path}: design_down must be ~unit and 0 < min < max length')
    t = PlumbTemplate(markers_mm=M, suspension_mm=susp, design_down=down / n,
                      line_min_mm=lo, line_max_mm=hi, source=path)
    s = sorted(t.sides_mm)
    if s[1] - s[0] < 3.0 * SIDE_TOL_MM or s[2] - s[1] < 3.0 * SIDE_TOL_MM:
        raise ValueError(f'plumb line {path}: side lengths too close to label by length: {t.sides_mm}')
    return t


# ---------------------------------------------------------------------------
#  Layer 1: per-frame finder
# ---------------------------------------------------------------------------

def kabsch(template: np.ndarray, measured: np.ndarray):
    """Proper rotation R, translation t, RMS (mm) with ``measured ~ template @ R.T + t``."""
    A = np.asarray(template, dtype=float)
    B = np.asarray(measured, dtype=float)
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    d = 1.0 if np.linalg.det(Vt.T @ U.T) >= 0 else -1.0
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = cb - R @ ca
    res = B - (A @ R.T + t)
    return R, t, float(math.sqrt(float(np.mean(np.sum(res * res, axis=1)))))


@dataclass(eq=False)
class PlumbObservation:
    """One frame in which the bracket and the tip were found. ``ok`` is True."""
    bracket_mm: np.ndarray          # (3, 3) measured M1, M2, M3, Mocap frame
    R: np.ndarray                   # (3, 3) bracket local -> Mocap
    suspension_mm: np.ndarray       # (3,) Mocap frame
    tip_mm: np.ndarray              # (3,) Mocap frame
    bracket_rms_mm: float
    line_length_mm: float           # |tip - suspension|
    orientation_deg: float          # angle of the measured down (local frame) to design down
    bracket_indices: Tuple[int, int, int] = (-1, -1, -1)   # rows of the (finite) input
    tip_index: int = -1

    ok = True
    reasons: tuple = ()


@dataclass(eq=False)
class PlumbNotFound:
    """A frame without a usable plumb line, with EVERY reason that applied."""
    reasons: List[Reason] = field(default_factory=list)
    n_points: int = 0

    ok = False

    @property
    def codes(self) -> List[str]:
        return [r.code for r in self.reasons]


def _finite_points(points_mm) -> np.ndarray:
    P = np.asarray(points_mm if points_mm is not None else np.empty((0, 3)), dtype=float)
    if P.size == 0:
        return np.empty((0, 3))
    P = P.reshape(len(P), -1)[:, :3]
    return P[np.all(np.isfinite(P), axis=1)]


def _bracket_matches(P: np.ndarray, sides, tol: float) -> List[Tuple[int, int, int]]:
    """All (i, j, k) with |Pi Pj| ~ s12, |Pi Pk| ~ s13, |Pj Pk| ~ s23 within tol.
    Vectorised: one n x n distance matrix, three masks, and a loop only over the
    points that have both a short and a middle neighbour."""
    s12, s13, s23 = sides
    D = np.sqrt(np.sum((P[:, None, :] - P[None, :, :]) ** 2, axis=2))
    A = np.abs(D - s12) <= tol
    B = np.abs(D - s13) <= tol
    C = np.abs(D - s23) <= tol
    out = []
    for i in np.flatnonzero(A.any(axis=1) & B.any(axis=1)):
        js = np.flatnonzero(A[i])
        ks = np.flatnonzero(B[i])
        sub = C[np.ix_(js, ks)]
        for a, b in zip(*np.nonzero(sub)):
            out.append((int(i), int(js[a]), int(ks[b])))
    return out


def _hint_match(P: np.ndarray, hint: PlumbObservation, sides, tol: float):
    """The hinted triple re-found near its old positions, or None."""
    idx = []
    for m in np.asarray(hint.bracket_mm, dtype=float).reshape(3, 3):
        d = np.linalg.norm(P - m, axis=1)
        j = int(np.argmin(d))
        if d[j] > HINT_RADIUS_MM:
            return None
        idx.append(j)
    if len(set(idx)) != 3:
        return None
    i, j, k = idx
    ok = (abs(np.linalg.norm(P[i] - P[j]) - sides[0]) <= tol
          and abs(np.linalg.norm(P[i] - P[k]) - sides[1]) <= tol
          and abs(np.linalg.norm(P[j] - P[k]) - sides[2]) <= tol)
    return (i, j, k) if ok else None


def find_plumb_line(points_mm, template: PlumbTemplate, hint: Optional[PlumbObservation] = None,
                    side_tol_mm: float = SIDE_TOL_MM, cone_deg: float = TIP_CONE_DEG,
                    orientation_max_deg: float = ORIENTATION_MAX_DEG):
    """Find the plumb line among the frame's markers (mm, Mocap frame, any order).

    ``points_mm``: (n, >=3) array; non-finite rows are dropped, extra columns
    (residual) ignored. Returns a :class:`PlumbObservation` (``.ok`` True) or a
    :class:`PlumbNotFound` (``.ok`` False) listing every reason that applied.

    ``hint`` (a previous observation) is a fast path: when its three bracket
    markers are still within HINT_RADIUS_MM and still match the template sides,
    that triple is used without scanning the frame, so the result equals the
    unhinted one whenever both succeed. The one difference is deliberate: the
    hinted path does not look for a second bracket elsewhere in the frame (an
    unhinted call reports BRACKET_AMBIGUOUS there), so a caller that wants the
    ambiguity check calls unhinted every so often.
    """
    P = _finite_points(points_mm)
    n = len(P)
    if n < MIN_POINTS:
        return PlumbNotFound([Reason(R_TOO_FEW_POINTS, f'{n} finite markers, need {MIN_POINTS}')], n)
    sides = template.sides_mm
    triple = _hint_match(P, hint, sides, side_tol_mm) if hint is not None else None
    if triple is None:
        found = _bracket_matches(P, sides, side_tol_mm)
        distinct = sorted({tuple(sorted(t)) for t in found})
        if not found:
            return PlumbNotFound([Reason(R_NO_BRACKET, f'no marker triple with sides '
                                         f'{sides[0]:.1f}/{sides[1]:.1f}/{sides[2]:.1f} mm '
                                         f'+/-{side_tol_mm:g} among {n} markers')], n)
        if len(distinct) > 1:
            return PlumbNotFound([Reason(R_BRACKET_AMBIGUOUS, f'{len(distinct)} distinct marker triples '
                                         f'match the bracket: {distinct}')], n)
        triple = found[0]
    reasons: List[Reason] = []
    i, j, k = triple
    Q = P[[i, j, k]]
    R, t, rms = kabsch(template.markers_mm, Q)
    susp = R @ template.suspension_mm + t
    # Tip: the single other marker in the cone below the suspension point.
    others = np.array([m for m in range(n) if m not in triple], dtype=int)
    tip_idx = -1
    if len(others):
        v = P[others] - susp
        dist = np.linalg.norm(v, axis=1)
        with np.errstate(invalid='ignore', divide='ignore'):
            cosang = np.where(dist > 0, -v[:, 2] / np.where(dist > 0, dist, 1.0), -1.0)
        ang = np.degrees(np.arccos(np.clip(cosang, -1.0, 1.0)))
        sel = (ang <= cone_deg) & (dist >= template.line_min_mm) & (dist <= template.line_max_mm)
        cand = others[sel]
    else:
        cand = np.empty(0, dtype=int)
    if len(cand) == 0:
        reasons.append(Reason(R_TIP_NOT_FOUND, f'no marker within {cone_deg:g} deg of Mocap -z and '
                                               f'{template.line_min_mm:.0f}-{template.line_max_mm:.0f} mm '
                                               f'below the suspension point'))
    elif len(cand) > 1:
        reasons.append(Reason(R_TIP_AMBIGUOUS, f'{len(cand)} markers qualify as the tip: rows {cand.tolist()}'))
    else:
        tip_idx = int(cand[0])
        tip = P[tip_idx]
        d = tip - susp
        length = float(np.linalg.norm(d))
        local = R.T @ (d / length)
        orient = math.degrees(math.acos(float(np.clip(local @ template.design_down, -1.0, 1.0))))
        if orient > orientation_max_deg:
            reasons.append(Reason(R_ORIENTATION_MISMATCH,
                                  f'measured down is {orient:.1f} deg from the design down in the '
                                  f'bracket frame (max {orientation_max_deg:g}): wrong triple or flipped bracket'))
    if reasons:
        return PlumbNotFound(reasons, n)
    return PlumbObservation(bracket_mm=Q.copy(), R=R, suspension_mm=susp, tip_mm=tip.copy(),
                            bracket_rms_mm=rms, line_length_mm=length, orientation_deg=orient,
                            bracket_indices=(i, j, k), tip_index=tip_idx)


# ---------------------------------------------------------------------------
#  Layer 2: window estimator
# ---------------------------------------------------------------------------

@dataclass(eq=False)
class PlumbLineMeasurement:
    """The plumb line over a window. ``reasons`` lists every failed quality gate;
    ``ok`` is True when none failed. The numbers are filled either way."""
    gx_mmps2: float                 # horizontal acceleration of a free body, Mocap x
    gy_mmps2: float
    tilt_x_mrad: float              # = 1000 * u_x / -u_z  (gx / G * 1000)
    tilt_y_mrad: float
    tilt_mrad: float                # total angle from vertical
    line_length_mm: float           # suspension to mean tip centre
    suspension_mm: np.ndarray       # (3,) Mocap frame
    bracket_mm: np.ndarray          # (3, 3) window-mean M1, M2, M3
    bracket_rms_mm: float           # rigid-fit RMS of the averaged bracket
    bracket_scatter_mm: float       # largest per-marker 3D RMS about its mean
    length_sd_mm: float
    window_s: float                 # last - first offered stamp
    frames_used: int
    frames_offered: int
    swing_halfrange_mm: float       # larger of the x / y half-ranges at 2.5/97.5 %
    sigma_x_mrad: float             # 1-sigma of tilt_x
    sigma_y_mrad: float
    sigma_mrad: float               # hypot of the two
    sigma_method: str               # 'blocks' or 'frames'
    direction: np.ndarray           # (3,) unit, down
    t_start: float = 0.0
    t_end: float = 0.0
    reasons: List[Reason] = field(default_factory=list)
    frames_dropped: int = 0         # stray-tip frames removed (counted as invalid)

    @property
    def ok(self) -> bool:
        return not self.reasons

    @property
    def gravity_world_xy(self) -> Tuple[float, float]:
        return (self.gx_mmps2, self.gy_mmps2)

    @property
    def valid_fraction(self) -> float:
        return self.frames_used / self.frames_offered if self.frames_offered else 0.0


@dataclass(eq=False)
class PlumbLineRefusal:
    """No numbers could be computed (too few valid frames). ``ok`` is False."""
    reasons: List[Reason]
    window_s: float = 0.0
    frames_used: int = 0
    frames_offered: int = 0

    ok = False


class PlumbLineEstimator:
    """Accumulate (t_s, observation-or-miss) samples; :meth:`measure` the window.

    ``add(t_s, result)``: ``result`` is what :func:`find_plumb_line` returned
    (a :class:`PlumbObservation`, a :class:`PlumbNotFound`, or None for a miss).
    Every call is one OFFERED frame. The window is everything added since
    :meth:`clear` (or :meth:`prune_before`); the caller owns its length.
    """

    def __init__(self, template: PlumbTemplate):
        self.template = template
        self._t: List[float] = []
        self._obs: List[Optional[PlumbObservation]] = []

    def __len__(self) -> int:
        return len(self._t)

    def clear(self) -> None:
        self._t.clear()
        self._obs.clear()

    def add(self, t_s: float, result) -> None:
        self._t.append(float(t_s))
        self._obs.append(result if (result is not None and getattr(result, 'ok', False)) else None)

    def prune_before(self, t_s: float) -> None:
        keep = [i for i, t in enumerate(self._t) if t >= t_s]
        self._t = [self._t[i] for i in keep]
        self._obs = [self._obs[i] for i in keep]

    def measure(self):
        """:class:`PlumbLineMeasurement` (check ``.ok`` / ``.reasons``) or, with
        fewer than MIN_VALID_FRAMES valid frames, a :class:`PlumbLineRefusal`."""
        offered = len(self._t)
        window = (max(self._t) - min(self._t)) if offered else 0.0
        valid = [i for i, o in enumerate(self._obs) if o is not None]
        used = len(valid)
        reasons: List[Reason] = []
        if window < MIN_WINDOW_S:
            reasons.append(Reason(R_WINDOW_TOO_SHORT, f'window {window:.1f} s < {MIN_WINDOW_S:g} s'))
        frac = used / offered if offered else 0.0
        if frac < MIN_VALID_FRACTION:
            reasons.append(Reason(R_VALID_FRACTION_LOW,
                                  f'{used} of {offered} frames valid ({frac:.2f} < {MIN_VALID_FRACTION:g})'))
        if used < MIN_VALID_FRAMES:
            reasons.insert(0, Reason(R_NO_VALID_FRAMES, f'{used} valid frames, need {MIN_VALID_FRAMES}'))
            return PlumbLineRefusal(reasons, window, used, offered)

        ts = np.array([self._t[i] for i in valid])
        order = np.argsort(ts, kind='stable')
        ts = ts[order]
        obs = [self._obs[valid[i]] for i in order]
        tips = np.array([o.tip_mm for o in obs])             # (n, 3)
        # Stray markers: a frame whose tip is far (laterally) from the window's
        # median tip is not the bob. Dropped, and counted as INVALID below.
        lateral = np.hypot(tips[:, 0] - np.median(tips[:, 0]), tips[:, 1] - np.median(tips[:, 1]))
        keep = lateral <= STRAY_TIP_SWING_MULT * MAX_SWING_MM
        dropped = int(np.count_nonzero(~keep))
        if dropped:
            ts, tips = ts[keep], tips[keep]
            obs = [o for o, k in zip(obs, keep) if k]
            used = len(obs)
            frac = used / offered
            reasons = [r for r in reasons if r.code != R_VALID_FRACTION_LOW]
            if frac < MIN_VALID_FRACTION:
                reasons.append(Reason(R_VALID_FRACTION_LOW,
                                      f'{used} of {offered} frames valid ({frac:.2f} < {MIN_VALID_FRACTION:g}; '
                                      f'{dropped} stray-tip frames dropped)'))
            if used < MIN_VALID_FRAMES:
                reasons.insert(0, Reason(R_NO_VALID_FRAMES,
                                         f'{used} valid frames after dropping {dropped} stray-tip frames, '
                                         f'need {MIN_VALID_FRAMES}'))
                return PlumbLineRefusal(reasons, window, used, offered)
        B = np.array([o.bracket_mm for o in obs])            # (n, 3, 3)
        Bm = B.mean(axis=0)
        R, t, brms = kabsch(self.template.markers_mm, Bm)
        susp = R @ self.template.suspension_mm + t
        scatter = float(np.max(np.sqrt(np.mean(np.sum((B - Bm) ** 2, axis=2), axis=0))))
        tip_mean = np.median(tips, axis=0)      # per-axis median: robust to a stray frame
        d = tip_mean - susp
        length = float(np.linalg.norm(d))
        u = d / length
        lens = np.linalg.norm(tips - susp, axis=1)
        length_sd = float(lens.std())
        lo, hi = np.percentile(tips[:, :2], SWING_PERCENTILES, axis=0)
        swing = float(np.max((hi - lo) / 2.0))
        full_range = float(np.max(np.ptp(tips[:, :2], axis=0)))

        if u[2] >= -1e-9:
            reasons.append(Reason(R_TILT_TOO_LARGE, 'mean tip is not below the suspension point'))
            return PlumbLineRefusal(reasons, window, used, offered)
        tx = 1000.0 * u[0] / -u[2]
        ty = 1000.0 * u[1] / -u[2]
        tilt = 1000.0 * math.atan2(math.hypot(u[0], u[1]), -u[2])
        gx = GRAVITY_MMPS2 * u[0] / -u[2]
        gy = GRAVITY_MMPS2 * u[1] / -u[2]
        sx, sy, method = self._sigma(ts, tips, susp)

        if swing > MAX_SWING_MM:
            reasons.append(Reason(R_SWING_TOO_LARGE, f'swing half-range {swing:.2f} mm > {MAX_SWING_MM:g} mm'))
        elif full_range > MAX_SWING_RANGE_MM:
            reasons.append(Reason(R_SWING_TOO_LARGE, f'swing full range {full_range:.2f} mm > '
                                                     f'{MAX_SWING_RANGE_MM:g} mm (stray tip frames?)'))
        # (Not alongside a swing failure: a big swing pollutes the block means, so sigma is then
        # a symptom that comes and goes between evaluations and would make the reason set flap.)
        if method == 'blocks' and math.hypot(sx, sy) > MAX_SIGMA_MRAD                 and not any(r.code == R_SWING_TOO_LARGE for r in reasons):
            reasons.append(Reason(R_DIRECTION_UNSTABLE,
                                  f'direction 1-sigma {math.hypot(sx, sy):.2f} mrad > {MAX_SIGMA_MRAD:g} mrad '
                                  f'(block means are walking: line still settling or creeping)'))
        if brms > MAX_BRACKET_RMS_MM:
            reasons.append(Reason(R_BRACKET_RMS_HIGH, f'bracket fit RMS {brms:.2f} mm > {MAX_BRACKET_RMS_MM:g} mm'))
        if scatter > MAX_BRACKET_SCATTER_MM:
            reasons.append(Reason(R_BRACKET_MOVED, f'bracket marker scatter {scatter:.2f} mm > '
                                                   f'{MAX_BRACKET_SCATTER_MM:g} mm: bracket moved in the window'))
        if length_sd > MAX_LENGTH_SD_MM:
            reasons.append(Reason(R_LENGTH_UNSTABLE, f'line length SD {length_sd:.2f} mm > {MAX_LENGTH_SD_MM:g} mm'))
        if tilt > MAX_TILT_MRAD:
            reasons.append(Reason(R_TILT_TOO_LARGE, f'total tilt {tilt:.1f} mrad > {MAX_TILT_MRAD:g} mrad'))
        return PlumbLineMeasurement(
            gx_mmps2=float(gx), gy_mmps2=float(gy), tilt_x_mrad=float(tx), tilt_y_mrad=float(ty),
            tilt_mrad=float(tilt), line_length_mm=length, suspension_mm=susp, bracket_mm=Bm,
            bracket_rms_mm=brms, bracket_scatter_mm=scatter, length_sd_mm=length_sd,
            window_s=float(window), frames_used=used, frames_offered=offered,
            swing_halfrange_mm=swing, sigma_x_mrad=sx, sigma_y_mrad=sy,
            sigma_mrad=float(math.hypot(sx, sy)), sigma_method=method, direction=u,
            t_start=float(ts[0]), t_end=float(ts[-1]), reasons=reasons,
            frames_dropped=dropped)

    @staticmethod
    def _sigma(ts: np.ndarray, tips: np.ndarray, susp: np.ndarray):
        """1-sigma of (tilt_x, tilt_y) in mrad. By BLOCKS when the window holds
        >= 3 whole blocks of SIGMA_BLOCK_S (~ one pendulum period): the SD of
        the block-mean directions over sqrt(n_blocks). Frame noise is tiny next
        to the swing and consecutive frames are strongly correlated, so a
        per-frame SD/sqrt(n) would claim far too much; a block mean is nearly
        swing-free and the blocks are independent. Falls back to the per-frame
        SD/sqrt(n) ('frames', optimistic) with fewer blocks."""
        def tilt(mean_tip):
            d = mean_tip - susp
            return np.array([1000.0 * d[0] / -d[2], 1000.0 * d[1] / -d[2]])
        nb = int(math.floor((ts[-1] - ts[0]) / SIGMA_BLOCK_S))
        if nb >= 3:
            b = np.minimum(np.floor((ts - ts[0]) / SIGMA_BLOCK_S).astype(int), nb - 1)
            means = np.array([tilt(tips[b == k].mean(axis=0)) for k in range(nb) if np.any(b == k)])
            if len(means) >= 3:
                s = means.std(axis=0, ddof=1) / math.sqrt(len(means))
                return float(s[0]), float(s[1]), 'blocks'
        per = np.array([tilt(p) for p in tips])
        s = per.std(axis=0, ddof=1) / math.sqrt(len(per)) if len(per) > 1 else np.zeros(2)
        return float(s[0]), float(s[1]), 'frames'


# ---------------------------------------------------------------------------
#  Layer 3: acceptance
# ---------------------------------------------------------------------------

@dataclass
class PlumbReference:
    """The vector the system currently uses: the last accepted plumb record, or
    (``source == 'config'``) the config value with no geometry."""
    gx_mmps2: float
    gy_mmps2: float
    suspension_mm: Optional[Tuple[float, float, float]] = None
    line_length_mm: Optional[float] = None
    when_iso: str = ''
    source: str = 'config'          # 'plumb' or 'config'
    how: str = ''                   # 'auto', 'offline', 'owner' or 'offline-owner'
    #: The reference point automatic adoptions are measured against over many
    #: launches: the last record the owner accepted, else the first record ever
    #: written. None = unknown (an old state file): treated as this record itself.
    anchor: Optional['PlumbReference'] = None

    @property
    def has_geometry(self) -> bool:
        return self.suspension_mm is not None and self.line_length_mm is not None


def config_reference(gravity_world_xy_mmps2) -> PlumbReference:
    """A reference from the config vector alone (no geometry to compare)."""
    return PlumbReference(float(gravity_world_xy_mmps2[0]), float(gravity_world_xy_mmps2[1]))


def _bare(ref: PlumbReference) -> PlumbReference:
    """``ref`` without its anchor (an anchor never nests)."""
    return PlumbReference(ref.gx_mmps2, ref.gy_mmps2, ref.suspension_mm, ref.line_length_mm,
                          ref.when_iso, ref.source, ref.how, None)


def accepted_record(measurement: PlumbLineMeasurement, when_iso: str, how: str = 'auto',
                    previous: Optional[PlumbReference] = None) -> PlumbReference:
    """The record to persist once a measurement is adopted (or accepted by the owner).

    ANCHOR: an owner record (``how`` in OWNER_HOWS) is its own anchor. Any other
    record keeps ``previous``'s anchor (``previous`` itself when it is a plumb
    record from an old file without one); with no previous plumb record (config
    reference) the new record is the first ever written and becomes the anchor."""
    rec = PlumbReference(gx_mmps2=float(measurement.gx_mmps2), gy_mmps2=float(measurement.gy_mmps2),
                         suspension_mm=tuple(float(v) for v in measurement.suspension_mm),
                         line_length_mm=float(measurement.line_length_mm),
                         when_iso=str(when_iso), source='plumb', how=str(how))
    if how in OWNER_HOWS or previous is None or previous.source != 'plumb':
        rec.anchor = _bare(rec)
    else:
        rec.anchor = previous.anchor if previous.anchor is not None else _bare(previous)
    return rec


def anchor_distance_mrad(ref: PlumbReference) -> float:
    """Angle (mrad) between ``ref``'s vector and its anchor's (0 with no anchor)."""
    if ref.anchor is None:
        return 0.0
    return 1000.0 * math.hypot(ref.gx_mmps2 - ref.anchor.gx_mmps2,
                               ref.gy_mmps2 - ref.anchor.gy_mmps2) / GRAVITY_MMPS2


@dataclass
class PlumbDecision:
    outcome: str                                  # ADOPT / PENDING / REFUSED
    reasons: List[Reason]
    measurement: object                           # PlumbLineMeasurement or PlumbLineRefusal
    reference: PlumbReference
    delta_mrad: Optional[float] = None            # vs the reference vector
    delta_suspension_mm: Optional[float] = None
    delta_length_mm: Optional[float] = None


def decide(measurement, reference: PlumbReference, band_mrad: float = ADOPT_BAND_MRAD,
           max_suspension_move_mm: float = MAX_SUSPENSION_MOVE_MM,
           max_length_change_mm: float = MAX_LENGTH_CHANGE_MM) -> PlumbDecision:
    """REFUSED: the measurement failed its quality gates (caller keeps the
    reference). ADOPT: gates passed and the direction is within ``band_mrad`` of
    the reference and, when the reference has geometry, the suspension point and
    line length are within their caps. PENDING: gates passed but one of those
    comparisons failed; the vector is NOT applied until the owner accepts it.
    All applicable reasons are listed."""
    if not getattr(measurement, 'ok', False):
        return PlumbDecision(REFUSED, list(measurement.reasons), measurement, reference)
    dg = math.hypot(measurement.gx_mmps2 - reference.gx_mmps2, measurement.gy_mmps2 - reference.gy_mmps2)
    d_mrad = 1000.0 * dg / GRAVITY_MMPS2
    d_susp = d_len = None
    reasons: List[Reason] = []
    if d_mrad > band_mrad:
        reasons.append(Reason(R_DIRECTION_MOVED, f'{d_mrad:.2f} mrad from the {reference.source} vector '
                                                 f'(band {band_mrad:g} mrad)'))
    if reference.has_geometry:
        d_susp = float(np.linalg.norm(np.asarray(measurement.suspension_mm) - np.asarray(reference.suspension_mm)))
        d_len = float(measurement.line_length_mm - reference.line_length_mm)
        if d_susp > max_suspension_move_mm:
            reasons.append(Reason(R_SUSPENSION_MOVED, f'suspension point moved {d_susp:.1f} mm '
                                                      f'(cap {max_suspension_move_mm:g} mm)'))
        if abs(d_len) > max_length_change_mm:
            reasons.append(Reason(R_LENGTH_CHANGED, f'line length changed {d_len:+.1f} mm '
                                                    f'(cap {max_length_change_mm:g} mm)'))
    return PlumbDecision(PENDING if reasons else ADOPT, reasons, measurement, reference,
                         d_mrad, d_susp, d_len)


def format_summary(decision: PlumbDecision) -> str:
    """One line for one INFO/WARN log record."""
    m, ref = decision.measurement, decision.reference
    if decision.outcome == REFUSED:
        why = '; '.join(str(r) for r in decision.reasons)
        return (f'Plumb line REFUSED ({m.frames_used} of {m.frames_offered} frames, '
                f'{m.window_s:.1f} s): {why}; keeping {ref.source} gravity_world_xy='
                f'({ref.gx_mmps2:.1f}, {ref.gy_mmps2:.1f}) mm/s^2')
    body = (f'gravity_world_xy=({m.gx_mmps2:.1f}, {m.gy_mmps2:.1f}) mm/s^2, tilt {m.tilt_mrad:.1f} mrad '
            f'(x {m.tilt_x_mrad:+.1f}, y {m.tilt_y_mrad:+.1f}), line {m.line_length_mm:.0f} mm, '
            f'swing {m.swing_halfrange_mm:.1f} mm, {m.frames_used} frames')
    last = ('config' if ref.source == 'config' else ref.when_iso[:10] or 'unknown date')
    if decision.outcome == ADOPT:
        return (f'Plumb line OK: {body}, adopted ({decision.delta_mrad:.2f} mrad from last accepted {last})')
    why = '; '.join(str(r) for r in decision.reasons)
    return f'Plumb line PENDING owner acceptance (not applied): {body}; {why}'


# ---------------------------------------------------------------------------
#  Persistence of the last-accepted record (pure path-taking helpers)
# ---------------------------------------------------------------------------

def reference_to_dict(ref: PlumbReference) -> dict:
    d = {'schema': STATE_SCHEMA, 'gx_mmps2': ref.gx_mmps2, 'gy_mmps2': ref.gy_mmps2,
         'suspension_mm': None if ref.suspension_mm is None else [float(v) for v in ref.suspension_mm],
         'line_length_mm': ref.line_length_mm, 'when': ref.when_iso, 'source': ref.source,
         'how': ref.how}
    if ref.anchor is not None:                    # optional key: schema 1 files without it still load
        d['anchor'] = reference_to_dict(_bare(ref.anchor))
    return d


def reference_from_dict(d) -> PlumbReference:
    """Raises (KeyError, TypeError, ValueError) if malformed."""
    if d.get('schema') != STATE_SCHEMA:
        raise ValueError(f'schema {d.get("schema")!r}')
    gx, gy = float(d['gx_mmps2']), float(d['gy_mmps2'])
    if not (math.isfinite(gx) and math.isfinite(gy)):
        raise ValueError('non-finite gravity vector')
    susp = d.get('suspension_mm')
    length = d.get('line_length_mm')
    if (susp is None) != (length is None):
        raise ValueError('suspension_mm and line_length_mm come together')
    if susp is not None:
        susp = tuple(float(v) for v in susp)
        length = float(length)
        if len(susp) != 3 or not all(math.isfinite(v) for v in susp) or not math.isfinite(length):
            raise ValueError('bad geometry')
    anchor = None
    if isinstance(d.get('anchor'), dict):
        try:                                      # a damaged anchor must not discard a valid vector
            anchor = _bare(reference_from_dict(d['anchor']))
        except (KeyError, TypeError, ValueError, AttributeError):
            anchor = None
    return PlumbReference(gx, gy, susp, length, str(d.get('when', '')), str(d.get('source', 'plumb')),
                          str(d.get('how', '')), anchor)


def dump_reference(path: str, ref: PlumbReference) -> None:
    """Write the record (tmp file then os.replace)."""
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(reference_to_dict(ref), f, indent=1)
    os.replace(tmp, path)


def load_reference(path: str, config_xy) -> Tuple[PlumbReference, List[Reason]]:
    """(reference, reasons). A missing, unreadable, malformed or unknown-schema
    file gives the config reference (no geometry) and a reason; never raises."""
    try:
        with open(path, 'r') as f:
            data = json.load(f)
    except FileNotFoundError:
        return config_reference(config_xy), [Reason(R_STATE_MISSING, f'{path}: no accepted plumb record yet')]
    except (OSError, ValueError) as e:
        return config_reference(config_xy), [Reason(R_STATE_MALFORMED, f'{path}: {e!r}')]
    if not isinstance(data, dict):
        return config_reference(config_xy), [Reason(R_STATE_MALFORMED, f'{path}: not a JSON object')]
    if data.get('schema') != STATE_SCHEMA:
        return config_reference(config_xy), [Reason(R_STATE_SCHEMA_UNKNOWN,
                                                    f'{path}: schema {data.get("schema")!r}, need {STATE_SCHEMA}')]
    try:
        return reference_from_dict(data), []
    except (KeyError, TypeError, ValueError, AttributeError) as e:
        return config_reference(config_xy), [Reason(R_STATE_MALFORMED, f'{path}: {e!r}')]
