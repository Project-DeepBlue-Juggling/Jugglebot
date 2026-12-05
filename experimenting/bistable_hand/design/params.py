"""Single source of truth for the bistable-petal hand design.

Units: mm, N, N*mm (= mJ for energy, mNm for torque), kg, rad unless noted.
Planar frame (r, z): origin at the centre of the SEATED ball, r radial, z up
along the cup axis.  Rocker angle q: 0 = closed (latched), -Q_OPEN = open.
Positive rotation (counter-clockwise in the r-z plane) = closing.

Numbers marked [repo] come from the Jugglebot repository
(config/hardware_config.yaml and plans/logbook entries, read 2026-12-03).
"""
from dataclasses import dataclass, field
import numpy as np

G = 9.81


@dataclass
class Params:
    # ---- ball / existing hand  [repo] ------------------------------------
    R: float = 37.0            # ball radius (74 mm caliper measurement)
    m_ball: float = 0.071      # kg
    seat_polar_deg: float = 55.0   # cone seat: contact ring 55 deg from bottom pole
    cup_rim_r: float = 42.5        # existing cone rim radius (dia 85)
    new_rim_r: float = 38.0        # new cup: cone is cut down to this radius so the flaps can stand at the rim
    envelope_r: float = 62.0       # max radius of anything on the hand (funnel ring is r=70)
    n_petals: int = 3

    # ---- rocker geometry (closed pose) -----------------------------------
    P: tuple = (41.0, -14.0)    # effective pivot (centre of the hinge strap)
    clear: float = 0.4         # flap-to-ball clearance when closed and seated
    flap_len: float = 53.0     # flap length measured from the pivot along the inner face
    flap_root: float = 6.5     # inner face starts this far from the pivot
    flap_t: float = 1.6        # flap thickness
    # flap planform: (s0, s1, width) strips along the flap, s measured from the pivot
    flap_strips: tuple = ((6.5, 33.0, 60.0), (33.0, 40.0, 50.0), (40.0, 46.0, 40.0), (46.0, 53.0, 26.0))
    paddle_hub: tuple = (40.0, -17.0)   # paddle polyline (closed pose): hub -> mid -> nub
    paddle_mid: tuple = (31.0, -27.5)
    q_open_deg: float = 31.0   # rocker stroke
    nub_polar_deg: float = 30.0    # paddle nub touches ball this far from bottom pole (closed)
    nub_r: float = 3.0         # nub radius
    paddle_gap: float = 0.3    # nub sits this far below the seated ball when closed

    # ---- bistable toggle (tension band A -> B, pivot between them) -------
    a_len: float = 12.0        # |P A|  (A fixed on cup)
    b_len: float = 5.5         # |P B|  (B on rocker)
    a_dir_deg: float = -75.0   # direction of A from P
    past_dc_deg: float = 4.0   # closed pose sits this far past dead centre
    band_k: float = 1.0        # N/mm
    band_F_open: float = 2.0   # N, band tension in the open pose
    hinge_K: float = 1.0       # N*mm/rad, strap hinge, stress-free in closed pose

    # ---- breakaway paddle (preloaded leaf lever) --------------------------
    paddle_preload: float = 4.0    # N*mm: torque below which paddle and rocker move as one
    paddle_rate: float = 6.0       # N*mm/rad beyond breakaway
    m_paddle: float = 0.0023       # kg
    I_paddle: float = 1.45e-6      # kg m^2 about the pivot

    # ---- rocker mass properties (whole rocker incl. paddle on its stop) ---
    m_rocker: float = 0.00812  # kg
    com_open: tuple = (-0.27, 11.9)  # rocker CoM relative to P in the OPEN pose
    I_rocker: float = 5.42e-6  # kg m^2 about the pivot

    @property
    def Q(self):
        return np.radians(self.q_open_deg)


def rot(v, ang):
    c, s = np.cos(ang), np.sin(ang)
    v = np.asarray(v, float)
    return np.array([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]]).T if v.ndim > 1 \
        else np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])
