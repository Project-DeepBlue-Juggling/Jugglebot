"""MuJoCo model of the bistable-petal hand, simulated in the HAND frame.

The hand is fixed in the world; hand acceleration and tilt enter as a
time-varying gravity vector (exact for a rigidly translating frame).
Ball velocity in the lab frame = v_ball(sim) + v_hand(t).

Rendering is done with matplotlib elsewhere (no GL in the container).
"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'design'))
import numpy as np
import mujoco
from params import Params, G
from planar import Petal

MM = 1e-3


def restitution_solref(e, t_contact=0.004):
    """direct (negative) solref giving roughly restitution e for a contact of duration t_contact"""
    if e <= 0.02:
        zeta = 1.0
    else:
        zeta = -np.log(e) / np.hypot(np.pi, np.log(e))
    w = np.pi / t_contact / np.sqrt(max(1 - zeta ** 2, 1e-3))
    return -w * w, -2 * zeta * w


def build_xml(p: Params, petals=True, e_cup=0.5, e_rocker=0.4, mu_cup=0.35, mu_rocker=0.3,
              n_tiles=48, cup_damp_scale=1.0, breakaway=True, fixed=False, damp_mult=1.0, roll_cup=None):
    # damp_mult: extra cone contact damping on top of the restitution calibration (a ball that deforms and
    # stays down); roll_cup: rolling-friction length (m) of the ball on the cone (condim 6) -- both added
    # 2026-12-05 to calibrate against measured Landings, defaults reproduce the original model
    pt = Petal(p)
    P = np.array(p.P)
    k_c, b_c = restitution_solref(e_cup)
    b_c *= cup_damp_scale * damp_mult
    condim = 4 if roll_cup is None else 6
    roll = 0.0001 if roll_cup is None else roll_cup
    k_r, b_r = restitution_solref(e_rocker, 0.003)
    b_r *= float(np.interp(e_rocker, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], [2.0, 1.55, 1.4, 1.3, 1.2, 1.1]))
    th = np.radians(p.seat_polar_deg)
    rs, zs = p.R * np.sin(th), -p.R * np.cos(th)
    slope = np.radians(p.seat_polar_deg)               # wall inclination from horizontal
    r1, r2 = 14.0, (p.new_rim_r if petals else p.cup_rim_r)
    Lc = (r2 - r1) / np.cos(slope)
    rm = 0.5 * (r1 + r2)
    zm = zs + (rm - rs) * np.tan(slope)
    tile_t = 1.5
    # tile centre sits half a thickness below the cone surface (outward normal = (sin, -cos))
    cr = rm + tile_t * np.sin(slope)
    cz = zm - tile_t * np.cos(slope)
    geoms = []
    dphi = 2 * np.pi / n_tiles
    petal_az = [2 * np.pi * k / p.n_petals for k in range(p.n_petals)]
    slot_half = np.radians(7.6)
    for i in range(n_tiles):
        phi = (i + 0.5) * dphi
        if petals and any(abs((phi - a + np.pi) % (2 * np.pi) - np.pi) < slot_half for a in petal_az):
            continue
        c, s = np.cos(phi), np.sin(phi)
        x = np.array([np.cos(slope) * c, np.cos(slope) * s, np.sin(slope)])
        y = np.array([-s, c, 0.0])
        hw = r2 * np.tan(dphi / 2) * 1.02
        geoms.append(
            f'<geom class="cup" type="box" pos="{cr*c*MM:.6f} {cr*s*MM:.6f} {cz*MM:.6f}" '
            f'size="{Lc/2*MM:.6f} {hw*MM:.6f} {tile_t*MM:.6f}" '
            f'xyaxes="{x[0]:.6f} {x[1]:.6f} {x[2]:.6f} {y[0]:.6f} {y[1]:.6f} {y[2]:.6f}"/>')
    geoms.append(f'<geom class="cup" type="cylinder" pos="0 0 {-(p.R+3.5)*MM}" size="{20*MM} {1.5*MM}"/>')

    bodies = []
    if petals:
        u = pt.u_flap
        n_out = pt.n_flap
        def flap_box(s0, s1, w):
            ctr = (0.5 * (s0 + s1)) * u + 0.5 * p.flap_t * n_out
            return (f'<geom class="rocker" type="box" pos="{ctr[0]*MM:.6f} 0 {ctr[1]*MM:.6f}" '
                    f'size="{(s1-s0)/2*MM:.6f} {w/2*MM:.6f} {p.flap_t/2*MM:.6f}" '
                    f'xyaxes="{u[0]:.6f} 0 {u[1]:.6f} 0 1 0"/>')
        flap_geoms = ' '.join(flap_box(*st) for st in p.flap_strips)
        nub = pt.nub - P
        hub = np.array(p.paddle_hub) - P
        mid = np.array(p.paddle_mid) - P
        def cap(a, b, r):
            return (f'<geom class="rocker" type="capsule" size="{r*MM}" '
                    f'fromto="{a[0]*MM:.6f} 0 {a[1]*MM:.6f} {b[0]*MM:.6f} 0 {b[1]*MM:.6f}"/>')
        # mass split: paddle body + flap/hub body; together they reproduce (m_rocker, com, I_rocker)
        pad_com = 0.5 * (hub + nub) * 0.5 + 0.5 * mid          # closed pose, relative to P
        com_tot = pt.com(0.0)
        if breakaway:
            m_f = p.m_rocker - p.m_paddle
            com_f = (p.m_rocker * com_tot - p.m_paddle * pad_com) / m_f
            I_f = p.I_rocker - p.I_paddle
        else:
            m_f, com_f, I_f = p.m_rocker, com_tot, p.I_rocker
        I_cm = max(I_f - m_f * (np.hypot(*com_f) * MM) ** 2, 2e-7)
        Ip_cm = max(p.I_paddle - p.m_paddle * (np.hypot(*pad_com) * MM) ** 2, 5e-8)
        pad_geoms = f"""{cap(hub, mid, 2.5)}
        {cap(mid, nub, 2.5)}
        <geom class="rocker" name="nubK" type="sphere" size="{p.nub_r*MM}" pos="{nub[0]*MM:.6f} 0 {nub[1]*MM:.6f}"/>"""
        for k, az in enumerate(petal_az):
            c, s = np.cos(az), np.sin(az)
            pg = pad_geoms.replace('nubK', f'nub{k}')
            if fixed:            # baseline: same flaps frozen open as a plain funnel, no trigger paddles
                paddle = ''
            elif breakaway:
                paddle = f"""
      <body name="paddle{k}" pos="0 0 0">
        <joint name="pad{k}" type="hinge" axis="0 -1 0" range="0 75" limited="true" solreflimit="0.002 1.0" damping="2e-5"/>
        <inertial pos="{pad_com[0]*MM:.6f} 0 {pad_com[1]*MM:.6f}" mass="{p.m_paddle}" diaginertia="{Ip_cm} {Ip_cm} {Ip_cm}"/>
        {pg}
      </body>"""
            else:
                paddle = pg
            bodies.append(f'''
    <body name="rocker{k}" pos="{P[0]*c*MM:.6f} {P[0]*s*MM:.6f} {P[1]*MM:.6f}" xyaxes="{c:.6f} {s:.6f} 0 {-s:.6f} {c:.6f} 0">
      <joint name="hinge{k}" type="hinge" axis="0 -1 0" range="{-p.q_open_deg} 0" limited="true"
             solreflimit="0.004 1.0" damping="1.5e-5" armature="{1.0 if fixed else 0}"/>
      <inertial pos="{com_f[0]*MM:.6f} 0 {com_f[1]*MM:.6f}" mass="{m_f}"
                diaginertia="{I_cm} {I_cm} {I_cm}"/>
      {flap_geoms}
      {paddle}
    </body>''')

    I_ball = 0.55 * p.m_ball * (p.R * MM) ** 2
    xml = f'''
<mujoco model="bistable_hand">
  <option timestep="5e-5" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="5"/>
  <default>
    <geom condim="{condim}" solimp="0.95 0.99 0.0005"/>
    <default class="cup"><geom contype="4" conaffinity="1" rgba=".6 .6 .65 1"
        friction="{mu_cup} 0.002 {roll}" solref="{k_c:.1f} {b_c:.2f}"/></default>
    <default class="rocker"><geom contype="2" conaffinity="1" rgba=".9 .5 .2 1" mass="0"
        friction="{mu_rocker} 0.002 {roll}" solref="{k_r:.1f} {b_r:.2f}"/></default>
  </default>
  <worldbody>
    {' '.join(geoms)}
    {''.join(bodies)}
    <body name="ball" pos="0 0 0">
      <freejoint name="ball"/>
      <geom name="ball" type="sphere" size="{p.R*MM}" contype="1" conaffinity="6" condim="{condim}"
            friction="1 0.002 0.0001" priority="-1"/>
      <inertial pos="0 0 0" mass="{p.m_ball}" diaginertia="{I_ball} {I_ball} {I_ball}"/>
    </body>
  </worldbody>
</mujoco>'''
    return xml


_CAL = {}


def cup_damp_scale(p, e_cup, **kw):
    """damping multiplier so that an on-axis 2 m/s drop into the bare cone rebounds with ratio e_cup"""
    key = (round(e_cup, 3), p.R, p.seat_polar_deg, kw.get('mu_cup', 0.35))
    if key in _CAL:
        return _CAL[key]

    def ratio(sc):
        m = mujoco.MjModel.from_xml_string(build_xml(p, petals=False, e_cup=e_cup, cup_damp_scale=sc, **kw))
        d = mujoco.MjData(m)
        d.qpos[-7:-4] = [0, 0, 0.003]
        d.qvel[-4] = -2.0
        vmax = 0
        for _ in range(900):
            mujoco.mj_step(m, d)
            vmax = max(vmax, d.qvel[-4])
        return vmax / 2.0
    lo, hi = 0.3, 12.0
    for _ in range(18):
        mid = np.sqrt(lo * hi)
        if ratio(mid) > e_cup:
            lo = mid
        else:
            hi = mid
    _CAL[key] = np.sqrt(lo * hi)
    return _CAL[key]


class HandSim:
    def __init__(self, p: Params = None, petals=True, band_scale=None, e_cup=0.5, **kw):
        self.p = p or Params()
        self.petals = petals
        self.pt = Petal(self.p)
        sc = cup_damp_scale(self.p, e_cup, **{k: v for k, v in kw.items() if k == 'mu_cup'})
        self.model = mujoco.MjModel.from_xml_string(
            build_xml(self.p, petals=petals, e_cup=e_cup, cup_damp_scale=sc, **kw))
        self.data = mujoco.MjData(self.model)
        self.n = self.p.n_petals if petals else 0
        # torque lookup (N m) versus q
        self.qs = np.linspace(-self.p.Q, 0, 600)
        self.tau_tab = np.array([self.pt.tau_spring(q) for q in self.qs]) * 1e-3
        self.band_scale = np.ones(max(self.n, 1)) if band_scale is None else np.asarray(band_scale, float)
        self.hinge_qadr = [self.model.joint(f'hinge{k}').qposadr[0] for k in range(self.n)]
        self.hinge_dadr = [self.model.joint(f'hinge{k}').dofadr[0] for k in range(self.n)]
        self.fixed = bool(kw.get('fixed', False))
        self.breakaway = petals and kw.get('breakaway', True) and not self.fixed
        if self.breakaway:
            self.pad_qadr = [self.model.joint(f'pad{k}').qposadr[0] for k in range(self.n)]
            self.pad_dadr = [self.model.joint(f'pad{k}').dofadr[0] for k in range(self.n)]
        self.ball_id = self.model.body('ball').id

    def reset(self, ball_pos, ball_vel=(0, 0, 0), q=None, ball_spin=(0, 0, 0)):
        mujoco.mj_resetData(self.model, self.data)
        d = self.data
        d.qpos[-7:-4] = np.asarray(ball_pos) * MM
        d.qpos[-4:] = [1, 0, 0, 0]
        d.qvel[-6:-3] = ball_vel
        d.qvel[-3:] = ball_spin
        for k in range(self.n):
            d.qpos[self.hinge_qadr[k]] = -self.p.Q if q is None else q
            if self.breakaway:
                d.qpos[self.pad_qadr[k]] = 0.0
        mujoco.mj_forward(self.model, d)

    def step(self, a_hand=(0, 0, 0)):
        """advance one step; a_hand = acceleration of the hand frame (m/s^2, lab)"""
        d = self.data
        self.model.opt.gravity[:] = [-a_hand[0], -a_hand[1], -G - a_hand[2]]
        for k in range(self.n):
            q = d.qpos[self.hinge_qadr[k]]
            d.qfrc_applied[self.hinge_dadr[k]] = np.interp(q, self.qs, self.tau_tab) * self.band_scale[k]
            if self.breakaway:
                phi = d.qpos[self.pad_qadr[k]]
                d.qfrc_applied[self.pad_dadr[k]] = -(self.p.paddle_preload + self.p.paddle_rate * max(phi, 0.0)) * 1e-3
        mujoco.mj_step(self.model, d)

    @property
    def ball(self):
        return self.data.qpos[-7:-4] / MM

    @property
    def ball_v(self):
        return self.data.qvel[-6:-3].copy()

    @property
    def q(self):
        return np.array([self.data.qpos[a] for a in self.hinge_qadr])

    def contact_force_on_ball(self):
        f = np.zeros(3)
        tmp = np.zeros(6)
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            mujoco.mj_contactForce(self.model, self.data, i, tmp)
            fw = c.frame.reshape(3, 3).T @ tmp[:3]
            b1 = self.model.geom_bodyid[c.geom1]
            b2 = self.model.geom_bodyid[c.geom2]
            if b2 == self.ball_id:
                f += fw
            elif b1 == self.ball_id:
                f -= fw
        return f
