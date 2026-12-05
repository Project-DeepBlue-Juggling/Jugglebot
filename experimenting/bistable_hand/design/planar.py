"""Planar (radial-section) synthesis and statics of one petal.

Gives: key geometry, ball<->rocker kinematic coupling, pinch check,
torque/energy curves of the bistable hinge, trigger and release forces.
"""
import numpy as np
from scipy.optimize import brentq
from params import Params, rot, G


class Petal:
    def __init__(self, p: Params):
        self.p = p
        P = np.array(p.P)
        self.P = P
        Rc = p.R + p.clear
        # --- flap: inner face is the tangent from the pivot to the circle R+clear
        dP = np.hypot(*P)
        ang_P = np.arctan2(P[1], P[0])
        self.T_lat = ang_P + np.arccos(Rc / dP)          # latitude of tangent point
        self.T = Rc * np.array([np.cos(self.T_lat), np.sin(self.T_lat)])
        self.tan_len = np.sqrt(dP ** 2 - Rc ** 2)
        self.u_flap = (self.T - P) / self.tan_len        # unit vector along flap (closed)
        self.flap_dir_closed = np.arctan2(self.u_flap[1], self.u_flap[0])
        self.n_flap = np.array([self.u_flap[1], -self.u_flap[0]])  # outward normal (away from ball)
        if np.dot(self.n_flap, self.T) < 0:
            self.n_flap = -self.n_flap
        self.flap_a = P + p.flap_root * self.u_flap
        self.flap_b = P + p.flap_len * self.u_flap
        # --- paddle nub (closed pose)
        b = np.radians(p.nub_polar_deg)
        self.nub = (p.R + p.nub_r + p.paddle_gap) * np.array([np.sin(b), -np.cos(b)])
        # --- toggle
        aA = np.radians(p.a_dir_deg)
        self.A = P + p.a_len * np.array([np.cos(aA), np.sin(aA)])
        bB = aA + np.pi + np.radians(p.past_dc_deg)
        self.B = P + p.b_len * np.array([np.cos(bB), np.sin(bB)])
        self.q_dc = -np.radians(p.past_dc_deg)
        L_open = np.linalg.norm(self.pose(self.B, -p.Q) - self.A)
        self.band_L0 = L_open - p.band_F_open / p.band_k

    # rocker-fixed point (given in closed pose) at rocker angle q
    def pose(self, pt, q):
        return self.P + rot(np.asarray(pt) - self.P, q)

    # ---------------- kinematics with a ball at (xb, zb) -------------------
    def flap_gap(self, q, ball):
        """distance from ball surface to flap inner face (segment), >0 = clear"""
        a, b = self.pose(self.flap_a, q), self.pose(self.flap_b, q)
        ab = b - a
        t = np.clip(np.dot(ball - a, ab) / np.dot(ab, ab), 0, 1)
        return np.linalg.norm(ball - (a + t * ab)) - self.p.R

    def nub_gap(self, q, ball):
        return np.linalg.norm(ball - self.pose(self.nub, q)) - self.p.R - self.p.nub_r

    def q_paddle(self, zb, xb=0.0):
        """rocker angle at which the nub just touches a ball at (xb, zb);
        the spring pushes the rocker open, so this is where it rests."""
        ball = np.array([xb, zb])
        f = lambda q: self.nub_gap(q, ball)
        if f(-self.p.Q) > 0:
            return -self.p.Q                      # ball not yet on the paddle
        if f(0.0) < 0:
            return 0.0
        return brentq(f, -self.p.Q, 0.0)

    def z_first_contact(self):
        nub_o = self.pose(self.nub, -self.p.Q)
        return nub_o[1] + np.sqrt((self.p.R + self.p.nub_r) ** 2 - nub_o[0] ** 2)

    # ---------------- statics ---------------------------------------------
    def band(self, q):
        Bq = self.pose(self.B, q)
        d = self.A - Bq
        L = np.linalg.norm(d)
        F = max(self.p.band_k * (L - self.band_L0), 0.0)
        rB = Bq - self.P
        tau = (rB[0] * d[1] - rB[1] * d[0]) / L * F     # N*mm, + = closing
        U = 0.5 * self.p.band_k * max(L - self.band_L0, 0) ** 2
        return tau, U, F, L

    def tau_spring(self, q):
        """net elastic torque on rocker, + = closing (N*mm = mNm)"""
        tb = self.band(q)[0]
        th = -self.p.hinge_K * q          # strap is stress-free at q=0; pulls toward closed when open
        return tb + th

    def U_spring(self, q):
        return self.band(q)[1] + 0.5 * self.p.hinge_K * q ** 2

    def com(self, q):
        """rocker CoM relative to pivot at angle q"""
        return rot(np.array(self.p.com_open), q + self.p.Q)

    def tau_gravity(self, q, g_eff=G):
        """torque from effective gravity g_eff (m/s^2, acting along -z), mNm"""
        c = self.com(q)
        return -c[0] * self.p.m_rocker * g_eff      # r x F with F = (0,-m g): tau = -x*m*g ; mm*kg*m/s2 = mNm

    def dq_dz(self, zb, h=1e-3):
        return (self.q_paddle(zb + h) - self.q_paddle(zb - h)) / (2 * h)

    def ball_force_to_close(self, zb, g_eff=G):
        """vertical force the ball must apply (all petals) to hold the rocker at q_paddle(zb)."""
        q = self.q_paddle(zb)
        tau = self.tau_spring(q) + self.tau_gravity(q, g_eff)   # + closing
        # virtual work: F_ball * dz = -tau * dq  (ball moving down = dz<0 closes: dq>0)
        return self.p.n_petals * tau * self.dq_dz(zb)           # N, + = ball must push down

    def release_force(self, g_eff=0.0):
        """upward force on the ball (all petals) needed to tip the latched rockers
        over centre by pushing the flaps at the tangent point."""
        tau_hold = self.tau_spring(0.0) + self.tau_gravity(0.0, g_eff)
        f_n = tau_hold / self.tan_len                 # normal force per flap
        return self.p.n_petals * f_n * np.sin(self.T_lat), tau_hold


def summary(p: Params = None):
    p = p or Params()
    pt = Petal(p)
    out = {}
    out['tangent_lat_deg'] = np.degrees(pt.T_lat)
    out['tangent_len'] = pt.tan_len
    out['flap_dir_closed_deg'] = np.degrees(pt.flap_dir_closed)
    out['flap_dir_open_deg'] = np.degrees(pt.flap_dir_closed) - p.q_open_deg
    tip_o = pt.pose(pt.flap_b, -p.Q)
    tip_c = pt.flap_b
    out['tip_open'] = tip_o
    out['tip_closed'] = tip_c
    out['nub_open'] = pt.pose(pt.nub, -p.Q)
    out['z_first'] = pt.z_first_contact()
    qs = np.linspace(-p.Q, 0, 400)
    tau = np.array([pt.tau_spring(q) for q in qs])
    U = np.array([pt.U_spring(q) for q in qs])
    out['tau_open'] = tau[0]
    out['tau_closed'] = tau[-1]
    out['E_open_to_dc'] = U.max() - U[0]
    out['E_closed_to_dc'] = U.max() - U[-1]
    out['q_dc_deg'] = np.degrees(qs[np.argmax(U)])
    zs = np.linspace(out['z_first'] - 1e-3, 0.0, 300)
    Fb = np.array([pt.ball_force_to_close(z) for z in zs])
    out['F_trigger_max'] = Fb.max()
    out['F_trigger_max_over_mg'] = Fb.max() / (p.m_ball * G)
    out['E_trigger_total'] = p.n_petals * out['E_open_to_dc']
    # pinch check
    gaps = [pt.flap_gap(pt.q_paddle(z), np.array([0, z])) for z in zs]
    out['min_flap_gap_during_closing'] = min(gaps)
    out['release_force_0g'], out['tau_hold_0g'] = pt.release_force(0.0)
    out['release_force_1g'], out['tau_hold_1g'] = pt.release_force(G)
    out['band_L0'] = pt.band_L0
    out['band_F_closed'] = pt.band(0.0)[2]
    out['band_L_open'], out['band_L_closed'] = pt.band(-p.Q)[3], pt.band(0)[3]
    return pt, out


if __name__ == '__main__':
    pt, o = summary()
    for k, v in o.items():
        print(f'{k:32s}', np.round(v, 3))
