"""matplotlib rendering of sim states (top view + side view)."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon
from params import rot

def petal_world(s, k, q, phi=0.0):
    """flap corner polygon and paddle polyline (3D, mm) of petal k"""
    p, pt = s.p, s.pt
    az = 2*np.pi*k/p.n_petals
    P = np.array(p.P)
    def w(pt2, y, ang):
        v = P + rot(np.asarray(pt2) - P, ang)
        return np.array([v[0]*np.cos(az) - y*np.sin(az), v[0]*np.sin(az) + y*np.cos(az), v[1]])
    left, right = [], []
    for s0, s1, wd in p.flap_strips:
        for sv in (s0, s1):
            left.append(w(P + sv*pt.u_flap, -wd/2, q)); right.append(w(P + sv*pt.u_flap, wd/2, q))
    flap = left + right[::-1]
    pad = [w(p.paddle_hub, 0, q+phi), w(p.paddle_mid, 0, q+phi), w(pt.nub, 0, q+phi)]
    return np.array(flap), np.array(pad)

def draw(s, ball, q, phi=None, axes=None, title='', view_az=0.0):
    p = s.p
    if axes is None:
        fig, axes = plt.subplots(1, 2, figsize=(9, 4.4))
    ax, ax2 = axes
    c, sn = np.cos(view_az), np.sin(view_az)
    for a in (ax, ax2):
        a.set_aspect('equal'); a.set_xticks([]); a.set_yticks([])
    # top view
    ax.add_patch(Circle((0, 0), p.new_rim_r if s.n else p.cup_rim_r, fc='#dddddd', ec='#888888'))
    ax.add_patch(Circle((0, 0), 14, fc='#bbbbbb', ec='#888888'))
    for k in range(s.n):
        f, pd = petal_world(s, k, q[k], 0.0 if phi is None else phi[k])
        ax.add_patch(Polygon(f[:, :2], fc='#e8853a', ec='#8a4a12', alpha=0.75))
        ax.plot(pd[:, 0], pd[:, 1], color='#8a4a12', lw=3, solid_capstyle='round')
    ax.add_patch(Circle(ball[:2], p.R, fc='#4a7fc1', ec='#1d3f6e', alpha=0.55))
    ax.set_xlim(-80, 80); ax.set_ylim(-80, 80)
    # side view (project on plane through axis at view_az)
    th = np.radians(p.seat_polar_deg)
    rs, zs = p.R*np.sin(th), -p.R*np.cos(th)
    rim = p.new_rim_r if s.n else p.cup_rim_r
    rr = np.array([14, rim]); zz = zs + (rr - rs)*np.tan(th)
    for sg in (1, -1):
        ax2.plot(sg*rr, zz, color='#666666', lw=3)
    ax2.plot([-14, 14], [zz[0], zz[0]], color='#666666', lw=3)
    for k in range(s.n):
        f, pd = petal_world(s, k, q[k], 0.0 if phi is None else phi[k])
        u = f[:, 0]*c + f[:, 1]*sn
        ax2.add_patch(Polygon(np.c_[u, f[:, 2]], fc='#e8853a', ec='#8a4a12', alpha=0.6))
        ax2.plot(pd[:, 0]*c + pd[:, 1]*sn, pd[:, 2], color='#8a4a12', lw=3, solid_capstyle='round')
    ax2.add_patch(Circle((ball[0]*c + ball[1]*sn, ball[2]), p.R, fc='#4a7fc1', ec='#1d3f6e', alpha=0.55))
    ax2.set_xlim(-85, 85); ax2.set_ylim(-50, 95)
    ax2.set_title(title, fontsize=9)
    return axes

def strip(s, frames, fname, view_az=0.0, ncol=6):
    """frames: list of (label, ball, q, phi)"""
    n = len(frames)
    fig, axs = plt.subplots(2, n, figsize=(2.6*n, 5.2))
    for i, (lab, ball, q, phi) in enumerate(frames):
        draw(s, ball, q, phi, axes=(axs[0, i], axs[1, i]), title=lab, view_az=view_az)
    fig.tight_layout()
    fig.savefig(fname, dpi=70)
    plt.close(fig)
