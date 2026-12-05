"""CAD-derived figures: cross-sections (mesh slicing) and hidden-line views."""
import sys, os
sys.path.insert(0, '../cad'); sys.path.insert(0, '../design')
import numpy as np, cadquery as cq
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle
import build as B
p, pt = B.p, B.pt

INK, MUTED = '#191919', '#666666'
COL = dict(cup='#5b6470', rocker='#f47230', pin='#191919', strap='#00b894', oring='#ec4647', ball='#257de0')

def slice_y(shape, y0, tol=0.03):
    v, t = shape.val().tessellate(tol, 0.15)
    V = np.array([[q.x, q.y, q.z] for q in v]); T = np.array(t)
    segs = []
    d = V[:, 1] - y0
    for tri in T:
        dd = d[tri]
        if (dd > 0).all() or (dd < 0).all():
            continue
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            da, db = dd[a], dd[b]
            if (da > 0) != (db > 0):
                f = da / (da - db)
                q = V[tri[a]] + f * (V[tri[b]] - V[tri[a]])
                pts.append((q[0], q[2]))
        if len(pts) == 2:
            segs.append(pts)
    return segs

def sections():
    cup, rocker = B.make_cup(), B.make_rocker()
    fig, axs = plt.subplots(2, 3, figsize=(13.5, 8.6))
    planes = [(0.0, 'Section through the trigger paddle (y = 0)'), (9.0, 'Section through a hinge strap (y = 9 mm)'),
              (16.0, 'Section through an O-ring toggle (y = 16 mm)')]
    for i, (q, pose) in enumerate(((0.0, 'CLOSED, ball seated'), (-p.Q, 'OPEN, hand empty'))):
        parts = dict(cup=cup, rocker=B.placed(rocker, 0, q), pin=B.placed(B.nub_pin(), 0, q), strap=B.make_strap(1),
                     oring=B.make_oring(1, q))
        for j, (y0, ttl) in enumerate(planes):
            ax = axs[i, j]
            for name, sh in parts.items():
                segs = slice_y(sh, y0 + 1e-3)
                if segs:
                    ax.add_collection(LineCollection(segs, colors=COL[name], linewidths=1.6 if name != 'cup' else 1.3))
            if i == 0:
                rb = np.sqrt(max(p.R ** 2 - y0 ** 2, 0))
                ax.add_patch(Circle((0, 0), rb, fc=COL['ball'], ec=COL['ball'], alpha=0.13, lw=1.2))
                ax.add_patch(Circle((0, 0), rb, fc='none', ec=COL['ball'], lw=1.2))
            ax.plot(*p.P, marker='+', color=INK, ms=9, mew=1.4)
            ax.set_aspect('equal'); ax.set_xlim(-2, 68); ax.set_ylim(-52, 44)
            ax.set_xticks([0, 20, 40, 60]); ax.set_yticks([-40, -20, 0, 20, 40])
            ax.tick_params(colors=MUTED, labelsize=8)
            for s in ax.spines.values():
                s.set_color('#cccccc')
            ax.grid(color='#eeeeee', lw=0.6)
            if i == 0:
                ax.set_title(ttl, fontsize=10, color=INK, loc='left')
            if j == 0:
                ax.set_ylabel(pose + '\n\nz (mm)', fontsize=10, color=INK)
            if i == 1:
                ax.set_xlabel('radius r (mm)', fontsize=9, color=MUTED)
    # annotations
    a = axs[0, 0]
    def note(ax, txt, xy, xt, **k):
        ax.annotate(txt, xy=xy, xytext=xt, fontsize=8.5, color=INK, arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8), **k)
    note(a, 'flap, tangent to ball\n0.4 mm clearance', pt.T, (44, 30))
    note(a, 'pivot', p.P, (53, -4))
    note(a, 'paddle with steel\nnub pin under ball', pt.nub, (30, -47))
    note(a, 'ball', (5, 5), (5, 5))
    a = axs[1, 0]
    tip = pt.pose(pt.flap_b, -p.Q)
    note(a, 'flap tip: capture radius\n%.0f mm (rim today 42.5)' % tip[0], tip, (8, 38))
    note(a, 'paddle raised %.0f mm\ninto the cup' % pt.z_first_contact(), pt.pose(pt.nub, -p.Q), (2, 2))
    note(a, 'open stop\n(bumper)', (45.8, -6.5), (52, -22))
    a = axs[0, 1]
    note(a, 'TPU strap hinge\n(stress-free closed)', (41, -14), (47, -30))
    note(a, 'hinge land\non cup rim', (39.6, -11.2), (48, 6))
    note(a, 'cone seat: ball rests\non this ring', (30.3, -21.2), (36, -46))
    a = axs[0, 2]
    note(a, 'peg B on rocker', pt.B, (4, 4))
    note(a, 'peg A on cup ear', pt.A, (48, -40))
    note(a, 'O-ring line sits %.0f° past\nthe pivot: weak latch' % p.past_dc_deg, (43.2, -17), (45, 14))
    a = axs[1, 2]
    note(a, 'O-ring line now %.0f° the other\nside: holds flap on its stop' % (p.q_open_deg - p.past_dc_deg), (42.5, -19), (1, 22))
    fig.tight_layout()
    fig.savefig('fig/sections.png', dpi=130, facecolor='white')

def hlr():
    cup, rocker = B.make_cup(), B.make_rocker()
    for name, q in (('closed', 0.0), ('open', -p.Q)):
        parts = [cup.val()]
        for k in range(p.n_petals):
            parts += [B.placed(rocker, k, q).val(), B.placed(B.nub_pin(), k, q).val()]
            for sg in (1, -1):
                parts += [B.placed(B.make_strap(sg), k, 0).val(), B.placed(B.make_oring(sg, q), k, 0).val()]
        if name == 'closed':
            parts.append(cq.Workplane('XY').sphere(p.R).val())
        comp = cq.Compound.makeCompound(parts)
        cq.exporters.export(cq.Workplane('XY').add(comp), f'fig/hlr_{name}.svg',
                            opt=dict(width=560, height=470, marginLeft=10, marginTop=10, showAxes=False,
                                     projectionDir=(1.0, -1.6, 0.75), strokeWidth=0.35, strokeColor=(40, 40, 40),
                                     hiddenColor=(200, 200, 200), showHidden=False))
        # cadquery's HLR picks an arbitrary in-plane x axis; for this view direction it comes out upside down
        t = open(f'fig/hlr_{name}.svg').read().replace('<g transform="scale(', '<g transform="rotate(180 280 235) scale(', 1)
        open(f'fig/hlr_{name}.svg', 'w').write(t)
        print('hlr', name)

if __name__ == '__main__':
    sections(); print('sections done')
    hlr()
