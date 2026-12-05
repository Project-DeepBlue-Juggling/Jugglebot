"""Figures from the statics model and the simulation results."""
import sys, os, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '../design')); sys.path.insert(0, os.path.join(HERE, '../sim'))
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.ticker
import matplotlib.pyplot as plt
from params import Params, G
from planar import Petal, summary

INK, MUTED, GRID = '#191919', '#666666', '#e9e9e9'
BLUE, ORANGE, AQUA, YELLOW = '#257de0', '#f47230', '#00b894', '#f2a600'
plt.rcParams.update({'font.size': 9.5, 'axes.edgecolor': '#cccccc', 'axes.labelcolor': MUTED, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.7, 'axes.titlecolor': INK,
                     'axes.titlesize': 10.5, 'axes.titlelocation': 'left', 'lines.linewidth': 2.0})
FIG = os.path.join(HERE, 'fig')

def fig_torque():
    p = Params(); pt, o = summary(p)
    qs = np.linspace(-p.Q, 0, 400)
    tau = np.array([pt.tau_spring(q) for q in qs])
    U = np.array([pt.U_spring(q) for q in qs]); U -= U[0]
    tg = np.array([pt.tau_gravity(q) for q in qs])
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.9))
    a = ax[0]
    d = np.degrees(qs)
    a.axhline(0, color='#999999', lw=0.8)
    a.plot(d, tau, color=BLUE, label='spring (O-rings + strap)')
    a.plot(d, tau + tg, color=ORANGE, label='spring + own weight at 1 g')
    a.set_xlabel('petal angle from closed (deg)   open <-            -> closed')
    a.set_ylabel('torque on petal (mN·m), + = closing')
    a.set_title('Hinge torque: strong open hold, feather latch')
    a.annotate('holds the flap on its\nopen stop: %.1f mN·m' % -tau[0], xy=(d[0], tau[0]), xytext=(-30.5, -0.75), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    a.annotate('latch: %.2f mN·m' % tau[-1], xy=(0, tau[-1]), xytext=(-12.5, 1.42), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    a.annotate('dead centre', xy=(o['q_dc_deg'], 0), xytext=(-10.5, -2.3), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    a.set_ylim(-3.2, 1.75)
    a.legend(frameon=False, loc='upper left', fontsize=8.5)
    a = ax[1]
    a.plot(d, U, color=BLUE)
    a.set_xlabel('petal angle from closed (deg)')
    a.set_ylabel('stored energy per petal (mJ)')
    a.set_title('Energy: deep open well, shallow closed well')
    a.annotate('%.2f mJ to trip closed' % o['E_open_to_dc'], xy=(-16, 0.55), xytext=(-21.5, 0.12), color=INK)
    a.annotate('%.3f mJ to reopen' % o['E_closed_to_dc'], xy=(0, U[-1]), xytext=(-14, U.max() * 0.72), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    a = ax[2]
    zs = np.linspace(o['z_first'] - 1e-3, 0.05, 300)
    F = np.array([pt.ball_force_to_close(z, 0.0) for z in zs]) / (p.m_ball * G)
    F1 = np.array([pt.ball_force_to_close(z, G) for z in zs]) / (p.m_ball * G)
    a.axhline(1.0, color='#999999', lw=0.8, ls=(0, (4, 3)))
    a.text(16.9, 1.03, 'ball weight (0.70 N)', color=MUTED, fontsize=8.5, ha='left')
    a.plot(zs, F1, color=ORANGE, label='all three petals, at 1 g')
    a.fill_between(zs, 0, F1, color=ORANGE, alpha=0.12, lw=0)
    a.set_xlabel('ball height above its seat (mm)')
    a.set_ylabel('push needed to keep closing ÷ ball weight')
    a.set_ylim(-0.25, 1.15); a.invert_xaxis()
    a.set_title('Trigger: the ball\'s own weight is enough')
    a.annotate('peak %.2f × ball weight' % F1.max(), xy=(zs[np.argmax(F1)], F1.max()), xytext=(13.5, 0.68), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    a.annotate('past dead centre the\npetal pulls itself shut', xy=(1.0, F1[-12]), xytext=(9.5, -0.2), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    fig.tight_layout(); fig.savefig(os.path.join(FIG, 'torque.png'), dpi=130, facecolor='white'); plt.close(fig)

def fig_catch_seq():
    from model import HandSim
    from scenarios import catch
    import viz
    az = np.radians(200.0)
    rows = []
    for petals in (True, False):
        s = HandSim(Params(), petals=petals, breakaway=False); log = []
        r = catch(s, 35.0, az, 2.4, (0.15, -0.1), log=log, t_end=0.9)
        fr = []
        for t in (0.012, 0.03, 0.05, 0.08, 0.14, 0.25, 0.45, 0.85):
            i = int(np.argmin([abs(l[0] - t) for l in log]))
            gone = t > log[-1][0] + 0.02
            fr.append((f'{t*1e3:.0f} ms', np.array([1e4, 1e4, 1e4]) if gone else log[i][1], log[i][2], gone))
        rows.append((s, fr, r['result']))
        print('catch seq', petals, r['result'], r.get('t_settle'))
    n = len(rows[0][1])
    fig, axs = plt.subplots(4, n, figsize=(2.05 * n, 8.4))
    for rr, (s, frames, res) in enumerate(rows):
        for i, (lab, ball, q, phi) in enumerate(frames):
            viz.draw(s, ball, q, None, axes=(axs[2 * rr, i], axs[2 * rr + 1, i]), title='', view_az=az + np.pi)
            if phi:
                axs[2 * rr, i].text(0, -66, 'ball lost', ha='center', color=MUTED, fontsize=9)
            axs[2 * rr, i].set_title(lab, fontsize=9, color=INK)
            for a in (axs[2 * rr, i], axs[2 * rr + 1, i]):
                a.grid(False)
                for sp in a.spines.values():
                    sp.set_visible(True); sp.set_color('#dddddd')
        axs[2 * rr, 0].set_ylabel(('Bistable petals' if rr == 0 else 'Bare cup (today)') + '\ntop view', fontsize=9.5, color=INK)
        axs[2 * rr + 1, 0].set_ylabel('side view', fontsize=9.5, color=INK)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, 'catch_seq.png'), dpi=110, facecolor='white'); plt.close(fig)

def fig_mc():
    res = json.load(open(os.path.join(HERE, '../sim/mc_final.json'))) + json.load(open(os.path.join(HERE, '../sim/mc_fixed.json')))
    names = [('bare cup', 'Bare cup (today)', MUTED), ('fixed funnel', 'Same flaps fixed open', AQUA),
             ('3 petals rigid', '3 bistable petals', ORANGE), ('4 petals rigid', '4 bistable petals', BLUE)]
    R0 = sorted(set(x['r0'] for x in res))
    sig = 18.4
    r = np.array(R0); w = r / sig ** 2 * np.exp(-r ** 2 / (2 * sig ** 2)); w[0] = w[1] * 0.25; w /= w.sum()
    es = sorted(set(x['e'] for x in res), reverse=True)
    fig, ax = plt.subplots(1, len(es) + 1, figsize=(13, 4.0), gridspec_kw=dict(width_ratios=[1] * len(es) + [0.95]))
    summ = {}
    for k, e in enumerate(es):
        a = ax[k]
        a.fill_between(r, 0, w / w.max() * 0.35, color='#000000', alpha=0.06, lw=0)
        a.text(17, 0.07, 'where balls actually land\n(fit to measured scatter)', color=MUTED, fontsize=8, ha='center')
        for nm, lab, col in names:
            pc = [np.mean([x['result'] == 'caught' for x in res if x['e'] == e and x['name'] == nm and x['r0'] == r0]) for r0 in R0]
            summ[(nm, e)] = float(np.dot(w, pc))
            a.plot(R0, pc, color=col, marker='o', ms=4.5, label=lab)
            a.text(R0[-1] + 1, pc[-1], '', color=INK)
        a.axvline(42.5, color='#999999', lw=0.8, ls=(0, (4, 3))); a.text(43.2, 1.04, 'old rim', color=MUTED, fontsize=8)
        a.axvline(58.7, color='#999999', lw=0.8, ls=(0, (4, 3))); a.text(59.3, 1.04, 'flap tips', color=MUTED, fontsize=8)
        a.set_ylim(-0.03, 1.12); a.set_xlim(-1, 71)
        a.set_xlabel('landing offset from cup axis (mm)'); a.set_ylabel('fraction caught and latched')
        a.set_title(f'Catch success, bounciness e = {e:g}')
        a.legend(frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.17), ncol=2, fontsize=8.5)
    a = ax[-1]
    x = np.arange(len(names)); bw = 0.36
    for k, e in enumerate(es):
        vals = [summ[(nm, e)] * 100 for nm, _, _ in names]
        bars = a.bar(x + (k - 0.5) * (bw + 0.03), vals, bw, color=[c for _, _, c in names], alpha=1.0 if k == 0 else 0.55)
        for b, v in zip(bars, vals):
            a.text(b.get_x() + b.get_width() / 2, v + 1.2, f'{v:.0f}', ha='center', color=INK, fontsize=8.5)
    a.set_xticks(x); a.set_xticklabels(['bare cup', 'fixed\nfunnel', '3 petals', '4 petals'])
    a.set_ylim(0, 112); a.set_ylabel('expected catch rate (%)')
    a.set_title('Weighted by measured landing scatter')
    a.set_xlabel('solid: e = %g      pale: e = %g' % tuple(es))
    a.grid(axis='x', visible=False)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, 'catch_mc.png'), dpi=130, facecolor='white'); plt.close(fig)
    ts = {}
    for nm, _, _ in names + [('3 petals breakaway', '', '')]:
        for e in es:
            a_ = [x for x in res if x['name'] == nm and x['e'] == e]
            if a_:
                summ.setdefault((nm, e), float(np.dot(w, [np.mean([x['result'] == 'caught' for x in a_ if x['r0'] == r0]) for r0 in R0])))
                ts[(nm, e)] = {int(r0): float(np.nanmedian([x['t_settle'] for x in a_ if x['r0'] == r0 and x['result'] == 'caught'] or [np.nan])) for r0 in R0}
    return summ, ts

def fig_release():
    d = json.load(open(os.path.join(HERE, '../sim/throw_study.json')))
    fig, ax = plt.subplots(1, 3, figsize=(13, 4.0))
    a = ax[0]
    for (name, h), col in zip(d['hist'].items(), (BLUE, ORANGE)):
        t = (np.array(h['t']) - h['t_rel']) * 1e3
        a.plot(t, np.array(h['q']), color=col, label=name)
    a.axvline(0, color='#999999', lw=0.8, ls=(0, (4, 3))); a.text(1, -30.2, 'hand passes −1 g', color=MUTED, fontsize=8)
    a.set_xlim(-10, 80); a.set_xlabel('time after nominal release (ms)'); a.set_ylabel('petal angle (deg), 0 = closed')
    a.set_title('Petals open as the hand brakes away'); a.legend(frameon=False, fontsize=8.5, loc='center right')
    a = ax[1]
    B = np.array(d['brakes']) / G; M = np.array(d['dvz'])
    cols = ['#b9d6f6', '#86b9f0', '#4f98e8', '#257de0', '#0f55a8']
    for j, J in enumerate(d['jerks']):
        a.plot(B, M[:, j], color=cols[j], marker='o', ms=4, label=f'{J/1000:g} km/s³')
    a.axhline(0, color='#999999', lw=0.8)
    a.set_xscale('log'); a.set_xticks([1.5, 2, 3, 5, 8, 15]); a.set_xticklabels(['1.5', '2', '3', '5', '8', '15'])
    a.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    a.set_xlabel('hand braking after release (g)'); a.set_ylabel('release speed change vs bare cup (mm/s)')
    a.set_title('What the petals do to the throw')
    a.legend(frameon=False, fontsize=8, title='brake jerk', title_fontsize=8, loc='upper left', bbox_to_anchor=(0.0, 0.93))
    a.annotate('petals swing clear:\nball never touched', xy=(10, 0), xytext=(6.3, -6.2), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    a.annotate('ball nudges the petals open', xy=(2.0, M[2, 2]), xytext=(1.3, -19.5), color=INK,
               arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    a = ax[2]
    L = d['latch']
    cs = [f'{c[0]/G:.1f} g' for c in L['cases']]
    x = np.arange(len(cs))
    cols2 = ['#0f55a8', '#257de0', '#86b9f0', '#cfe2f8']
    for k, row in enumerate(L['rows']):
        a.plot(x, row['dvz'], color=cols2[k], marker='o', ms=4.5,
               label=f"{row['past_dc']:g}° past centre: opens at {row['release_mN']:.0f} mN")
    a.axhline(0, color='#999999', lw=0.8)
    a.set_xticks(x); a.set_xticklabels(cs)
    a.set_xlabel('hand braking after release'); a.set_ylabel('release speed change vs bare cup (mm/s)')
    a.set_title('The closed-stop screw sets how light the touch is')
    a.set_xlim(-0.2, len(cs) - 0.6)
    a.legend(frameon=False, fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.17), ncol=2)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, 'release.png'), dpi=130, facecolor='white'); plt.close(fig)
    return d

if __name__ == '__main__':
    which = sys.argv[1:] or ['torque', 'seq', 'mc', 'release']
    if 'torque' in which: fig_torque()
    if 'seq' in which: fig_catch_seq()
    if 'mc' in which: print(fig_mc())
    if 'release' in which: fig_release()
