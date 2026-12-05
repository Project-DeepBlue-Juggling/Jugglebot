"""Summary of the measured Landings (all *_rec.pkl).  [measured]
Usage: python real_stats.py [since-date-prefix]"""
import sys, glob, pickle, os
import numpy as np
from collections import Counter
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'landings')


def load(since=''):
    recs = []
    for f in sorted(glob.glob(os.path.join(D, '*_rec.pkl'))):
        if os.path.basename(f) >= since:
            recs += pickle.load(open(f, 'rb'))
    return recs


def usable(r):
    """a real Catch attempt with a clean entry measurement (drops mis-associated announcements: a ball already
    in the Cup reads 'seated' before t*, and entries beyond 60 mm are other balls or far misses no Cup reaches)"""
    cal = r.get('seat_cal', (0, 0, 32.3, 0.013))
    if not (31.3 < cal[2] < 33.3 and 0.007 < cal[3] < 0.019):        # the bag's seat line or lag did not calibrate
        return False
    return (r.get('status') == 'ok' and r.get('raw_caught') is not None and np.isfinite(r['entry_r']) and r['entry_r'] < 60
            and np.isfinite(r['vrel']).all() and not (np.isfinite(r['raw_t_seat']) and r['raw_t_seat'] < 0.0))


def table(ok, label):
    r = np.array([x['entry_r'] for x in ok]); c = np.array([bool(x['raw_caught']) for x in ok])
    vl = np.array([np.hypot(x['vrel'][0], x['vrel'][1]) for x in ok]); vz = np.array([-x['vrel'][2] for x in ok])
    print('%s: n %d, caught (raw sensor at t*+0.16..0.25 s) %.1f %%' % (label, len(ok), 100 * c.mean()))
    print('   entry offset mm  p50 %.1f p90 %.1f p95 %.1f | closing m/s p10/50/90 %.2f %.2f %.2f | lateral m/s p10/50/90 %.2f %.2f %.2f | tilt deg p50 %.1f p90 %.1f'
          % (np.percentile(r, 50), np.percentile(r, 90), np.percentile(r, 95), *np.nanpercentile(vz, [10, 50, 90]) / 1e3,
             *np.nanpercentile(vl, [10, 50, 90]) / 1e3, *np.percentile([x['tilt_deg'] for x in ok], [50, 90])))
    for lo, hi in ((0, 5), (5, 10), (10, 15), (15, 20), (20, 25), (25, 30), (30, 40), (40, 50), (50, 70), (70, 1e9)):
        m = (r >= lo) & (r < hi)
        if m.sum():
            zr = np.array([x['z_reb'] for x, k in zip(ok, m) if k and x['raw_caught']])
            ts = np.array([x['raw_t_seat'] for x, k in zip(ok, m) if k and x['raw_caught']])
            print('   r %3.0f-%-4s n %4d caught %5.1f %%  | caught ones: z_reb p50 %5.1f p90 %5.1f mm, raw seat p50 %3.0f p90 %3.0f ms'
                  % (lo, '%.0f' % hi if hi < 1e8 else 'inf', m.sum(), 100 * c[m].mean(),
                     *(np.nanpercentile(zr, [50, 90]) if len(zr) else (np.nan, np.nan)),
                     *(np.nanpercentile(ts, [50, 90]) * 1e3 if np.isfinite(ts).any() else (np.nan, np.nan))))


if __name__ == '__main__':
    recs = load(sys.argv[1] if len(sys.argv) > 1 else '')
    print('records', len(recs), dict(Counter(r['status'] for r in recs)), 'bags', len(set(r['bag'] for r in recs)))
    ok = [r for r in recs if usable(r)]
    table(ok, 'ALL')
    table([r for r in ok if r['self_throw']], 'SELF THROWS')
    table([r for r in ok if not r['self_throw']], 'FEEDS')
