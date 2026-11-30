"""Replay the SECOND-WINDOW fence (BUG-75, `executor.RESEND_SECOND_MIN_WINDOW_S`) over flown launch logs.

For every second re-aim that reached a re-solve (a RESEND or RESEND-REFUSED line for a Catch that already had an
installed re-aim) it recomputes the quantity the executor fences on, the time between the re-send's raw splice
(`t + LEAD_S`, the log's own LEAD_KNOTS) and the asked touch-down (installed `t_land` plus the line's time shift),
and reports how many flown-installed and flown-refused solves the fence would have declined.  BUMP lines only
advance the re-aim count: the BUMP route never reaches this fence.  Read-only; prints a table.

Usage: python tools/probes/late_reaim/second_reaim_window.py [--since YYYY-MM-DD] [--until YYYY-MM-DD]
                                                             [--threshold S] [--log-root DIR]
"""
import argparse
import collections
import glob
import os
import re
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(_ROOT, 'ros_ws', 'src', 'jugglebot'))
sys.path.insert(0, _ROOT)

AIM = re.compile(r"(\d+\.\d+) CATCH-AIM skill (\d+): .*t_land=(\d+\.\d+)")
ASK = re.compile(r"(\d+\.\d+) (RESEND-REFUSED (\S+) at|RESEND|BUMP) skill (\d+): the fit moved the landing "
                 r"[\d.]+ mm / ([-+][\d.]+) s")
PAT = re.compile(r"skills/nominate '([a-z_0-9]+)|pattern='([a-z_0-9]+)'")
KNOTS = re.compile(r"wire budget: .*?\bLEAD_KNOTS=(\d+)")


def second_asks(log_path, knot_dt_s, default_lead_knots):
    """Yield ``(pattern, window_s, installed, code)`` for each second re-aim that reached a re-solve."""
    pat = None
    t_land = {}
    n_ok = {}
    lead_s = default_lead_knots * knot_dt_s
    with open(log_path, errors='replace') as fh:
        for ln in fh:
            if 'skill' not in ln and 'wire budget' not in ln and "pattern='" not in ln:
                continue
            m = KNOTS.search(ln)
            if m:
                lead_s = int(m.group(1)) * knot_dt_s
                continue
            m = PAT.search(ln)
            if m:
                pat = m.group(1) or m.group(2)
                t_land, n_ok = {}, {}
                continue
            m = AIM.search(ln)
            if m:
                k, tl = int(m.group(2)), float(m.group(3))
                if k not in t_land or abs(t_land[k] - tl) > 0.3:    # a new Catch reusing the skill index
                    n_ok[k] = 0
                t_land[k] = tl
                continue
            m = ASK.search(ln)
            if not m or int(m.group(4)) not in t_land:
                continue
            t, kind, k, ds = float(m.group(1)), m.group(2).split()[0], int(m.group(4)), float(m.group(5))
            nth = re.search(r"re-aim (\d) of", ln)
            before = (int(nth.group(1)) - 1) if nth else n_ok.get(k, 0)
            asked_land = t_land[k] + ds
            if kind != 'BUMP' and before >= 1:
                yield pat, asked_land - (t + lead_s), kind == 'RESEND', m.group(3) or ''
            if kind != 'RESEND-REFUSED':
                n_ok[k] = before + 1
                if kind == 'RESEND':
                    t_land[k] = asked_land


def main(argv=None):
    from jugglebot.motion.skills import executor as ex
    from jugglebot.motion.skills import schedule as sc
    from config.generated import hardware_config as hw
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--since', default='2026-11-01')
    ap.add_argument('--until', default='9999')
    ap.add_argument('--threshold', type=float, default=float(ex.RESEND_SECOND_MIN_WINDOW_S))
    ap.add_argument('--log-root', default=os.path.expanduser('~/.ros/log'))
    a = ap.parse_args(argv)
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    rows = []
    logs = 0
    for d in sorted(glob.glob(os.path.join(a.log_root, '20*'))):
        day = os.path.basename(d)[:10]
        p = os.path.join(d, 'launch.log')
        if not (a.since <= day <= a.until) or not os.path.exists(p):
            continue
        logs += 1
        rows.extend(second_asks(p, dt, sc.LEAD_KNOTS))
    by = collections.defaultdict(lambda: [0, 0, 0, 0])
    for pat, w, ok, _code in rows:
        for key in (str(pat), 'ALL'):
            b = by[key]
            b[0 if ok else 1] += 1
            if w < a.threshold - 1e-12:
                b[2 if ok else 3] += 1
    print('%d launch logs %s..%s, %d second re-aims that reached a re-solve; fence %.3f s'
          % (logs, a.since, a.until, len(rows), a.threshold))
    print('%-18s %9s %8s | %s' % ('Pattern', 'installed', 'refused', 'declined by the fence: installed, refused'))
    for key in sorted(by, key=lambda s: (s == 'ALL', s)):
        b = by[key]
        print('%-18s %9d %8d | %9d %8d' % (key, b[0], b[1], b[2], b[3]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
