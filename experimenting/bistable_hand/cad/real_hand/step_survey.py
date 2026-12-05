"""Survey of the analytic surfaces and circles in a STEP file, with no CAD kernel (this box has none).
Prints each cone/cylinder/sphere/torus/circle with its axis placement, grouped by axis line."""
import re, sys, numpy as np
txt = open(sys.argv[1]).read()
txt = re.sub(r'/\*.*?\*/', '', txt, flags=re.S)
ents = {}
for m in re.finditer(r'#(\d+)\s*=\s*(.*?);\s*\n', txt.replace('\r', ''), flags=re.S):
    ents[int(m.group(1))] = ' '.join(m.group(2).split())
def args(s):
    return s[s.index('(') + 1:s.rindex(')')]
def pt(i):
    return np.array([float(x) for x in re.findall(r'[-+0-9.Ee]+', args(ents[i]).split('(')[-1])])
def placement(i):
    r = [int(x) for x in re.findall(r'#(\d+)', ents[i])]
    loc = pt(r[0]); ax = pt(r[1]) if len(r) > 1 else np.array([0, 0, 1.])
    return loc, ax
rows = []
for i, e in ents.items():
    k = e.split('(')[0].strip()
    if k in ('CONICAL_SURFACE', 'CYLINDRICAL_SURFACE', 'SPHERICAL_SURFACE', 'TOROIDAL_SURFACE', 'CIRCLE'):
        a = args(e); ref = int(re.search(r'#(\d+)', a).group(1)); nums = [float(x) for x in a.split(',')[2:]]
        loc, ax = placement(ref)
        rows.append((k, loc, ax, nums))
scale = 1.0
if 'SI_UNIT(.MILLI.,.METRE.)' not in txt.replace(' ', ''):
    scale = 1000.0 if 'SI_UNIT($,.METRE.)' in txt.replace(' ', '') else 1.0
print('entities', len(ents), 'scale to mm', scale)
P = np.array([pt(i) for i, e in ents.items() if e.startswith('CARTESIAN_POINT')]) * scale
print('point cloud bbox mm', P.min(0).round(2), P.max(0).round(2))
for k, loc, ax, nums in sorted(rows, key=lambda r: (r[0], tuple(np.round(np.abs(r[2]), 2)), tuple(np.round(r[1] * scale, 1)))):
    n = [round(x * scale, 3) for x in nums]
    if k == 'CONICAL_SURFACE':
        n = [round(nums[0] * scale, 3), round(np.degrees(nums[1]), 3) if abs(nums[1]) < 3.2 else nums[1]]
    print('%-20s loc %-28s axis %-22s %s' % (k, np.round(loc * scale, 2), np.round(ax, 3), n))
