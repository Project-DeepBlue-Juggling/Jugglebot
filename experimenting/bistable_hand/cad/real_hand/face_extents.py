"""Extent of every face lying on a cone, sphere or large torus/cylinder in a STEP file (no CAD kernel):
the vertex points of the face's edge loops, as ranges of y and of radius about the cup axis."""
import re, sys, numpy as np
AX0 = np.array([0.0, 0.0, 63.4]); S = 1000.0
txt = re.sub(r'/\*.*?\*/', '', open(sys.argv[1]).read(), flags=re.S).replace('\r', '')
E = {int(m.group(1)): ' '.join(m.group(2).split()) for m in re.finditer(r'#(\d+)\s*=\s*(.*?);\s*\n', txt, flags=re.S)}
refs = lambda i: [int(x) for x in re.findall(r'#(\d+)', E[i])]
kind = lambda i: E[i].split('(')[0].strip()
def pts(i, seen=None, depth=0):
    """all CARTESIAN_POINTs of VERTEX_POINTs reachable from a face bound"""
    out = []
    stack = [i]; seen = set()
    while stack:
        j = stack.pop()
        if j in seen: continue
        seen.add(j); k = kind(j)
        if k == 'VERTEX_POINT':
            out.append([float(x) for x in re.findall(r'[-+0-9.Ee]+', E[refs(j)[0]].split('(')[-1])])
        elif k in ('FACE_OUTER_BOUND', 'FACE_BOUND', 'EDGE_LOOP', 'ORIENTED_EDGE', 'EDGE_CURVE'):
            stack += refs(j)[:3] if k == 'EDGE_CURVE' else refs(j)
    return np.array(out) * S
for i in sorted(E):
    if kind(i) != 'ADVANCED_FACE': continue
    r = refs(i); surf = r[-1]; k = kind(surf)
    if k not in ('CONICAL_SURFACE', 'SPHERICAL_SURFACE', 'TOROIDAL_SURFACE', 'PLANE', 'CYLINDRICAL_SURFACE'): continue
    P = np.concatenate([pts(b) for b in r[:-1]])
    if not len(P): continue
    rad = np.hypot(P[:, 0] - AX0[0], P[:, 2] - AX0[2])
    nums = E[surf][E[surf].index('(') + 1:].split(',')[2:]
    if k in ('PLANE', 'CYLINDRICAL_SURFACE') and not (rad.max() < 50 and P[:, 1].min() > 15): continue
    print('%-20s %-22s y %6.2f..%6.2f  r_axis %6.2f..%6.2f  x %6.1f..%6.1f z %6.1f..%6.1f  nv %d' % (k, ','.join(nums).rstrip(')')[:22], P[:, 1].min(), P[:, 1].max(), rad.min(), rad.max(), P[:, 0].min(), P[:, 0].max(), P[:, 2].min(), P[:, 2].max(), len(P)))
