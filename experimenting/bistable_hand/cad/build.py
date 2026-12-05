"""Parametric CAD of the bistable-petal hand (CadQuery).

Frame: z up along the cup axis, origin at the centre of the seated ball.
Petal parts are built at azimuth 0 (x radial, y tangential) in the CLOSED
pose and then patterned.  Run:  python3 cad/build.py
Outputs go to cad/out/.
"""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'design'))
import numpy as np
import cadquery as cq
from params import Params, rot
from planar import Petal

OUT = os.path.join(os.path.dirname(__file__), 'out')
os.makedirs(OUT, exist_ok=True)
RHO_ASA = 1.07e-3      # g/mm^3
RHO_STEEL = 7.85e-3
RHO_TPU = 1.21e-3

p = Params()
pt = Petal(p)
P = np.array(p.P)
u = pt.u_flap                 # along flap (closed)
n_out = pt.n_flap             # outward normal of flap (closed)
SLOPE = np.radians(p.seat_polar_deg)
RS, ZS = p.R * np.sin(SLOPE), -p.R * np.cos(SLOPE)
WALL = 3.0
FLOOR_Z = -40.0


def cone_z(r):
    return ZS + (r - RS) * np.tan(SLOPE)


def cone_r(z):
    return RS + (z - ZS) / np.tan(SLOPE)


def prism(pts, y0, y1):
    """extrude an (r,z) polygon from y0 to y1"""
    h = 0.5 * (y1 - y0)
    s = cq.Workplane('XZ').polyline([tuple(map(float, q)) for q in pts]).close().extrude(h, both=True)
    assert s.val().isValid(), f'invalid prism polygon: {[tuple(np.round(q, 1)) for q in pts]}'
    return s.translate((0, 0.5 * (y0 + y1), 0))


def ycyl(c, d, y0, y1):
    return (cq.Workplane('XZ').center(float(c[0]), float(c[1])).circle(d / 2).extrude((y1 - y0) / 2, both=True)
            .translate((0, 0.5 * (y0 + y1), 0)))


def thick_polyline(pts, t):
    """(r,z) polygon of a polyline thickened by t (mitred)"""
    pts = [np.asarray(q, float) for q in pts]
    left, right = [], []
    for i, q in enumerate(pts):
        if i == 0:
            d = pts[1] - pts[0]
        elif i == len(pts) - 1:
            d = pts[-1] - pts[-2]
        else:
            d1 = (pts[i] - pts[i - 1]); d1 /= np.linalg.norm(d1)
            d2 = (pts[i + 1] - pts[i]); d2 /= np.linalg.norm(d2)
            d = d1 + d2
        d = d / np.linalg.norm(d)
        nrm = np.array([-d[1], d[0]])
        k = 1.0
        if 0 < i < len(pts) - 1:
            k = 1.0 / max(np.dot(nrm, np.array([-d1[1], d1[0]])), 0.5)
        left.append(q + nrm * t / 2 * k)
        right.append(q - nrm * t / 2 * k)
    return left + right[::-1]


# ------------------------------------------------------------------ key points (closed pose)
STRAP_DIR = np.radians(p.a_dir_deg + 180.0)                 # strap runs along the band line
e_strap = np.array([np.cos(STRAP_DIR), np.sin(STRAP_DIR)])
STRAP_FREE = 5.0
BEAD_D = 2.4
bead_cup = P + 0.5 * STRAP_FREE * e_strap                   # bead fixed in the cup hinge land
bead_rock = P - 0.5 * STRAP_FREE * e_strap                  # bead in the rocker hub
A_pt, B_pt = pt.A, pt.B
STRAP_Y = (4.5, 13.0)                                       # strap zones, both sides
HUB_Y = 14.0
RING_Y = (14.0, 18.0)                                       # pegs / O-ring zone
EAR_Y = (18.6, 21.6)
PEG_D = 3.0
PAD_W = 5.0                                                 # paddle arm width
SLOT_W = 8.0
paddle_line = [np.array(p.paddle_hub), np.array(p.paddle_mid), pt.nub]
FLAP_PLAN = [(p.flap_root, 30.0), (33.0, 30.0), (46.0, 20.0), (p.flap_len, 11.0)]   # (s, half width)


# ------------------------------------------------------------------ rocker
def make_rocker():
    # flap: planform polygon in the flap plane, thickness along the outward normal
    plane = cq.Plane(origin=(P[0], 0, P[1]), xDir=(u[0], 0, u[1]), normal=(n_out[0], 0, n_out[1]))
    pts = [(s, w) for s, w in FLAP_PLAN] + [(s, -w) for s, w in FLAP_PLAN[::-1]]
    flap = cq.Workplane(plane).polyline(pts).close().extrude(p.flap_t)
    # two stiffening ribs on the back of the flap
    for yr in (-25.5, 25.5):
        a = P + (p.flap_root) * u + p.flap_t * n_out
        b = P + 40.0 * u + p.flap_t * n_out
        rib = prism([a, b, b + 0.8 * n_out, a + 2.6 * n_out], yr - 0.8, yr + 0.8)
        flap = flap.union(rib)
    # hub: outboard of the strap line, wraps the lower bead, gusset up the back of the flap
    nrm = np.array([e_strap[1], -e_strap[0]])                 # outboard normal of the strap line
    root_in = P + p.flap_root * u
    gus = P + (p.flap_root + 4.5) * u + p.flap_t * n_out
    hub_poly = [root_in, gus, (45.5, -9.5), (46.5, -13.0), (46.0, -17.0), (44.2, -19.8), (41.2, -20.2),
                (39.9, -18.6), (39.6, -16.8), (39.6, -15.4),
                bead_rock + 1.5 * e_strap - 0.5 * nrm, bead_rock + 1.5 * e_strap + 0.7 * nrm,
                P + 0.25 * e_strap + 0.9 * nrm, P + 0.6 * e_strap + 2.7 * nrm,
                bead_cup + 1.4 * e_strap + 3.0 * nrm, root_in + 1.9 * n_out - 0.9 * u]
    hub = prism(hub_poly, -HUB_Y, HUB_Y)
    rocker = flap.union(hub)
    # pegs for the O-rings (B) on both sides
    for sg in (1, -1):
        y0, y1 = sorted((sg * HUB_Y, sg * RING_Y[1]))
        rocker = rocker.union(ycyl(B_pt, PEG_D, y0, y1))
        # web connecting the peg to the flap root so the peg is supported
        rocker = rocker.union(prism([B_pt + np.array([-0.2, 1.3]), root_in + 2.0 * u, root_in + 2.0 * u + p.flap_t * n_out,
                                     root_in + p.flap_t * n_out - 0.5 * u, B_pt + np.array([1.5, -0.2])],
                                    *sorted((sg * (HUB_Y - 2.0), sg * HUB_Y))))
    # paddle arm + nub
    arm = prism(thick_polyline(paddle_line, 4.5), -PAD_W / 2, PAD_W / 2)
    root = prism([(37.8, -15.5), (38.5, -19.5), (39.9, -20.4), (41.2, -20.2), (42.5, -19.6), (42.0, -17.0)],
                 -PAD_W / 2, PAD_W / 2)
    rocker = rocker.union(arm).union(root)
    # steel dowel as nub (counterweight + hard contact): Ø5 x 6 across the arm; model the bore
    nub_bore = ycyl(pt.nub, 2 * p.nub_r, -3.2, 3.2)
    boss = ycyl(pt.nub + 1.5 * pt.nub / np.linalg.norm(pt.nub), 8.0, -PAD_W / 2, PAD_W / 2)
    rocker = rocker.union(boss).cut(nub_bore)
    # bead sockets + web slots for the straps (open to the sides for sliding in)
    for sg in (1, -1):
        y0, y1 = sorted((sg * (STRAP_Y[0] - 0.5), sg * (HUB_Y + 0.1)))
        rocker = rocker.cut(ycyl(bead_rock, BEAD_D + 0.15, y0, y1))
        slot = prism([bead_rock + 0.5 * nrm, bead_rock - 0.5 * nrm, bead_rock - 0.5 * nrm + 6 * e_strap,
                      bead_rock + 0.5 * nrm + 6 * e_strap], y0, y1)
        rocker = rocker.cut(slot)
    return rocker


def nub_pin():
    return ycyl(pt.nub, 2 * p.nub_r, -3.0, 3.0)


# ------------------------------------------------------------------ TPU strap and O-ring
def make_strap(sign):
    y0, y1 = sorted((sign * STRAP_Y[0], sign * STRAP_Y[1]))
    nrm = np.array([e_strap[1], -e_strap[0]])
    web = prism([bead_rock + 0.25 * nrm, bead_rock - 0.25 * nrm, bead_cup - 0.25 * nrm, bead_cup + 0.25 * nrm], y0, y1)
    return web.union(ycyl(bead_rock, BEAD_D, y0, y1)).union(ycyl(bead_cup, BEAD_D, y0, y1))


def make_oring(sign, q=0.0):
    """stadium loop around pegs A (cup) and B (rocker at angle q), cord 1 mm"""
    Bq = pt.pose(B_pt, q)
    yc = sign * 0.5 * (RING_Y[0] + RING_Y[1])
    d = (Bq - A_pt); L = np.linalg.norm(d); d /= L
    nrm = np.array([-d[1], d[0]])
    rr = PEG_D / 2 + 0.5
    a1, a2 = A_pt + rr * nrm, A_pt - rr * nrm
    b1, b2 = Bq + rr * nrm, Bq - rr * nrm
    path = (cq.Workplane('XZ').moveTo(*a1).lineTo(*b1).threePointArc(tuple(Bq + rr * d), tuple(b2))
            .lineTo(*a2).threePointArc(tuple(A_pt - rr * d), tuple(a1)).close())
    plane = cq.Plane(origin=(float(a1[0] + 0.5 * L * d[0]), 0, float(a1[1] + 0.5 * L * d[1])),
                     xDir=(float(nrm[0]), 0, float(nrm[1])), normal=(float(d[0]), 0, float(d[1])))
    ring = cq.Workplane(plane).circle(0.5).sweep(path)
    return ring.translate((0, yc, 0))


# ------------------------------------------------------------------ cup
def make_cup():
    ri = p.new_rim_r
    r_floor = cone_r(FLOOR_Z)
    nx, nz = np.sin(SLOPE), -np.cos(SLOPE)                 # outward normal of the cone wall
    rim_in = np.array([ri, cone_z(ri)])
    rim_out = rim_in + WALL * np.array([nx, nz])
    zb = FLOOR_Z - WALL
    r_out_b = rim_out[0] + (zb - rim_out[1]) / np.tan(SLOPE)
    prof = [(0, FLOOR_Z), (r_floor, FLOOR_Z), tuple(rim_in), tuple(rim_out), (r_out_b, zb), (0, zb)]
    cup = cq.Workplane('XZ').polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0))
    # mount boss (placeholder interface: adapt to the slider carriage in the master CAD)
    boss = cq.Workplane('XY').workplane(offset=zb - 10).circle(15).extrude(10)
    cup = cup.union(boss)
    cup = cup.cut(cq.Workplane('XY').workplane(offset=zb - 12).circle(4.0).extrude(20))        # ball-switch port
    cup = cup.cut(cq.Workplane('XY').workplane(offset=zb - 12).polarArray(11, 45, 360, 4).circle(1.6).extrude(9))
    nrm = np.array([e_strap[1], -e_strap[0]])
    # everything inside the cone seat surface (used to trim prismatic features so the seat stays a true cone)
    interior = (cq.Workplane('XZ').polyline([(0, FLOOR_Z), (r_floor, FLOOR_Z), tuple(rim_in), (rim_in[0], 60.0), (0, 60.0)])
                .close().revolve(360, (0, 0, 0), (0, 1, 0)))
    for k in range(p.n_petals):
        az = 360.0 * k / p.n_petals
        feats = None
        cuts = None
        # --- trough that houses the paddle arm when closed
        lower = [q + np.array([nx, nz]) * 0 for q in paddle_line]
        arm_lo = thick_polyline(paddle_line, 4.5 + 2 * 1.2)                         # clearance envelope
        lo_pts = arm_lo[:len(paddle_line)]                                          # lower/outer side
        nub_c = pt.nub + 1.5 * pt.nub / np.linalg.norm(pt.nub)
        tr_in = [(15.0, cone_z(15.0) + 0.0), (ri, cone_z(ri)), (ri + 2.0, cone_z(ri) - 1.0)]
        floor_line = [np.array([44.0, -22.5]), lo_pts[1] + np.array([0.6, -0.9]), nub_c + np.array([4.5, -4.6]),
                      nub_c + np.array([0.0, -5.4]), np.array([15.0, nub_c[1] - 5.4])]
        outer = [q + np.array([0.3, -2.0]) for q in floor_line]
        trough = prism(tr_in + outer, -SLOT_W / 2 - 2.0, SLOT_W / 2 + 2.0)
        trough = trough.intersect(prism([(0, -80), (36.6, -80), (36.6, 40), (0, 40)], -12, 12))
        slot = prism([(13.5, 30.0), (70.0, 30.0), (70.0, -30.0), (46.0, -30.0)] + floor_line, -SLOT_W / 2, SLOT_W / 2)
        # --- hinge lands (two, either side of the slot) holding the upper strap bead
        land_poly = [rim_in + np.array([-1.5, -0.6]), bead_cup + 2.2 * e_strap - 1.2 * nrm,
                     bead_cup + 2.3 * e_strap + 0.3 * nrm, bead_cup + 0.6 * e_strap + 1.9 * nrm,
                     bead_cup - 1.3 * e_strap + 1.9 * nrm, bead_cup - 1.5 * e_strap + 0.35 * nrm,
                     bead_cup - 1.5 * e_strap - 0.35 * nrm, rim_out + np.array([-1.6, -2.2]), rim_in + np.array([-3.0, -3.5])]
        # --- ears: A pegs for the O-rings + open-stop face for the flap back
        uo = rot(u, -p.Q); no = rot(n_out, -p.Q)
        stop_a = P + (p.flap_root + 0.5) * uo + (p.flap_t + 1.0) * no        # 1 mm left for a TPU bumper
        stop_b = P + (p.flap_root + 7.0) * uo + (p.flap_t + 1.0) * no
        ear_poly = [(27.0, -13.5), (39.5, -12.8), stop_a + np.array([-1.2, -0.6]), stop_a, stop_b,
                    stop_b + np.array([2.6, -1.0]), A_pt + np.array([3.2, 1.0]), A_pt + np.array([1.6, -3.0]),
                    A_pt + np.array([-2.4, -2.6]), (38.5, -23.5), (27.0, -25.0)]
        for sg in (1, -1):
            y0, y1 = sorted((sg * (SLOT_W / 2), sg * HUB_Y))
            land = prism(land_poly, y0, y1)
            land = land.cut(ycyl(bead_cup, BEAD_D + 0.15, y0 - 0.1, y1 + 0.1))
            land = land.cut(prism([bead_cup + 0.5 * nrm, bead_cup - 0.5 * nrm, bead_cup - 0.5 * nrm - 6 * e_strap,
                                   bead_cup + 0.5 * nrm - 6 * e_strap], y0 - 0.1, y1 + 0.1))
            e0, e1 = sorted((sg * EAR_Y[0], sg * EAR_Y[1]))
            ear = prism(ear_poly, e0, e1)
            p0, p1 = sorted((sg * (RING_Y[0] + 0.3), sg * EAR_Y[0]))
            peg = ycyl(A_pt, PEG_D, p0, p1)
            for f in (land, ear, peg):
                feats = f if feats is None else feats.union(f)
        feats = feats.union(trough)
        # closed-stop adjuster: M3 grub from below the trough, bearing on the arm near the knee
        knee = paddle_line[1]
        grub = cq.Workplane('XY').workplane(offset=knee[1] - 9.0).center(float(knee[0] - 3.0), 0).circle(1.25).extrude(8.0)
        feats = feats.cut(slot).cut(grub).cut(interior)
        cup = cup.union(feats.rotate((0, 0, 0), (0, 0, 1), az)).cut(slot.rotate((0, 0, 0), (0, 0, 1), az))
    # drop boolean slivers: keep the one real body
    main = max(cup.solids().vals(), key=lambda q: q.Volume())
    return cq.Workplane('XY').newObject([main])


def placed(shape, k, q=0.0):
    """pattern a petal part: rotate about the hinge by q (rad, closing +) then to azimuth k"""
    if abs(q) > 1e-9:
        # closing (+q) is counter-clockwise in the (r,z) plane = rotation about -Y
        shape = shape.rotate((P[0], 0, P[1]), (P[0], -1, P[1]), np.degrees(q))
    return shape.rotate((0, 0, 0), (0, 0, 1), 360.0 * k / p.n_petals)


def mass_props(rocker):
    sol = rocker.val()
    V = sol.Volume()
    c = cq.Shape.centerOfMass(sol)
    Icm = cq.Shape.matrixOfInertia(sol)
    m_pl = V * RHO_ASA
    pin = nub_pin().val()
    Vp = pin.Volume(); cp = cq.Shape.centerOfMass(pin); Ip = cq.Shape.matrixOfInertia(pin)
    m_pin = Vp * RHO_STEEL
    m = m_pl + m_pin
    com = (m_pl * np.array([c.x, c.z]) + m_pin * np.array([cp.x, cp.z])) / m
    # inertia about the hinge axis (parallel to y through P):  Iyy_cm + m d^2
    Iyy = lambda I: I[1][1]
    I_h = (Iyy(Icm) * RHO_ASA + m_pl * ((c.x - P[0]) ** 2 + (c.z - P[1]) ** 2)
           + Iyy(Ip) * RHO_STEEL + m_pin * ((cp.x - P[0]) ** 2 + (cp.z - P[1]) ** 2))
    com_rel_closed = com - P
    com_rel_open = rot(com_rel_closed, -p.Q)
    return dict(m_plastic_g=m_pl, m_pin_g=m_pin, m_total_g=m, com_closed=com_rel_closed.tolist(),
                com_open=com_rel_open.tolist(), I_hinge_kgm2=I_h * 1e-9)


if __name__ == '__main__':
    rocker = make_rocker()
    cup = make_cup()
    mp = mass_props(rocker)
    cup_g = cup.val().Volume() * RHO_ASA
    strap_g = make_strap(1).val().Volume() * RHO_TPU
    mp['cup_g'] = cup_g
    mp['strap_g'] = strap_g
    mp['added_moving_mass_g'] = cup_g + p.n_petals * (mp['m_total_g'] + 2 * strap_g + 2 * 0.05)
    print(json.dumps(mp, indent=1))
    json.dump(mp, open(os.path.join(OUT, 'mass_props.json'), 'w'), indent=1)

    # interference checks (closed and open)
    def vol(a, b):
        try:
            return a.intersect(b).val().Volume()
        except Exception:
            return 0.0
    ball = cq.Workplane('XY').sphere(p.R)
    for name, q in (('closed', 0.0), ('open', -p.Q), ('mid', -0.5 * p.Q)):
        r0 = placed(rocker, 0, q)
        print(f'{name:6s} rocker-cup overlap {vol(r0, cup):8.3f} mm3   rocker-ball overlap {vol(r0, ball):8.3f} mm3'
              f'   rocker-strap {vol(r0, make_strap(1)) if q == 0 else float("nan"):6.3f}')
    print('cup-ball overlap', round(vol(cup, ball), 3))
    r1 = placed(rocker, 1, 0.0)
    print('rocker0-rocker1 overlap closed', round(vol(placed(rocker, 0, 0.0), r1), 3))

    # exports
    cq.exporters.export(cup, os.path.join(OUT, 'cup.step'))
    cq.exporters.export(cup, os.path.join(OUT, 'cup.stl'), tolerance=0.05, angularTolerance=0.2)
    cq.exporters.export(rocker, os.path.join(OUT, 'petal_rocker.step'))
    cq.exporters.export(rocker, os.path.join(OUT, 'petal_rocker.stl'), tolerance=0.03, angularTolerance=0.2)
    cq.exporters.export(make_strap(1), os.path.join(OUT, 'hinge_strap_tpu.step'))
    cq.exporters.export(make_strap(1), os.path.join(OUT, 'hinge_strap_tpu.stl'), tolerance=0.02, angularTolerance=0.2)
    for name, q in (('closed', 0.0), ('open', -p.Q)):
        asm = cq.Assembly(name=f'bistable_hand_{name}')
        asm.add(cup, name='cup', color=cq.Color(0.75, 0.75, 0.78))
        for k in range(p.n_petals):
            asm.add(placed(rocker, k, q), name=f'rocker{k}', color=cq.Color(0.91, 0.52, 0.23))
            asm.add(placed(nub_pin(), k, q), name=f'nub_pin{k}', color=cq.Color(0.4, 0.4, 0.45))
            for sg in (1, -1):
                asm.add(placed(make_strap(sg), k, 0.0), name=f'strap{k}_{sg}', color=cq.Color(0.2, 0.2, 0.2))
                asm.add(placed(make_oring(sg, q), k, 0.0), name=f'oring{k}_{sg}', color=cq.Color(0.7, 0.1, 0.1))
        if name == 'closed':
            asm.add(ball, name='ball', color=cq.Color(0.29, 0.5, 0.76, 0.5))
        asm.save(os.path.join(OUT, f'assembly_{name}.step'))
    print('exported to', OUT)
