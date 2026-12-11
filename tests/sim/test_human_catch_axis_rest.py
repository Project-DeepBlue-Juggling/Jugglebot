"""BUG-207 / I-LEVEL-6: the tilted human CATCH's axis-line rest
(``human_catch_axis_rest``).

Under a held Tilt the tilted-frame Cup solver maps the Cup to the Platform as
``centroid_xy = cup_xy - sin(tilt) * (cup_z - C)``; a Cup rest pinned to the
Landing xy therefore slid the Platform ``sin(tilt)`` times the post-touch-down
descent (17 to 37 mm, Sitting 2026-12-10).  With the switch on, a tilted CATCH
rests on the Cup's axis line through its touch-down
(``segments.hold_axis_site``), re-derived per install by
``executor.catch_rest_site_mm``; off, or Level, nothing changes.

The planned Segments are the sim gate's (``sim/human_catch_gate.py``): the
CATCH from the pre-tilted wait REST, at the Sitting limits, over lobs of the
Sitting of 2026-12-09.
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as st
from jugglebot.motion.trajectory import tilt_geometry as tg
from sim import human_catch_gate as g

LOBS = 'sim/human_catch_lobs_2026-12-09.json'
T_NOW = g.T_NOW
#: Lobs of 2026-12-09 that plan at a fixed 8 deg with the switch off and on
#: (the replay in the BUG-207 report); the first few are enough here.
N_LOBS = 3


def _lobs(n=N_LOBS):
    return g.load_lobs(LOBS)[:n]


def _compile(landing, vel, tilt, axis_rest, t_land=T_NOW + 0.9):
    return sc.compile_human_catch(np.asarray(landing, float),
                                  np.asarray(vel, float), t_land, T_NOW,
                                  g.DISPATCH_LOOKAHEAD_S, fixed_tilt=tilt,
                                  axis_rest=axis_rest).skills[0]


def _terminal(sk, landing_mm=None, rest_mm=None):
    lp = sk.landing_prior
    pos = lp.pos_mm if landing_mm is None else np.asarray(landing_mm, float)
    rest = ex.catch_rest_site_mm(sk, pos) if rest_mm is None else rest_mm
    return ex.CatchTerminal(
        landing_mm=pos, landing_vel_mm_s=lp.vel_mm_s,
        t_land_s=float(lp.t_land_abs_s), rest_site_mm=rest, then_throw=None,
        hold_tilt=None, receive_tilt=sk.receive_tilt,
        fixed_tilt=sk.fixed_tilt)


def _plan(gate, sk, term):
    """The CATCH Segment on its own clock from the gate's (pre-tilted) seed,
    as ``HumanCatchGate.check`` plans it for the RETURN REST."""
    t0 = float(sk.dispatch_s()) + float(sk.lead_s)
    return sg.plan_segment(sc.CATCH, gate.seed(), dataclasses.replace(
        term, t_land_s=float(term.t_land_s) - t0), gate.cfg, gate.limits,
        gate.geom)


def _aim(gate, lob):
    evt = hcp.HumanThrowEvt(
        track_id=lob.id, flight_seq=0, revision=0,
        landing_mm=(float(lob.fit_xy[0]), float(lob.fit_xy[1]),
                    st.CATCH_CUP_Z_MM),
        landing_vel_mm_s=tuple(float(v) for v in lob.vel_mm_s),
        landing_time_s=T_NOW + lob.plan_lead_s)
    aimed, _o, _e = gate.policy.edge_aim(
        gate.policy.drag_corrected(evt, lob.plan_lead_s))
    return np.asarray(aimed.landing_mm, dtype=float)


def _same(a, b) -> bool:
    """Bit-for-bit equality of two Skills (dataclasses holding arrays)."""
    if dataclasses.is_dataclass(a) and not isinstance(a, type):
        return type(a) is type(b) and all(
            _same(getattr(a, f.name), getattr(b, f.name))
            for f in dataclasses.fields(a))
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        return (isinstance(a, np.ndarray) and isinstance(b, np.ndarray)
                and a.dtype == b.dtype and np.array_equal(a, b))
    if isinstance(a, (tuple, list)):
        return (type(a) is type(b) and len(a) == len(b)
                and all(_same(x, y) for x, y in zip(a, b)))
    return a == b


TILT8 = hcp.held_tilt_rad(8.0, 36.0)
V = (-1200.0, -900.0, -5600.0)


@pytest.mark.parametrize('tilt', [None, (0.0, 0.0), TILT8])
def test_off_plans_todays_catch_bit_for_bit(tilt):
    """Off (the default): no rest override, the executor's rest is the Site's
    own ``rest_site_mm()`` (the Landing xy) to the bit, and the planned CATCH
    Segment equals the one planned from today's terminal
    (``rest_site_mm=sk.site.rest_site_mm()``) array for array."""
    gate = g.HumanCatchGate(pretilt_deg=8.0 if tilt == TILT8 else 0.0,
                            catch_mode='fixed')
    for lob in _lobs(2):
        aim = _aim(gate, lob)
        sk = _compile(aim, lob.vel_mm_s, tilt, axis_rest=False)
        assert sk.rest_site_mm is None
        default = sc.compile_human_catch(
            aim, lob.vel_mm_s, T_NOW + 0.9, T_NOW, g.DISPATCH_LOOKAHEAD_S,
            fixed_tilt=tilt).skills[0]
        assert _same(default, sk)
        rest = ex.catch_rest_site_mm(sk, sk.landing_prior.pos_mm)
        assert np.array_equal(rest, sk.site.rest_site_mm())
        assert rest[0] == aim[0] and rest[1] == aim[1]
        if tilt is None:
            continue
        new = _plan(gate, sk, _terminal(sk))
        today = _plan(gate, sk, _terminal(sk, rest_mm=sk.site.rest_site_mm()))
        assert np.array_equal(new.plan.pose, today.plan.pose)
        assert np.array_equal(new.plan.hand_rev, today.plan.hand_rev)


@pytest.mark.parametrize('tilt', [None, (0.0, 0.0)])
def test_on_level_equals_off(tilt):
    """Level, the switch changes nothing: the axis is vertical."""
    aim = np.array([-40.0, 25.0, st.CATCH_CUP_Z_MM])
    on = _compile(aim, V, tilt, axis_rest=True)
    off = _compile(aim, V, tilt, axis_rest=False)
    assert on.rest_site_mm is None and _same(on, off)
    assert np.array_equal(ex.catch_rest_site_mm(on, aim),
                          ex.catch_rest_site_mm(off, aim))
    pol = hcp.HumanCatchPolicy(axis_rest=True)
    assert not pol.tilted and 'axis rest on' in pol.attitude_text()
    # default ON since 2026-12-11 (owner): the switch stays, off by request
    assert hcp.HumanCatchPolicy().axis_rest is True
    assert 'axis rest on' in hcp.HumanCatchPolicy().attitude_text()
    assert 'axis rest' not in hcp.HumanCatchPolicy(
        axis_rest=False).attitude_text()


def test_axis_rest_is_the_default_everywhere():
    """Policy, the sim gate class and its CLI default ON; ``--no-axis-rest``
    is the opt-out and ``--axis-rest`` stays accepted."""
    import inspect
    assert hcp.HumanCatchPolicy().axis_rest is True
    assert inspect.signature(
        g.HumanCatchGate.__init__).parameters['axis_rest'].default is True
    assert g.HumanCatchGate().policy.axis_rest is True
    assert g.HumanCatchGate(axis_rest=False).policy.axis_rest is False


def _on_axis_line(rest, landing, tilt):
    axis = np.asarray(tg.cup_axis(float(tilt[0]), float(tilt[1])))
    dz = float(rest[2]) - float(landing[2])
    return np.asarray(landing[:2]) + axis[:2] / axis[2] * dz


def test_on_tilted_rests_on_the_axis_line_and_the_platform_does_not_slide():
    """On, at a fixed 8 deg: the rest is on the axis line through the
    touch-down, ``tan(tilt)`` x the ~145 mm descent (about 20 mm) from the
    Landing, AWAY from the lean.  The streamed centroid ends within
    ``SLIDE_BOUND_MM`` of where it was AT touch-down, where off it ends
    ``sin(tilt)`` x the descent away (about 20 mm), and its largest
    excursion after touch-down is smaller than off's: what is left is the
    braking of the lateral velocity the Catch carries at touch-down, not a
    second move."""
    gate_on = g.HumanCatchGate(pretilt_deg=8.0, catch_mode='fixed',
                               axis_rest=True)
    gate_off = g.HumanCatchGate(pretilt_deg=8.0, catch_mode='fixed')
    tilt = gate_on.tilt
    axis = np.asarray(tg.cup_axis(*tilt))
    for lob in _lobs():
        aim = _aim(gate_on, lob)
        sk = _compile(aim, lob.vel_mm_s, tilt, axis_rest=True)
        rest = ex.catch_rest_site_mm(sk, sk.landing_prior.pos_mm)
        assert rest[2] == st.REST_CUP_Z_MM
        assert np.allclose(rest[:2], _on_axis_line(rest, aim, tilt),
                           rtol=0.0, atol=1e-9)
        off_xy = rest[:2] - aim[:2]
        descent = aim[2] - rest[2]
        assert np.linalg.norm(off_xy) == pytest.approx(
            descent * math.tan(math.radians(8.0)), rel=1e-6)
        assert float(off_xy @ axis[:2]) < 0.0      # away from the lean
        on = _plan(gate_on, sk, _terminal(sk))
        off_sk = _compile(aim, lob.vel_mm_s, tilt, axis_rest=False)
        off = _plan(gate_off, off_sk, _terminal(off_sk))
        s_on, s_off = g.centroid_slide(on), g.centroid_slide(off)
        assert s_on[1] <= SLIDE_BOUND_MM, (lob.id, s_on, s_off)
        assert s_off[1] >= 15.0, (lob.id, s_off)
        assert s_on[0] < s_off[0], (lob.id, s_on, s_off)
        # the Cup ends where the rest says (the terminal equality)
        assert np.allclose(on.rest_site_mm, rest)


#: The bound (mm) on the streamed centroid's net lateral travel from
#: touch-down to rest with the switch on.  The geometry leaves
#: ``decompose``'s first-order lever residual ``sin * (1/cos - 1) * 144.5``
#: = 0.20 mm at 8 deg (0.33 mm at the 12 deg clamp); the bound allows that
#: plus the solver's terminal tolerance.  Off it is about 20 mm at 8 deg.
SLIDE_BOUND_MM = 0.5


def test_a_reaim_moves_the_rest_along_its_own_axis_line():
    """A re-aimed Landing (``_resend_live_catch`` / the clamp) re-derives the
    rest on the NEW axis line, at the Schedule's z; off it stays the Site."""
    aim = np.array([-40.0, 25.0, st.CATCH_CUP_Z_MM])
    moved = aim + np.array([18.0, -11.0, 0.0])
    on = _compile(aim, V, TILT8, axis_rest=True)
    rest = ex.catch_rest_site_mm(on, moved)
    assert np.allclose(rest[:2], _on_axis_line(rest, moved, TILT8),
                       rtol=0.0, atol=1e-9)
    assert np.allclose(rest[:2] - ex.catch_rest_site_mm(on, aim)[:2],
                       moved[:2] - aim[:2], rtol=0.0, atol=1e-9)
    off = _compile(aim, V, TILT8, axis_rest=False)
    assert np.array_equal(ex.catch_rest_site_mm(off, moved),
                          off.site.rest_site_mm())


def test_the_return_rest_starts_at_the_rest_pose_at_rest():
    """The CATCH ends at rest (velocity zero) at its axis-line rest, and the
    RETURN REST planned from that terminal starts at that pose with zero
    velocity and ends at the wait Site at the held attitude (the gate's
    RETURN, ``skill_node._hc_rest_schedule``'s shape)."""
    gate = g.HumanCatchGate(pretilt_deg=8.0, catch_mode='fixed',
                            axis_rest=True)
    lob = _lobs(1)[0]
    sk = _compile(_aim(gate, lob), lob.vel_mm_s, gate.tilt, axis_rest=True)
    seg = _plan(gate, sk, _terminal(sk))
    assert np.allclose(seg.plan.pose_vel[-1], 0.0, atol=1e-9)
    seed = g._terminal(seg)
    term = sg.RestTerminal(rest_site_mm=gate.wait_rest_mm(),
                           t_rest_s=max(gate.policy.return_s, sc.PRETILT_S),
                           tilt=gate.tilt, holds_ball=False)
    ret = sg.plan_segment(sc.REST, seed, term, gate.cfg, gate.limits,
                          gate.geom)
    assert np.allclose(ret.plan.pose[0], seg.plan.pose[-1], rtol=0.0,
                       atol=1e-9)
    assert np.allclose(ret.plan.pose_vel[0], 0.0, atol=1e-9)
    assert ret.plan.hand_rev[0] == pytest.approx(seg.plan.hand_rev[-1],
                                                 abs=1e-9)
    assert tuple(ret.plan.pose[-1, 3:5]) == pytest.approx(gate.tilt,
                                                          abs=1e-9)


def test_adaptive_seam_identity_holds_with_axis_rest():
    """I-LEVEL-5 under the switch: every CATCH holds exactly the attitude the
    previous RETURN REST ended at (the gate replays the lobs in order, each
    CATCH seeded from the previous RETURN REST's terminal), and each planned
    CATCH rests on its axis line without the slide."""
    gate = g.HumanCatchGate(pretilt_deg=8.0, pretilt_az_deg=36.0,
                            adaptive=True, axis_rest=True)
    prev_ret_tilt = hcp.held_tilt_rad(8.0, 36.0)
    n_ok = 0
    for lob in _lobs(5):
        r = gate.check(lob)
        assert r.att == prev_ret_tilt
        if r.ok:
            n_ok += 1
            assert r.ret is not None and r.ret[0] == 'OK'
            assert r.slide is not None and r.slide[1] <= SLIDE_BOUND_MM
            prev_ret_tilt = gate.policy.held_tilt_rad()
    assert n_ok >= 4


def test_the_goal_end_level_rest_plans_in_place():
    """HC-LEVEL-ON-END from an axis-line rest: a level REST in place at the
    Cup's rest xy over PRETILT_S plans inside the Sitting limits."""
    gate = g.HumanCatchGate(pretilt_deg=8.0, catch_mode='fixed',
                            axis_rest=True)
    lob = _lobs(1)[0]
    sk = _compile(_aim(gate, lob), lob.vel_mm_s, gate.tilt, axis_rest=True)
    seg = _plan(gate, sk, _terminal(sk))
    rest = ex.catch_rest_site_mm(sk, sk.landing_prior.pos_mm)
    code, margin, _pk, term = gate._rest(g._terminal(seg), rest,
                                         sc.PRETILT_S, (0.0, 0.0))
    assert code == 'OK' and margin >= 0.0
    assert tuple(term.pose[3:5]) == pytest.approx((0.0, 0.0), abs=1e-9)


# ── the edge fallback (I-LEVEL-6): never fewer lobs planned than switch off ──

BOX_MM = 150.0
#: A lob aimed near the box edge on the side AWAY from the thrower (lob 22 of
#: 2026-12-09): its axis rest at 8 deg lands about 20 mm further out, outside
#: the +-150 mm box, where the Landing-xy rest is inside.
EDGE_AIM = np.array([-135.8, -54.4, st.CATCH_CUP_Z_MM])
INTERIOR_AIM = np.array([-40.0, 25.0, st.CATCH_CUP_Z_MM])


def _outside(rest_xy):
    return bool(np.any(np.abs(np.asarray(rest_xy[:2])) / 1000.0
                       > 0.15))


def test_edge_lob_falls_back_to_the_landing_rest_and_plans():
    """The axis rest of an edge lob is outside the box, so the choice is the
    Landing-xy (Site) rest, and the CATCH plans where the pure axis rest is
    refused SETTLE_SITE by the planner's own gate."""
    gate = g.HumanCatchGate(pretilt_deg=8.0, catch_mode='fixed',
                            axis_rest=True)
    tilt = gate.tilt
    sk = _compile(EDGE_AIM, V, tilt, axis_rest=True)
    pure = sg.hold_axis_site(sk.landing_prior.pos_mm, tilt,
                             float(sk.rest_site_mm[2]))
    assert _outside(pure) and not _outside(sk.site.rest_site_mm())
    rest, fell = ex.catch_rest_choice(sk, sk.landing_prior.pos_mm)
    assert fell and np.array_equal(rest, sk.site.rest_site_mm())
    assert np.array_equal(ex.catch_rest_site_mm(sk, sk.landing_prior.pos_mm),
                          rest)
    seg = _plan(gate, sk, _terminal(sk))             # plans: no raise
    assert np.allclose(seg.rest_site_mm, rest)
    with pytest.raises(Exception) as err:             # the pure axis rest
        _plan(gate, sk, _terminal(sk, rest_mm=pure))
    assert 'SETTLE_SITE' in repr(getattr(err.value, 'reason', '')) + str(err.value) \
        or 'outside' in str(err.value)


def test_interior_lob_keeps_the_axis_rest():
    sk = _compile(INTERIOR_AIM, V, TILT8, axis_rest=True)
    rest, fell = ex.catch_rest_choice(sk, sk.landing_prior.pos_mm)
    assert not fell and not _outside(rest)
    assert np.allclose(rest[:2], _on_axis_line(rest, INTERIOR_AIM, TILT8),
                       rtol=0.0, atol=1e-9)
    assert not np.allclose(rest[:2], sk.site.rest_site_mm()[:2], atol=5.0)


def test_off_never_falls_back_even_at_the_edge():
    sk = _compile(EDGE_AIM, V, TILT8, axis_rest=False)
    rest, fell = ex.catch_rest_choice(sk, sk.landing_prior.pos_mm)
    assert not fell and np.array_equal(rest, sk.site.rest_site_mm())


def test_a_reaim_across_the_boundary_flips_the_choice_both_ways():
    """The choice is a pure function of (skill, this install's Landing): a
    re-aim from the interior to the edge falls back, and back inside it
    returns to the axis rest; the executor records the rest of the last
    accepted install, and the fallback is logged and counted once per Throw."""
    sk = _compile(INTERIOR_AIM, V, TILT8, axis_rest=True)
    inside = sk.landing_prior.pos_mm
    edge = inside + (EDGE_AIM - INTERIOR_AIM)
    assert ex.catch_rest_choice(sk, inside)[1] is False
    assert ex.catch_rest_choice(sk, edge)[1] is True
    assert ex.catch_rest_choice(sk, inside)[1] is False
    sch = sc.compile_human_catch(INTERIOR_AIM, V, T_NOW + 0.9, T_NOW,
                                 g.DISPATCH_LOOKAHEAD_S, fixed_tilt=TILT8,
                                 axis_rest=True)
    x = ex.SkillExecutor(sch, lambda *a, **k: None)
    sk = sch.skills[0]
    lp = sk.landing_prior
    for pos, want in ((inside, False), (edge, True), (edge, True),
                      (inside, False)):
        rest = x._catch_rest_mm(sk, dataclasses.replace(lp, pos_mm=pos), 0)
        assert (not np.allclose(rest, ex.catch_rest_choice(sk, pos)[0])) is False
        assert np.array_equal(rest, sk.site.rest_site_mm()) is want
    assert x.axis_rest_fallback_idx == {0}
    notes = [n for n in x._pending_notes
             if n.startswith('HUMAN-CATCH-AXIS-REST-FALLBACK')]
    assert len(notes) == 1 and 'outside the +-150 mm box' in notes[0]


def test_the_fallback_line_is_info_and_names_the_lob():
    """The fallback line reaches the console (INFO, not DEBUG) and carries
    the lob's own ``id N seq M`` when the node sets ``lob_label`` (every lob's
    Schedule is skill 0 of ball 0, so the schedule ids cannot name it)."""
    from jugglebot import skill_node as sn
    line = '12.345 HUMAN-CATCH-AXIS-REST-FALLBACK id 3 seq 2: axis rest'
    assert sn._tick_line_is_evidence(line)
    assert not sn._tick_line_is_evidence('12.345 DISPATCH skill 0 CATCH')
    sch = sc.compile_human_catch(EDGE_AIM, V, T_NOW + 0.9, T_NOW,
                                 g.DISPATCH_LOOKAHEAD_S, fixed_tilt=TILT8,
                                 axis_rest=True)
    x = ex.SkillExecutor(sch, lambda *a, **k: None)
    x.lob_label = 'id 7 seq 4'
    sk = sch.skills[0]
    x._catch_rest_mm(sk, sk.landing_prior, 0)
    notes = [n for n in x._pending_notes
             if n.startswith('HUMAN-CATCH-AXIS-REST-FALLBACK')]
    assert len(notes) == 1
    assert notes[0].startswith('HUMAN-CATCH-AXIS-REST-FALLBACK id 7 seq 4:')
