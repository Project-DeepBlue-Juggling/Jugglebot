"""I-EXCH-4: the joined exchange Segment is an UPGRADE spliced onto the
streaming plain Catch, and its install is its own admissibility verdict.

The Sitting of 2026-12-13 (second, branch ``offline/joined-exchange`` at
11632b02) flew the old flow: a ``check_only`` solve of the joined Segment at
the claim, then a SECOND solve at the install, 0.10-0.15 s later. The Catch
from rest has a lead cliff at about 0.50 s, so all 8 lobs below checked OK and
were refused at the install (Hand acc 4810.6 / 4605.9 > 4500 rev/s^2, Leg acc
5330-6070 > 5200 mm/s^2, a closing-speed miss), and the plain fallback,
planned later still, was refused too: nothing moved on any lob. The inputs
are the robot's own, from ``temp/logs/launch_2026-12-13_3.log`` (diagnosis:
scratchpad ``deb7/joined-install.md`` § 2): the aimed Landing xy, the Partner
point frozen at the claim, the lob origin (arrival velocity through
``nominate._joined_lob_vel``), Apex 1.0 m, Dwell 0.70 s, tail 0.40 s, seed at
rest at W, the launch release shape and the Sitting limits.

The new flow, modelled with the measured latency: the plain Catch is
installed at the 0.62 s plan window plus the node's 0.05 s dispatch
look-ahead (planner lead 0.57 s), exactly as stand-still mode; its solve takes
:data:`SOLVE_S` (the robot's p99, 0.125 s); on that same tick the upgrade
asks for the joined Segment as a splice (one solve, also :data:`SOLVE_S`,
checked against the wire by ``install_segment``'s own lateness fence) whose
plan must have margin >= 0 to install.
"""
from __future__ import annotations

import dataclasses
from unittest.mock import patch

import numpy as np
import pytest

from jugglebot.motion.skills import admissible as adm
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as sites_mod
from tests.launch_shape import launch_release_acc_step

W = (-50.0, 0.0)
LIMITS = nom.sitting_limits(600.0, 5200.0, 200000.0, 4500.0)
CFG = sg.SegmentConfig(planner_mode='pose',
                       release_acc_step=launch_release_acc_step())
GEOM = nom._default_geom()
SEED = nom.rest_state(np.array([W[0], W[1], sites_mod.REST_CUP_Z_MM]))
T_LAND = 100.62
PLAN_LEAD_S = 0.62          # human_catch plan_lead_s (owner 2026-11-21)
LOOKAHEAD_S = 0.05          # skill_node._DISPATCH_LOOKAHEAD_S (tick + knot)
SOLVE_S = 0.125             # the robot's check solve, p99 (80-123 ms)
REAIM_FLOOR_S = 0.43        # HumanCatchPolicy.reaim_min_lead_s default

#: id: (aim xy, Partner point at the claim, lob origin xy) -- the 8 lobs
#: refused at the install on 2026-12-13
LOBS = {
    284: ((39, 34), (510, 376), (510, 376)),
    287: ((-25, 112), (465, 408), (420, 440)),
    292: ((-54, 150), (434, 423), (372, 452)),
    294: ((9, 140), (418, 427), (418, 427)),
    299: ((36, 73), (411, 403), (479, 282)),
    303: ((16, 48), (408, 374), (411, 324)),
    306: ((-89, 22), (418, 346), (411, 339)),
    321: ((-107, 150), (511, 445), (517, 467)),
}
#: id: (lead at the check's worker rx, lead at the PLANNED line) on the robot
ROBOT_LEADS = {284: (0.609, 0.475), 287: (0.611, 0.509), 292: (0.609, 0.515),
               294: (0.607, 0.490), 299: (0.607, 0.497), 303: (0.604, 0.508),
               306: (0.622, 0.473), 321: (0.611, 0.515)}


def _lob(lid):
    aim, pp, org = LOBS[lid]
    point = np.array([pp[0], pp[1], 1100.0])
    land = np.array([aim[0], aim[1], sites_mod.CATCH_CUP_Z_MM])
    vel = nom._joined_lob_vel(np.array([org[0], org[1], 1100.0]), aim)
    pt = xc.joined_point_throw(land, T_LAND, point, 1.0, 0.70, W, 0.40)
    return land, vel, pt


def _joined_terminal(land, vel, pt, t_now):
    sk = sc.compile_human_catch(land, vel, T_LAND, t_now - LOOKAHEAD_S,
                                LOOKAHEAD_S, point_throw=pt).skills[0]
    return ex.joined_exchange_terminal(sk, ex.Landing(
        pos_mm=land, vel_mm_s=vel, t_land_abs_s=T_LAND))


class _Emitter:
    """The emitter's install path over a local record (as the sim gate's),
    every solve charged :attr:`solve_s` of wall time against the wire."""

    def __init__(self, solve_s=SOLVE_S, limits=LIMITS):
        self.record = None
        self.solve_s = float(solve_s)
        self.limits = limits
        self.calls = []

    def installer(self, kind, terminal, t_abs_s, *, ball_id):
        rec, res, _seg = ex.install_segment(
            self.record, SEED, kind, terminal, t_abs_s, cfg=CFG,
            limits=self.limits, geom=GEOM, reserve_fresh_lead=True,
            t_install_s=t_abs_s + self.solve_s)
        if res.accepted:
            self.record = rec
        self.calls.append((kind, terminal, float(t_abs_s), res))
        return res


def _plain_streaming(lid, emitter):
    """The new flow's first half: the plain Catch compiled at the plan window
    and installed at its dispatch, as stand-still mode does."""
    land, vel, pt = _lob(lid)
    t_claim = T_LAND - PLAN_LEAD_S
    sched = sc.compile_human_catch(land, vel, T_LAND, t_claim, LOOKAHEAD_S)
    exe = ex.SkillExecutor(sched, emitter.installer)
    # the node's tick lands just after the dispatch instant, never on it
    t_d = float(sched.skills[0].dispatch_s()) + 1e-6
    exe.tick(t_d)
    return exe, pt, t_d


@pytest.mark.parametrize('lid', sorted(LOBS))
def test_the_old_flow_checked_ok_and_was_refused_at_the_install(lid):
    """The Sitting's failure, reproduced: the check (one solve at the lead of
    its worker rx) passes; the same Segment planned one Knot after the
    PLANNED line (the earliest the old flow's second solve could start)
    refuses on a limit. Two solves at two instants were two verdicts."""
    land, vel, pt = _lob(lid)
    lc, lp = ROBOT_LEADS[lid]
    t_chk = T_LAND - lc
    chk = ex.check_segment(None, SEED, ex.CATCH,
                           _joined_terminal(land, vel, pt, t_chk), t_chk,
                           cfg=CFG, limits=LIMITS, geom=GEOM,
                           reserve_fresh_lead=True)
    assert chk.code == 'OK' and chk.margin >= 0.0, chk
    t_inst = T_LAND - (lp - 0.025)
    _rec, res, _seg = ex.install_segment(
        None, SEED, ex.CATCH, _joined_terminal(land, vel, pt, t_inst),
        t_inst, cfg=CFG, limits=LIMITS, geom=GEOM, reserve_fresh_lead=True)
    assert not res.accepted, (lid, res)


@pytest.mark.parametrize('lid', sorted(LOBS))
def test_the_new_flow_installs_the_plain_catch_then_upgrades_it(lid):
    """The same 8 lobs on the new flow, latency charged: the plain Catch
    installs at planner lead 0.57 s (a fresh origin), and the joined
    upgrade, asked the instant its solve returns (lead 0.445 s, above the
    0.43 s floor), splices onto it with ONE solve whose own plan has
    margin >= 0 -- that plan, not a re-solve, is what streams."""
    em = _Emitter()
    exe, pt, t_d = _plain_streaming(lid, em)
    assert len(em.calls) == 1 and em.calls[0][3].accepted, em.calls
    assert em.calls[0][3].splice_k == 0                 # a fresh origin
    plain_record = em.record
    t_up = t_d + SOLVE_S
    assert T_LAND - t_up >= REAIM_FLOOR_S
    up = exe.upgrade_live_catch(t_up, pt, min_lead_s=REAIM_FLOOR_S)
    assert up.accepted, (lid, up.code, up.message)
    assert up.margin >= 0.0
    assert up.result.splice_k > 0                       # a splice, not fresh
    assert em.record is not plain_record
    assert up.terminal.require_margin and up.terminal.then_throw is not None
    assert exe.schedule.skills[0].point_throw is pt
    assert exe.upgrade_rows == {1}


def test_the_installed_plan_is_the_checked_plan():
    """One solve: the margin a ``require_margin`` install reports is the
    margin ``check_segment`` computes for the same inputs at the same instant
    (the planner is deterministic), i.e. the verdict is taken on the plan that
    installs, never on a sibling solve at another lead."""
    land, vel, pt = _lob(303)
    t = T_LAND - 0.57
    term = _joined_terminal(land, vel, pt, t)
    chk = ex.check_segment(None, SEED, ex.CATCH, term, t, cfg=CFG,
                           limits=LIMITS, geom=GEOM, reserve_fresh_lead=True)
    _r, res, _s = ex.install_segment(
        None, SEED, ex.CATCH, dataclasses.replace(term,
                                                     require_margin=True),
        t, cfg=CFG, limits=LIMITS, geom=GEOM, reserve_fresh_lead=True)
    assert res.accepted and chk.code == 'OK'
    assert res.margin == pytest.approx(chk.margin, abs=1e-9)


def test_a_negative_margin_refuses_the_install_and_leaves_the_record():
    """The enforcement point: ``install_segment`` refuses a
    ``require_margin`` plan whose own margin is < 0 with ``MARGIN`` and the
    binding quantity, and returns the record it was given (nothing
    spliced). The margin is forced negative here (``admissible.margin``
    patched) because the refusal is what is under test, not a geometry."""
    em = _Emitter()
    exe, pt, t_d = _plain_streaming(303, em)
    plain = em.record
    with patch.object(adm, 'margin', return_value=-0.05):
        up = exe.upgrade_live_catch(t_d + SOLVE_S, pt,
                                    min_lead_s=REAIM_FLOOR_S)
    assert not up.accepted and up.code == ex.MARGIN
    assert up.margin == pytest.approx(-0.05)
    assert adm.BINDING_TAG in up.message
    _assert_plain_untouched(exe, em, plain)


def _assert_plain_untouched(exe, em, plain):
    """A refused or declined upgrade changed nothing that streams: the same
    record, the plain skill, one result, no upgrade row, the committed
    terminal still the plain one."""
    assert em.record is plain
    assert exe.schedule.skills[0].point_throw is None
    assert len(exe.results) == 1 and not exe.upgrade_rows
    idx, term = exe._committed_catch
    assert term.then_throw is None and not term.require_margin
    assert not exe.attempt_ended


def test_a_late_upgrade_is_refused_by_the_wire_and_the_plain_catch_streams():
    """A real refusal on the install path: an upgrade solve that outruns its
    splice budget (0.30 s here) is refused SPLICE_TOO_LATE by the emitter's
    own lateness fence; the plain Catch streams on unchanged and the lob
    falls back (the node then takes the stand-still Throw back)."""
    em = _Emitter()
    exe, pt, t_d = _plain_streaming(303, em)
    plain = em.record
    em.solve_s = 0.30
    up = exe.upgrade_live_catch(t_d + SOLVE_S, pt, min_lead_s=REAIM_FLOOR_S)
    assert not up.accepted and up.code == ex.SPLICE_TOO_LATE, up
    _assert_plain_untouched(exe, em, plain)


def test_an_upgrade_under_the_reaim_floor_is_declined_before_any_solve():
    """The re-aim floor (0.43 s) bounds the upgrade: later than the latest
    safe splice it is declined, never forced, and no installer call is
    made."""
    em = _Emitter()
    exe, pt, _t_d = _plain_streaming(303, em)
    plain = em.record
    t = T_LAND - (REAIM_FLOOR_S - 0.01)
    up = exe.upgrade_live_catch(t, pt, min_lead_s=REAIM_FLOOR_S)
    assert not up.accepted and up.code == ex.UPGRADE_LEAD, up
    assert len(em.calls) == 1
    _assert_plain_untouched(exe, em, plain)


def test_no_streaming_catch_is_declined():
    """Nothing to splice onto (the plain install was refused): declined by
    name, no installer call."""
    land, vel, pt = _lob(303)
    sched = sc.compile_human_catch(land, vel, T_LAND, T_LAND - PLAN_LEAD_S,
                                   LOOKAHEAD_S)
    calls = []
    exe = ex.SkillExecutor(sched, lambda *a, **k: calls.append(a))
    up = exe.upgrade_live_catch(T_LAND - 0.5, pt, min_lead_s=REAIM_FLOOR_S)
    assert not up.accepted and up.code == ex.UPGRADE_NO_CATCH
    assert not calls


# -- an upgrade asked within 50 ms of the plain install (2026-12-14) ---------

class _GridEmitter(_Emitter):
    """:class:`_Emitter` with the node's fresh-origin grid snap
    (``trajectory_node._snap_t0_to_grid``): the plain Catch's knot 0 is
    ``ceil_grid(t_request) + LEAD_S``, as on the robot."""

    def installer(self, kind, terminal, t_abs_s, *, ball_id):
        if self.record is not None:
            return super().installer(kind, terminal, t_abs_s, ball_id=ball_id)
        rec, res, _seg = ex.install_segment(
            None, SEED, kind, terminal,
            nom._grid_ceil(t_abs_s, nom.JOINED_GAP_STEP_S), cfg=CFG,
            limits=self.limits, geom=GEOM, reserve_fresh_lead=True,
            t_install_s=t_abs_s + self.solve_s)
        if res.accepted:
            self.record = rec
        self.calls.append((kind, terminal, float(t_abs_s), res))
        return res


@pytest.mark.parametrize('lid', [284, 303])
@pytest.mark.parametrize('delta_s', [0.026, 0.0308, 0.0497, 0.050])
def test_the_sitting_upgrades_asked_within_50_ms_of_the_plain_install_splice_at_knot_2(
        lid, delta_s):
    """The Sitting of 2026-12-13 (third): 10 of 40 upgrades were asked
    30.8-49.7 ms after the plain Catch's grid-snapped origin request
    (``delta_s`` = t_upgrade - ceil_grid(t_plain)), which is splice Knot 2,
    and the formerly unconditional first detach-cone bound refused every one
    (``splice knot 2 <= detach knots 2``) although the plain Catch, planned
    from rest, follows no release.  Now each installs at Knot 2 with its own
    margin >= 0, and the plain head (Knots 0..2) streams on unchanged.

    Fail-before, on the same record: stating ``follows_release=True`` on the
    plain record (what every meta read before 2026-12-14) refuses the same
    upgrade REPLAN_WINDOW by the detach bound."""
    em = _GridEmitter()
    exe, pt, t_p = _plain_streaming(lid, em)
    assert em.calls[0][3].accepted and em.calls[0][3].splice_k == 0
    plain = em.record
    assert plain.meta.follows_release is False
    t_up = nom._grid_ceil(t_p, nom.JOINED_GAP_STEP_S) + delta_s
    up = exe.upgrade_live_catch(t_up, pt, min_lead_s=REAIM_FLOOR_S)
    assert up.accepted, (lid, delta_s, up.code, up.message)
    assert up.result.splice_k == 2
    assert up.margin >= 0.0
    for name in ('pose', 'hand_rev'):
        assert np.array_equal(getattr(em.record.plan, name)[:3],
                              getattr(plain.plan, name)[:3])

    em2 = _GridEmitter()
    exe2, pt2, t_p2 = _plain_streaming(lid, em2)
    em2.record = dataclasses.replace(
        em2.record, meta=dataclasses.replace(em2.record.meta,
                                             follows_release=True))
    up2 = exe2.upgrade_live_catch(t_up, pt2, min_lead_s=REAIM_FLOOR_S)
    assert not up2.accepted and up2.code == 'REPLAN_WINDOW', up2.code
    assert 'detach knots' in up2.message


# -- the offline gates charge real time (2026-12-13 gate + nominate) ---------

def test_the_nominate_walk_charges_the_robots_solve_latency_by_default():
    """(a) Zero latency is the false green of 2026-12-13 (one solve at the
    claim's instant): the default must be the robot's measured p99."""
    import inspect
    default = inspect.signature(
        nom.walk_joined_exchange).parameters['solve_latency_s'].default
    assert default == nom.JOINED_SOLVE_LATENCY_S == SOLVE_S
    assert nom.JOINED_SOLVE_LATENCY_S >= 0.10      # the Sitting's 66-123 ms


def _hx():
    point = (W[0] + 650.0 * np.cos(np.radians(33.0)),
             W[1] + 650.0 * np.sin(np.radians(33.0)))
    return xc.ExchangeConfig(joined=True, point_xy_mm=point, point_z_mm=1100.0,
                             bounds=xc.ExchangeBounds(point_max_mm=800.0))


def test_the_nominate_walk_runs_both_steps_at_the_realistic_lead():
    """(b) Each cell is the plain Catch at planner lead 0.57 s, then the
    upgrade asked one solve later (lead 0.445 s, above the 0.43 s floor):
    9 of 9 cells OK, both steps named in the verdict text with the upgrade's
    lead and margin."""
    vs = nom.walk_joined_exchange(_hx(), W, LIMITS, GEOM, CFG)
    assert len(vs) == 9 and all(v.ok for v in vs), [v.line() for v in vs]
    for v in vs:
        assert 'plain Catch OK at planner lead 0.570' in v.message
        assert 'upgrade OK at lead' in v.message, v.message
        assert 'gap sweep 0.025-0.125 s: 5 of 5 OK' in v.message, v.message
        assert 'margin' in v.message and v.margin >= 0.0


def test_the_nominate_walk_sweeps_the_gap_one_knot_to_p99():
    """2026-12-14: the gaps are one Knot up to the p99 latency in one-Knot
    steps (the p99 always last), so with the grid snap the upgrade splices at
    every Knot 1..5 a real solve time gives.  A fixed 0.125 s always spliced
    at Knot 5 and could not see the Knot-2 refusals of the Sitting."""
    assert nom.joined_upgrade_gaps_s() == pytest.approx(
        (0.025, 0.05, 0.075, 0.1, 0.125))
    assert nom.joined_upgrade_gaps_s(0.145)[-1] == pytest.approx(0.145)
    assert len(nom.joined_upgrade_gaps_s(0.145)) == 6
    knots = []
    vs = nom.walk_joined_exchange(_hx(), W, LIMITS, GEOM, CFG,
                                  radii=(), gaps_s=(0.025, 0.05))
    assert len(vs) == 1 and vs[0].ok, vs[0].message
    for gap, k in ((0.025, 1), (0.05, 2)):
        v = nom.walk_joined_exchange(_hx(), W, LIMITS, GEOM, CFG,
                                     radii=(), gaps_s=(gap,))[0]
        assert v.ok and '(splice Knot %d)' % k in v.message, v.message
        knots.append(k)
    assert knots == [1, 2]


def test_the_nominate_walk_refuses_when_the_real_flow_would():
    """A walk the robot's flow cannot pass is refused by name: a solve that
    costs 0.145 s (the plain Catch still installs; the fresh-origin fence
    refuses from about 0.15 s) puts the upgrade ask at lead 0.425 s, under
    the 0.43 s re-aim floor, and every cell reports the decline (never a
    green).  The margin above the floor is about 15 ms at p99 0.125 s."""
    vs = nom.walk_joined_exchange(_hx(), W, LIMITS, GEOM, CFG,
                                  solve_latency_s=0.145)
    assert len(vs) == 9 and not any(v.ok for v in vs)
    assert all('REFUSED UPGRADE-LEAD' in v.message for v in vs), vs[0].message


@pytest.mark.parametrize('lid', sorted(LOBS))
def test_the_old_fresh_origin_flow_with_latency_charged_refuses_the_8_lobs(lid):
    """(c) The regression that closes the false-green class: the OLD flow
    (the joined Segment as a fresh origin) with the check's solve latency
    charged -- the install starts one solve after the claim's dispatch, at
    planner lead 0.57 - 0.125 = 0.445 s -- refuses every one of the Sitting's
    8 lobs, as the robot did; a gate that plans it at the claim's lead with
    zero latency (the 2026-12-13 gate and nominate) passes them."""
    land, vel, pt = _lob(lid)
    t0 = T_LAND - (PLAN_LEAD_S - LOOKAHEAD_S)
    _r, ok, _s = ex.install_segment(
        None, SEED, ex.CATCH, _joined_terminal(land, vel, pt, t0), t0,
        cfg=CFG, limits=LIMITS, geom=GEOM, reserve_fresh_lead=True)
    assert ok.accepted, (lid, 'the zero-latency model passes it', ok)
    t1 = t0 + SOLVE_S
    _r, res, _s = ex.install_segment(
        None, SEED, ex.CATCH, _joined_terminal(land, vel, pt, t1), t1,
        cfg=CFG, limits=LIMITS, geom=GEOM, reserve_fresh_lead=True,
        t_install_s=t1 + SOLVE_S)
    assert not res.accepted, (lid, res)
