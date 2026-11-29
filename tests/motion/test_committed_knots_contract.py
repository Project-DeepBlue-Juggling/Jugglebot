"""I-WIRE-8 (proposed): no install changes a committed Knot of a published frame.

A Setpoint frame carries ``FRAME_KNOTS`` Knots from its stamp and declares the
first ``COMMITTED_KNOTS`` (C) committed: FW 54 plays them through a late
successor and accepts that successor WITHOUT a continuity test while it is
inside the committed cover, so a committed Knot an install changed is played
and then stepped off (design ``A.1``/``F2``).  The planner's side of the
contract is ``schedule.WIRE_READ_BASE_KNOTS = f(C) = C`` (derivation at the
constant): every install is checked at its own clock ``t`` with
``k > floor((t - t0)/dt) + WIRE_READ_KNOTS`` and may land up to one tick later.

Each test here drives the REAL install path of one install kind at the LATEST
instant its own check still accepts (the worst case the horizon must cover),
then builds, with the REAL emitter, every frame a tick could have published
before the install landed -- ticks at four phases against the plan grid (on-
and off-grid origins), up to one tick of install flight past the check -- from
the stream before and from the stream after the install, and asserts the first
C Knots (leg position and velocity, Hand position and velocity) are equal.
A later frame samples the same stream at the same instant, so equality here IS
"the Knots the stream plays after the install".

Install kinds and where they are checked (``trajectory_node`` callers of
``_install`` / ``install_segment`` / ``bump_record``): a Splice (CATCH into a
THROW), a Catch re-aim (the same CATCH re-solved with a moved Landing), the
handoff (CATCH-with-throw pinned at the head's release), the bump (I-CATCH-5),
a reserved fresh origin (THROW), a rebased fresh REST.  Holds and graceful
stops are node-level: ``tests/ros/test_committed_knots_stops.py``.  The
un-rebased fresh REST is the one designed exception (I-INSTALL-1 + C-HAND-4:
its origin is its dispatch instant, so it rewrites the held rest Knots already
on the wire by at most the onset envelope); it is pinned to that bound here,
not to equality.

Runs at the configured depth per commit and at N/C = 7/4 through the
``tests/conftest.py`` hook (``JUGGLEBOT_TEST_FRAME_DEPTH``), see
``tests/motion/test_emit_lead_derivation.py``.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

import jugglebot.hardware_config as hw
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.skills import bump as bp
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as si
from jugglebot.motion.trajectory import cup_realize as cr
from jugglebot.motion.trajectory.emitter import KnotEmitter
from jugglebot.motion.trajectory.limits import TrajectoryLimits
from jugglebot.motion.trajectory.stream_handoff import StreamHandoff

DT = float(hw.JB_TRAJ_KNOT_DT_S)
C = sc.COMMITTED_KNOTS
L = sc.EMIT_LEAD_KNOTS
W = sc.WIRE_READ_KNOTS
T0_ABS = 100.0
FLIGHT_S = 0.857
LAUNCH_S = 0.4
LAND_VEL = np.array([0.0, 0.0, -FLIGHT_S / 2.0 * 9806.0])
#: Emitter tick phase against the plan grid (0 = on-grid origin).
PHASES = (0.0, 0.3, 0.7, 0.999)
#: Install flight past the check: up to one tick (the "+1" of f(C)).
FLIGHT_MAX = DT * (1.0 - 1e-6)
#: A Splice keeps its seam knot ``k_s`` in value but re-derives its velocity
#: (``unified_cycle._seam_velocity``, I-PLAN-10/11: within the seam baseline,
#: measured <= 3.1 mm/s pose, <= 0.0041 rev/s Hand), so a committed Knot
#: sampled INSIDE the seam span ``(k_s - 1, k_s)`` at an off-grid tick moves by
#: that much: measured 2026-11-29 at C=3, phase 0.999: 0.97 um, 0.26 mm/s,
#: Hand 4e-9 rev.  The tolerances admit that baseline and nothing a solved
#: Knot carries (one Knot of a new Segment past the horizon: see the
#: lowered-horizon run in the logbook, mm and tens of mm/s).
POS_TOL_MM = 0.01
VEL_TOL_MM_S = 1.0
HAND_TOL = 1e-3


def _wire_read() -> int:
    """The horizon the planner runs: ``ex``'s binding (``schedule``'s object)."""
    return ex.WIRE_READ_KNOTS


@pytest.fixture(scope='module')
def geom():
    return StewartGeometry()


@pytest.fixture(scope='module')
def limits():
    return TrajectoryLimits.from_config(hw).with_sitting_limits(
        leg_vel_mmps=300.0, leg_acc_mmps2=5000.0, leg_jerk_mmps3=200000.0,
        hand_acc_rps2=3500.0)


@pytest.fixture(scope='module')
def emitter(geom):
    return KnotEmitter(geom, knot_dt_s=DT, frame_knots=7, committed_knots=C)


@pytest.fixture(scope='module')
def sites():
    return si.columns_sites(100.0)


def _rest_state(cup_mm) -> uc.CycleState:
    cfg = cr.RealizeConfig()
    slider_mm = float(cup_mm[2]) - cfg.cup_z_base_mm
    rev = (slider_mm - cfg.slider_rev_zero_mm) / 1000.0 * cr.HAND_REV_PER_M
    pose = np.array([cup_mm[0], cup_mm[1], cfg.active_z_mm, 0.0, 0.0, 0.0])
    return uc.CycleState.at_rest(pose, rev, cfg)


class _Held:
    """The wire before a fresh origin: the running record's held terminal
    rest (``CyclePlan.state_at`` past its end), i.e. the seed, constant."""

    def __init__(self, seed):
        self._pose = np.asarray(seed.pose, dtype=float).copy()
        self._rev = float(seed.hand_rev)

    def state_at(self, tau):
        return self._pose.copy(), np.zeros(6), np.zeros(6)

    def hand_at(self, tau):
        return self._rev, 0.0

    def hand_accel_at(self, tau):
        return 0.0


def _knots(frame, n):
    legs = [('ext_mm', 'vel_mm_s'), ('cmd_next_mm', 'vel_next_mm_s'),
            ('cmd_next2_mm', 'vel_next2_mm_s')]
    hand = [('hand_rev', 'hand_vel_rps'), ('hand_next_rev', 'hand_next_vel_rps'),
            ('hand_next2_rev', 'hand_next2_vel_rps')]
    out = []
    for j in range(n):
        if j < 3:
            p = np.asarray(frame[legs[j][0]], float)
            v = np.asarray(frame[legs[j][1]], float)
            hp = frame.get(hand[j][0])
            hv = frame.get(hand[j][1])
        else:
            p = np.asarray(frame['cmd_deep_mm'], float)[j - 3]
            v = np.asarray(frame['vel_deep_mm_s'], float)[j - 3]
            hd = frame.get('hand_deep_rev')
            hp = None if hd is None else float(np.asarray(hd)[j - 3])
            hdv = frame.get('hand_deep_vel_rps')
            hv = None if hdv is None else float(np.asarray(hdv)[j - 3])
        out.append((p, v, hp, hv))
    return out


def committed_deviation(emitter, before, after, t_check, *, phases=PHASES,
                        flight=FLIGHT_MAX):
    """Max deviation over the committed Knots of every frame published before
    the install lands, ``before``/``after`` = ``(stream, t0)``.

    Ticks run at ``(m + phase)*dt`` on the plan grid of ``before``'s origin;
    a tick published before landing is any tick ``< t_check + flight``; only
    the last ``FRAME_KNOTS + 1`` such ticks can still reach the install."""
    (s_b, t0_b), (s_a, t0_a) = before, after
    worst = dict(pos=0.0, vel=0.0, hand=0.0, where=None)
    for ph in phases:
        m_last = math.ceil((t_check + flight - t0_b) / DT - ph) - 1
        for m in range(m_last - 8, m_last + 1):
            t_k = t0_b + (m + ph) * DT
            assert t_k < t_check + flight
            stamp = t_k + L * DT
            fb = emitter.frame(s_b, stamp - t0_b, 0)
            fa = emitter.frame(s_a, stamp - t0_a, 0)
            for j, (kb, ka) in enumerate(zip(_knots(fb, C), _knots(fa, C))):
                dp = float(np.max(np.abs(kb[0] - ka[0])))
                dv = float(np.max(np.abs(kb[1] - ka[1])))
                dh = 0.0
                if kb[2] is not None and ka[2] is not None:
                    dh = max(abs(kb[2] - ka[2]), abs(kb[3] - ka[3]))
                if dp > worst['pos'] or dv > worst['vel'] or dh > worst['hand']:
                    worst['where'] = (ph, m - m_last, j)
                worst['pos'] = max(worst['pos'], dp)
                worst['vel'] = max(worst['vel'], dv)
                worst['hand'] = max(worst['hand'], dh)
    return worst


def _assert_untouched(w, kind):
    print('CONTRACT %s C=%d W=%d %r' % (kind, C, _wire_read(), w))
    assert (w['pos'] <= POS_TOL_MM and w['vel'] <= VEL_TOL_MM_S
            and w['hand'] <= HAND_TOL), (
        '%s changed a committed Knot (C=%d, W=%d): %r' % (kind, C, _wire_read(), w))


# ---------------------------------------------------------------------------
# Records
# ---------------------------------------------------------------------------

def _throw_terminal(site, target, t_release_abs):
    return sg.ThrowTerminal(site_mm=site.throw_site_mm(),
                            target_mm=target.catch_site_mm(),
                            flight_s=FLIGHT_S, t_release_s=t_release_abs)


def _catch_terminal(site, t_land_abs, dx_mm=0.0, t_release_abs=None):
    kw = {}
    if t_release_abs is not None:
        kw['then_throw'] = sg.ThrowAfterCatch(
            t_release_s=t_release_abs, site_mm=site.throw_site_mm(),
            target_mm=site.catch_site_mm(), flight_s=FLIGHT_S)
    return sg.CatchTerminal(
        landing_mm=site.catch_site_mm() + np.array([dx_mm, 0.0, 0.0]),
        landing_vel_mm_s=LAND_VEL, t_land_s=t_land_abs,
        rest_site_mm=site.rest_site_mm(), **kw)


@pytest.fixture(scope='module')
def throw_record(limits, geom, sites):
    p1, _p2 = sites
    rec, res, _seg = ex.install_segment(
        None, _rest_state(p1.rest_site_mm()), sg.THROW,
        _throw_terminal(p1, p1, T0_ABS + LAUNCH_S), T0_ABS,
        limits=limits, geom=geom)
    assert res.accepted, res.message
    return rec


def _install_at_cliff(record, kind, terminal, t_now, limits, geom):
    """Install once on time to learn ``k_s``, then again with the check a
    hair before the cliff ``t0 + (k_s - W)*dt``: the latest accepted instant.
    Returns ``(new_record, t_check)``."""
    _r, res, _s = ex.install_segment(record, None, kind, terminal, t_now,
                                     limits=limits, geom=geom)
    assert res.accepted, res.message
    t_check = record.t0_s + (res.splice_k - _wire_read()) * DT - 1e-6
    new, res2, _s = ex.install_segment(record, None, kind, terminal, t_now,
                                       limits=limits, geom=geom,
                                       t_install_s=t_check)
    assert res2.accepted, res2.message
    assert res2.splice_k == res.splice_k
    # one microsecond later is refused: this IS the edge of the rule
    _u, late, _s = ex.install_segment(record, None, kind, terminal, t_now,
                                      limits=limits, geom=geom,
                                      t_install_s=t_check + 2e-6)
    assert late.code == ex.SPLICE_TOO_LATE, late.message
    return new, t_check


# ---------------------------------------------------------------------------
# The contract, per install kind
# ---------------------------------------------------------------------------

def test_a_splice_at_its_cliff_keeps_every_committed_knot(
        throw_record, limits, geom, sites, emitter):
    _p1, p2 = sites
    t_now = T0_ABS + LAUNCH_S
    new, t_check = _install_at_cliff(
        throw_record, sg.CATCH, _catch_terminal(p2, t_now + FLIGHT_S),
        t_now, limits, geom)
    w = committed_deviation(emitter, (throw_record.plan, throw_record.t0_s),
                            (new.plan, new.t0_s), t_check)
    _assert_untouched(w, 'Splice')


def test_a_catch_reaim_at_its_cliff_keeps_every_committed_knot(
        throw_record, limits, geom, sites, emitter):
    """A re-aim re-solves the CATCH on the same head with a moved Landing
    (the resend path is ``install_segment`` again): the same rule, checked
    at its own latest instant."""
    _p1, p2 = sites
    t_now = T0_ABS + LAUNCH_S - 0.1
    new, t_check = _install_at_cliff(
        throw_record, sg.CATCH,
        _catch_terminal(p2, T0_ABS + LAUNCH_S + FLIGHT_S, dx_mm=15.0),
        t_now, limits, geom)
    w = committed_deviation(emitter, (throw_record.plan, throw_record.t0_s),
                            (new.plan, new.t0_s), t_check)
    _assert_untouched(w, 'Catch re-aim')


def test_a_handoff_at_its_cliff_keeps_every_committed_knot(
        throw_record, limits, geom, sites, emitter):
    """The handoff CATCH pins its splice at the head's release knot; the
    latest accepted instant is that knot's cliff."""
    _p1, p2 = sites
    t_release = T0_ABS + LAUNCH_S
    t_land = t_release + FLIGHT_S
    new, t_check = _install_at_cliff(
        throw_record, sg.CATCH,
        _catch_terminal(p2, t_land, t_release_abs=t_land + 0.30),
        t_release - ex.HANDOFF_LEAD_S, limits, geom)
    w = committed_deviation(emitter, (throw_record.plan, throw_record.t0_s),
                            (new.plan, new.t0_s), t_check)
    _assert_untouched(w, 'Handoff')


def test_a_bump_applied_at_its_latest_instant_keeps_every_committed_knot(
        throw_record, limits, geom, sites, emitter):
    """I-CATCH-5: the bump is zero through ``k_b = k_wire@dispatch + 2`` and
    the node refuses an apply with ``k_b <= k_wire@apply``; the latest apply
    is a hair before ``t0 + (k_b - W)*dt``."""
    _p1, p2 = sites
    t_release = T0_ABS + LAUNCH_S
    t_land = t_release + FLIGHT_S
    rec, res, _s = ex.install_segment(
        throw_record, None, sg.CATCH,
        _catch_terminal(p2, t_land, t_release_abs=t_land + 0.30),
        t_release - ex.HANDOFF_LEAD_S, limits=limits, geom=geom)
    assert res.accepted, res.message
    t_c = rec.t0_s + float(rec.meta.catches[0].t_s)
    t_disp = t_c - 0.45
    k_b = int(math.floor((t_disp - rec.t0_s) / DT)) + _wire_read() + 2
    t_apply = rec.t0_s + (k_b - _wire_read()) * DT - 1e-6
    out, _kw = bp.bump_record(rec.plan, rec.meta, rec.t0_s, t_disp,
                              np.array([6.0, 0.0]), t_c, limits, geom,
                              t_apply_s=t_apply)
    assert out.accepted, out.message
    assert out.k_b == k_b
    w = committed_deviation(emitter, (rec.plan, rec.t0_s),
                            (out.plan, rec.t0_s), t_apply)
    _assert_untouched(w, 'Bump')


def test_a_reserved_fresh_throw_at_its_cliff_keeps_every_committed_knot(
        limits, geom, sites, emitter):
    """A reserved fresh origin is the splice rule with ``k_s = 0``: the wire
    streams the held rest until ``t0`` (I-INSTALL-1, StreamHandoff)."""
    p1, _p2 = sites
    seed = _rest_state(p1.rest_site_mm())
    term = _throw_terminal(p1, p1, T0_ABS + 0.9)
    _r, res, _s = ex.install_segment(None, seed, sg.THROW, term, T0_ABS,
                                     limits=limits, geom=geom,
                                     reserve_fresh_lead=True)
    assert res.accepted, res.message
    t0 = res.t0_s
    t_check = t0 - _wire_read() * DT - 1e-6
    new, res2, _s = ex.install_segment(None, seed, sg.THROW, term, T0_ABS,
                                       limits=limits, geom=geom,
                                       reserve_fresh_lead=True,
                                       t_install_s=t_check)
    assert res2.accepted and res2.t0_s == t0, res2.message
    held = _Held(seed)
    view = StreamHandoff(held, t0, new.plan, t0)
    w = committed_deviation(emitter, (held, t0), (view, t0), t_check)
    _assert_untouched(w, 'Fresh-origin THROW')


def _fresh_rest(limits, geom, solve_s):
    seed = _rest_state(np.array([40.0, 0.0, 750.0]))
    term = sg.RestTerminal(rest_site_mm=np.array([0.0, 0.0, 750.0]),
                           t_rest_s=T0_ABS + 0.8)
    t_check = T0_ABS + solve_s
    new, res, _s = ex.install_segment(None, seed, sg.REST, term, T0_ABS,
                                      limits=limits, geom=geom,
                                      t_install_s=t_check)
    assert res.accepted, res.message
    return seed, new, res, t_check


def test_a_rebased_fresh_rest_keeps_every_committed_knot(limits, geom,
                                                         emitter):
    """Past ``FRESH_REST_REBASE_S`` the REST is rebased to
    ``t_inst + WIRE_READ_KNOTS*dt``: past every committed Knot."""
    seed, new, res, t_check = _fresh_rest(limits, geom,
                                          sc.FRESH_REST_REBASE_S + 0.010)
    assert 'REBASED' in res.message
    assert new.t0_s == pytest.approx(t_check + _wire_read() * DT, abs=1e-9)
    held = _Held(seed)
    view = StreamHandoff(held, new.t0_s, new.plan, new.t0_s)
    w = committed_deviation(emitter, (held, new.t0_s), (view, new.t0_s),
                            t_check)
    _assert_untouched(w, 'Rebased fresh REST')


def test_an_unrebased_fresh_rest_rewrites_held_knots_only_inside_its_onset(
        limits, geom, emitter):
    """The designed exception (I-INSTALL-1 + C-HAND-4): a fresh REST solved
    inside ``FRESH_REST_REBASE_S`` keeps its dispatch-instant origin, so it
    rewrites held-rest Knots the wire already carries.  It does so from rest
    (I-PLAN-17: zero rate at knot 0), so the rewrite is bounded by the onset
    envelope at the deepest committed Knot of the last published frame,
    ``delta = FRESH_REST_REBASE_S + (L + C)*dt`` (flight included), never by
    the horizon.  Pinned here so a deeper C shows its price: the Hand bound
    ``_ONSET_KP * a * delta**2`` (0.45 * 5 rev/s^2) is 0.0506 rev at C=3 and
    0.0689 rev at C=4."""
    seed, new, res, t_check = _fresh_rest(limits, geom,
                                          sc.FRESH_REST_REBASE_S - 0.001)
    assert 'REBASED' not in res.message
    assert new.t0_s == T0_ABS
    held = _Held(seed)
    view = StreamHandoff(held, new.t0_s, new.plan, new.t0_s)
    w = committed_deviation(emitter, (held, T0_ABS), (view, T0_ABS), t_check)
    delta = sc.FRESH_REST_REBASE_S + (L + C) * DT
    bound = 0.45 * sc.REST_RETURN_HAND_ACC_LIMIT_RPS2 * delta ** 2
    assert w['hand'] <= bound, (w, bound)
    assert bound == pytest.approx(sc.fresh_rest_rewrite_bound_rev(C))
    from teensy_link import stop_curve as stc
    tol = stc.SCHED_RESUME_TOL_HAND[0]
    print('fresh-REST rewrite at C=%d: measured %.4f rev, bound %.4f rev, firmware Hand resume '
          'tolerance %.3f rev (margin to tolerance %.4f rev)' % (C, w['hand'], bound, tol, tol - w['hand']))
    assert w['hand'] < tol, (w['hand'], tol)


def test_the_fresh_rest_rewrite_envelope_exceeds_the_resume_tolerance_by_design():
    """A DOCUMENTED, ACCEPTED RESIDUAL (owner decision 2026-11-29), pinned so that a change to either
    side forces a re-decision.  The conservative envelope ``_ONSET_KP*a*delta**2`` of an un-rebased
    fresh REST's rewrite of held-rest Knots is 0.0506 rev at C=3 and 0.0689 rev at C=4, OVER the
    firmware Hand RESUME position tolerance (0.05 rev); the MEASURED rewrite (0.035 / 0.046 rev,
    ``test_an_unrebased_fresh_rest_rewrites_held_knots_only_inside_its_onset``) is under it.  Consequence if
    a delivery stall long enough to promote tentative Knots ever coincides with a rewrite over the
    tolerance: the firmware refuses the resume and stops the Hand from rest (travel ~0), the forwarder
    hold keeps it there and the Attempt ends LANE_REFUSED, no Guard latch -- exercised on the twin in
    ``tests/firmware/test_stream_stall_twin.py::test_a_fresh_rest_rewrite_over_the_resume_tolerance_stops_the_hand_from_rest_without_a_latch``.
    Not changed: the rebase threshold, the tolerance, or C.  A deeper C (0.141 rev at C=7) is refused by
    ``generate_config.py``."""
    from teensy_link import stop_curve as stc
    tol = stc.SCHED_RESUME_TOL_HAND[0]
    assert tol == pytest.approx(0.05)
    assert sc.fresh_rest_rewrite_bound_rev(3) == pytest.approx(0.050625, abs=1e-6)
    assert sc.fresh_rest_rewrite_bound_rev(4) == pytest.approx(0.068906, abs=1e-6)
    assert sc.fresh_rest_rewrite_bound_rev(3) > tol and sc.fresh_rest_rewrite_bound_rev(4) > tol
    assert sc.fresh_rest_rewrite_bound_rev(7) > tol          # the guard is not vacuous
