"""``motion/skills/executor`` — the one install path and the Orchestrator.

WHAT THESE TESTS DEFEND
-----------------------
``install_segment`` is the only place a skill becomes a plan on the machine, so
its two branches are the whole of R2's continuity story:

* **Fresh origin.**  The previous segment has ENDED — every segment is
  rest-terminal, so the machine is stopped over a seated ball — and the new one
  is planned from that rest with ``t0 = t_now``.  The seed being at rest is what
  makes skipping no solve time sound; a moving seed has no such property.
* **Splice.**  The previous segment is still streaming, so the new window opens
  at a knot the wire has not read, the head is carried bit for bit, and two
  refusals fence it: ``WINDOW_TOO_SHORT`` (no room to plan the event) and
  ``SPLICE_TOO_LATE`` (the solve outran its own splice knot — which, unguarded,
  rewrites trajectory the can-bridge is interpolating at 500 Hz).

``SkillExecutor`` holds no plan at all: it decides WHEN to dispatch, WHAT
terminal describes the skill, when to re-send a refined catch, and when a
refusal ends the attempt.  Those policy tests run against a FAKE installer, so
they cost no solves and assert the policy rather than the planner.

A CATCH may CARRY the next same-site throw (``schedule.ThenThrow``), and its
splice lands on the previous release knot, SNAPS to it and is seeded
post-release — whatever its dispatch instant, which is what lets it dispatch
``HANDOFF_LEAD_S`` early and spend the extra knots on the solve without moving
the seam.  That seam rule is what keeps a thrown ball's detach cone intact, and
it has its own tests below alongside a whole six-throw schedule driven through
the real chain.

The lead IS the solve budget: a splice must still be ``WIRE_READ_KNOTS`` (3)
ahead of the install instant, so a pinned handoff may take ``(8-3)·dt`` =
125 ms and an unpinned splice ``(6-3)·dt`` = 75 ms, against a measured 26–34 ms
(``temp/probes/skills_segment_run2.md``, 2026-09-12).  Both ends of the handoff
budget are tested.

Operating point: the owner's R2 point (2026-09-12, ``brief_common.md``) — apex
0.9 m (``flight_s`` 0.857 s), separation 100 mm, leg 300/5000/200000, hand acc
3500 rev/s².  Solve budget: the module-scoped fixtures keep the policy tests
free (they run against a fake installer); the real solves are the fixtures plus
the end-to-end schedules' installs — (date, command, result) 2026-09-28,
``pytest tests/motion/test_skills_executor.py -q -p no:cacheprovider``,
**133 passed in 3.74 s** (re-measured after the fly-back pre-compensation tests landed).

Unmarked and parallel-safe: pure Python, no filesystem, no ports, no clock
measurement (every "now" below is a number this file chooses).

Plan: ``plans/archived/two-ball-skill-stack.md`` § 2.4 (R2 unit D1).
"""

from __future__ import annotations

import dataclasses
import types

import numpy as np
from types import SimpleNamespace
import pytest

import jugglebot.hardware_config as hw
from jugglebot import ball_possession as bp
from jugglebot.motion import levelling
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import sites as si
from jugglebot.motion.skills.schedule import Schedule, Skill
from jugglebot.motion.trajectory import ballistics_bc
from jugglebot.motion.trajectory import cup_realize as cr
from jugglebot.motion.trajectory import feasibility as feas
from jugglebot.motion.trajectory.limits import TrajectoryLimits

FLIGHT_S = 0.857
#: The apex that flight belongs to — and, since 2026-09-18, the third
#: component of the learner's command every ``y_d`` in this module carries.
APEX_M = sc.apex_m(FLIGHT_S)
LAUNCH_S = 0.4
SEPARATION_MM = 100.0
#: The R5 operating point (plan § 0, catch-high sitting 6, 2026-10-05):
#: apex 0.95 m, dwell 0.27 s, separation 125 mm, leg 350/5000/200000, hand
#: acc 3900 rev/s^2 -- the point the (since retired) committed box was swept at, re-swept there after
#: ``sites.CATCH_CUP_Z_MM`` moved 830 -> 930 mm. A handful of tests below
#: need only a FEASIBLE schedule to exercise executor/learner/attribution
#: logic (not a check of the R2/R3 point itself); those move here rather
#: than loosen any assertion, since the R2 point's final rest-terminal
#: CATCH now refuses LIMIT_JERK at the new catch height (218k at 900 mm,
#: 272k at 930 against the R2 fixture's 200000 cap).
R5_APEX_M = 0.95
R5_DWELL_S = 0.27
R5_SEPARATION_MM = 125.0
#: An arbitrary non-zero wall-clock origin: nothing in the executor may assume
#: the schedule starts at t = 0 (the robot's is the CAN wall clock).
T0_ABS = 100.0
DT = float(hw.JB_TRAJ_KNOT_DT_S)
#: Knots of wire read beyond the committed-depth-3, emit-lead-0 baseline of 3:
#: ``WIRE_READ_KNOTS = COMMITTED_KNOTS + EMIT_LEAD_KNOTS`` (I-WIRE-8 proposed), so it is
#: 1 at C=4 (or at emit lead 1) and 0 at the configured 3/3.  Every expectation below that
#: was written at 3/3 and counts knots off the wire horizon shifts by exactly this.
WIRE_EXTRA_KNOTS = ex.WIRE_READ_KNOTS - 3
#: The ball's arrival speed for a ``FLIGHT_S`` vertical flight.
LAND_VEL = np.array([0.0, 0.0, -FLIGHT_S / 2.0 * 9806.0])


def _fit_landing(*args, **kwargs):
    """``ex.Landing`` with ``from_fit=True``: every landing in this module is
    a CONVERGED ballistic-fit estimate unless a test says otherwise, since
    2026-09-18 only a fitted landing may become a learner row."""
    kwargs.setdefault('from_fit', True)
    return ex.Landing(*args, **kwargs)


@pytest.fixture(scope='module')
def geom():
    return StewartGeometry()


@pytest.fixture(scope='module')
def limits():
    return TrajectoryLimits.from_config(hw).with_sitting_limits(
        leg_vel_mmps=300.0, leg_acc_mmps2=5000.0, leg_jerk_mmps3=200000.0,
        hand_acc_rps2=3500.0)


@pytest.fixture(scope='module')
def sites():
    return si.columns_sites(SEPARATION_MM)


@pytest.fixture(scope='module')
def limits_r5():
    """The R5 operating point's sitting limits (see ``R5_APEX_M`` above)."""
    return TrajectoryLimits.from_config(hw).with_sitting_limits(
        leg_vel_mmps=350.0, leg_acc_mmps2=5000.0, leg_jerk_mmps3=200000.0,
        hand_acc_rps2=float(hw.JB_TRAJ_HAND_ACC_LIMIT_RPS2))


@pytest.fixture(scope='module')
def sites_r5():
    return si.columns_sites(R5_SEPARATION_MM)


def _rest_state(cup_mm, correction=None) -> uc.CycleState:
    cfg = cr.RealizeConfig()
    slider_mm = float(cup_mm[2]) - cfg.cup_z_base_mm
    rev = (slider_mm - cfg.slider_rev_zero_mm) / 1000.0 * cr.HAND_REV_PER_M
    pose = np.array([cup_mm[0], cup_mm[1], cfg.active_z_mm, 0.0, 0.0, 0.0])
    return uc.CycleState.at_rest(pose, rev, cfg,
                                 levelling_correction=correction)


def _throw_terminal(site, target, t_release_abs) -> sg.ThrowTerminal:
    return sg.ThrowTerminal(site_mm=site.throw_site_mm(),
                            target_mm=target.catch_site_mm(),
                            flight_s=FLIGHT_S, t_release_s=t_release_abs)


def _catch_terminal(site, t_land_abs, dx_mm=0.0) -> sg.CatchTerminal:
    return sg.CatchTerminal(
        landing_mm=site.catch_site_mm() + np.array([dx_mm, 0.0, 0.0]),
        landing_vel_mm_s=LAND_VEL, t_land_s=t_land_abs,
        rest_site_mm=site.rest_site_mm())


@pytest.fixture(scope='module')
def throw_record(limits, geom, sites):
    """The first THROW, installed from rest at a fresh origin."""
    p1, _p2 = sites
    return ex.install_segment(
        None, _rest_state(p1.rest_site_mm()), sg.THROW,
        _throw_terminal(p1, p1, T0_ABS + LAUNCH_S), T0_ABS,
        limits=limits, geom=geom)


@pytest.fixture(scope='module')
def spliced_record(throw_record, limits, geom, sites):
    """The CATCH dispatched a transit into the THROW — the splice case."""
    record, _res, _seg = throw_record
    _p1, p2 = sites
    t_now = T0_ABS + LAUNCH_S
    return ex.install_segment(
        record, None, sg.CATCH,
        _catch_terminal(p2, T0_ABS + LAUNCH_S + FLIGHT_S), t_now,
        limits=limits, geom=geom)


# ---------------------------------------------------------------------------
# install_segment — the fresh origin
# ---------------------------------------------------------------------------

def test_the_first_throw_installs_at_a_fresh_origin(throw_record):
    """No record ⇒ ``k_s = 0`` and ``t0 = t_now``: the seed is at rest, so the
    machine is still exactly there when the solve finishes, however long it
    took.  The release lands where the schedule asked, on the plan clock."""
    record, res, seg = throw_record
    assert res.accepted, res.message
    assert res.splice_k == 0
    assert res.t0_s == T0_ABS
    assert record.t0_s == T0_ABS
    assert res.event_t_s == pytest.approx(LAUNCH_S)
    assert record.meta.releases[0].t_s == pytest.approx(LAUNCH_S)
    # Rest-terminal, always: the tail is the probed SETTLE runway.
    assert record.plan.total_duration == pytest.approx(LAUNCH_S + sg.REST_TAIL_S)
    assert np.allclose(record.plan.pose_vel[-1], 0.0, atol=1e-6)
    assert seg.kind == sg.THROW


def test_a_segment_after_the_previous_one_ENDED_starts_fresh_from_its_rest(
        throw_record, limits, geom, sites):
    """Past ``t0 + duration`` the machine is holding the plan's terminal rest,
    so the next skill is planned FROM that rest (no ``seed_rest`` needed) at a
    fresh origin — not spliced onto a plan that has already run out."""
    record, _res, _seg = throw_record
    p1, _p2 = sites
    t_now = record.end_s + 0.01
    new_record, res, _seg2 = ex.install_segment(
        record, None, sg.REST,
        sg.RestTerminal(rest_site_mm=p1.rest_site_mm(), t_rest_s=t_now + 0.5),
        t_now, limits=limits, geom=geom)
    assert res.accepted, res.message
    assert res.splice_k == 0
    assert res.t0_s == pytest.approx(t_now)
    # The seed IS the old plan's terminal knot, so the new plan opens there.
    assert np.allclose(new_record.plan.pose[0], record.plan.pose[-1], atol=1e-9)
    assert float(new_record.plan.hand_rev[0]) == pytest.approx(
        float(record.plan.hand_rev[-1]), abs=1e-9)


# ---------------------------------------------------------------------------
# install_segment — the splice
# ---------------------------------------------------------------------------

def test_a_catch_during_the_throw_splices_at_the_first_knot_past_the_lead(
        throw_record, spliced_record):
    """``k_s`` is the first knot at least ``lead_s`` ahead of now, the record's
    ORIGIN does not move, and the head below the splice is bit-identical to what
    the emitter has already sent."""
    old, _r0, _s0 = throw_record
    new, res, seg = spliced_record
    tau = (T0_ABS + LAUNCH_S) - old.t0_s
    want_k = uc.splice_knot(old.meta, tau, ex.LEAD_S)

    assert res.accepted, res.message
    # 25 at 3/3; LEAD_S = (WIRE_READ_KNOTS + SOLVE_BUDGET_KNOTS)*dt is one knot longer
    # per knot of wire read (emit lead OR committed depth), so the first knot past
    # it moves with it: 25 + (WIRE_READ_KNOTS - 3).  A planner whose lead did not
    # follow the wire horizon would splice at 25 and be refused SPLICE_TOO_LATE.
    assert res.splice_k == want_k == 25 + WIRE_EXTRA_KNOTS
    assert res.t0_s == old.t0_s          # the origin never moves on a splice
    assert new.t0_s == old.t0_s
    k = res.splice_k
    assert np.array_equal(new.plan.pose[:k + 1], old.plan.pose[:k + 1])
    # Velocities are bit-identical BELOW the seam only (R4, 2026-09-23): the
    # seam knot's commanded velocity is re-derived from the JOINED series by
    # `unified_cycle._concat_plans` (a truncated head's own derivative at k_s
    # was taken against a neighbour belonging to the discarded tail -- 59 k
    # mm/s^3 of stale leg jerk at a 250 mm hop seam, measured), and knot k_s
    # has not been read by the wire by construction (`SPLICE_TOO_LATE`).
    assert np.array_equal(new.plan.pose_vel[:k], old.plan.pose_vel[:k])
    assert np.array_equal(new.plan.hand_rev[:k + 1], old.plan.hand_rev[:k + 1])
    # The hand's seam velocity is re-derived with the pose's (same fix, all
    # seven channels) -- bit-identical below the seam only.
    assert np.array_equal(new.plan.hand_vel_rps[:k], old.plan.hand_vel_rps[:k])
    assert new.meta.kind == uc.SPLICED
    # The touch-down is on the NEW record's plan clock, and the schedule's
    # absolute instant reads back off it.
    assert new.t0_s + res.event_t_s == pytest.approx(
        T0_ABS + LAUNCH_S + FLIGHT_S, abs=0.5 * DT)
    # The segment's knot 0 IS the head's knot k_s, on all seven channels.
    assert np.max(np.abs(seg.plan.pose[0] - old.plan.pose[k])) < 1e-9
    assert abs(float(seg.plan.hand_rev[0])
               - float(old.plan.hand_rev[k])) < 1e-9


def test_the_spliced_meta_keeps_the_HEADS_levelling_frame(limits, geom, sites):
    """Row E8 / I-LEVEL-2: a plan the emitter is streaming keeps the gravity
    frame it was BUILT in.  A re-level landing between the install and this
    splice must not re-frame it — the whole correction would arrive as a step on
    one 25 ms knot (11.7 mrad ⇒ ~1.8 mm of cup lever through the 744.3 mm arm),
    which ``_joined_correction`` refuses by identity rather than by millimetres.
    """
    p1, p2 = sites
    correction = levelling.correction_from_offset(0.001, -0.0008)
    record, res, _seg = ex.install_segment(
        None, _rest_state(p1.rest_site_mm(), correction), sg.THROW,
        _throw_terminal(p1, p1, T0_ABS + LAUNCH_S), T0_ABS,
        limits=limits, geom=geom)
    assert res.accepted, res.message
    assert record.meta.levelling_correction is not None

    new, res2, _seg2 = ex.install_segment(
        record, None, sg.CATCH,
        _catch_terminal(p2, T0_ABS + LAUNCH_S + FLIGHT_S),
        T0_ABS + LAUNCH_S, limits=limits, geom=geom)
    assert res2.accepted, res2.message
    assert np.array_equal(new.meta.levelling_correction, correction)


def test_a_splice_that_finishes_behind_the_wire_is_refused(throw_record,
                                                            limits, geom,
                                                            sites):
    """``SPLICE_TOO_LATE``: the solve ran long enough that the can-bridge has
    already read past ``k_s``.  Installing anyway would rewrite knots the Teensy
    is interpolating — a step command on six legs, invisible to every gate.

    The lateness is injected through ``t_install_s`` rather than by slowing a
    solve down, so the test measures the RULE and never the box's load.
    """
    record, _res, _seg = throw_record
    _p1, p2 = sites
    t_now = T0_ABS + LAUNCH_S
    unchanged, res, seg = ex.install_segment(
        record, None, sg.CATCH,
        _catch_terminal(p2, T0_ABS + LAUNCH_S + FLIGHT_S), t_now,
        limits=limits, geom=geom,
        t_install_s=t_now + (ex.LEAD_KNOTS - ex.WIRE_READ_KNOTS) * DT + 1e-6)
    assert not res.accepted
    assert res.code == ex.SPLICE_TOO_LATE
    assert res.splice_k == -1
    assert seg is None
    assert unchanged is record          # the live plan is left alone
    assert 'wire has read to knot' in res.message


def test_a_window_too_short_to_plan_is_refused_before_the_solve(throw_record,
                                                                limits, geom,
                                                                sites):
    """``WINDOW_TOO_SHORT``: fewer than four knots from the splice to the
    touch-down.  ``validate_cycle``'s per-knot passes need a handful of knots to
    measure a jerk or a hand span at all, so there is no trajectory to refuse —
    only a window that is not one."""
    record, _res, _seg = throw_record
    _p1, p2 = sites
    t_now = T0_ABS + LAUNCH_S
    unchanged, res, seg = ex.install_segment(
        record, None, sg.CATCH, _catch_terminal(p2, t_now + 0.12), t_now,
        limits=limits, geom=geom)
    assert not res.accepted
    assert res.code == ex.WINDOW_TOO_SHORT
    assert res.plan_wall_s == 0.0       # nothing was solved
    assert seg is None
    assert unchanged is record


def test_a_planner_refusal_becomes_a_result_and_never_an_exception(limits, geom,
                                                                   sites):
    """Nothing escapes this function but a programming error: a caller that has
    to branch on an exception type is a caller that will one day forget to."""
    p1, _p2 = sites
    # A 0.05 s launch to a 0.857 s flight is far outside the leg envelope.
    _rec, res, seg = ex.install_segment(
        None, _rest_state(p1.rest_site_mm()), sg.THROW,
        _throw_terminal(p1, p1, T0_ABS + 0.05), T0_ABS,
        limits=limits, geom=geom)
    assert not res.accepted and seg is None
    assert res.code and res.code != 'OK'


# ---------------------------------------------------------------------------
# install_segment — the ring's handoff: a splice that lands on a release
# ---------------------------------------------------------------------------

def _catch_throw_terminal(site, t_land_abs, t_release_abs) -> sg.CatchTerminal:
    return sg.CatchTerminal(
        landing_mm=site.catch_site_mm(), landing_vel_mm_s=LAND_VEL,
        t_land_s=t_land_abs, rest_site_mm=site.rest_site_mm(),
        then_throw=sg.ThrowAfterCatch(
            t_release_s=t_release_abs, site_mm=site.throw_site_mm(),
            target_mm=site.catch_site_mm(), flight_s=FLIGHT_S))


@pytest.fixture(scope='module')
def handoff_record(throw_record, limits, geom, sites):
    """A CATCH-with-throw dispatched at ``t_release - lead`` — the instant
    ``compile_columns`` schedules it at, so the splice lands on the release."""
    record, _res, _seg = throw_record
    _p1, p2 = sites
    t_release = T0_ABS + LAUNCH_S
    t_land = t_release + FLIGHT_S
    return ex.install_segment(
        record, None, sg.CATCH,
        _catch_throw_terminal(p2, t_land, t_land + 0.30),
        t_release - ex.LEAD_S, limits=limits, geom=geom)


def test_a_handoff_splice_snaps_to_the_release_and_is_seeded_post_release(
        throw_record, handoff_record):
    """THE seam rule this rung turns on.

    A catch-with-throw dispatches at ``t_release - lead``, so its splice knot
    IS the release knot (or one of the ``n_detach`` after it).  Splicing inside
    that cone with a mid-carry seed re-solves the knots whose acceleration
    DIRECTION the QP pinned against the ball's take-off axis — 1.126 m/s² of
    off-axis specific force against an original 4.4e-16, a lateral shove
    delivered to a ball already off the lip, and ``validate_cycle`` cannot see
    it because what is left is a perfectly smooth track.  So the splice snaps
    back to the release knot and the segment is seeded POST-RELEASE, carrying
    the cone itself.
    """
    old, _r0, _s0 = throw_record
    new, res, seg = handoff_record
    dt = float(old.plan.dt)
    k_rel = int(round(float(old.meta.releases[0].t_s) / dt))

    assert res.accepted, res.message
    assert res.splice_k == k_rel
    assert res.seeded_post_release is True
    # The seed's cup acceleration is the release mark's post-release value —
    # g EXACTLY for a continuous release (the free-fall equality it ended on),
    # the stepped brake seed (C-HAND-5) otherwise — not a mid-carry
    # acceleration read off the plan.
    brake = old.meta.releases[0].brake_accel_mm_s2
    assert np.allclose(seg.meta.cup_plan.acc[0] * 1000.0,
                       uc._G_MM_S2 if brake is None else brake, atol=1e-9)
    # The head keeps the release mark AT the seam: the ball that just left the
    # cup is still recorded as thrown, and the head is bit-identical.
    assert np.array_equal(new.plan.pose[:k_rel + 1], old.plan.pose[:k_rel + 1])
    assert any(abs(float(m.t_s) - k_rel * dt) < 0.5 * dt
               for m in new.meta.releases)
    # ...and the carried throw is a SECOND release, later on the joint clock.
    assert len(new.meta.releases) == 2
    assert new.meta.releases[-1].t_s > new.meta.releases[0].t_s
    # One window, two events: the touch-down is the segment's `event_t_s`.
    assert new.t0_s + res.event_t_s == pytest.approx(
        T0_ABS + LAUNCH_S + FLIGHT_S, abs=1.5 * DT)
    assert seg.release_t_s is not None


def test_an_ordinary_splice_reports_no_post_release_seeding(spliced_record):
    """A standalone CATCH spliced mid-carry is seeded by ``state_at_knot`` —
    no ball leaves the cup there, so the window carries no detach cone."""
    _new, res, _seg = spliced_record
    assert res.accepted and res.seeded_post_release is False


@pytest.fixture(scope='module')
def early_handoff_record(throw_record, limits, geom, sites):
    """The SAME catch-with-throw, dispatched a full ``HANDOFF_LEAD_S`` early —
    two knots before the on-lead dispatch ``handoff_record`` uses."""
    record, _res, _seg = throw_record
    _p1, p2 = sites
    t_release = T0_ABS + LAUNCH_S
    t_land = t_release + FLIGHT_S
    return ex.install_segment(
        record, None, sg.CATCH,
        _catch_throw_terminal(p2, t_land, t_land + 0.30),
        t_release - ex.HANDOFF_LEAD_S, limits=limits, geom=geom)


def test_an_early_dispatch_still_splices_at_the_release(
        throw_record, handoff_record, early_handoff_record):
    """Decision 2 of the splice-lead unit: a segment that FOLLOWS a release
    splices AT that release whatever its dispatch instant.

    Dispatching early is how a skill buys solve time
    (``schedule.HANDOFF_LEAD_S``), and it is only safe because the seam does
    not move with it.  Under the old rule — snap only inside
    ``k_rel <= k_s <= k_rel + n_detach`` — this dispatch produced ``k_s`` TWO
    knots BEFORE the release, which no guard refuses and which cuts the head
    below the throw: the new window would re-solve the release with a mid-carry
    seed and shove the ball off the lip (1.126 m/s² of off-axis specific force
    against an original 4.4e-16), leaving a perfectly smooth track the gate
    cannot fault.  So the splice knot is pinned by the HEAD's release, and
    dispatch jitter cannot move it either.
    """
    old, _r0, _s0 = throw_record
    _on_lead_rec, on_lead, _s1 = handoff_record
    new, res, seg = early_handoff_record
    dt = float(old.plan.dt)
    k_rel = int(round(float(old.meta.releases[0].t_s) / dt))

    assert res.accepted, res.message
    # Two knots earlier on the clock, the SAME knot on the plan.
    assert res.splice_k == k_rel == on_lead.splice_k
    assert res.seeded_post_release is True
    assert np.array_equal(new.plan.pose[:k_rel + 1], old.plan.pose[:k_rel + 1])
    # The window to the touch-down is the head's, not the dispatch's: the early
    # dispatch neither lengthens nor shortens what the QP plans over.
    assert seg.event_t_s == pytest.approx(
        T0_ABS + LAUNCH_S + FLIGHT_S - (T0_ABS + k_rel * dt), abs=1e-9)


def test_the_handoff_budget_is_the_lead_less_the_wire_read_and_the_knot_past_it_refuses(
        throw_record, limits, geom, sites):
    """The lead IS the solve budget, and this is where it runs out.

    A handoff dispatches ``HANDOFF_LEAD_KNOTS`` (17 since P1a, 2026-10; 13
    from 2026-10-14; 11 before) ahead of a splice knot the head pins, and the
    wire has read ``WIRE_READ_KNOTS`` (3) past the install instant, so the
    solve may take ``(17 - 3)·dt`` = 350 ms.  The measured solve is 26–34 ms on the idle
    Jetson (``temp/probes/skills_segment_run2.md``, 2026-09-12) and 40–134 ms
    under sitting load (2026-09-18, n = 51, p95 113 ms); accepted handoff
    installs on 2026-10-14 reached 223-231 ms dispatch-to-install, which is
    what moved the budget from 200 ms — 340 ms now installs; 360 ms is past
    the budget and is refused rather than written under the emitter.  The
    lateness is INJECTED (``t_install_s``), so this measures the rule and never
    the box's load.
    """
    record, _res, _seg = throw_record
    _p1, p2 = sites
    t_release = T0_ABS + LAUNCH_S
    t_land = t_release + FLIGHT_S
    t_now = t_release - ex.HANDOFF_LEAD_S
    budget_s = (ex.HANDOFF_LEAD_KNOTS - ex.WIRE_READ_KNOTS) * DT
    assert budget_s == pytest.approx(0.350)

    def _install(solve_s):
        return ex.install_segment(
            record, None, sg.CATCH,
            _catch_throw_terminal(p2, t_land, t_land + 0.30), t_now,
            limits=limits, geom=geom, t_install_s=t_now + solve_s)

    _rec, ok, seg = _install(0.340)
    assert ok.accepted, ok.message
    assert ok.seeded_post_release is True and seg is not None

    unchanged, late, seg_late = _install(0.360)
    assert not late.accepted
    assert late.code == ex.SPLICE_TOO_LATE
    assert late.splice_k == -1 and seg_late is None
    assert unchanged is record
    assert 'budget 0.350 s' in late.message


# ---------------------------------------------------------------------------
# The whole columns schedule, through the real chain
# ---------------------------------------------------------------------------

def test_a_six_throw_columns_schedule_installs_end_to_end(limits_r5, geom):
    """The acceptance shape, offline: ``compile_columns`` -> ``SkillExecutor``
    -> ``install_segment``, a perfect analytic tracker, no plant.

    Every install is accepted, every peak stays inside the sitting limits, and
    the machine ends at rest.  Moved to the R5 operating point 2026-10-05 (the
    R2 point's final rest-terminal CATCH refuses LIMIT_JERK once
    ``sites.CATCH_CUP_Z_MM`` moves 830 -> 930 mm): (date, command, result)
    2026-10-05, ``pytest tests/motion/test_skills_executor.py::test_a_six_throw_columns_schedule_installs_end_to_end -q``:
    8 installs, peaks 288 mm/s / 4194 mm/s² / 156387 mm/s³ / 3655 rev/s²
    against 350 / 5000 / 200000 / 3900 (the R5 point's sitting limits).
    ``plan_wall_s`` is not pinned here (load-dependent under xdist -- see the
    note below the install loop); an unloaded probe of this exact schedule
    measured a worst install at 183 ms.
    """
    sites = si.columns_sites(R5_SEPARATION_MM)
    sched = sc.compile_columns(
        sc.Pattern(sites=sites, apex_m=R5_APEX_M, dwell_s=R5_DWELL_S,
                  n_throws=6), T0_ABS)
    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = {}
    for sk in sched.skills:
        if sk.kind == sg.CATCH:
            landings.setdefault(sk.ball_id, []).append(_fit_landing(
                pos_mm=sk.site.catch_site_mm(), vel_mm_s=arrival.copy(),
                t_land_abs_s=float(sk.t_abs_s)))
    clock = {'t': T0_ABS - 1.0}

    def tracker(ball_id):
        for land in landings.get(ball_id, ()):
            if land.t_land_abs_s > clock['t'] - 0.05:
                return land
        return None

    state = {'record': None}
    walls, peaks, snapped = [], [], []

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = (_rest_state(sites[0].rest_site_mm()) if rec is None else None)
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r5, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        state['record'] = new_rec
        walls.append(res.plan_wall_s)
        snapped.append(res.seeded_post_release)
        r = new_rec.meta.report
        peaks.append((r.peak_leg_vel_mmps, r.peak_leg_acc_mmps2,
                      r.peak_leg_jerk_mmps3, r.peak_hand_acc_rps2))
        return res

    execu = ex.SkillExecutor(sched, installer, tracker=tracker)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 0.5
    t = clock['t']
    # A tenth of a knot: the dispatch instants are not on the knot grid, and a
    # splice's whole wire margin is ONE knot, so a coarser poll would spend it
    # on this loop's own sampling rather than on the solve.
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += DT / 10.0

    assert not execu.attempt_ended, execu.end_code
    assert len(walls) == len(sched.skills) == 8
    # The launch THROW is a fresh origin.  EVERY catch snaps to the previous
    # release — the standalone last one too, because its window is the transit
    # as well, so the ball it is catching was thrown at exactly its splice.
    # Only the REST, dispatched a tail after the last touch-down, does not.
    assert snapped == [False] + [True] * 6 + [False]
    worst = np.max(np.array(peaks), axis=0)
    assert worst[0] <= limits_r5.leg_vel_mmps
    assert worst[1] <= limits_r5.leg_acc_mmps2
    assert worst[2] <= limits_r5.leg_jerk_mmps3
    assert worst[3] <= limits_r5.hand_acc_limit_rps2
    # ``plan_wall_s`` is RECORDED (in this test's docstring), never asserted:
    # this file runs under xdist, and a solve on a loaded box inflates ~100x
    # (3.58 s observed 2026-09-12 against a competing suite — the thread-pool
    # starvation shape ``CycleMeta.stage_wall_s`` documents).  The per-cycle
    # wall-clock budget has its own ``serial``-marked home in
    # ``tests/motion/test_unified_cycle_budget.py``; a second copy here would
    # only be a load flake.
    assert all(w > 0.0 for w in walls)
    record = state['record']
    assert np.allclose(record.plan.pose_vel[-1], 0.0, atol=1e-6)


# ---------------------------------------------------------------------------
# R3/R4 — compile_one_ball through the real chain (leg 300/5000/150000, hand 3500 —
# the R3 build note's operating point, NOT the R2 fixture's 200000 jerk cap)
# ---------------------------------------------------------------------------

@pytest.fixture(scope='module')
def limits_r3():
    return TrajectoryLimits.from_config(hw).with_sitting_limits(
        leg_vel_mmps=300.0, leg_acc_mmps2=5000.0, leg_jerk_mmps3=150000.0,
        hand_acc_rps2=3500.0)


def test_self_toss_opening_rest_then_throw_0_installs_as_a_fresh_origin(
        limits_r3, geom):
    """The whole reason ``compile_one_ball`` places THROW 0 where it does
    (plan § 0 / R3 build note): the opening REST installs (fresh, ``record`` is
    ``None``), and THROW 0 — dispatched only once that REST's own plan has
    ended — installs FRESH too (``splice_k == 0``), never a splice onto a plan
    still mid-settle."""
    site = si.columns_sites(SEPARATION_MM)[0]
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=(site,), apex_m=0.9, dwell_s=0.30, n_throws=1),
        t0_abs_s=T0_ABS)
    rest0, throw0 = sched.skills[0], sched.skills[1]
    assert rest0.kind == sg.REST and throw0.kind == sg.THROW

    rest_terminal = sg.RestTerminal(rest_site_mm=site.rest_site_mm(),
                                    t_rest_s=rest0.t_abs_s)
    record, res_rest, _seg = ex.install_segment(
        None, _rest_state(site.rest_site_mm()), sg.REST, rest_terminal,
        rest0.dispatch_s(), limits=limits_r3, geom=geom)
    assert res_rest.accepted, res_rest.message
    assert res_rest.splice_k == 0
    assert record.end_s == pytest.approx(rest0.t_abs_s)

    throw_terminal = sg.ThrowTerminal(
        site_mm=site.throw_site_mm(), target_mm=site.catch_site_mm(),
        flight_s=sched.flight_s, t_release_s=throw0.t_abs_s)
    _record2, res_throw, _seg2 = ex.install_segment(
        record, None, sg.THROW, throw_terminal, throw0.dispatch_s(),
        limits=limits_r3, geom=geom)
    assert res_throw.accepted, res_throw.message
    assert res_throw.splice_k == 0          # fresh, never a splice


def test_the_opening_rest_installs_from_the_activate_park_at_150k_jerk(
        limits_r3, geom):
    """R3-h1 (2026-09-13): the PREVIOUS test seeds from the rest site itself,
    which is a near-zero move and never exercised the real opening move.  The
    real seed is the centred ACTIVATE park (hand 0 rev, platform xy (0, 0)) --
    ``tests/hardware/skills_plan_bench.py --rehearse --pattern self-toss``
    found THIS exact move (through ``install_segment``, a fresh REST from the
    park to P1's rest site, window = :data:`sc.FLOOR_LIFT_S`) refusing
    ``LIMIT_JERK`` at 177 241 mm/s³ against the R3 session's 150 000 with the
    old 1.0 s window (205 051 at 1.2 s, a non-monotonic solver artifact) --
    CLEAN at 1.5 s, the fix this unit lands (``tests/hardware/
    session_skills_r3.md`` Finding A's own table; this test pins the same
    numbers so a regression here fails in CI, not only in a rehearsal)."""
    site = si.columns_sites(SEPARATION_MM)[0]
    park = uc.CycleState.at_rest(
        np.array([0.0, 0.0, float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM), 0.0, 0.0, 0.0]),
        float(hw.JB_OP_HAND_ACTIVATE_POSITION_REV), cr.RealizeConfig())

    rest_terminal = sg.RestTerminal(rest_site_mm=site.rest_site_mm(),
                                    t_rest_s=sc.FLOOR_LIFT_S)
    _record, res_rest, _seg = ex.install_segment(
        None, park, sg.REST, rest_terminal, 0.0,
        limits=limits_r3, geom=geom)
    assert res_rest.accepted, res_rest.message


def test_a_four_throw_self_toss_schedule_installs_end_to_end_at_a_ros_epoch(
        limits_r3, geom):
    """Mirrors ``test_a_six_throw_columns_schedule_installs_end_to_end``: the
    whole ``compile_one_ball`` -> ``SkillExecutor`` -> ``install_segment``
    chain, offline, with a perfect analytic tracker — but at a ROS-epoch t0
    (the magnitude that broke ``compile_columns`` before the 2026-09-13 fix),
    since this compiler carries the exact same 1e-9 s comparisons.
    """
    site = si.columns_sites(SEPARATION_MM)[0]
    t0 = 1789263419.5
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=(site,), apex_m=0.9, dwell_s=0.30, n_throws=4),
        t0_abs_s=t0)
    assert len(sched.skills) == 4 + 3
    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = [_fit_landing(pos_mm=sk.site.catch_site_mm(), vel_mm_s=arrival.copy(),
                           t_land_abs_s=float(sk.t_abs_s))
               for sk in sched.skills if sk.kind == sg.CATCH]
    clock = {'t': t0 - sc.FLOOR_LIFT_S - 1.0}

    def tracker(ball_id):
        for land in landings:
            if land.t_land_abs_s > clock['t'] - 0.05:
                return land
        return None

    state = {'record': None}
    walls, snapped = [], []

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = _rest_state(site.rest_site_mm()) if rec is None else None
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r3, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        state['record'] = new_rec
        walls.append(res.plan_wall_s)
        snapped.append(res.seeded_post_release)
        return res

    execu = ex.SkillExecutor(sched, installer, tracker=tracker)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 0.5
    t = clock['t']
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += DT / 10.0

    assert not execu.attempt_ended, execu.end_code
    assert len(walls) == len(sched.skills) == 7
    # The opening REST and the launch THROW are both fresh; every CATCH snaps
    # to the previous release (the standalone last one too — its window is
    # still the full flight, so the ball it is catching left the cup at
    # exactly its splice); the closing REST does not.
    assert snapped == [False, False] + [True] * 4 + [False]
    record = state['record']
    assert np.allclose(record.plan.pose_vel[-1], 0.0, atol=1e-6)


def test_the_chain_this_schedule_installs_is_hand_C2_through_validate_cycle(
        limits_r3, geom):
    """C2FF spec (2026-09-14), scratchpad probe_hand_c2.md: install_segment
    seeds the cup acceleration exactly at every splice, so the REAL chain a
    self-toss schedule installs — the same one the test above builds — should
    never trip the new ``HAND_LIMIT_C2`` gate.  The probe measured this by
    hand (raw Hermite math, <= 8.544e-09 rev/s^2 over the 0.9 m / 4-throw
    chain's 206 interior knots); this test exercises the SAME chain through
    the REAL ``install_segment`` path and the REAL ``validate_cycle`` gate
    function, end to end, as a standing regression check rather than a one-off
    measurement.
    """
    site = si.columns_sites(SEPARATION_MM)[0]
    t0 = 1789263419.5
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=(site,), apex_m=0.9, dwell_s=0.30, n_throws=4),
        t0_abs_s=t0)
    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = [_fit_landing(pos_mm=sk.site.catch_site_mm(), vel_mm_s=arrival.copy(),
                           t_land_abs_s=float(sk.t_abs_s))
               for sk in sched.skills if sk.kind == sg.CATCH]
    clock = {'t': t0 - sc.FLOOR_LIFT_S - 1.0}

    def tracker(ball_id):
        for land in landings:
            if land.t_land_abs_s > clock['t'] - 0.05:
                return land
        return None

    state = {'record': None}

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = _rest_state(site.rest_site_mm()) if rec is None else None
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r3, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        state['record'] = new_rec
        return res

    execu = ex.SkillExecutor(sched, installer, tracker=tracker)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 0.5
    t = clock['t']
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += DT / 10.0
    assert not execu.attempt_ended, execu.end_code

    report = feas.validate_cycle(state['record'].plan, limits_r3, geom)
    assert report.code != feas.HAND_LIMIT_C2, report.reasons
    # The probe's measured noise floor is ~8.5e-9 rev/s^2; 1e-6 is a loose
    # regression bound (still ~4 orders of magnitude below the gate's own
    # tolerance) so this test does not become a second copy of the probe's
    # float-noise measurement.
    assert report.peak_hand_c2_rps2 < 1e-6, report.peak_hand_c2_rps2


def test_a_four_throw_self_toss_schedule_installs_end_to_end_with_a_tracker_gated_on_release(
        limits_r3, geom):
    """R3-h1 (2026-09-13): the PREVIOUS test's tracker answers a landing
    before the ball carrying it is ever released — an unrealistic tracker
    that hid a defect this file's history fixed in two steps.
    ``sim/skills_gate.py --learn`` first measured every self-toss attempt
    producing exactly ONE throw before ending ``NO_LANDING``: every
    catch-with-throw dispatched ``HANDOFF_LEAD_S`` BEFORE its own ball's
    release, so a tracker that only knows a ball once it has actually flown
    returned nothing at that instant (R3-h1's "wait for landing" fix). R3-l
    then found that waiting itself was the wrong policy for a catch-with-
    throw — see :data:`ex.CATCH_DEADLINE_WINDOW_S`'s docstring — and replaced
    it with dispatch at the SCHEDULED instant, aimed at the predicted
    landing; this test's tracker (below) is now mostly moot for the
    catch-with-throw skills (they dispatch before it has anything) and still
    exercises the real "wait" path for the schedule's one STANDALONE catch.

    This tracker is gated on release: it returns a ball's landing only once
    ``t_now >= its own release + 0.05 s`` — nothing before, exactly the
    physical case. Still asserts what it always has: the whole schedule
    installs end to end through the real chain."""
    site = si.columns_sites(SEPARATION_MM)[0]
    t0 = 1789263419.5
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=(site,), apex_m=0.9, dwell_s=0.30, n_throws=4),
        t0_abs_s=t0)
    assert len(sched.skills) == 4 + 3

    releases = []
    for sk in sched.skills:
        if sk.kind == sg.THROW:
            releases.append(float(sk.t_abs_s))
        elif sk.kind == sg.CATCH and sk.then_throw is not None:
            releases.append(float(sk.then_throw.t_release_abs_s))
    releases.sort()
    catches = [sk for sk in sched.skills if sk.kind == sg.CATCH]
    assert len(releases) == len(catches) == 4    # one release per catch, paired

    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = [_fit_landing(pos_mm=cat.site.catch_site_mm(),
                           vel_mm_s=arrival.copy(),
                           t_land_abs_s=float(cat.t_abs_s)) for cat in catches]
    landing_by_release = dict(zip(releases, landings))
    clock = {'t': t0 - sc.FLOOR_LIFT_S - 1.0}
    #: Releases the INSTALLER has actually sent (below) — not the schedule's
    #: nominal times.  A release the schedule names but whose skill has not
    #: yet dispatched (e.g. a catch-with-throw still deferred, waiting on
    #: ITS OWN ball's landing) has not happened on the machine either, so a
    #: tracker keyed on the nominal schedule would answer for a ball that has
    #: not left the cup — the same bug this unit fixes, smuggled into the
    #: test double instead of the code under test.
    known = []

    def tracker(ball_id):
        # Only the MOST RECENTLY released ball is ever in flight (one ball,
        # self-toss): falling back to an EARLIER release's (already caught)
        # landing once a newer one exists but has not cleared its own 0.05 s
        # gate would hand a catch the wrong ball's landing entirely.
        if not known:
            return None
        rel_t, land = known[-1]
        return land if clock['t'] >= rel_t + 0.05 else None

    state = {'record': None}
    walls, snapped = [], []

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = _rest_state(site.rest_site_mm()) if rec is None else None
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r3, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        state['record'] = new_rec
        walls.append(res.plan_wall_s)
        snapped.append(res.seeded_post_release)
        rel_t = None
        if kind == sg.THROW:
            rel_t = float(terminal.t_release_s)
        elif kind == sg.CATCH and terminal.then_throw is not None:
            rel_t = float(terminal.then_throw.t_release_s)
        if rel_t is not None:
            known.append((rel_t, landing_by_release[rel_t]))
        return res

    execu = ex.SkillExecutor(sched, installer, tracker=tracker)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 0.5
    t = clock['t']
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += DT / 10.0

    assert not execu.attempt_ended, execu.end_code
    assert len(walls) == len(sched.skills) == 7
    record = state['record']
    assert np.allclose(record.plan.pose_vel[-1], 0.0, atol=1e-6)


# ---------------------------------------------------------------------------
# SkillExecutor — the policy, against a fake installer
# ---------------------------------------------------------------------------

class _FakeInstaller:
    """Records every install call and answers with a scripted verdict."""

    def __init__(self, verdicts=()):
        self.calls = []
        self.verdicts = list(verdicts)

    def __call__(self, kind, terminal, t_now_s, ball_id=None):
        self.calls.append((kind, terminal, t_now_s, ball_id))
        if self.verdicts:
            return self.verdicts.pop(0)
        return ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0)


def _schedule(sites, catch_window_s: float = 0.278,
              catch_ball_id: int = 0) -> Schedule:
    """A THROW then its CATCH then a REST — the smallest schedule with one of
    each, built by hand so the dispatch instants are this file's numbers.

    ``catch_window_s`` defaults to the R2 operating point's transit (also
    :data:`ex.CATCH_DEADLINE_WINDOW_S`, so by default the CATCH's own
    dispatch instant coincides with its NO_LANDING deadline — exactly the
    "refuse at once" case).  A caller testing genuine deferral passes a
    larger window so the dispatch instant precedes the deadline and there is
    room for a tick to find nothing, then a later one to find a landing.

    ``catch_ball_id`` != the THROW's is how a caller gets a catch with NO
    schedule prior — a ball this schedule never threw.  Since the aim became
    ordered (2026-09-18, ``ex._catch_aim``: fit > schedule > filter) that is
    the ONLY catch that can still wait on the tracker or end
    ``NO_LANDING``; every catch whose ball was released in this schedule is
    aimed at the landing that release was commanded to achieve."""
    p1, p2 = sites
    t_throw = T0_ABS + LAUNCH_S
    t_land = t_throw + FLIGHT_S
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.CATCH, ball_id=catch_ball_id, site=p2, t_abs_s=t_land,
              window_s=catch_window_s),
        Skill(kind=sg.REST, ball_id=0, site=p2,
              t_abs_s=t_land + sg.REST_TAIL_S, window_s=sg.REST_TAIL_S),
    )
    return Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S, beat_s=0.578,
                    transit_s=catch_window_s, dwell_s=0.30, t0_abs_s=T0_ABS)


def _tracker(landing):
    return lambda ball_id: landing


def test_the_executor_dispatches_each_skill_once_at_its_dispatch_instant(sites):
    """A skill installs at ``t_abs − window − lead`` and never twice: a second
    install of the same skill would splice a duplicate segment onto a plan that
    already carries it."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=sch.skills[1].t_abs_s)
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(land))

    x.tick(T0_ABS - 1.0)
    assert inst.calls == []
    x.tick(sch.skills[0].dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW]
    x.tick(sch.skills[1].dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    x.tick(sch.skills[2].dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH, sg.REST]
    x.tick(sch.skills[2].dispatch_s() + 1.0)
    assert len(inst.calls) == 3
    assert not x.attempt_ended


@pytest.mark.parametrize('lookahead_s, dispatches', [(0.025, True),
                                                     (0.0, False)])
def test_a_dispatch_lookahead_dispatches_a_skill_due_inside_it(
        sites, lookahead_s, dispatches):
    """``dispatch_lookahead_s`` (2026-10-02): a skill due ``0.02 s`` after the
    tick dispatches ON that tick with a 0.025 s look-ahead, and not with none
    — so a reserved fresh origin (``t_now + LEAD_S``) plans at least the
    schedule's own window instead of losing the tick's quantisation (the
    live first throws planned 0.375 s against a certified 0.4 s). The
    installer is handed the TICK instant, never ``dispatch_s()``."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, dispatch_lookahead_s=lookahead_s)
    t = sch.skills[0].dispatch_s() - 0.02
    x.tick(t)
    assert bool(inst.calls) is dispatches
    if dispatches:
        kind, _terminal, t_now_s, _ball = inst.calls[0]
        assert kind == sg.THROW
        assert t_now_s == t
        # The window a reserved origin would plan: t_event - (t + LEAD_S).
        assert (sch.skills[0].t_abs_s - (t_now_s + ex.LEAD_S)
                >= sch.skills[0].window_s)


def test_a_negative_dispatch_lookahead_is_refused(sites):
    with pytest.raises(ValueError):
        ex.SkillExecutor(_schedule(sites), _FakeInstaller(),
                         dispatch_lookahead_s=-0.01)


def test_the_throw_terminal_carries_the_identity_prior_command(sites):
    """R2's learner is off, so the commanded landing IS the desired one: the
    target is the throw's own site (columns is two self-tosses) and ``y_d``'s
    offset is zero.  When R3 turns the learner on, THIS is the line that moves.
    """
    sch = _schedule(sites)
    inst = _FakeInstaller()
    ex.SkillExecutor(sch, inst).tick(sch.skills[0].dispatch_s())
    kind, terminal, _t, ball_id = inst.calls[0]
    assert kind == sg.THROW and ball_id == 0
    assert np.array_equal(terminal.site_mm, sites[0].throw_site_mm())
    assert np.array_equal(terminal.target_mm, sites[0].catch_site_mm())
    assert terminal.flight_s == pytest.approx(FLIGHT_S)
    assert terminal.t_release_s == pytest.approx(sch.skills[0].t_abs_s)


def test_a_catch_with_neither_a_prior_nor_a_landing_ends_at_the_deadline(sites):
    """Perception loss still ends the attempt — it never waits forever — but
    only for the catch the SCHEDULE cannot aim either (here a ball this
    schedule never threw; live, columns' very first catch).  An undispatched
    CATCH is retried every tick until either a landing appears or ``t_now``
    passes ``skill.t_abs_s - CATCH_DEADLINE_WINDOW_S - skill.lead_s``.  Once
    that deadline passes, the plan that is streaming is rest-terminal, so
    stopping dispatch leaves the machine coasting to a stop; carrying on
    would aim the next skill from a pose the machine was never commanded
    into.

    A catch WITH a schedule prior never reaches this — see
    :func:`test_a_catch_the_tracker_cannot_see_is_aimed_from_the_schedule_prior`.
    """
    sch = _schedule(sites, catch_window_s=0.6, catch_ball_id=7)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: None)
    x.tick(sch.skills[0].dispatch_s())
    catch = sch.skills[1]
    deadline = (float(catch.t_abs_s) - ex.CATCH_DEADLINE_WINDOW_S
               - float(catch.lead_s))
    assert catch.dispatch_s() < deadline

    lines = x.tick(catch.dispatch_s())
    assert lines == [] and not x.attempt_ended
    assert len(inst.calls) == 1          # only the THROW so far -- deferred

    lines = x.tick(deadline - DT)
    assert lines == [] and not x.attempt_ended
    assert len(inst.calls) == 1          # still deferred, one tick shy

    lines = x.tick(deadline)
    assert x.attempt_ended and x.end_code == ex.NO_LANDING
    assert len(inst.calls) == 1          # the CATCH never reached the installer
    assert sc.ball_label(7) in lines[0]        # 'Ball 8' -- id 7 is outside 0/1
    # Nothing further dispatches, including the REST.
    assert x.tick(sch.skills[2].dispatch_s() + 1.0) == []
    assert len(inst.calls) == 1


def test_a_deferred_catch_dispatches_on_the_first_tick_a_landing_appears(
        sites):
    """The tracker gaining a landing between ticks is what ends the wait —
    the catch installs on the FIRST tick that happens, at ITS OWN instant,
    not the schedule's nominal one (``install_segment`` measures every
    splice window against ``t_now`` regardless).  A catch with no schedule
    prior is the only one that ever defers (2026-09-18) — hence ball 7."""
    sch = _schedule(sites, catch_window_s=0.6, catch_ball_id=7)
    inst = _FakeInstaller()
    landing_box = {'landing': None}
    x = ex.SkillExecutor(sch, inst,
                         tracker=lambda ball_id: landing_box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    catch = sch.skills[1]

    t0 = catch.dispatch_s()
    x.tick(t0)
    assert len(inst.calls) == 1          # only the THROW -- no landing yet

    t1 = t0 + 3 * DT
    x.tick(t1)
    assert len(inst.calls) == 1          # still nothing

    landing_box['landing'] = _fit_landing(
        pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
        t_land_abs_s=catch.t_abs_s)
    t2 = t1 + DT
    x.tick(t2)
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    assert inst.calls[1][2] == pytest.approx(t2)     # dispatched at ITS tick
    assert not x.attempt_ended


def test_skill_order_is_preserved_while_a_catch_is_deferred(sites):
    """A later skill must not dispatch ahead of a deferred catch (plan § 0:
    "one schedule").  Built so the REST's own dispatch instant falls
    strictly inside the CATCH's defer window — a naive per-skill loop that
    ignored order would dispatch the REST here."""
    p1, p2 = sites
    t_throw = T0_ABS + LAUNCH_S
    t_land = t_throw + FLIGHT_S
    # Ball 7: a catch with no schedule prior, the only kind that defers.
    catch = Skill(kind=sg.CATCH, ball_id=7, site=p2, t_abs_s=t_land,
                 window_s=0.6)
    deadline = t_land - ex.CATCH_DEADLINE_WINDOW_S - catch.lead_s
    t_mid = (catch.dispatch_s() + deadline) / 2.0
    rest = Skill(kind=sg.REST, ball_id=0, site=p2,
                t_abs_s=t_mid + sg.REST_TAIL_S + sc.LEAD_S,
                window_s=sg.REST_TAIL_S)
    assert catch.dispatch_s() < rest.dispatch_s() < deadline

    sch = Schedule(
        pattern='self_toss',
        skills=(Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw,
                     window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M),
                     target=p1), catch, rest),
        flight_s=FLIGHT_S, beat_s=0.578, transit_s=0.6, dwell_s=0.30,
        t0_abs_s=T0_ABS)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: None)
    x.tick(sch.skills[0].dispatch_s())
    lines = x.tick(rest.dispatch_s())    # both the CATCH and the REST are due
    assert lines == [] and not x.attempt_ended
    assert [c[0] for c in inst.calls] == [sg.THROW]  # REST did not jump ahead


def test_an_install_refusal_ends_the_attempt(sites):
    sch = _schedule(sites)
    inst = _FakeInstaller([ex.InstallResult(False, ex.SPLICE_TOO_LATE,
                                            'too late', 0.0)])
    x = ex.SkillExecutor(sch, inst)
    lines = x.tick(sch.skills[0].dispatch_s())
    assert x.attempt_ended and x.end_code == ex.SPLICE_TOO_LATE
    assert 'too late' in lines[0]
    x.tick(sch.skills[2].dispatch_s() + 1.0)
    assert len(inst.calls) == 1


def test_a_landing_inside_the_tolerance_is_not_re_sent_and_says_so_once(sites):
    """A re-solve costs 25-130 ms of orchestrator time, so the catch is only
    re-aimed when the landing has moved further than the catch's own timing
    cliff cares about (``resend_pos_tol_mm`` / ``resend_t_tol_s``).  The
    refusal is reported ONCE per catch and reason — the tracker answers every
    tick, and the same sentence at the re-send cadence would bury the
    dispatch lines."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=sch.skills[1].t_abs_s)
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(land))
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)
    n = len(inst.calls)
    lines = x.tick(t_catch + 0.05)
    assert len(inst.calls) == n
    assert len(lines) == 1 and 'RESEND-SKIPPED WITHIN-TOLERANCE' in lines[0]
    # Inside the tolerance on BOTH axes, and reported only the first time.
    assert x.tick(t_catch + 0.10) == []
    assert len(inst.calls) == n


def test_a_moved_landing_is_re_sent_and_a_refused_re_send_does_not_end_the_attempt(
        sites):
    """The tracker refining a landing re-aims the committed catch; a refusal of
    that RE-aim leaves the committed catch standing, which is strictly better
    than no catch, so the attempt continues."""
    # catch_window_s=0.6: the second ask below keeps over 0.20 s after its
    # splice, clear of the SECOND-WINDOW fence (BUG-75, 2026-11-29).
    sch = _schedule(sites, catch_window_s=0.6)
    land0 = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=sch.skills[1].t_abs_s)
    moved = _fit_landing(pos_mm=sites[1].catch_site_mm() + np.array([12.0, 0, 0]),
                       vel_mm_s=LAND_VEL, t_land_abs_s=sch.skills[1].t_abs_s)
    box = {'landing': land0}
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)
    n = len(inst.calls)

    box['landing'] = moved
    lines = x.tick(t_catch + 0.05)
    assert len(inst.calls) == n + 1
    assert 'RESEND' in lines[0]
    assert np.array_equal(inst.calls[-1][1].landing_mm, moved.pos_mm)

    # A refused re-send: logged, attempt continues, and the REST still installs.
    inst.verdicts.append(ex.InstallResult(False, 'LIMIT_JERK', 'nope', 0.0))
    box['landing'] = _fit_landing(pos_mm=moved.pos_mm + np.array([30.0, 0, 0]),
                                vel_mm_s=LAND_VEL,
                                t_land_abs_s=sch.skills[1].t_abs_s)
    lines = x.tick(t_catch + 0.10)
    assert 'RESEND-REFUSED' in lines[0]
    assert not x.attempt_ended
    x.tick(sch.skills[2].dispatch_s())
    assert [c[0] for c in inst.calls][-1] == sg.REST


def test_re_aim_lines_carry_the_signed_robot_frame_direction_of_the_ask(sites):
    """BUG-75 observability: every RESEND line ends in `` dx=<mm> dy=<mm>``,
    the new landing minus the installed one in the Robot frame, signed, one
    decimal -- on the accepted line, the refused line and the pre-declined
    (WITHIN-TOLERANCE) line.  Mutation: drop the `_reaim_dir_suffix(...)`
    from any of the three formats (or swap dx/dy, or flip the subtraction)
    and the matching assertion fails."""
    # catch_window_s=0.6: the second ask below keeps over 0.20 s after its
    # splice, clear of the SECOND-WINDOW fence (BUG-75, 2026-11-29).
    sch = _schedule(sites, catch_window_s=0.6)
    site = sites[1].catch_site_mm()
    t_land = sch.skills[1].t_abs_s
    land0 = _fit_landing(pos_mm=site, vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    box = {'landing': land0}
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)

    # Within tolerance: the ask is +1.0 / -1.5 mm.
    box['landing'] = _fit_landing(pos_mm=site + np.array([1.0, -1.5, 0.0]),
                                  vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    lines = x.tick(t_catch + 0.05)
    assert 'RESEND-SKIPPED WITHIN-TOLERANCE' in lines[0]
    assert lines[0].endswith(' dx=+1.0 dy=-1.5'), lines[0]

    # Accepted: +12 / -7 from the installed (schedule-aimed) landing.
    moved = site + np.array([12.0, -7.0, 0.0])
    box['landing'] = _fit_landing(pos_mm=moved, vel_mm_s=LAND_VEL,
                                  t_land_abs_s=t_land)
    lines = x.tick(t_catch + 0.10)
    assert 'RESEND skill' in lines[0] and 'RESEND-' not in lines[0]
    assert lines[0].endswith(' dx=+12.0 dy=-7.0'), lines[0]

    # Refused: the next ask is -30 / +14 from the NOW-installed landing.
    inst.verdicts.append(ex.InstallResult(False, 'LIMIT_JERK', 'nope', 0.0))
    box['landing'] = _fit_landing(pos_mm=moved + np.array([-30.0, 14.0, 0.0]),
                                  vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    lines = x.tick(t_catch + 0.15)
    assert 'RESEND-REFUSED LIMIT_JERK' in lines[0]
    assert lines[0].endswith(' dx=-30.0 dy=+14.0'), lines[0]


def test_nothing_is_re_sent_inside_the_catch_freeze(sites):
    """Inside ``catch_freeze_s`` of touch-down the hand is already decelerating
    into the ball; a re-solve there is a change nothing can execute."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    land0 = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=sch.skills[1].t_abs_s)
    box = {'landing': land0}
    # A freeze two knots wider than the lead, so the frozen window opens BEFORE
    # the REST's own dispatch instant (``t_land - LEAD_S``) and this test is
    # about the freeze alone; the probe below sits between the two.
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'],
                         catch_freeze_s=ex.LEAD_S + 2 * DT)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    n = len(inst.calls)
    box['landing'] = _fit_landing(pos_mm=land0.pos_mm + np.array([30.0, 0, 0]),
                                vel_mm_s=LAND_VEL,
                                t_land_abs_s=sch.skills[1].t_abs_s)
    x.tick(sch.skills[1].t_abs_s - ex.LEAD_S - DT)
    assert len(inst.calls) == n


def test_an_unfitted_landing_never_re_aims_a_committed_catch(sites):
    """The re-aim is the whole reason the tracker aim exists, and the ONLY
    estimate worth paying a solve for is the converged fit: an unfitted
    Kalman crossing runs 0.06-0.20 s late and grows later through the
    descent (2026-09-17), so re-aiming from one would pull the committed
    catch AWAY from the schedule's prior, not towards the ball."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    land0 = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                         t_land_abs_s=sch.skills[1].t_abs_s)
    box = {'landing': land0}
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)
    n = len(inst.calls)

    # Far outside both tolerances, but unfitted (`from_fit` defaults False).
    box['landing'] = ex.Landing(pos_mm=land0.pos_mm + np.array([60.0, 0, 0]),
                                vel_mm_s=LAND_VEL,
                                t_land_abs_s=sch.skills[1].t_abs_s + 0.05)
    lines = x.tick(t_catch + 0.05)
    assert len(inst.calls) == n
    assert len(lines) == 1 and 'RESEND-SKIPPED NO-CONVERGED-FIT' in lines[0]
    assert '60.0 mm' in lines[0] and '+0.050 s' in lines[0]


def test_one_catch_may_spend_no_more_than_the_re_send_cap(sites):
    """A fit that jitters across the tolerance must not spend the catch's
    whole splice budget: each re-solve costs 25-130 ms on the loaded Jetson
    (six ``SPLICE_TOO_LATE`` at the 2026-09-17 23:49 sitting), so after
    ``resend_max_per_catch`` re-aims the committed catch stands."""
    # catch_window_s=0.6: the second ask below keeps over 0.20 s after its
    # splice, clear of the SECOND-WINDOW fence (BUG-75, 2026-11-29).
    sch = _schedule(sites, catch_window_s=0.6)
    inst = _FakeInstaller()
    land0 = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                         t_land_abs_s=sch.skills[1].t_abs_s)
    box = {'landing': land0}
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    assert x.resend_max_per_catch == 2
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)
    n = len(inst.calls)

    for i, dx in enumerate((20.0, 40.0, 60.0)):
        box['landing'] = _fit_landing(
            pos_mm=land0.pos_mm + np.array([dx, 0, 0]), vel_mm_s=LAND_VEL,
            t_land_abs_s=sch.skills[1].t_abs_s)
        lines = x.tick(t_catch + 0.05 * (i + 1))
    assert len(inst.calls) == n + 2           # two re-aims, not three
    assert len(lines) == 1 and 'RESEND-SKIPPED CAP-SPENT' in lines[0]
    assert np.allclose(inst.calls[-1][1].landing_mm,
                       land0.pos_mm + np.array([40.0, 0, 0]))
    assert not x.attempt_ended


# ---------------------------------------------------------------------------
# The lateral clamp on the tracker-aimed catch (2026-09-18, C-CATCH-2)
# ---------------------------------------------------------------------------
#
# Sitting 2026-09-18 (``temp/logs/launch_r2gate_20260918_1325.log``): two
# accepted re-aims moved the committed catch 84.4 mm / 95.1 mm laterally
# (the plant's constant lateral landing bias) and the ball was dropped both
# times, while every SCHEDULE-aimed catch caught balls that landed 50-75 mm
# off. ``_catch_terminal`` now clamps a landing's lateral (x, y) to within
# ``lateral_authority_m`` of the schedule's commanded landing
# (``_predicted_landing``) before it becomes a ``CatchTerminal`` -- the same
# knob ``_command_u`` already clamps the learner's lateral command to.

def test_tracker_lateral_landing_is_clamped_to_the_schedule_site(sites):
    """Authority 0: a tracker landing 85 mm off in y from the schedule's
    commanded site keeps the schedule's lateral site exactly; the tracker's
    own touch-down time and arrival velocity still land on the terminal."""
    p1, _p2 = sites
    sch = _schedule(sites)
    inst = _FakeInstaller()
    sched_xy = p1.catch_site_mm()
    t_land = sch.skills[1].t_abs_s
    tracked = _fit_landing(pos_mm=sched_xy + np.array([0.0, 85.0, 0.0]),
                          vel_mm_s=LAND_VEL * 1.1, t_land_abs_s=t_land + 0.03)
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: tracked,
                         lateral_authority_m=0.0)
    x.tick(sch.skills[0].dispatch_s())
    lines = x.tick(sch.skills[1].dispatch_s())
    terminal = inst.calls[-1][1]
    assert np.allclose(terminal.landing_mm[:2], sched_xy[:2])
    assert terminal.landing_mm[2] == pytest.approx(tracked.pos_mm[2])
    assert np.allclose(terminal.landing_vel_mm_s, tracked.vel_mm_s)
    assert terminal.t_land_s == pytest.approx(tracked.t_land_abs_s)
    assert any('AIM-LATERAL-CLAMPED' in l for l in lines)


def test_lateral_authority_widens_the_clamp(sites):
    """A nonzero authority lets the lateral aim move that far, and no
    further: 85 mm off with a 20 mm authority clips to 20 mm."""
    p1, _p2 = sites
    sch = _schedule(sites)
    inst = _FakeInstaller()
    sched_xy = p1.catch_site_mm()
    t_land = sch.skills[1].t_abs_s
    tracked = _fit_landing(pos_mm=sched_xy + np.array([0.0, 85.0, 0.0]),
                          vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: tracked,
                         lateral_authority_m=0.020)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    terminal = inst.calls[-1][1]
    assert np.allclose(terminal.landing_mm[:2], sched_xy[:2] + np.array([0.0, 20.0]))


def _outward_run(sites, offset_xy, outward_m, one_site=False,
                 authority_m=0.020):
    """Drive a CATCH at P1 (x = -50) thrown from P2 (x = +50): the other site
    is P2, so OUTWARD at the catch is -x. ``offset_xy`` (mm) is the tracker
    landing's offset from the schedule's (P1); returns ``(terminal, lines,
    p1)``. ``one_site`` puts every skill at P1 (a self-toss shape: no 'other
    site', so no outward)."""
    p1, p2 = sites
    sch = _schedule(sites)
    thrower = p1 if one_site else p2
    sch = dataclasses.replace(sch, skills=tuple(
        dataclasses.replace(k, site=thrower) if k.kind == sg.THROW
        else dataclasses.replace(k, site=p1) for k in sch.skills))
    inst = _FakeInstaller()
    sched_xy = p1.catch_site_mm()
    tracked = _fit_landing(
        pos_mm=sched_xy + np.array([offset_xy[0], offset_xy[1], 0.0]),
        vel_mm_s=LAND_VEL, t_land_abs_s=sch.skills[1].t_abs_s)
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: tracked,
                         lateral_authority_m=authority_m,
                         catch_outward_authority_m=outward_m)
    x.tick(sch.skills[0].dispatch_s())
    lines = x.tick(sch.skills[1].dispatch_s())
    return inst.calls[-1][1], lines, p1


def test_catch_outward_reaim_is_clipped_to_the_outward_authority(sites):
    """44.6 mm outward in x (away from P2) with a 10 mm outward authority
    keeps 10 mm; y keeps its ordinary 20 mm clip; the note names the side."""
    terminal, lines, p1 = _outward_run(sites, (-44.6, -30.0), 0.010)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([-10.0, -20.0]))
    note = [l for l in lines if 'AIM-LATERAL-CLAMPED' in l]
    assert len(note) == 1 and 'OUTWARD side, authority 10 mm' in note[0]
    assert 'inward 20 mm' in note[0]
    # The message states the offset the catch ACTUALLY moves (2026-10-19),
    # not "keeps the schedule's site" (it moved 10 mm here).
    assert "keeps the schedule" not in note[0]
    assert 'clamped to -10.0 mm applied' in note[0]
    assert '-44.6 mm in x' in note[0]


def test_catch_inward_reaim_keeps_the_full_lateral_authority(sites):
    """The same asymmetric clamp leaves the INWARD side at 20 mm."""
    terminal, lines, p1 = _outward_run(sites, (44.6, 0.0), 0.010)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([20.0, 0.0]))
    note = [l for l in lines if 'AIM-LATERAL-CLAMPED' in l]
    assert len(note) == 1 and 'OUTWARD' not in note[0]
    assert 'authority 20 mm' in note[0]


def test_catch_outward_within_authority_is_untouched_and_silent(sites):
    terminal, lines, p1 = _outward_run(sites, (-8.0, 0.0), 0.010)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([-8.0, 0.0]))
    assert not any('AIM-LATERAL-CLAMPED' in l for l in lines)


def test_catch_clamp_stays_symmetric_for_a_one_site_pattern(sites):
    """No other site => no outward: 44.6 mm keeps the full 20 mm even with
    a 10 mm outward authority configured."""
    terminal, lines, p1 = _outward_run(sites, (-44.6, 0.0), 0.010,
                                       one_site=True)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([-20.0, 0.0]))
    assert not any('OUTWARD' in l for l in lines)


def test_catch_outward_authority_none_is_the_symmetric_clamp(sites):
    terminal, _lines, p1 = _outward_run(sites, (-44.6, 0.0), None)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([-20.0, 0.0]))


def test_catch_outward_authority_never_exceeds_the_lateral_authority(sites):
    """An outward authority wider than the lateral one is capped by it."""
    terminal, _lines, p1 = _outward_run(sites, (-44.6, 0.0), 0.050)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([-20.0, 0.0]))


def test_resend_declines_within_tolerance_against_the_clamped_landing(sites):
    """The re-send 'moved' test is against the CLAMPED landing: a later fit
    that only asks for a further LATERAL move the catch may not take has not
    moved the committed catch at all, so it is declined WITHIN-TOLERANCE
    without spending an install call."""
    p1, _p2 = sites
    sch = _schedule(sites)
    inst = _FakeInstaller()
    sched_xy = p1.catch_site_mm()
    t_land = sch.skills[1].t_abs_s
    box = {'landing': _fit_landing(pos_mm=sched_xy + np.array([0.0, 60.0, 0.0]),
                                  vel_mm_s=LAND_VEL, t_land_abs_s=t_land)}
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'],
                         lateral_authority_m=0.0)
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)
    n = len(inst.calls)

    # A different, still purely-lateral, fit: clamps to the SAME schedule
    # site as the committed terminal, so the clamped move is zero.
    box['landing'] = _fit_landing(pos_mm=sched_xy + np.array([0.0, 85.0, 0.0]),
                                 vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    lines = x.tick(t_catch + 0.05)
    assert len(inst.calls) == n
    assert len(lines) == 1 and 'RESEND-SKIPPED WITHIN-TOLERANCE' in lines[0]


def test_resend_still_fires_on_a_timing_only_move(sites):
    """The same purely-lateral clamp must not swallow a genuine TIMING move:
    30 ms is well past ``resend_t_tol_s`` (10 ms) and still re-sends, even
    though the lateral component clamps to the same schedule site."""
    p1, _p2 = sites
    sch = _schedule(sites)
    inst = _FakeInstaller()
    sched_xy = p1.catch_site_mm()
    t_land = sch.skills[1].t_abs_s
    box = {'landing': _fit_landing(pos_mm=sched_xy + np.array([0.0, 60.0, 0.0]),
                                  vel_mm_s=LAND_VEL, t_land_abs_s=t_land)}
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'],
                         lateral_authority_m=0.0)
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)
    n = len(inst.calls)

    box['landing'] = _fit_landing(pos_mm=sched_xy + np.array([0.0, 85.0, 0.0]),
                                 vel_mm_s=LAND_VEL, t_land_abs_s=t_land + 0.030)
    lines = x.tick(t_catch + 0.05)
    assert len(inst.calls) == n + 1
    assert any('RESEND' in l and 'RESEND-SKIPPED' not in l for l in lines)
    assert np.allclose(inst.calls[-1][1].landing_mm[:2], sched_xy[:2])


# U1 test 5 (``plans/archived/cup-contact-contract.md`` § 4): ONE knob,
# ``lateral_authority_m``, bounds BOTH the tracker-aimed catch's lateral
# clamp (``_clamp_lateral_to_schedule``, exercised above by
# ``test_lateral_authority_widens_the_clamp`` at 20 mm) and the learner's
# lateral command clamp (``_command_u``, exercised below at R3 by
# ``test_lateral_authority_pins_the_learner_to_the_desired_offset`` at 5 mm).
# This test varies the ONE parameter (40 mm) and watches BOTH paths move by
# the same amount, in one place, rather than trusting two separately-tuned
# tests never to drift apart. ``_FakeLearner`` / ``sc`` are defined further
# down this module (R3 section) but that is a textual detail only — both
# names are bound in the module namespace by the time any test runs.
def test_lateral_authority_moves_the_tracker_clamp_and_the_learner_clamp_together(
        sites):
    """``lateral_authority_m=0.040``: an 85 mm tracker-fit offset clamps to
    40 mm (``_clamp_lateral_to_schedule``), and an 85 mm learner-commanded
    offset (in the same y axis) also clamps to 40 mm (``_command_u``) —
    demonstrating the two paths share the one knob rather than each having
    its own independently-tuned authority."""
    p1, _p2 = sites
    a_m = 0.040

    # -- path 1: the tracker-aimed CATCH's lateral clamp --
    sch = _schedule(sites)
    inst = _FakeInstaller()
    sched_xy = p1.catch_site_mm()
    t_land = sch.skills[1].t_abs_s
    tracked = _fit_landing(pos_mm=sched_xy + np.array([0.0, 85.0, 0.0]),
                          vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: tracked,
                         lateral_authority_m=a_m)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    terminal = inst.calls[-1][1]
    assert np.allclose(terminal.landing_mm[:2],
                       sched_xy[:2] + np.array([0.0, a_m * 1000.0]))

    # -- path 2: the learner's commanded lateral offset --
    sch2 = _schedule(sites)
    inst2 = _FakeInstaller()
    y_d = np.asarray(sch2.skills[0].y_d[0], dtype=float).reshape(2)
    learner = _FakeLearner(u=[float(y_d[0]), float(y_d[1]) + 0.085, 0.9])
    x2 = ex.SkillExecutor(sch2, inst2, learner=learner, lateral_authority_m=a_m)
    x2.tick(sch2.skills[0].dispatch_s())
    _kind, terminal2, _t, _b = inst2.calls[0]
    want2 = p1.catch_site_mm() + np.array([y_d[0] * 1000.0,
                                           (y_d[1] + a_m) * 1000.0, 0.0])
    assert np.allclose(terminal2.target_mm, want2)


# ---------------------------------------------------------------------------
# R3 — the learner's command and outcome capture
# ---------------------------------------------------------------------------
#
# ``executor.CATCH_FREEZE_S`` is 0.175 s as landed (``LEAD_S`` + one knot).
# A ROS-epoch t0 is used below for the outcome tests (plan § 2.4's 1e-9 s
# comparisons live in ``schedule``, not here, but a wall clock this large is
# the shape a real sitting's tracker/observer callables actually see).

ROS_T0 = 1789263419.5


class _FakeLearner:
    """Records every ``command(x, y_d)`` call; returns a fixed ``u`` or raises
    ``ValueError`` (the R3-a interface for a non-finite fit — plan § 2.5)."""

    def __init__(self, u=None, raise_value_error=False):
        self.calls = []
        self._u = u
        self._raise = raise_value_error

    def command(self, x, y_d):
        self.calls.append((np.array(x, dtype=float), np.array(y_d, dtype=float)))
        if self._raise:
            raise ValueError('neighbourhood weights underflowed to 0')
        return np.array(y_d if self._u is None else self._u, dtype=float)


def _schedule_with_then_throw(sites):
    """THROW(P1) then a CATCH(P2) carrying a same-site-as-P1 then_throw — the
    smallest schedule that exercises the once-per-throw command cache across a
    re-send."""
    p1, p2 = sites
    t_throw = T0_ABS + LAUNCH_S
    t_land = t_throw + FLIGHT_S
    tt = sc.ThenThrow(t_release_abs_s=t_land + 0.30,
                      y_d=(np.zeros(2), APEX_M), target=p1)
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.CATCH, ball_id=0, site=p2, t_abs_s=t_land,
              window_s=0.278, then_throw=tt),
    )
    return Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S, beat_s=0.578,
                    transit_s=0.278, dwell_s=0.30, t0_abs_s=T0_ABS)


def _single_throw_schedule(site, ball_id, t_release, apex=APEX_M):
    """One standalone THROW — enough to exercise outcome capture without a
    matching CATCH skill (the pending outcome finalises on the wall clock
    alone, independent of whether anything else is scheduled)."""
    flight = sc.flight_s(apex)
    skills = (Skill(kind=sg.THROW, ball_id=ball_id, site=site, t_abs_s=t_release,
                    window_s=LAUNCH_S, y_d=(np.zeros(2), apex), target=site),)
    return Schedule(pattern='self_toss', skills=skills, flight_s=flight, beat_s=flight,
                    transit_s=flight, dwell_s=0.30, t0_abs_s=t_release - LAUNCH_S)


def test_the_learner_command_replaces_the_throw_target_and_flight(sites):
    p1, _p2 = sites
    sch = _schedule(sites)
    inst = _FakeInstaller()
    learner = _FakeLearner(u=[0.01, -0.02, 0.9])
    x = ex.SkillExecutor(sch, inst, learner=learner)
    x.tick(sch.skills[0].dispatch_s())
    assert len(learner.calls) == 1
    _kind, terminal, _t, _b = inst.calls[0]
    want_target = p1.catch_site_mm() + np.array([10.0, -20.0, 0.0])
    assert np.allclose(terminal.target_mm, want_target)
    # The learner commands an APEX; the planner's flight is derived from it.
    assert terminal.flight_s == pytest.approx(sc.flight_s(0.9))


def test_lateral_authority_pins_the_learner_to_the_desired_offset(sites):
    """Owner 2026-09-16: a 4 mm learner-commanded lateral offset saturated the
    banking step and put leg jerk over the limit (the 0.9 m 'wobble').  With
    ``lateral_authority_m=0.0`` the learner may move APEX only; the lateral
    command is the schedule's own ``y_d``.  A nonzero authority clamps the
    learner's lateral delta to that band."""
    p1, _p2 = sites
    sch = _schedule(sites)
    inst = _FakeInstaller()
    learner = _FakeLearner(u=[0.03, -0.02, 0.9])
    x = ex.SkillExecutor(sch, inst, learner=learner, lateral_authority_m=0.0)
    x.tick(sch.skills[0].dispatch_s())
    _kind, terminal, _t, _b = inst.calls[0]
    y_d = np.asarray(sch.skills[0].y_d[0], dtype=float).reshape(2)
    want_target = p1.catch_site_mm() + np.array([y_d[0] * 1000.0, y_d[1] * 1000.0, 0.0])
    assert np.allclose(terminal.target_mm, want_target)
    assert terminal.flight_s == pytest.approx(sc.flight_s(0.9))
    inst2 = _FakeInstaller()
    x2 = ex.SkillExecutor(_schedule(sites), inst2, learner=_FakeLearner(u=[0.03, -0.02, 0.9]),
                          lateral_authority_m=0.005)
    x2.tick(sch.skills[0].dispatch_s())
    _kind, terminal2, _t, _b = inst2.calls[0]
    want2 = p1.catch_site_mm() + np.array([(y_d[0] + 0.005) * 1000.0,
                                           (y_d[1] - 0.005) * 1000.0, 0.0])
    assert np.allclose(terminal2.target_mm, want2)


def test_a_catch_with_throw_computes_u_once_and_a_resend_reuses_it(sites):
    """The command must not change late in a transit (plan § 0): a re-send
    re-aims the CATCH half, but the carried throw's command is whatever the
    first dispatch computed."""
    sch = _schedule_with_then_throw(sites)
    inst = _FakeInstaller()
    learner = _FakeLearner(u=[0.01, -0.02, FLIGHT_S])
    land0 = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=sch.skills[1].t_abs_s)
    box = {'landing': land0}
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'],
                         learner=learner)
    x.tick(sch.skills[0].dispatch_s())      # THROW's own command: call 1
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)                          # the CATCH's carried throw: call 2
    assert len(learner.calls) == 2
    first_then_throw = inst.calls[-1][1].then_throw
    assert first_then_throw is not None
    first_target = first_then_throw.target_mm.copy()
    first_shift = x._offset_flyback_mm(1, sch.skills[1].then_throw.y_d, FLIGHT_S)

    box['landing'] = _fit_landing(pos_mm=land0.pos_mm + np.array([12.0, 0, 0]),
                                vel_mm_s=LAND_VEL,
                                t_land_abs_s=sch.skills[1].t_abs_s)
    x.tick(t_catch + 0.05)
    assert len(learner.calls) == 2          # NOT recomputed on the re-send
    resent_then_throw = inst.calls[-1][1].then_throw
    # The COMMAND is reused; the AIM is allowed to move by exactly the fly-back
    # pre-compensation of the re-derived release offset (`_offset_flyback_mm`,
    # 2026-09-28): the re-send moved the release, so the shift that makes that
    # offset fly back exactly moves with it. Everything else is identical.
    shift = (x._offset_flyback_mm(1, sch.skills[1].then_throw.y_d, FLIGHT_S)
             - first_shift)
    np.testing.assert_allclose(resent_then_throw.target_mm, first_target + shift,
                               atol=1e-9)


def test_a_catch_with_throw_dispatches_at_its_scheduled_instant_aimed_at_the_predicted_landing(
        sites):
    """Owner decision 2026-09-13, "at release, then refine": a catch carrying
    a throw must NOT wait for the tracker.  With the tracker giving nothing at
    all, it still dispatches at its own scheduled instant, aimed at the
    landing its previous release was COMMANDED to achieve -- ``y_d`` (here the
    identity prior, since R2's learner is off), not a tracked observation.
    Waiting instead dispatches AFTER the release and splices into the launch
    THROW's settle tail -- see :data:`ex.CATCH_DEADLINE_WINDOW_S`'s docstring
    for the measured refusal this replaces."""
    sch = _schedule_with_then_throw(sites)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: None)
    x.tick(sch.skills[0].dispatch_s())
    catch = sch.skills[1]

    x.tick(catch.dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    assert inst.calls[1][2] == pytest.approx(catch.dispatch_s())
    assert not x.attempt_ended

    p1, _p2 = sites
    terminal = inst.calls[1][1]
    want_pos = p1.catch_site_mm()             # y_d's offset is zero (R2)
    assert np.allclose(terminal.landing_mm, want_pos)
    assert terminal.t_land_s == pytest.approx(catch.t_abs_s)
    want_launch = ballistics_bc.launch_velocity(
        p1.throw_site_mm(), want_pos, FLIGHT_S)
    want_vel = ballistics_bc.arrival_velocity(want_launch, FLIGHT_S)
    assert np.allclose(terminal.landing_vel_mm_s, want_vel)


def test_a_predicted_catch_is_resent_once_the_tracker_has_a_real_landing(
        sites):
    """"...then refine": the predicted landing stands until the tracker has a
    real one, and a real one that has MOVED triggers the ordinary re-send
    fences (unchanged, ``_resend_live_catch``)."""
    sch = _schedule_with_then_throw(sites)
    inst = _FakeInstaller()
    landing_box = {'landing': None}
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing_box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    catch = sch.skills[1]

    x.tick(catch.dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    predicted_pos = inst.calls[1][1].landing_mm.copy()

    landing_box['landing'] = _fit_landing(
        pos_mm=predicted_pos + np.array([12.0, 0.0, 0.0]), vel_mm_s=LAND_VEL,
        t_land_abs_s=catch.t_abs_s)
    x.tick(catch.dispatch_s() + 0.05)
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH, sg.CATCH]
    assert np.allclose(inst.calls[2][1].landing_mm, landing_box['landing'].pos_mm)
    assert not x.attempt_ended


def test_a_catch_the_tracker_cannot_see_is_aimed_from_the_schedule_prior(sites):
    """2026-09-18: the aim no longer branches on ``then_throw``.  A STANDALONE
    catch whose ball WAS released in this schedule is aimed from the prior at
    its own SCHEDULED instant when the tracker has nothing — it does not wait,
    and it does not reach the deadline.  The 2026-09-15 lesson stands under
    the tracker aim too: a catch that waits for perception is a catch that
    does not happen."""
    sch = _schedule(sites, catch_window_s=0.6)
    catch = sch.skills[1]
    assert catch.then_throw is None
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: None)
    x.tick(sch.skills[0].dispatch_s())

    lines = x.tick(catch.dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    assert inst.calls[1][2] == pytest.approx(catch.dispatch_s())
    pos, t_land = _predicted(sites, sch)
    assert np.allclose(inst.calls[1][1].landing_mm, pos)
    assert inst.calls[1][1].t_land_s == pytest.approx(t_land)
    assert any('source=schedule' in ln for ln in lines)
    assert not x.attempt_ended


def test_a_stale_tracked_landing_at_dispatch_falls_back_to_the_predicted_landing(
        sites):
    """R3-n defect (diagnosed 2026-09-13, ``/tmp/probe_handoff_capture_v3.py`` /
    ``/tmp/probe_handoff_flip_v3.py``): the tracker's estimator is not reset
    until the ball's next physical release, so after a catch it keeps
    returning the FROZEN landing of the flight that just ended -- here, a
    landing at-or-before this catch's own previous release (the THROW at
    ``sch.skills[0]``).  ``_valid_tracked_landing`` must treat that the same
    as no landing at all, so a catch-with-throw still falls through to the
    predicted landing, exactly as :func:`test_a_catch_with_throw_dispatches_at_its_scheduled_instant_aimed_at_the_predicted_landing`
    pins for a bare ``None`` tracker."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    stale = _fit_landing(pos_mm=catch.site.catch_site_mm() + np.array([99.0, 0, 0]),
                       vel_mm_s=LAND_VEL, t_land_abs_s=throw.t_abs_s)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: stale)
    x.tick(throw.dispatch_s())
    x.tick(catch.dispatch_s())

    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    p1, _p2 = sites
    terminal = inst.calls[1][1]
    assert np.allclose(terminal.landing_mm, p1.catch_site_mm())  # predicted
    assert terminal.t_land_s == pytest.approx(catch.t_abs_s)


def test_a_stale_tracked_landing_is_never_resent(sites):
    """The same staleness gate applies to :meth:`SkillExecutor._resend_live_catch`
    -- a stale landing must not overwrite the committed (predicted) catch."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    landing_box = {'landing': None}
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing_box['landing'])
    x.tick(throw.dispatch_s())
    x.tick(catch.dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    predicted_pos = inst.calls[1][1].landing_mm.copy()

    # A landing that has clearly "moved" but lands at-or-before the previous
    # release -- the frozen estimate of the flight that just ended.
    landing_box['landing'] = _fit_landing(
        pos_mm=predicted_pos + np.array([50.0, 0.0, 0.0]), vel_mm_s=LAND_VEL,
        t_land_abs_s=throw.t_abs_s)
    lines = x.tick(catch.dispatch_s() + 0.05)

    assert lines == []
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]  # not resent


def test_a_fresh_tracked_landing_is_still_used(sites):
    """The staleness gate must not block a genuinely fresh landing (later than
    the ball's own previous release) -- the ordinary "at release, then
    refine" path stays intact."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    fresh = _fit_landing(pos_mm=catch.site.catch_site_mm() + np.array([12.0, 0, 0]),
                       vel_mm_s=LAND_VEL, t_land_abs_s=catch.t_abs_s)
    assert fresh.t_land_abs_s > throw.t_abs_s
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: fresh)
    x.tick(throw.dispatch_s())
    x.tick(catch.dispatch_s())

    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    terminal = inst.calls[1][1]
    assert np.allclose(terminal.landing_mm, fresh.pos_mm)
    assert terminal.t_land_s == pytest.approx(fresh.t_land_abs_s)


def test_an_end_to_end_self_toss_schedule_fails_today_without_the_scheduled_dispatch_fix(
        limits_r3, geom):
    """Regression pin for the bug this unit fixes (measured 2026-09-13,
    ``sim/skills_gate.py --learn --policy B --seeds 0`` plus
    ``/tmp/probe_handoff_bisect_v2.py``'s "attempt-20" capture): a catch-with-
    throw that only dispatches once the tracker has a landing (today's policy
    before this unit) installs AFTER its own ball's release and splices into
    the launch THROW's settle tail -- REFUSED ``LIMIT_JERK``, even at a
    converged learner's own (non-identity) command.  Checked by reverting this
    unit's ``executor.py`` change and re-running this exact body: it then
    fails at the FIRST catch-with-throw (``dispatched=3/7``, ``LIMIT_JERK``)
    -- (date, command, result) 2026-09-13, restored after.

    A fixed non-identity offset (-49.96, -25.25) mm / 0.777 s stands in for a
    converged learner's own command on every release EXCEPT the last: the
    final throw is left at the identity prior because its catch is the
    schedule's one STANDALONE catch, which decision 3 leaves waiting for the
    tracker unchanged -- stressing it here would pin a different, unrelated
    code path.
    """
    site = si.columns_sites(SEPARATION_MM)[0]
    t0 = 1789263419.5
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=(site,), apex_m=0.9, dwell_s=0.30, n_throws=4),
        t0_abs_s=t0)
    assert len(sched.skills) == 4 + 3

    release_idx = [i for i, sk in enumerate(sched.skills)
                   if sk.kind == sg.THROW
                   or (sk.kind == sg.CATCH and sk.then_throw is not None)]
    last_release_idx = max(release_idx)
    y_d = (np.array([-0.04996, -0.02525]), 0.7769)
    skills = []
    for i, sk in enumerate(sched.skills):
        if i == last_release_idx:
            skills.append(sk)
        elif sk.kind == sg.THROW:
            skills.append(dataclasses.replace(sk, y_d=y_d))
        elif sk.kind == sg.CATCH and sk.then_throw is not None:
            skills.append(dataclasses.replace(
                sk, then_throw=dataclasses.replace(sk.then_throw, y_d=y_d)))
        else:
            skills.append(sk)
    sched = dataclasses.replace(sched, skills=tuple(skills))

    known = []
    clock = {'t': t0 - sc.FLOOR_LIFT_S - 1.0}

    def tracker(ball_id):
        if not known:
            return None
        rel_t, land = known[-1]
        return land if clock['t'] >= rel_t + 0.05 else None

    state = {'record': None}
    dispatched_kinds = []

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = _rest_state(site.rest_site_mm()) if rec is None else None
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r3, geom=geom)
        dispatched_kinds.append(kind)
        if not res.accepted:
            return res
        state['record'] = new_rec
        rel_t = None
        if kind == sg.THROW:
            rel_site, tgt, flight = (terminal.site_mm, terminal.target_mm,
                                     terminal.flight_s)
            rel_t = float(terminal.t_release_s)
        elif kind == sg.CATCH and terminal.then_throw is not None:
            tt = terminal.then_throw
            rel_site, tgt, flight = tt.site_mm, tt.target_mm, tt.flight_s
            rel_t = float(tt.t_release_s)
        if rel_t is not None:
            launch_vel = ballistics_bc.launch_velocity(rel_site, tgt, flight)
            vel_mm_s = ballistics_bc.arrival_velocity(launch_vel, flight)
            known.append((rel_t, _fit_landing(
                pos_mm=tgt, vel_mm_s=vel_mm_s, t_land_abs_s=rel_t + flight)))
        return res

    execu = ex.SkillExecutor(sched, installer, tracker=tracker)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 0.5
    t = clock['t']
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += DT / 10.0

    assert not execu.attempt_ended, (
        'end_code=%s dispatched=%d/%d' % (execu.end_code, len(dispatched_kinds),
                                          len(sched.skills)))
    assert len(dispatched_kinds) == len(sched.skills) == 7


def test_a_learner_value_error_ends_the_attempt_with_no_admissible_command(sites):
    """R3-a interface (owner amendment): ``learner.command`` raises
    ``ValueError`` rather than returning a non-finite command; the executor
    refuses it with one code (NO_ADMISSIBLE_COMMAND) — nothing solved."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    learner = _FakeLearner(raise_value_error=True)
    x = ex.SkillExecutor(sch, inst, learner=learner)
    lines = x.tick(sch.skills[0].dispatch_s())
    assert x.attempt_ended and x.end_code == ex.NO_ADMISSIBLE_COMMAND
    assert inst.calls == []
    assert 'finite' in lines[0]


def test_outcome_y_is_exact_and_rows_land_in_schedule_order(sites):
    p1, p2 = sites
    t1 = ROS_T0
    t2 = ROS_T0 + 2.0
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t1, window_s=LAUNCH_S,
              y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.THROW, ball_id=1, site=p2, t_abs_s=t2, window_s=LAUNCH_S,
              y_d=(np.zeros(2), APEX_M), target=p2),
    )
    sch = Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S, beat_s=FLIGHT_S,
                  transit_s=FLIGHT_S, dwell_s=0.3, t0_abs_s=t1 - LAUNCH_S)
    inst = _FakeInstaller()
    landings = {
        0: _fit_landing(pos_mm=p1.catch_site_mm() + np.array([5.0, -3.0, 0.0]),
                      vel_mm_s=LAND_VEL, t_land_abs_s=t1 + FLIGHT_S + 0.01),
        1: _fit_landing(pos_mm=p2.catch_site_mm() + np.array([-2.0, 1.0, 0.0]),
                      vel_mm_s=LAND_VEL, t_land_abs_s=t2 + FLIGHT_S - 0.02),
    }
    experiences = []

    def observer(ball_id, t):
        return ex.CAUGHT_EVIDENCE

    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landings.get(b),
                         observer=observer, on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t2 + FLIGHT_S + ex.CAUGHT_WINDOW_S + 1.0
    while t < t_end:
        x.tick(t)
        t += 0.01

    assert not x.attempt_ended
    assert x.done
    assert [e.ball_id for e in experiences] == [0, 1]
    exp0 = experiences[0]
    want_xy0 = (landings[0].pos_mm[:2] - p1.catch_site_mm()[:2]) / 1000.0
    # The outcome's third component is the APEX the arrival speed implies.
    want_apex0 = ex._observed_apex_m(landings[0])
    assert np.allclose(exp0.y[:2], want_xy0)
    assert exp0.y[2] == pytest.approx(want_apex0)
    assert exp0.caught is True
    # schema v2 (P1, 2026-11-06): the release Site and a zero seat offset,
    # a plain THROW from rest is a free cup released at its Site
    assert np.allclose(exp0.site_xy_m, [p1.cup_mm[0] / 1000.0,
                                        p1.cup_mm[1] / 1000.0])
    assert np.allclose(exp0.seat_offset_m, [0.0, 0.0])
    assert np.allclose(exp0.release_m, p1.throw_site_mm() / 1000.0)
    assert exp0.release_kind == 'free_cup'
    assert np.allclose(exp0.u, [0.0, 0.0, APEX_M])         # no learner: identity


def test_a_fitted_estimate_at_or_after_its_crossing_is_admitted_and_the_last_wins(sites):
    """The crossing guard is RETIRED (2026-09-20). It discarded any sample
    within ``OUTCOME_GUARD_S`` of its own predicted landing because a KALMAN
    estimate wobbles at its crossing; a converged ballistic fit is the same
    parabola read before, at or after its crossing, so the guard only refused
    the fits that converged late (34 of 60 flights, 2026-09-18 16:16). The
    last fitted estimate before the next release wins."""
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    early = _fit_landing(pos_mm=p1.catch_site_mm() + np.array([7.0, 0.0, 0.0]),
                         vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    refined = _fit_landing(pos_mm=p1.catch_site_mm() + np.array([4.0, 0.0, 0.0]),
                           vel_mm_s=LAND_VEL, t_land_abs_s=t_land + 0.005)
    clock = {'t': ROS_T0}

    def tracker(ball_id):
        return early if clock['t'] < t_land - 0.05 else refined

    experiences = []
    x = ex.SkillExecutor(sch, inst, tracker=tracker,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_land + 2.0:
        clock['t'] = t
        x.tick(t)
        t += 0.025
    assert len(experiences) == 1
    assert experiences[0].y[0] == pytest.approx(0.004)      # the refined fit stood


# ---------------------------------------------------------------------------
# B2 (`columns_1ball`): a phantom ball produces motion and nothing else —
# `Schedule.is_phantom`'s three enforcement points (2026-10-04)
# ---------------------------------------------------------------------------

def test_a_phantom_balls_release_registers_no_outcome_row(sites):
    """`_register_outcome`'s guard: a phantom's THROW still installs (motion
    happens) but writes no pending row, so no OUTCOME line and no learner
    row ever follow it — the real ball's own row is unaffected."""
    p1, p2 = sites
    t1 = ROS_T0
    t2 = ROS_T0 + 2.0
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t1, window_s=LAUNCH_S,
              y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.THROW, ball_id=1, site=p2, t_abs_s=t2, window_s=LAUNCH_S,
              y_d=(np.zeros(2), APEX_M), target=p2),
    )
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                  beat_s=FLIGHT_S, transit_s=FLIGHT_S, dwell_s=0.3,
                  t0_abs_s=t1 - LAUNCH_S, phantom_balls=(1,))
    inst = _FakeInstaller()
    landings = {
        0: _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=t1 + FLIGHT_S + 0.01),
        1: _fit_landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=t2 + FLIGHT_S - 0.02),
    }
    experiences = []
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landings.get(b),
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t2 + FLIGHT_S + ex.CAUGHT_WINDOW_S + 1.0
    while t < t_end:
        x.tick(t)
        t += 0.01
    assert not x.attempt_ended
    # Both throws installed (motion happened for both)...
    throw_calls = [c for c in inst.calls if c[0] == sg.THROW]
    assert [c[3] for c in throw_calls] == [0, 1]
    # ...but only the REAL ball's release produced an experience row.
    assert [e.ball_id for e in experiences] == [0]


def test_a_phantom_balls_catch_never_reads_the_tracker_and_ignores_a_landing_it_offers(sites):
    """`_tracked_landing`'s guard: even when a tracker fit is sitting right
    there for the phantom's ball id, the catch is aimed at the schedule's
    own synthesised vertical landing, never the tracker's -- open-loop on
    the schedule, no re-aim (`schedule.Schedule.is_phantom`'s docstring)."""
    p1, p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    # A standalone CATCH with NO previous release in this schedule at all --
    # the one case (columns' "ball already airborne before t0") that used to
    # fall through to the tracker; for a phantom it now falls through to the
    # schedule's own synthesised landing instead (`_predicted_landing`).
    skills = (
        Skill(kind=sg.CATCH, ball_id=1, site=p2, t_abs_s=t_land,
              window_s=0.5),
    )
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                  beat_s=FLIGHT_S, transit_s=0.5, dwell_s=0.3,
                  t0_abs_s=ROS_T0, phantom_balls=(1,))
    inst = _FakeInstaller()
    # A tracker fit sitting at a DIFFERENT position than the schedule's own
    # vertical landing -- if this were ever read, the catch would aim there.
    decoy = _fit_landing(pos_mm=p2.catch_site_mm() + np.array([40.0, 0.0, 0.0]),
                         vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: decoy)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_land + 1.0 and not x.done:
        x.tick(t)
        t += 0.01
    assert not x.attempt_ended, x.end_message
    catch_calls = [c for c in inst.calls if c[0] == sg.CATCH]
    assert len(catch_calls) == 1
    terminal = catch_calls[0][1]
    assert np.allclose(terminal.landing_mm[:2], p2.catch_site_mm()[:2])
    assert not np.allclose(terminal.landing_mm[:2], decoy.pos_mm[:2])


def test_a_phantom_balls_predicted_landing_is_the_patterns_own_vertical_self_toss(sites):
    """Direct unit check of the synthesised landing `_predicted_landing`
    hands the phantom's first catch: the position is the site's own catch
    point, and the arrival speed is exactly the no-drag vertical speed this
    schedule's `flight_s` implies -- the same closed form a real self-toss
    catch at this site would be aimed at."""
    _p1, p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    skills = (Skill(kind=sg.CATCH, ball_id=1, site=p2, t_abs_s=t_land,
                    window_s=0.5),)
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                  beat_s=FLIGHT_S, transit_s=0.5, dwell_s=0.3,
                  t0_abs_s=ROS_T0, phantom_balls=(1,))
    x = ex.SkillExecutor(sch, _FakeInstaller())
    landing = x._predicted_landing(0, sch.skills[0])
    assert landing is not None
    assert np.allclose(landing.pos_mm, p2.catch_site_mm())
    assert landing.t_land_abs_s == pytest.approx(t_land)
    # The SAME no-drag closed form `ballistics_bc` uses everywhere else in
    # this module -- release and catch z differ (RELEASE_CUP_Z_MM vs
    # CATCH_CUP_Z_MM: 70 mm since R5 sitting 6's catch-high, 2026-10-05; was
    # -30 mm), so the plain symmetric ``g*(t_f/2)`` estimate is not quite
    # exact; this is what the real function actually computes, read back
    # through the same closed form.
    want_launch = ballistics_bc.launch_velocity(
        p2.throw_site_mm(), p2.catch_site_mm(), FLIGHT_S)
    want_vel = ballistics_bc.arrival_velocity(want_launch, FLIGHT_S)
    assert np.allclose(landing.vel_mm_s, want_vel)


def test_a_non_phantom_balls_first_catch_still_falls_back_to_the_tracker(sites):
    """Unchanged control: WITHOUT `phantom_balls`, the identical schedule
    shape (a standalone catch with no release of its own) still predicts
    nothing and falls through to the tracker -- exactly the pre-B2
    behaviour this unit must not disturb for a real ball."""
    _p1, p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    skills = (Skill(kind=sg.CATCH, ball_id=1, site=p2, t_abs_s=t_land,
                    window_s=0.5),)
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                  beat_s=FLIGHT_S, transit_s=0.5, dwell_s=0.3,
                  t0_abs_s=ROS_T0)
    x = ex.SkillExecutor(sch, _FakeInstaller())
    assert x._predicted_landing(0, sch.skills[0]) is None
    assert sch.is_phantom(1) is False


def test_a_blind_flight_produces_no_row(sites):
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    experiences = []
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: None,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = ROS_T0 + FLIGHT_S + ex.CAUGHT_WINDOW_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert x.done
    assert experiences == []


def test_an_outcome_still_finalises_after_a_later_skill_refuses(sites):
    """Plan § 2.7: a refused catch ends the attempt, but the throw already in
    flight is still worth a row — ``done`` stays False until it lands."""
    p1, p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=ROS_T0,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.CATCH, ball_id=0, site=p2, t_abs_s=t_land, window_s=0.278),
    )
    sch = Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S, beat_s=0.578,
                  transit_s=0.278, dwell_s=0.3, t0_abs_s=ROS_T0 - LAUNCH_S)
    inst = _FakeInstaller([
        ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0),
        ex.InstallResult(False, ex.SPLICE_TOO_LATE, 'too late', 0.0)])
    land = _fit_landing(pos_mm=p1.catch_site_mm() + np.array([4.0, 0, 0]),
                      vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    experiences = []
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: land,
                         on_experience=experiences.append)

    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    assert x.attempt_ended and x.end_code == ex.SPLICE_TOO_LATE
    assert not x.done                       # the throw's outcome is still pending
    assert experiences == []

    x.tick(t_land + ex.CAUGHT_WINDOW_S + 0.01)
    assert x.done
    assert len(experiences) == 1 and experiences[0].ball_id == 0


def test_caught_reads_the_observers_evidence_at_finalisation(sites):
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_land)
    seen = []

    def observer(ball_id, t):
        seen.append((ball_id, t))
        return 'EMPTY'

    experiences = []
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: land, observer=observer,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert experiences[0].caught is False
    # The observer is now READ ACROSS THE WINDOW, not once at finalisation
    # (2026-09-16): the first read is the first tick at or after
    # ``t_land - CAUGHT_LEAD_S`` and the last is at or before ``finalise_at``.
    assert seen
    t_open = t_land - ex.CAUGHT_LEAD_S
    assert seen[0][1] >= t_open
    assert seen[0][1] < t_open + 0.02 + 1e-9
    assert seen[-1][1] <= t_land + ex.CAUGHT_WINDOW_S + 1e-9
    assert all(b == 0 for b, _t in seen)


# ── the verdict window (2026-09-16, the R3 apex-ladder sitting) ────────────
#
# The defect these pin: ``caught`` was one observer sample taken at
# ``t_land_scheduled + 0.15 s``. The plant throws ~8 % fast, so the ball landed
# +0.04..+0.20 s LATE, and the seated verdict debounces on top of that — four of
# five real catches read ``caught=False``.


def _windowed_outcome(sites, *, t_land_obs_offset, seated_window,
                      tick_s=0.01, tail_s=1.0):
    """Run one throw and return ``(experiences, finalise_line)``.

    ``t_land_obs_offset`` moves the TRACKER's landing off the scheduled one;
    ``seated_window`` is the ``(lo, hi)`` interval, RELATIVE to the scheduled
    landing, in which the possession observer reads SEATED.
    """
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_sched + t_land_obs_offset)
    lo, hi = seated_window

    def observer(_ball_id, t):
        return (ex.CAUGHT_EVIDENCE if t_sched + lo <= t <= t_sched + hi
                else 'EMPTY')

    experiences = []
    lines = []
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: land, observer=observer,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t_sched + t_land_obs_offset + ex.CAUGHT_WINDOW_S + tail_s
    while t < t_end:
        lines.extend(x.tick(t))
        t += tick_s
    return experiences, [ln for ln in lines if 'OUTCOME' in ln]


def test_a_seated_tick_after_a_late_observed_landing_counts_as_caught(sites):
    """THE 2026-09-16 DEFECT. The ball lands 0.19 s late and seats 0.12 s after
    that; the old point sample at ``scheduled + 0.15 s`` read an empty cup."""
    experiences, _ = _windowed_outcome(
        sites, t_land_obs_offset=0.19, seated_window=(0.31, 0.60))
    assert len(experiences) == 1
    assert experiences[0].caught is True


def test_a_LATE_SETTLING_catch_counts(sites):
    """Owner ruling 2026-09-16: the +281.9 ms 09-16 arrival is a CATCH.

    The operator's note for that attempt is "worked", every ball caught, and
    the throw after it was itself caught -- so the ``ball_held`` False ~150 ms
    after the seat is the next throw's RELEASE, not a drop. The window covers a
    seat that far behind the landing, and the ball leaving again afterwards
    does not retract it (the latch is one-way).
    """
    experiences, _ = _windowed_outcome(
        sites, t_land_obs_offset=0.0, seated_window=(0.282, 0.282 + 0.150))
    assert len(experiences) == 1
    assert experiences[0].caught is True


def test_a_seated_tick_before_the_observed_landing_counts_as_caught(sites):
    """The 2026-09-15 regime: the sensor seated 39-48 ms BEFORE the tracker's
    interpolated crossing on all 22 throws. A window opening AT the landing
    would have scored every one of them a miss."""
    experiences, _ = _windowed_outcome(
        sites, t_land_obs_offset=0.0, seated_window=(-0.048, -0.020))
    assert len(experiences) == 1
    assert experiences[0].caught is True


def test_a_seat_that_predates_the_lead_does_not_count(sites):
    """The lead is bounded: a cup seated well before the ball could arrive is
    the PREVIOUS ball, not this one."""
    experiences, _ = _windowed_outcome(
        sites, t_land_obs_offset=0.0,
        seated_window=(-ex.CAUGHT_LEAD_S - 0.05, -ex.CAUGHT_LEAD_S - 0.01))
    assert len(experiences) == 1
    assert experiences[0].caught is False


def test_a_seat_after_the_window_closes_does_not_count(sites):
    """The window is finite: a seat past its close is not this row's catch.

    Owner ruling 2026-09-16 widened the window to 0.35 s so a LATE-SETTLING
    catch counts (the +281.9 ms 09-16 arrival is a real catch, not a bobble --
    see ``CAUGHT_WINDOW_S``), so this is no longer a measured case but the
    boundary itself: something seating a third of a second after the ball was
    due has not been caught by THIS throw's row."""
    experiences, _ = _windowed_outcome(
        sites, t_land_obs_offset=0.0,
        seated_window=(ex.CAUGHT_WINDOW_S + 0.01, ex.CAUGHT_WINDOW_S + 0.20))
    assert len(experiences) == 1
    assert experiences[0].caught is False


def test_the_verdict_latches_and_a_re_thrown_ball_cannot_retract_it(sites):
    """SEATED for one tick only, then EMPTY for the rest of the window — which
    is what a chained catch-and-throw looks like, the ball leaving again before
    the row finalises."""
    experiences, _ = _windowed_outcome(
        sites, t_land_obs_offset=0.05, seated_window=(0.06, 0.07))
    assert len(experiences) == 1
    assert experiences[0].caught is True


def test_a_wild_observed_landing_cannot_defer_the_row_AT_ALL(sites):
    """A diverged tracker estimate no longer defers the row by the cap — it is
    refused at admission by ``memory.APEX_RATIO_BAND`` (2026-09-16), so the
    row never has an observed landing to hang its window on and closes on the
    SCHEDULE, naming the reason.

    Before, this test asserted the opposite half of the same worry: that such
    an estimate deferred the close by a BOUNDED amount and then WROTE a row.
    Writing it was the contamination. The cap still exists for an in-band late
    landing and its arithmetic is pinned by
    ``test_the_window_bounds_are_a_pure_function_of_the_row``.
    """
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    land = _land(p1, t_sched + 5.0)
    experiences = []
    lines = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: land,
                         observer=lambda b, t: 'EMPTY',
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    t_close = t_sched + ex.CAUGHT_WINDOW_S
    while t < t_close - 0.02:
        lines.extend(x.tick(t))
        t += 0.01
    assert not any('OUTCOME' in ln for ln in lines)
    while t < t_close + ex.CAUGHT_LAND_DEFER_CAP_S:
        lines.extend(x.tick(t))
        t += 0.01
    assert experiences == []
    out = [ln for ln in lines if 'OUTCOME' in ln]
    assert len(out) == 1
    assert 'no row: observed apex' in out[0] and 'refused' in out[0]
    assert float(out[0].split()[0]) == pytest.approx(t_close, abs=0.011)


def test_an_unobserved_landing_still_leaves_no_row(sites):
    """The "no landing -> no row" rule is untouched: the window falls back to
    the SCHEDULED landing and the row is dropped, not deferred."""
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    experiences = []
    lines = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: None,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_sched + ex.CAUGHT_WINDOW_S + 0.10:
        lines.extend(x.tick(t))
        t += 0.01
    assert experiences == []
    assert any('no landing estimate was ever observed' in ln for ln in lines)


def test_the_window_bounds_are_a_pure_function_of_the_row():
    """:meth:`_outcome_window` -- the arithmetic, stated once."""
    import numpy as _np
    mk = lambda t_obs: ex._PendingOutcome(
        ball_id=0, x=_np.zeros(3), u=_np.zeros(3), t_release_s=0.0,
        t_land_scheduled_s=10.0, target_xy_mm=_np.zeros(2),
        best_landing=(None if t_obs is None else _fit_landing(
            pos_mm=_np.zeros(3), vel_mm_s=_np.zeros(3), t_land_abs_s=t_obs)))
    # No landing: both bounds hang off the schedule.
    assert ex.SkillExecutor._outcome_window(mk(None)) == (
        pytest.approx(10.0 - ex.CAUGHT_LEAD_S),
        pytest.approx(10.0 + ex.CAUGHT_WINDOW_S))
    # A LATE landing moves the close; the open stays on the earlier schedule.
    assert ex.SkillExecutor._outcome_window(mk(10.2)) == (
        pytest.approx(10.0 - ex.CAUGHT_LEAD_S),
        pytest.approx(10.2 + ex.CAUGHT_WINDOW_S))
    # An EARLY landing moves the open; the close stays on the later schedule.
    assert ex.SkillExecutor._outcome_window(mk(9.9)) == (
        pytest.approx(9.9 - ex.CAUGHT_LEAD_S),
        pytest.approx(10.0 + ex.CAUGHT_WINDOW_S))
    # The lead never reaches back past the RELEASE.
    late = ex._PendingOutcome(
        ball_id=0, x=np.zeros(3), u=np.zeros(3), t_release_s=9.95,
        t_land_scheduled_s=10.0, target_xy_mm=np.zeros(2))
    assert ex.SkillExecutor._outcome_window(late)[0] == pytest.approx(9.95)
    # A WILD landing is clamped to the cap.
    assert ex.SkillExecutor._outcome_window(mk(99.0))[1] == pytest.approx(
        10.0 + ex.CAUGHT_LAND_DEFER_CAP_S + ex.CAUGHT_WINDOW_S)


def test_no_observer_defaults_caught_to_false(sites):
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_land)
    experiences = []
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: land,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert experiences[0].caught is False


def test_a_shadow_landed_throw_is_never_read_caught(sites):
    """The columns Stop's cross-site last throw (owner decision D2,
    2026-09-30, R5 rescope, E1'): ``Skill.shadow_landing=True`` is the ONE
    explicit flag the schedule sets (:func:`~jugglebot.motion.skills.
    schedule.compile_columns`) -- read straight off the skill here, never
    inferred from "what comes after it in the schedule" (plan § 0). A
    possession sensor reading SEATED throughout (the ball ALREADY held from
    the PREVIOUS catch) must not verdict this row caught, even though the
    observer never once reads EMPTY, and the row must never reach the
    learner's memory (``u = y_d`` exactly -- there is nothing for a fit to
    learn against, and this segment shape was never box-swept). The ordinary
    ``_single_throw_schedule`` (``shadow_landing`` defaults False) pins the
    fix is scoped to the flag, not a blanket change to how SEATED evidence is
    read."""
    p1, p2 = sites
    t_release = ROS_T0
    t_land = t_release + FLIGHT_S

    shadow_skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_release,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p2,
              shadow_landing=True),
        Skill(kind=sg.REST, ball_id=0, site=p1, t_abs_s=t_land + sg.REST_TAIL_S,
              window_s=sg.REST_TAIL_S),
    )
    shadow_sch = Schedule(pattern='columns', skills=shadow_skills,
                          flight_s=FLIGHT_S, beat_s=0.578, transit_s=0.278,
                          dwell_s=0.30, t0_abs_s=t_release - LAUNCH_S)
    assert shadow_sch.skills[0].shadow_landing is True

    ordinary_sch = _single_throw_schedule(p1, ball_id=0, t_release=t_release)
    assert ordinary_sch.skills[0].shadow_landing is False

    land = _fit_landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_land)
    ordinary_land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                                 t_land_abs_s=t_land)

    def run(sch, fit):
        inst = _FakeInstaller()
        experiences = []
        x = ex.SkillExecutor(sch, inst, tracker=lambda b: fit,
                             observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                             on_experience=experiences.append)
        t = sch.skills[0].dispatch_s() - 0.01
        t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
        lines = []
        while t < t_end:
            lines.extend(x.tick(t))
            t += 0.02
        return experiences, lines

    shadow_exp, shadow_lines = run(shadow_sch, land)
    # NO memory row: `on_experience` must never be called for a shadow-landed
    # throw (E2 adjudication, 2026-09-30) -- the pending row still finalises
    # (the operator gets an OUTCOME line) but nothing is appended here.
    assert shadow_exp == []
    outcome = [ln for ln in shadow_lines if 'OUTCOME' in ln][0]
    assert 'caught=False' in outcome
    assert 'landed on the held ball, by design; not counted' in outcome

    # The SAME evidence (SEATED throughout), on the ordinary schedule
    # (``shadow_landing=False``, the pre-Stop shape every earlier rung used),
    # still reads caught=True AND still writes a memory row: the fix is
    # scoped to the flag, not a blanket change.
    ordinary_exp, ordinary_lines = run(ordinary_sch, ordinary_land)
    assert ordinary_exp[0].caught is True
    ordinary_outcome = [ln for ln in ordinary_lines if 'OUTCOME' in ln][0]
    assert 'landed on the held ball' not in ordinary_outcome


def _hop_setup(sites, learner, lateral_authority_m=None, target_is_p2=True,
               hop_lateral_authority_m=None):
    """A one-THROW hop schedule (release P1, target P2 -- the sitting-7 shape,
    y_d = (0, APEX_M)) plus an executor wired with ``learner``."""
    p1, p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    hop_skill = dataclasses.replace(sch.skills[0], entry_hop=True,
                                    target=p2 if target_is_p2 else p1)
    sch = dataclasses.replace(sch, skills=(hop_skill,))
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, learner=learner,
                         lateral_authority_m=lateral_authority_m,
                         hop_lateral_authority_m=hop_lateral_authority_m)
    lines = x.tick(sch.skills[0].dispatch_s())
    return sch, inst, x, lines


def test_an_entry_hop_throw_borrows_the_p1_column_correction(sites):
    """Sitting 7 (bag 2026-10-11_15-14-11, owner decision 2026-10-11): the
    bypassed hop flew apex 1.010-1.021 m against 0.95 (+38..+43 ms late,
    P2 catch LIMIT_JERK 238-258k > 200k). The hop now queries the learner at
    the release site's column context -- exactly the (x, y_d) a P1 column
    throw uses -- and commands ``y_d + (u - y_d)``: the commanded apex equals
    the column query's (0.871 for y_d 0.95), the lateral target stays at the
    cross-site P2 catch point plus the lateral correction."""
    p1, p2 = sites
    learner = _FakeLearner(u=[0.0, -0.010, 0.871])
    sch, inst, x, lines = _hop_setup(sites, learner)
    assert len(learner.calls) == 1
    qx, qy = learner.calls[0]
    # same query a P1 column throw (release P1, zero offset) would make
    assert np.allclose(qx, [p1.cup_mm[0] / 1000.0, p1.cup_mm[1] / 1000.0,
                            0.0, 0.0])
    assert np.allclose(qy, [0.0, 0.0, APEX_M])
    _kind, terminal, _t, _b = inst.calls[0]
    assert terminal.flight_s == pytest.approx(sc.flight_s(0.871), abs=1e-9)
    assert terminal.flight_s != pytest.approx(sc.flight_s(APEX_M))
    assert np.allclose(terminal.target_mm,
                       p2.catch_site_mm() + np.array([0.0, -10.0, 0.0]))
    assert any('HOP-COMMAND skill 0' in ln
               and 'old-API Learner: no holding_start row' in ln
               for ln in lines)


def test_an_entry_hop_without_a_learner_commands_y_d(sites):
    """No learner => ``u = y_d`` as before the 2026-10-11 change."""
    _p1, p2 = sites
    sch, inst, x, lines = _hop_setup(sites, None)
    _kind, terminal, _t, _b = inst.calls[0]
    assert np.allclose(terminal.target_mm, p2.catch_site_mm())
    assert terminal.flight_s == pytest.approx(sc.flight_s(APEX_M))
    assert not any('HOP-COMMAND' in ln for ln in lines)


def test_an_entry_hop_falls_back_to_y_d_when_the_learner_fails(sites):
    """A learner that raises (or returns non-finite) never refuses the hop:
    it falls back to the old bypass ``u = y_d`` and notes it."""
    _p1, p2 = sites
    for learner in (_FakeLearner(raise_value_error=True),
                    _FakeLearner(u=[0.0, 0.0, float('nan')])):
        sch, inst, x, lines = _hop_setup(sites, learner)
        _kind, terminal, _t, _b = inst.calls[0]
        assert np.allclose(terminal.target_mm, p2.catch_site_mm())
        assert terminal.flight_s == pytest.approx(sc.flight_s(APEX_M))
        assert any('HOP-COMMAND' in ln and 'failed' in ln for ln in lines)


def test_an_entry_hop_lateral_correction_is_clipped_to_the_authority(sites):
    """The learner's lateral correction obeys ``lateral_authority_m`` (20 mm
    live) about the hop's cross-site target."""
    _p1, p2 = sites
    learner = _FakeLearner(u=[0.080, -0.080, 0.871])
    sch, inst, x, lines = _hop_setup(sites, learner, lateral_authority_m=0.020)
    _kind, terminal, _t, _b = inst.calls[0]
    assert np.allclose(terminal.target_mm,
                       p2.catch_site_mm() + np.array([20.0, -20.0, 0.0]))
    assert terminal.flight_s == pytest.approx(sc.flight_s(0.871), abs=1e-9)


#: The Hop's landing bias relative to its COMMAND [m] measured at Sitting 2026-12-06-robot-2 (fixed
#: Columns, n 19): it landed (+44, -47) mm off under the borrowed free_cup correction (-20, -30) mm,
#: so the plant moved it (+64, -17) mm from where it was commanded. Scatter sd (16, 11) mm.
HOP_BIAS_M = np.array([0.064, -0.017])
HOP_SD_M = np.array([0.016, 0.011])


def _hop_row(ctx, u, y, t):
    from jugglebot.motion.skills import memory as _mem
    return _mem.Experience(
        site_xy_m=np.asarray(ctx.site_xy_m), release_m=np.asarray(ctx.release_m),
        release_vel_mps=np.asarray(ctx.release_vel_mps), dwell_s=ctx.dwell_s,
        seat_offset_m=np.asarray(ctx.seat_offset_m), u=u, y=y, t_abs_s=t,
        ball_id=0, release_kind=ctx.release_kind, caught=True)


def test_the_hop_learns_its_own_offset_in_its_own_release_kind(sites):
    """2026-12-06 (owner: let the hop learn its own offset in the Memory). A
    REAL Learner whose free_cup law at P1 has learned a (+20, +30) mm offset
    from P1's vertical Throws, then 12 Hops from P1 that land (+64, -17) mm
    from their command (Sitting 2026-12-06-robot-2, with its measured
    scatter). Each Hop is commanded by the executor (lateral clip 30 mm about
    ``y_d``, and the Learner's Hop cap 30 mm: the authority before the owner's
    70 mm Hop-only limit of 2026-12-06, kept as the 30 mm case) and its row
    observed in kind ``holding_start``:

    * the first Hop commands the identity laterally (no holding_start rows),
      not the free_cup correction it used to borrow;
    * the Hop's rows never move a P1 vertical Throw's lateral command;
    * the command moves the right way (x down, y up) and converges: y to
      +17 mm (inside the clip), x to the clip's -30 mm, so the landing bias
      falls from |(+64, -17)| = 66 mm to about |(+34, 0)| = 34 mm. The x
      remainder is the clip's (an owner question, the clip is unchanged)."""
    from jugglebot.motion.skills import learner as _lr
    from jugglebot.motion.skills import plant_model as _pm
    p1, p2 = sites
    rng = np.random.default_rng(20261206)
    K_TRUE = 1.075
    learner = _lr.Learner(_pm.PlantModel(), _lr.LearnerConfig(
        c_max_xy_m=0.030, c_max_xy_hop_m=0.030))
    # P1's vertical (free_cup) Throws: 40 rows landing (+20, +30) mm off.
    col = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    probe = ex.SkillExecutor(col, _FakeInstaller(), learner=learner)
    y_d = np.array([0.0, 0.0, APEX_M])
    for i in range(40):
        c, (um_dy, um_apex) = probe._throw_context(
            col.skills[0], p1, p1.throw_site_mm(), p1, (np.zeros(2), APEX_M),
            np.zeros(2))
        u = learner.command(c, y_d)
        y = np.array([u[0] + 0.020, u[1] + 0.030, K_TRUE * u[2]])
        y[:2] += rng.normal(0.0, 0.004, 2)
        assert learner.observe(_hop_row(c, u, y, float(i)))
    assert c.release_kind == 'free_cup'
    col_before = learner.command(c, y_d)
    assert col_before[0] == pytest.approx(-0.020, abs=0.004)
    assert col_before[1] == pytest.approx(-0.030, abs=0.004)

    d_dys, biases = [], []
    for n in range(12):
        sch, inst, x, lines = _hop_setup(sites, learner,
                                         lateral_authority_m=0.030)
        _x, u_dy, u_apex = x._u_cache[0]
        ctx = x._ctx_cache[0]
        assert ctx.release_kind == 'holding_start'
        hop_line = [ln for ln in lines if 'HOP-COMMAND skill 0' in ln][0]
        assert 'holding_start rows used %d' % min(n, 16) in hop_line
        d_dys.append(np.asarray(u_dy, dtype=float))
        land = u_dy + HOP_BIAS_M + rng.normal(0.0, HOP_SD_M)
        biases.append(land)
        u = np.array([u_dy[0], u_dy[1], u_apex])
        assert learner.observe(_hop_row(ctx, u, np.array(
            [land[0], land[1], K_TRUE * u_apex]), 100.0 + n))
    # the first Hop: the identity laterally (the free_cup (-20, -30) is NOT borrowed)
    np.testing.assert_allclose(d_dys[0], [0.0, 0.0], atol=1e-12)
    # no contamination: a P1 vertical Throw's lateral command is bit-identical
    np.testing.assert_array_equal(learner.command(c, y_d)[:2], col_before[:2])
    # converged (the last four Hops): x at the clip, y at the bias, inside the clip
    late = np.array(d_dys[-4:])
    np.testing.assert_allclose(late[:, 0], -0.030, atol=1e-12)
    assert np.all(np.abs(late[:, 1] - 0.017) < 0.010), late[:, 1]
    mean_land = np.mean(biases[-4:], axis=0)
    assert np.hypot(*mean_land) < 0.045, mean_land     # was |(+64, -17)| = 66 mm


def test_the_hop_converges_within_the_scatter_under_its_own_authority(sites):
    """Owner 2026-12-06: a Hop-only lateral authority of 70 mm (executor clip
    ``hop_lateral_authority_m`` and the Learner's ``c_max_xy_hop_m``), every
    other Throw keeping 30 mm. Same plant as the 30 mm case above (P1's free_cup
    Throws +20, +30 mm off; Hops landing (+64, -17) mm off their command with
    the Sitting's scatter sd (16, 11) mm), 20 Hops at the node's launch values:

    * the first Hop is the identity laterally (owner accepted: the first one or
      two Hops of a Memory with no Hop rows fly uncorrected);
    * no command leaves the 70 mm box about ``y_d``;
    * the last 8 Hops land within the scatter: |mean| under one sd per axis
      (the x remainder is the residual memory's trust, alpha <= k / (k + w0) =
      0.889 of 64 mm, about 7 mm);
    * a P1 vertical Throw's lateral command is bit-identical before and after."""
    from jugglebot.motion.skills import learner as _lr
    from jugglebot.motion.skills import plant_model as _pm
    p1, p2 = sites
    rng = np.random.default_rng(20261206)
    K_TRUE = 1.075
    learner = _lr.Learner(_pm.PlantModel(), _lr.LearnerConfig(
        c_max_xy_m=0.030, c_max_xy_hop_m=0.070))
    col = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    probe = ex.SkillExecutor(col, _FakeInstaller(), learner=learner)
    y_d = np.array([0.0, 0.0, APEX_M])
    for i in range(40):
        c, _um = probe._throw_context(
            col.skills[0], p1, p1.throw_site_mm(), p1, (np.zeros(2), APEX_M),
            np.zeros(2))
        u = learner.command(c, y_d)
        y = np.array([u[0] + 0.020, u[1] + 0.030, K_TRUE * u[2]])
        y[:2] += rng.normal(0.0, 0.004, 2)
        assert learner.observe(_hop_row(c, u, y, float(i)))
    col_before = learner.command(c, y_d)

    d_dys, lands = [], []
    for n in range(20):
        sch, inst, x, lines = _hop_setup(sites, learner,
                                         lateral_authority_m=0.030,
                                         hop_lateral_authority_m=0.070)
        _x, u_dy, u_apex = x._u_cache[0]
        ctx = x._ctx_cache[0]
        assert ctx.release_kind == 'holding_start'
        d_dys.append(np.asarray(u_dy, dtype=float))
        land = u_dy + HOP_BIAS_M + rng.normal(0.0, HOP_SD_M)
        lands.append(land)
        u = np.array([u_dy[0], u_dy[1], u_apex])
        assert learner.observe(_hop_row(ctx, u, np.array(
            [land[0], land[1], K_TRUE * u_apex]), 100.0 + n))
    d_dys = np.array(d_dys)
    np.testing.assert_allclose(d_dys[0], [0.0, 0.0], atol=1e-12)
    assert np.all(np.abs(d_dys) <= 0.070 + 1e-12)
    assert np.any(d_dys[:, 0] < -0.045)          # x went past the old 30 mm
    mean_land = np.mean(lands[-8:], axis=0)
    assert np.all(np.abs(mean_land) < HOP_SD_M), mean_land
    # lateral part bit-identical (its apex follows the shared K by design)
    np.testing.assert_array_equal(learner.command(c, y_d)[:2], col_before[:2])


def test_the_hop_authority_reaches_both_clips_and_a_vertical_throw_keeps_30_mm(
        sites, monkeypatch):
    """The Hop's own authority (70 mm) is the clip at BOTH places the Hop's
    lateral command is bounded in the executor: :meth:`_hop_command` and the
    Hop's envelope fallback (the model command) in :meth:`_command_u`. A
    vertical Throw with the same over-large Learner answer is still clipped at
    ``lateral_authority_m`` (30 mm), and an executor built without
    ``hop_lateral_authority_m`` clips the Hop at ``lateral_authority_m`` as
    before 2026-12-06."""
    p1, p2 = sites
    big = [-0.090, 0.090, APEX_M]
    # (1) _hop_command's clip
    _s, inst, x, _l = _hop_setup(sites, _FakeLearner(u=big),
                                 lateral_authority_m=0.030,
                                 hop_lateral_authority_m=0.070)
    assert x.hop_lateral_authority_m == pytest.approx(0.070)
    np.testing.assert_allclose(inst.calls[0][1].target_mm,
                               p2.catch_site_mm() + [-70.0, 70.0, 0.0])
    _s, inst, _x, _l = _hop_setup(sites, _FakeLearner(u=big),
                                  lateral_authority_m=0.030)
    np.testing.assert_allclose(inst.calls[0][1].target_mm,
                               p2.catch_site_mm() + [-30.0, 30.0, 0.0])
    # (2) a vertical Throw keeps lateral_authority_m
    col = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    inst = _FakeInstaller()
    xv = ex.SkillExecutor(col, inst, learner=_FakeLearner(u=big),
                          lateral_authority_m=0.030,
                          hop_lateral_authority_m=0.070)
    xv.tick(col.skills[0].dispatch_s())
    np.testing.assert_allclose(inst.calls[0][1].target_mm,
                               p1.catch_site_mm() + [-30.0, 30.0, 0.0])
    # (3) the Hop's envelope fallback: the model command is clipped at 70 mm
    seen = {}
    sch = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    hop = dataclasses.replace(sch.skills[0], entry_hop=True, target=p2)
    sch = dataclasses.replace(sch, skills=(hop,))
    xf = ex.SkillExecutor(sch, _FakeInstaller(), learner=_FakeLearner(u=big),
                          checker=lambda *a, **k: None,
                          lateral_authority_m=0.030,
                          hop_lateral_authority_m=0.070)
    monkeypatch.setattr(
        xf, '_context_or_refuse',
        lambda *a, **k: (None, (np.array([-0.090, 0.090]), APEX_M)))

    def _resolve(idx, release_mm, target, u_cand, u_model):
        seen['model'] = u_model
        return u_model
    monkeypatch.setattr(xf, '_resolve_throw_envelope', _resolve)
    u_dy, _apex = xf._command_u(0, p1, p2, (np.zeros(2), APEX_M),
                                entry_hop=True,
                                online_release_mm=p1.throw_site_mm())
    np.testing.assert_allclose(seen['model'][0], [-0.070, 0.070])
    np.testing.assert_allclose(u_dy, [-0.070, 0.070])


def test_a_shadow_landing_throw_still_bypasses_the_learner(sites):
    """`shadow_landing` keeps its plain bypass (2026-10-11 change is hop only)."""
    p1, p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    sk = dataclasses.replace(sch.skills[0], shadow_landing=True, target=p2)
    sch = dataclasses.replace(sch, skills=(sk,))
    inst = _FakeInstaller()
    learner = _FakeLearner(u=[0.5, 0.5, 5.0])
    x = ex.SkillExecutor(sch, inst, learner=learner)
    x.tick(sch.skills[0].dispatch_s())
    assert learner.calls == []
    _kind, terminal, _t, _b = inst.calls[0]
    assert np.allclose(terminal.target_mm, p2.catch_site_mm())
    assert terminal.flight_s == pytest.approx(sc.flight_s(APEX_M))


def test_an_entry_hop_throw_writes_a_holding_start_row_and_reports_normally(sites):
    """The Holding start's THROW 0 writes its memory row in its OWN release
    kind, ``holding_start`` (2026-12-06, owner: let the hop learn its own
    offset; until then it wrote none, because a cross-site throw from the
    feed site keyed by that site's xy alone would have pooled with the
    site's vertical column throws). It has none of ``shadow_landing``'s
    possession-latch override: this ball is caught in the ordinary way, so
    `caught` reads normally and the OUTCOME line is reported exactly like
    any other throw's, just tagged so an operator can tell it was the
    Holding start."""
    p1, p2 = sites
    t_release = ROS_T0
    t_land = t_release + FLIGHT_S
    hop_skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p2, t_abs_s=t_release,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1,
              entry_hop=True),
        Skill(kind=sg.REST, ball_id=0, site=p1, t_abs_s=t_land + sg.REST_TAIL_S,
              window_s=sg.REST_TAIL_S),
    )
    hop_sch = Schedule(pattern='columns', skills=hop_skills,
                       flight_s=FLIGHT_S, beat_s=0.578, transit_s=0.278,
                       dwell_s=0.30, t0_abs_s=t_release - LAUNCH_S)
    assert hop_sch.skills[0].entry_hop is True
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                        t_land_abs_s=t_land)
    inst = _FakeInstaller()
    experiences = []
    # a correcting learner is wired: the row is written, in its own kind.
    x = ex.SkillExecutor(hop_sch, inst, tracker=lambda b: land,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         learner=_FakeLearner(u=[0.0, 0.0, 0.871]),
                         on_experience=experiences.append)
    t = hop_sch.skills[0].dispatch_s() - 0.01
    t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
    lines = []
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02
    # ONE row, kind holding_start; `caught` reads NORMALLY (the observer saw
    # SEATED evidence for THIS ball's own catch, not a latched-over reading).
    assert len(experiences) == 1
    assert experiences[0].release_kind == 'holding_start'
    assert experiences[0].caught is True
    outcome = [ln for ln in lines if 'OUTCOME' in ln][0]
    assert 'no learner row' not in outcome
    assert 'caught=True' in outcome
    assert 'Holding start' in outcome


# ── one sensor, one row per tick (2026-09-16, the audit on the R2/R3 columns
# operating point) ───────────────────────────────────────────────────────
#
# The defect: ``_advance_outcomes`` read the observer once per PENDING ROW,
# so with two balls in flight (columns, beat ~0.58 s) two rows' verdict
# windows (up to 0.80 s wide) can both be open on the same tick, and one
# ball's SEATED cup latched BOTH rows even though the observer is one
# physical sensor blind to ``ball_id``. The fix attributes a SEATED sample to
# the single open row whose expected landing (``_landing_instant``) is
# nearest the sampled tick.

def _mk_pending(ball_id, t_release, t_land_scheduled):
    return ex._PendingOutcome(
        ball_id=ball_id, x=np.zeros(3), u=np.zeros(3), t_release_s=t_release,
        t_land_scheduled_s=t_land_scheduled, target_xy_mm=np.zeros(2))


def test_a_seated_sample_nearer_ball_bs_landing_latches_only_b(sites):
    p1, _p2 = sites
    t_a = ROS_T0 + FLIGHT_S
    t_b = t_a + 0.15                    # close enough that the windows overlap
    pend_a = _mk_pending(0, ROS_T0, t_a)
    pend_b = _mk_pending(1, ROS_T0 + 0.1, t_b)
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    seen = []

    def observer(ball_id, t):
        seen.append((ball_id, t))
        return ex.CAUGHT_EVIDENCE

    x = ex.SkillExecutor(sch, _FakeInstaller(), observer=observer)
    x._pending_outcomes = [pend_a, pend_b]

    t_tick = t_b                        # exactly ball B's expected landing
    wa = ex.SkillExecutor._outcome_window(pend_a)
    wb = ex.SkillExecutor._outcome_window(pend_b)
    assert wa[0] <= t_tick <= wa[1] and wb[0] <= t_tick <= wb[1]   # both open

    x._advance_outcomes(t_tick)
    assert pend_b.caught_seen is True
    assert pend_a.caught_seen is False
    assert len(seen) == 1                       # one read attributed once


def test_a_seated_sample_nearer_ball_as_landing_latches_only_a(sites):
    p1, _p2 = sites
    t_a = ROS_T0 + FLIGHT_S
    t_b = t_a + 0.15
    pend_a = _mk_pending(0, ROS_T0, t_a)
    pend_b = _mk_pending(1, ROS_T0 + 0.1, t_b)
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)

    x = ex.SkillExecutor(sch, _FakeInstaller(),
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE)
    x._pending_outcomes = [pend_a, pend_b]

    t_tick = t_a + 0.06                 # nearer A's landing than B's
    wa = ex.SkillExecutor._outcome_window(pend_a)
    wb = ex.SkillExecutor._outcome_window(pend_b)
    assert wa[0] <= t_tick <= wa[1] and wb[0] <= t_tick <= wb[1]   # both open

    x._advance_outcomes(t_tick)
    assert pend_a.caught_seen is True
    assert pend_b.caught_seen is False


def test_a_single_pending_row_still_latches_as_before(sites):
    p1, _p2 = sites
    t_a = ROS_T0 + FLIGHT_S
    pend_a = _mk_pending(0, ROS_T0, t_a)
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    x = ex.SkillExecutor(sch, _FakeInstaller(),
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE)
    x._pending_outcomes = [pend_a]
    x._advance_outcomes(t_a)
    assert pend_a.caught_seen is True


def test_a_columns_schedule_attributes_every_catch_to_its_own_ball(limits_r5,
                                                                  geom):
    """The end-to-end shape: a real ``compile_columns`` schedule (two balls,
    overlapping verdict windows at the R5 operating point -- moved from R2
    2026-10-05, the R2 point's final CATCH refuses LIMIT_JERK once the catch
    plane moved 830 -> 930 mm, and this test only needs a FEASIBLE schedule
    to exercise the attribution logic) run through the real chain with a
    shared, ``ball_id``-blind observer that reads SEATED continuously. Every
    released ball must still finalise ``caught=True`` on its own row -- one
    ball's cup never steals another's verdict."""
    sites_ = si.columns_sites(R5_SEPARATION_MM)
    sched = sc.compile_columns(
        sc.Pattern(sites=sites_, apex_m=R5_APEX_M, dwell_s=R5_DWELL_S,
                  n_throws=6), T0_ABS)
    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = {}
    for sk in sched.skills:
        if sk.kind == sg.CATCH:
            landings.setdefault(sk.ball_id, []).append(_fit_landing(
                pos_mm=sk.site.catch_site_mm(), vel_mm_s=arrival.copy(),
                t_land_abs_s=float(sk.t_abs_s)))
    clock = {'t': T0_ABS - 1.0}

    def tracker(ball_id):
        for land in landings.get(ball_id, ()):
            if land.t_land_abs_s > clock['t'] - 0.05:
                return land
        return None

    state = {'record': None}

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = (_rest_state(sites_[0].rest_site_mm()) if rec is None else None)
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r5, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        state['record'] = new_rec
        return res

    experiences = []
    execu = ex.SkillExecutor(sched, installer, tracker=tracker,
                             observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                             on_experience=experiences.append)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 1.5
    t = clock['t']
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += DT / 10.0

    assert not execu.attempt_ended, execu.end_code
    # 6 registered rows (the launch THROW plus the 5 chained catch-with-
    # then_throw releases; the final standalone CATCH carries no then_throw
    # and registers nothing). The last row's own release has no matching
    # CATCH left in the schedule to seed a tracker landing for, so it drops
    # with "no landing estimate" -- a real, expected drop, not this fix's
    # concern -- leaving 5 rows that finalise, each on its own ball.
    assert len(experiences) == 5
    assert all(e.caught for e in experiences)


# ---------------------------------------------------------------------------
# R3 — the PORT@R3 precondition ladder (INVARIANTS.md § 8)
# ---------------------------------------------------------------------------
#
# ``observations`` gates all three ladder behaviours in one switch (see
# ``SkillExecutor``'s docstring): the pre-dispatch ladder below, the
# ``ABORTED_MODE_CHANGED`` mid-attempt check, and ``ABORTED_NO_RELEASE``.
# With no ``observations`` wired every test above this line is unaffected —
# that is the whole point of gating on it, not on ``observer``.

def _obs(**over) -> ex.Observations:
    """An all-clear :class:`~jugglebot.motion.skills.executor.Observations`
    with the named fields overridden — one flipped field, one refused code."""
    fields = dict(mocap_fresh=True, hand_fresh=True, levelled=True,
                  ball_evidence=bp.EVIDENCE_SEATED, in_trajectory_mode=True)
    fields.update(over)
    return ex.Observations(**fields)


def _single_catch_schedule(site, ball_id, t_land):
    """One standalone CATCH — enough to exercise the ladder's non-launch rows
    without a preceding THROW (whose own launch checks would otherwise fire
    first against the same shared ``obs``)."""
    skills = (Skill(kind=sg.CATCH, ball_id=ball_id, site=site, t_abs_s=t_land,
                    window_s=0.278),)
    return Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S, beat_s=FLIGHT_S,
                    transit_s=0.278, dwell_s=0.30, t0_abs_s=t_land - FLIGHT_S)


@pytest.mark.parametrize('field, value, code', [
    ('mocap_fresh', False, 'REJECTED_MOCAP_STALE'),
    ('robot_frame_known', False, 'REJECTED_ROBOT_FRAME_UNKNOWN'),
    ('robot_frame_settled', False, 'REJECTED_ROBOT_FRAME_SETTLING'),
    ('levelled', False, 'REJECTED_NOT_LEVELLED'),
    ('hand_fresh', False, 'REJECTED_HAND_STALE'),
    ('ball_evidence', bp.EVIDENCE_UNKNOWN, 'REJECTED_BALL_UNKNOWN'),
    ('ball_evidence', bp.EVIDENCE_EMPTY, 'REJECTED_NO_BALL'),
])
def test_a_launch_throw_refuses_each_ladder_row_alone(sites, field, value, code):
    """Each PORT@R3 row fails ALONE, on a fresh-origin (launch) THROW — one
    flipped observation, one code, and the installer never reached."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    want = getattr(ex, code)
    obs = _obs(**{field: value})
    x = ex.SkillExecutor(sch, inst, observations=lambda t: obs)
    lines = x.tick(sch.skills[0].dispatch_s())

    assert x.attempt_ended and x.end_code == want
    assert inst.calls == []
    assert want in lines[0]


def test_a_phantom_throw_dispatches_on_an_empty_cup_with_no_ball_evidence_refusal(sites):
    """B2 (`columns_1ball_fed`, R5 sitting 4): `_dispatch`'s ladder call
    (``launch=skill.kind == THROW and not schedule.is_phantom(ball_id)``)
    must not demand ball evidence for a phantom's THROW — an empty cup is
    its normal state (`schedule.Pattern.phantom_balls`'s docstring). Same
    fresh-origin launch shape as `test_a_launch_throw_refuses_each_ladder_
    row_alone`'s own `EVIDENCE_EMPTY` row, just phantom this time: that
    row refuses `REJECTED_NO_BALL`; this one must install instead."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    sch = dataclasses.replace(sch, phantom_balls=(0,))
    inst = _FakeInstaller()
    obs = _obs(ball_evidence=bp.EVIDENCE_EMPTY)
    x = ex.SkillExecutor(sch, inst, observations=lambda t: obs)
    lines = x.tick(sch.skills[0].dispatch_s())

    assert not x.attempt_ended, lines
    assert ex.REJECTED_NO_BALL not in lines[0]
    assert ex.REJECTED_BALL_UNKNOWN not in lines[0]
    throw_calls = [c for c in inst.calls if c[0] == sg.THROW]
    assert len(throw_calls) == 1


def test_a_fully_failing_observation_reports_every_row_at_once(sites):
    """The runsheet rehearsal reports every refusal together (Workflow Rules:
    "make gates report every refusal at once"): the log line names all five
    applicable codes even though only the first (dependency order) ends the
    attempt."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    obs = _obs(mocap_fresh=False, hand_fresh=False, robot_frame_known=False,
               robot_frame_settled=False,
               levelled=False, ball_evidence=bp.EVIDENCE_UNKNOWN)
    x = ex.SkillExecutor(sch, inst, observations=lambda t: obs)
    lines = x.tick(sch.skills[0].dispatch_s())

    assert x.end_code == ex.REJECTED_MOCAP_STALE
    for code in (ex.REJECTED_MOCAP_STALE, ex.REJECTED_ROBOT_FRAME_UNKNOWN,
                ex.REJECTED_ROBOT_FRAME_SETTLING,
                ex.REJECTED_NOT_LEVELLED,
                ex.REJECTED_HAND_STALE, ex.REJECTED_BALL_UNKNOWN):
        assert code in lines[0]
    assert ex.REJECTED_NO_BALL not in lines[0]     # UNKNOWN, not EMPTY
    assert inst.calls == []


def test_precondition_refusals_direct_order_and_launch_gate():
    """The pure function itself: dependency order, and the launch-only rows
    absent from a non-launch (CATCH) call even when they would fail."""
    all_bad = _obs(mocap_fresh=False, hand_fresh=False,
                   levelled=False, ball_evidence=bp.EVIDENCE_EMPTY)
    assert ex.precondition_refusals(all_bad, launch=True) == [
        ex.REJECTED_MOCAP_STALE, ex.REJECTED_NOT_LEVELLED,
        ex.REJECTED_HAND_STALE, ex.REJECTED_NO_BALL]
    assert ex.precondition_refusals(all_bad, launch=False) == [
        ex.REJECTED_MOCAP_STALE, ex.REJECTED_NOT_LEVELLED,
        ex.REJECTED_HAND_STALE]
    assert ex.precondition_refusals(_obs(), launch=True) == []
    # The robot-frame row sits right after the mocap row and, like it, is
    # dropped for a REST (a REST does not aim).
    no_frame = _obs(mocap_fresh=False, robot_frame_known=False,
                    levelled=False)
    assert ex.precondition_refusals(no_frame, launch=False) == [
        ex.REJECTED_MOCAP_STALE, ex.REJECTED_ROBOT_FRAME_UNKNOWN,
        ex.REJECTED_NOT_LEVELLED]
    assert ex.precondition_refusals(no_frame, launch=False,
                                    skip_mocap=True) == [
        ex.REJECTED_NOT_LEVELLED]
    # The settling row follows the UNKNOWN row, defaults True, and is dropped
    # for a REST like it.
    assert ex.Observations.__dataclass_fields__[
        'robot_frame_settled'].default is True
    settling = _obs(robot_frame_known=False, robot_frame_settled=False)
    assert ex.precondition_refusals(settling, launch=False) == [
        ex.REJECTED_ROBOT_FRAME_UNKNOWN, ex.REJECTED_ROBOT_FRAME_SETTLING]
    assert ex.precondition_refusals(settling, launch=False,
                                    skip_mocap=True) == []


def test_a_catch_only_checks_the_non_launch_rows(sites):
    """A CATCH is never a launch: the ball-evidence rows do not apply, even
    set to fail."""
    _p1, p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_catch_schedule(p2, ball_id=0, t_land=t_land)
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_land)
    obs = _obs(ball_evidence=bp.EVIDENCE_UNKNOWN)
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(land),
                         observations=lambda t: obs)
    x.tick(sch.skills[0].dispatch_s())

    assert not x.attempt_ended
    assert len(inst.calls) == 1 and inst.calls[0][0] == sg.CATCH


def test_a_non_fresh_rest_is_exempt_from_the_ladder(sites):
    """The schedule's CLOSING REST (idx > 0, spliced onto the live plan) is
    checked against nothing, even a fully-failing observation — only the
    OPENING (fresh-origin, idx 0) REST is ever checked (Unit B, R3 first
    sitting, 2026-09-13)."""
    sch = _schedule(sites)          # THROW, CATCH, REST — REST is idx 2
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=sch.skills[1].t_abs_s)
    state = {'good': True}
    x = ex.SkillExecutor(
        sch, inst, tracker=_tracker(land),
        observations=lambda t: (_obs() if state['good'] else _obs(
            mocap_fresh=False, hand_fresh=False, levelled=False,
            ball_evidence=bp.EVIDENCE_UNKNOWN)))
    x.tick(sch.skills[0].dispatch_s())            # THROW, all-clear obs
    x.tick(sch.skills[1].dispatch_s())             # CATCH, all-clear obs
    assert not x.attempt_ended and len(inst.calls) == 2

    state['good'] = False                          # everything now failing
    x.tick(sch.skills[2].dispatch_s())              # REST, idx 2 — not fresh

    assert not x.attempt_ended
    assert len(inst.calls) == 3 and inst.calls[2][0] == sg.REST


# ── The hand-park row is RETIRED (2026-09-16) — a fresh origin is no longer
# refused for where the hand IS ────────────────────────────────────────────

def _fresh_rest_schedule(site):
    """A single-skill schedule whose only skill (idx 0) is a REST — always a
    fresh origin by `_dispatch`'s rule."""
    skills = (Skill(kind=sg.REST, ball_id=0, site=site, t_abs_s=ROS_T0,
                    window_s=sg.REST_TAIL_S),)
    return Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S, beat_s=FLIGHT_S,
                    transit_s=FLIGHT_S, dwell_s=0.3,
                    t0_abs_s=ROS_T0 - sg.REST_TAIL_S)


def test_the_ladder_has_no_hand_position_row_at_all():
    """`REJECTED_HAND_NOT_PARKED` and the two observations that fed it are
    GONE from the module (owner decision, 2026-09-16) — asserted on the
    module surface, because a row that merely stops firing would come back
    the next time someone adds a `fresh_origin=` argument.

    The class it stood proxy for is enforced at the SEED instead
    (`trajectory_node._cycle_start_state`, tested in
    `tests/ros/test_install_segment.py`)."""
    assert not hasattr(ex, 'REJECTED_HAND_NOT_PARKED')
    fields = set(ex.Observations.__dataclass_fields__)
    assert 'hand_at_seed' not in fields and 'hand_at_park' not in fields
    # ...and the retired argument that gated it.
    import inspect
    params = inspect.signature(ex.precondition_refusals).parameters
    assert 'fresh_origin' not in params


def test_a_fresh_origin_rest_off_the_park_is_accepted(sites):
    """THE REGRESSION THIS RETIREMENT EXISTS FOR (2026-09-16, bag
    `2026-09-16_14-16-38`): after an attempt ended `SPLICE_TOO_LATE` and
    installed a hold at +0.5639 rev, nine consecutive schedules were refused
    `REJECTED_HAND_NOT_PARKED` at skill 0 (the opening REST) — on a hand
    measured at +0.0001 rev, i.e. genuinely parked, because the bridge's
    `pos_cmd` echo had gone stale at the held value.

    The ladder now knows nothing about where the hand is, so the fresh-origin
    REST dispatches and the REST itself carries the hand to its settle site.
    There is no observation to flip here — which IS the assertion."""
    p1, _p2 = sites
    sch = _fresh_rest_schedule(p1)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, observations=lambda t: _obs())
    x.tick(sch.skills[0].dispatch_s())

    assert not x.attempt_ended and not x.end_code
    assert len(inst.calls) == 1 and inst.calls[0][0] == sg.REST


def test_a_fresh_origin_rest_still_refuses_a_stale_hand(sites):
    """`REJECTED_HAND_STALE` is KEPT and is now load-bearing: the seed the
    retirement relies on is reconciled against the ENCODER, so a stale
    encoder reading must still stop the attempt (the same fact one level
    down)."""
    p1, _p2 = sites
    sch = _fresh_rest_schedule(p1)
    inst = _FakeInstaller()
    obs = _obs(hand_fresh=False)
    x = ex.SkillExecutor(sch, inst, observations=lambda t: obs)
    lines = x.tick(sch.skills[0].dispatch_s())

    assert x.attempt_ended and x.end_code == ex.REJECTED_HAND_STALE
    assert inst.calls == []
    assert ex.REJECTED_HAND_STALE in lines[0]


def test_mode_change_mid_attempt_aborts_and_stops_further_dispatch(sites):
    sch = _schedule(sites)          # THROW, CATCH, REST
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=sch.skills[1].t_abs_s)
    state = {'mode': True}
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(land),
                         observations=lambda t: _obs(
                             in_trajectory_mode=state['mode']))
    x.tick(sch.skills[0].dispatch_s())
    assert len(inst.calls) == 1 and not x.attempt_ended

    state['mode'] = False
    lines = x.tick(sch.skills[0].dispatch_s() + 0.05)
    assert x.attempt_ended and x.end_code == ex.ABORTED_MODE_CHANGED
    assert ex.ABORTED_MODE_CHANGED in lines[0]

    # Nothing further dispatches, including the already-due CATCH.
    x.tick(sch.skills[2].dispatch_s() + 1.0)
    assert len(inst.calls) == 1


def test_a_refused_hand_lane_ends_the_attempt_and_stops_dispatch(sites):
    """``LANE_REFUSED`` (2026-09-18): the firmware refused the streamed
    lane's promotion and is HOLDING the hand, so the rest tail is NOT a safe
    end — every knot the plan walks on widens the deviation the guard measures.
    Read every tick, like the mode check, and never at dispatch alone: the
    refusal happens while a window streams, not when it installs."""
    sch = _schedule(sites)          # THROW, CATCH, REST
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=sch.skills[1].t_abs_s)
    state = {'refused': False}
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(land),
                         observations=lambda t: _obs(
                             hand_lane_refused=state['refused']))
    x.tick(sch.skills[0].dispatch_s())
    assert len(inst.calls) == 1 and not x.attempt_ended

    state['refused'] = True
    lines = x.tick(sch.skills[0].dispatch_s() + 0.05)
    assert x.attempt_ended and x.end_code == ex.LANE_REFUSED
    assert ex.LANE_REFUSED in lines[0]
    assert 'sched_refused' in lines[0]

    # Nothing further dispatches, including the already-due CATCH.
    x.tick(sch.skills[2].dispatch_s() + 1.0)
    assert len(inst.calls) == 1


def test_a_caller_that_cannot_observe_the_counter_is_unchanged(sites):
    """``hand_lane_refused`` defaults False, so the sim gate and every
    pre-2026-09-18 observer keep their exact behaviour."""
    assert ex.Observations(mocap_fresh=True, hand_fresh=True, levelled=True,
                           ball_evidence=bp.EVIDENCE_SEATED,
                           in_trajectory_mode=True).hand_lane_refused is False


def test_no_release_evidence_aborts_and_produces_no_row(sites):
    """``ABORTED_NO_RELEASE`` at a ROS-epoch clock: neither the observer nor
    the tracker ever reports evidence the ball left, so the grace deadline
    ends the attempt and the pending outcome is dropped -- no learner row."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    experiences = []
    x = ex.SkillExecutor(
        sch, inst, tracker=lambda b: None,
        observer=lambda ball_id, t: bp.EVIDENCE_SEATED,   # never EMPTY
        observations=lambda t: _obs(), on_experience=experiences.append)

    t_release = sch.skills[0].t_abs_s
    assert t_release == pytest.approx(ROS_T0)
    x.tick(sch.skills[0].dispatch_s())
    assert len(inst.calls) == 1
    lines = x.tick(t_release + ex.RELEASE_GRACE_S + 0.01)

    assert x.attempt_ended and x.end_code == ex.ABORTED_NO_RELEASE
    assert ex.ABORTED_NO_RELEASE in lines[0]
    assert experiences == []
    assert x.done


def _drive_to_no_release_deadline(sites, tracker_landing):
    """A single Throw whose release is never confirmed (possession stays
    SEATED); the tracker serves ``tracker_landing`` throughout. Returns
    ``(executor, lines, experiences)`` after the grace deadline."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    experiences = []
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: tracker_landing,
        observer=lambda ball_id, t: bp.EVIDENCE_SEATED,
        observations=lambda t: _obs(), on_experience=experiences.append)
    lines = []
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = ROS_T0 + ex.RELEASE_GRACE_S + 0.02
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02
    return x, lines, experiences


def test_a_confirmed_flight_refused_by_the_identity_bound_says_it_left_the_hand_wild(sites):
    """2026-12-06 A18 shape (wording only, INVARIANTS.md § 8): the Tracker
    fitted a flight at this release's instant, 221 mm off the Site (bound
    200 mm). The code, the dropped row and the stop path are exactly the
    plain no-release end's; only the text says the Ball left the Hand."""
    p1, _p2 = sites
    wild = _land(p1, ROS_T0 + FLIGHT_S, dx_mm=221.0, t_release=ROS_T0)
    x, lines, experiences = _drive_to_no_release_deadline(sites, wild)
    assert x.attempt_ended and x.end_code == ex.ABORTED_NO_RELEASE
    assert x.end_message == ('throw 1/1 left the hand wild: landed 221 mm '
                             'from the Site (identity bound 200 mm)')
    assert 'never left the hand' not in x.end_message
    end = [ln for ln in lines if ' END ' in ln]
    assert len(end) == 1 and 'left the hand wild' in end[0]
    assert experiences == [] and x.done


def test_a_wild_fit_outside_the_release_band_keeps_never_left_the_hand(sites):
    """The fit lands a beat late (the other flight's instant): the TIME band
    refuses it first, so it is no evidence the Ball left THIS release and the
    plain text stays; so does no fit at all."""
    p1, _p2 = sites
    late = _land(p1, ROS_T0 + FLIGHT_S + 0.6, dx_mm=350.0, t_release=ROS_T0)
    x, _lines, _e = _drive_to_no_release_deadline(sites, late)
    assert x.end_code == ex.ABORTED_NO_RELEASE
    assert 'never left the hand' in x.end_message
    x2, _l2, _e2 = _drive_to_no_release_deadline(sites, None)
    assert 'never left the hand' in x2.end_message


def test_a_drop_with_a_survivor_still_in_flight_keeps_catching_it(sites):
    """D3, the survivor drop policy (owner decision, 2026-09-30, R5 rescope):
    ball 0's release is never confirmed (the SAME deadline
    ``test_no_release_evidence_aborts_and_produces_no_row`` hits), but ball 1
    still has an undispatched CATCH -- so the attempt does NOT abort. The
    schedule is cut to ball 1's catch (its carried throw stripped -- nothing
    is thrown after a drop) plus a fresh closing REST at its site, and
    ``end_code`` names the drop even though dispatch continues."""
    p1, p2 = sites
    t_throw0 = ROS_T0
    t_land1 = t_throw0 + 2.0          # comfortably past ball 0's own deadline
    # Ball 1's catch carries a THEN_THROW so stripping it is actually
    # observable (it would otherwise already be ``None``).
    tt = sc.ThenThrow(t_release_abs_s=t_land1 + 0.3,
                      y_d=(np.zeros(2), APEX_M), target=p2)
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw0,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.CATCH, ball_id=1, site=p2, t_abs_s=t_land1,
              window_s=0.5, then_throw=tt),
        Skill(kind=sg.REST, ball_id=1, site=p2,
              t_abs_s=t_land1 + sg.REST_TAIL_S, window_s=sg.REST_TAIL_S),
    )
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                   beat_s=0.578, transit_s=0.278, dwell_s=0.30,
                   t0_abs_s=t_throw0)
    # Ball 1's own CATCH must stay UNDISPATCHED through the deadline tick --
    # confirmed below (its dispatch_s is far later than the grace window).
    assert skills[1].dispatch_s() > t_throw0 + ex.RELEASE_GRACE_S + 0.05

    inst = _FakeInstaller()
    experiences = []
    x = ex.SkillExecutor(
        sch, inst, tracker=lambda b: None,
        observer=lambda ball_id, t: bp.EVIDENCE_SEATED,   # never EMPTY
        observations=lambda t: _obs(), on_experience=experiences.append)

    t = skills[0].dispatch_s() - 0.01
    t_end = t_throw0 + ex.RELEASE_GRACE_S + 0.05
    lines = []
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02

    assert experiences == []                          # dropped, no row
    assert x.attempt_ended is False
    assert x.end_code == ex.DROPPED_SURVIVOR_STOPPED
    assert ex.DROPPED_SURVIVOR_STOPPED in ''.join(lines)
    # The schedule was cut: the ORIGINAL REST (a different t_abs_s -- no
    # fresh-origin margin) is gone, replaced with one at the standard
    # closing-REST instant.
    assert len(x.schedule.skills) == 3
    # Prefix unchanged (`_assign_leads` rebuilds objects, so compare the
    # fields that matter rather than identity): same site/time/window/lead.
    new_throw = x.schedule.skills[0]
    assert new_throw.kind == skills[0].kind
    assert new_throw.t_abs_s == skills[0].t_abs_s
    assert new_throw.window_s == skills[0].window_s
    assert new_throw.lead_s == skills[0].lead_s
    catch, rest = x.schedule.skills[1], x.schedule.skills[2]
    assert catch.kind == sg.CATCH and catch.ball_id == 1
    assert catch.then_throw is None                   # stripped
    assert rest.kind == sg.REST and rest.ball_id == 1
    assert rest.site.name == p2.name
    assert rest.t_abs_s == pytest.approx(
        sc.closing_rest_t_abs(t_land1, sg.REST_TAIL_S))
    assert abs(rest.t_abs_s - skills[2].t_abs_s) > 0.1


def test_a_drop_with_only_a_phantom_partner_left_aborts_instead_of_a_survivor_tail(sites):
    """B2 (`columns_1ball_fed`): the same shape as `test_a_drop_with_a_
    survivor_still_in_flight_keeps_catching_it`, except ball 1's own
    undispatched CATCH is now the schedule's PHANTOM -- `_survivor_catch`
    must exclude it (`schedule.Schedule.is_phantom`), so there is no real
    survivor to keep catching and the attempt aborts exactly as a
    genuinely one-ball schedule would, instead of installing a tail around
    a catch with nothing in it."""
    p1, p2 = sites
    t_throw0 = ROS_T0
    t_land1 = t_throw0 + 2.0
    tt = sc.ThenThrow(t_release_abs_s=t_land1 + 0.3,
                      y_d=(np.zeros(2), APEX_M), target=p2)
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw0,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.CATCH, ball_id=1, site=p2, t_abs_s=t_land1,
              window_s=0.5, then_throw=tt),
        Skill(kind=sg.REST, ball_id=1, site=p2,
              t_abs_s=t_land1 + sg.REST_TAIL_S, window_s=sg.REST_TAIL_S),
    )
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                   beat_s=0.578, transit_s=0.278, dwell_s=0.30,
                   t0_abs_s=t_throw0, phantom_balls=(1,))
    assert skills[1].dispatch_s() > t_throw0 + ex.RELEASE_GRACE_S + 0.05

    inst = _FakeInstaller()
    experiences = []
    x = ex.SkillExecutor(
        sch, inst, tracker=lambda b: None,
        observer=lambda ball_id, t: bp.EVIDENCE_SEATED,
        observations=lambda t: _obs(), on_experience=experiences.append)

    t = skills[0].dispatch_s() - 0.01
    t_end = t_throw0 + ex.RELEASE_GRACE_S + 0.05
    lines = []
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02

    assert experiences == []
    assert x.attempt_ended is True
    assert x.end_code == ex.ABORTED_NO_RELEASE
    assert ex.DROPPED_SURVIVOR_STOPPED not in ''.join(lines)
    # The schedule was NOT cut -- no survivor tail installed.
    assert len(x.schedule.skills) == 3
    assert x.schedule.skills[1].then_throw is tt


def test_a_release_with_evidence_produces_no_abort_possession_path(sites):
    """A possession EMPTY reading, following a SEATED reading taken at or
    after the release, is release evidence on its own -- no tracker wired at
    all. A blind flight (no tracker) produces no outcome row; this test only
    pins that possession evidence stops the abort."""
    p1, _p2 = sites
    t_release = ROS_T0
    sch = _single_throw_schedule(p1, ball_id=0, t_release=t_release)
    inst = _FakeInstaller()
    experiences = []

    def observer(ball_id, t):
        return bp.EVIDENCE_SEATED if t <= t_release else bp.EVIDENCE_EMPTY

    x = ex.SkillExecutor(
        sch, inst, tracker=None, observer=observer,
        observations=lambda t: _obs(), on_experience=experiences.append)

    x.tick(sch.skills[0].dispatch_s())              # SEATED at t_release
    lines = x.tick(t_release + 0.02)                # EMPTY confirms release
    assert ex.ABORTED_NO_RELEASE not in ''.join(lines)
    x.tick(t_release + ex.RELEASE_GRACE_S + 0.05)    # past the old deadline

    assert not x.attempt_ended
    assert experiences == []                         # blind flight, no row


def test_a_release_with_evidence_produces_no_abort_tracker_path(sites):
    """A tracker landing after the release is release evidence on its own --
    no observer wired at all -- and the throw's outcome finalises normally
    at its own window."""
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    inst = _FakeInstaller()
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_land)
    experiences = []
    x = ex.SkillExecutor(
        sch, inst, tracker=lambda b: land, observer=None,
        observations=lambda t: _obs(), on_experience=experiences.append)

    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert not x.attempt_ended
    assert x.done
    assert len(experiences) == 1 and experiences[0].ball_id == 0


def test_a_carried_throw_that_never_leaves_aborts_no_release(sites):
    """A catch-with-throw is registered at the CATCH's dispatch, up to a beat
    before its own release -- while the cup still carries the ball from the
    THROW that preceded it. Here the carried throw never actually leaves the
    cup (the ball stays SEATED forever), so it must abort ``ABORTED_NO_RELEASE``
    -- the fresh-origin THROW's own release (confirmed by its EMPTY flight
    window) must not leak into confirming the carried throw's row too."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    t_release_1 = float(catch.then_throw.t_release_abs_s)

    def observer(ball_id, t):
        if throw.t_abs_s <= t < catch.t_abs_s:
            return bp.EVIDENCE_EMPTY        # throw 0's own flight
        return bp.EVIDENCE_SEATED           # caught, then never re-released

    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: None, observer=observer,
        observations=lambda t: _obs(), on_experience=lambda e: None)

    t = throw.dispatch_s() - 0.05
    t_end = t_release_1 + ex.RELEASE_GRACE_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert x.attempt_ended and x.end_code == ex.ABORTED_NO_RELEASE


def test_a_missed_catch_before_a_carried_throw_is_not_a_release(sites):
    """The cup reads EMPTY from throw 0's release onward -- the catch missed,
    so the carried throw's own release evidence (an EMPTY reading with no
    preceding SEATED at or after ITS release) must never be latched from the
    stale EMPTY that predates it."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    t_release_1 = float(catch.then_throw.t_release_abs_s)

    def observer(ball_id, t):
        return bp.EVIDENCE_SEATED if t < throw.t_abs_s else bp.EVIDENCE_EMPTY

    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: None, observer=observer,
        observations=lambda t: _obs(), on_experience=lambda e: None)

    t = throw.dispatch_s() - 0.05
    t_end = t_release_1 + ex.RELEASE_GRACE_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert x.end_code == ex.ABORTED_NO_RELEASE


def test_an_unfitted_tracker_landing_is_not_release_evidence(sites):
    """R4 gate sitting (2026-09-29 19:22:24): a dropped ball bounced beside
    the cup, the tracker produced a Kalman landing estimate for it, and the
    EMPTY throw that followed was confirmed as released -- so the attempt ran
    on to a second (and, with the hold refused, a third) empty throw. Only a
    CONVERGED fit is release evidence from the tracker now. Measured on that
    sitting's bag: all 106 real releases had a converged fit before landing
    (p95 0.227 s, max 0.406 s after release); all 11 releases without one were
    empty throws after drops."""
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    bounce = ex.Landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                        t_land_abs_s=t_land, from_fit=False)
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: bounce, observer=None,
        observations=lambda t: _obs(), on_experience=lambda e: None)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(ROS_T0 + 0.2)
    x.tick(ROS_T0 + ex.RELEASE_GRACE_S + 0.01)
    assert x.attempt_ended and x.end_code == ex.ABORTED_NO_RELEASE


def test_a_fitted_landing_far_from_the_schedule_is_not_release_evidence(sites):
    """A bounce off the rim can fly a ballistic arc of its own; its converged
    fit lands nowhere near the throw's scheduled touch-down. A fit confirms
    the release only within ``RELEASE_FIT_TOL_S`` of it."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    t_land_sched = ROS_T0 + sc.flight_s(APEX_M)
    arc = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=t_land_sched - 0.5)
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: arc, observer=None,
        observations=lambda t: _obs(), on_experience=lambda e: None)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(ROS_T0 + 0.2)
    x.tick(ROS_T0 + ex.RELEASE_GRACE_S + 0.01)
    assert x.attempt_ended and x.end_code == ex.ABORTED_NO_RELEASE


def test_the_stop_rests_come_before_then_after_the_next_pending_release(sites):
    """``stop_terminals`` (2026-09-29, owner: always make the first throw after
    a catch, then stop before the second empty one): the stop is a REST
    spliced into the running plan, at the site of the skill carrying the next
    pending release. First choice: at rest ``STOP_BEFORE_MARGIN_S`` BEFORE
    that release, so ``_snap_to_release`` has nothing to snap to and the throw
    never runs (the cup may still hold a ball: ``holds_ball``). Second: at
    rest ``STOP_AFTER_S`` after it, which snaps to the release and is seeded
    post-release (the cup is empty by then)."""
    p1, p2 = sites
    sch = _schedule_with_then_throw(sites)
    throw, catch = sch.skills
    t_rel_1 = float(catch.then_throw.t_release_abs_s)
    land = _fit_landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                        t_land_abs_s=catch.t_abs_s)
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=_tracker(land))

    # Only the THROW dispatched: its own release is the pending one, at P1.
    x.tick(throw.dispatch_s())
    t_now = throw.dispatch_s() + 0.01
    stops = x.stop_terminals(t_now)
    assert [label for label, _t in stops] == ['before', 'after']
    assert stops[0][1].t_rest_s == pytest.approx(
        float(throw.t_abs_s) - ex.STOP_BEFORE_MARGIN_S)
    np.testing.assert_allclose(stops[0][1].rest_site_mm, p1.rest_site_mm())

    # The CATCH dispatched: its carried release is pending, at P2.
    x.tick(catch.dispatch_s())
    assert len(x.dispatched) == 2
    t_now = catch.dispatch_s() + 0.01
    stops = x.stop_terminals(t_now)
    assert [label for label, _t in stops] == ['before', 'after']
    before, after = stops[0][1], stops[1][1]
    assert before.t_rest_s == pytest.approx(t_rel_1 - ex.STOP_BEFORE_MARGIN_S)
    assert before.holds_ball is True
    np.testing.assert_allclose(before.rest_site_mm, p2.rest_site_mm())
    assert after.t_rest_s == pytest.approx(t_rel_1 + ex.STOP_AFTER_S)
    assert after.holds_ball is False
    np.testing.assert_allclose(after.rest_site_mm, p2.rest_site_mm())
    assert before.tilt is None and after.tilt is None

    # Too close to the release for a REST window to fit before it (the
    # install's lead plus its minimum window): only the 'after' REST.
    stops = x.stop_terminals(t_rel_1 - 0.2)
    assert [label for label, _t in stops] == ['after']

    # Past the last release nothing is pending: the plan's own rest tail is
    # the stop, and there is nothing to install.
    assert x.stop_terminals(t_rel_1 + 0.01) == []


def test_the_before_stop_splice_clears_the_pre_release_hold_band():
    """Phase-end audit, 2026-09-29: 'before' is offered only when ``LEAD_S +
    MIN_WINDOW_S + STOP_BEFORE_MARGIN_S`` fit ahead of the release, and the
    splice lands at most ``LEAD_KNOTS + 1`` knots past now (the first knot
    at least ``LEAD_S`` ahead). The release knot is therefore at least
    ``MIN_WINDOW_KNOTS + margin_knots`` knots past the splice, minus the one
    knot of rounding, and it must clear the PRE-RELEASE hold band
    ``[k_rel - n_pre, k_rel)`` that ``unified_cycle`` refuses to splice into.
    The constants are independent, so this pins their relation (exactly
    6 >= 6 at the defaults)."""
    margin_knots = int(round(ex.STOP_BEFORE_MARGIN_S / DT))
    n_pre = int(round(uc.PRE_RELEASE_HOLD_S / DT))
    assert ex.MIN_WINDOW_KNOTS + margin_knots >= n_pre + 2


def test_a_hop_stop_rest_installs_before_the_next_throw_on_the_real_planner(
        limits_r3, geom):
    """The stop REST on the REAL planner (2026-09-29, the scratchpad probe
    this pins): a 250 mm hop chain through ``SkillExecutor`` ->
    ``install_segment`` with schedule-aimed catches, stopped
    ``RELEASE_GRACE_S`` after a release -- the instant an empty throw's
    ``ABORTED_NO_RELEASE`` fires. The 'before' REST must install, and the
    plan it leaves must carry no release after the stop's splice. Probe
    (2026-09-29, 7 releases per cell, R4 limits 300/5000/150000/3500): the
    'before' REST installed 7/7 when asked 0.50-0.60 s after the release
    (0.45 s: CUP_CONTACT_ACC/LIMIT_JERK, the platform still mid-traverse;
    0.65 s: LIMIT_JERK, the window too short) and the 'after' REST 7/7 at
    every instant; plan 12-18 ms."""
    p1, p2 = si.columns_sites(250.0)
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=(p1, p2), apex_m=0.9, dwell_s=0.30, n_throws=3),
        t0_abs_s=T0_ABS)
    state = {'record': None}

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = _rest_state(p1.rest_site_mm()) if rec is None else None
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r3, geom=geom)
        if res.accepted:
            state['record'] = new_rec
        return res

    x = ex.SkillExecutor(sched, installer, catch_aim_source=ex.AIM_SCHEDULE)
    # The second throw of the chain: a CATCH's carried release.
    t_rel = float(next(sk.then_throw.t_release_abs_s for sk in sched.skills
                       if sk.kind == sg.CATCH and sk.then_throw is not None))
    t = sched.skills[0].dispatch_s() - DT
    while t < t_rel + ex.RELEASE_GRACE_S:
        x.tick(t)
        t += DT / 5.0
    assert not x.attempt_ended, x.end_code
    rec = state['record']
    stops = x.stop_terminals(t)
    assert [label for label, _term in stops] == ['before', 'after']
    new_rec, res, _seg = ex.install_segment(
        rec, None, sg.REST, stops[0][1], t, limits=limits_r3, geom=geom)
    assert res.accepted, '%s: %s' % (res.code, res.message)
    t_splice = float(new_rec.t0_s) + res.splice_k * DT
    later = [float(new_rec.t0_s) + float(m.t_s) for m in new_rec.meta.releases
             if float(new_rec.t0_s) + float(m.t_s) > t_splice]
    assert later == []


def test_a_seat_edge_that_lags_past_the_release_still_confirms(sites):
    """Robot sensor lag: the SEATED->EMPTY edge for the carried throw's own
    release is read a little late. A SEATED sample taken AT OR AFTER the
    release, followed by EMPTY, must still confirm -- the predicate does not
    require the SEATED sample to land before the release instant."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    t_release_1 = float(catch.then_throw.t_release_abs_s)

    def observer(ball_id, t):
        if t < throw.t_abs_s:
            return bp.EVIDENCE_SEATED
        if t < catch.t_abs_s:
            return bp.EVIDENCE_EMPTY        # throw 0's own flight
        if t < t_release_1 + 0.05:
            return bp.EVIDENCE_SEATED       # caught, carried -- edge lags
        return bp.EVIDENCE_EMPTY            # released for real

    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: None, observer=observer,
        observations=lambda t: _obs(), on_experience=lambda e: None)

    t = throw.dispatch_s() - 0.05
    t_end = t_release_1 + ex.RELEASE_GRACE_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert x.end_code != ex.ABORTED_NO_RELEASE


def test_a_tracked_flight_then_a_blind_flight_writes_no_stale_row(sites):
    """Flight 0 is tracked and finalises normally; flight 1 (the carried
    throw) is blind -- its tracker must not still be returning flight 0's
    landing, so it must drop with no row rather than write a second, stale
    one."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    t_land_0 = throw.t_abs_s + FLIGHT_S
    land0 = _fit_landing(pos_mm=catch.site.catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=t_land_0)
    clock = {'t': None}

    def tracker(ball_id):
        t = clock['t']
        if throw.t_abs_s + 0.05 < t < t_land_0:
            return land0
        return None

    experiences = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=tracker,
                         observations=lambda t: _obs(),
                         on_experience=experiences.append)

    t_release_1 = float(catch.then_throw.t_release_abs_s)
    t = throw.dispatch_s() - 0.05
    t_end = t_release_1 + FLIGHT_S + ex.CAUGHT_WINDOW_S + 0.1
    while t < t_end and not x.done:
        clock['t'] = t
        x.tick(t)
        t += 0.02

    assert [round(e.t_abs_s - throw.t_abs_s, 3) for e in experiences] == [0.0]
    assert all(e.y[2] > 0.0 for e in experiences)


def test_a_stale_previous_flight_landing_never_confirms_a_release(sites):
    """The robot shape: correlation latched on flight 0 keeps returning its
    landing (whose ``t_land_abs_s`` is before the carried throw's release)
    forever -- that stale landing must never confirm the carried throw's own
    release, so it still aborts ``ABORTED_NO_RELEASE``."""
    sch = _schedule_with_then_throw(sites)
    throw = sch.skills[0]
    catch = sch.skills[1]
    t_land_0 = throw.t_abs_s + FLIGHT_S
    t_release_1 = float(catch.then_throw.t_release_abs_s)
    stale = _fit_landing(pos_mm=catch.site.catch_site_mm(), vel_mm_s=LAND_VEL,
                       t_land_abs_s=t_land_0)

    def observer(ball_id, t):
        if throw.t_abs_s <= t < catch.t_abs_s:
            return bp.EVIDENCE_EMPTY
        return bp.EVIDENCE_SEATED

    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: stale, observer=observer,
        observations=lambda t: _obs(), on_experience=lambda e: None)

    t = throw.dispatch_s() - 0.05
    t_end = t_release_1 + ex.RELEASE_GRACE_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02

    assert x.end_code == ex.ABORTED_NO_RELEASE


# ═════════════════════════════════════════════════════════════════════════════
# Where a CATCH is aimed from — `catch_aim_source` (owner decision 2026-09-18)
#
# At the 2026-09-15 sitting all 13 self-tosses ended `NO_LANDING`: mocap never
# produced a marker for the flying ball, so a catch that DEPENDS on the
# tracker is a catch that never happens.  The fix was the ORDER, not the
# source: since 2026-09-18 the live default (`tracker`) aims at the tracker's
# converged fit when there is one and at the schedule's commanded landing
# when there is not, never waiting for either — the tracker has confirmed
# every flight since `ce6d603` (22/22 on 2026-09-17) and the release slips
# 0.019-0.137 s from its knot, which only an observation can see.  `schedule`
# stays selectable and stays tested as the open-loop A/B arm.
# ═════════════════════════════════════════════════════════════════════════════


def _predicted(sites, sch):
    """The landing the schedule's THROW was COMMANDED to achieve — a vertical
    self-toss from the throw site, so ``_predicted_landing``'s answer is this
    file's own arithmetic rather than the method's."""
    throw = sch.skills[0]
    return (throw.site.catch_site_mm(), float(throw.t_abs_s) + FLIGHT_S)


def _angry_tracker(ball_id):
    raise AssertionError('the tracker was called under an open-loop aim')


def test_an_unknown_aim_source_is_refused_at_construction(sites):
    """A typo must not silently select a mode: the executor owns the
    vocabulary (`AIM_SOURCES`) and `skill_node` validates against it."""
    with pytest.raises(ValueError):
        ex.SkillExecutor(_schedule(sites), _FakeInstaller(),
                         catch_aim_source='mocap')


def test_a_converged_fit_outranks_the_schedule_prior_at_dispatch(sites):
    """Step 1 of the ordered rule (owner 2026-09-18).  The fit has seen the
    ball's ACTUAL release; the prior has not, and the release lags its knot
    by 0.019-0.137 s throw to throw (2026-09-17) — an error no learner can
    remove because it does not repeat.  So a fitted landing aims the
    dispatch even though the prior is available."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    catch = sch.skills[1]
    fitted = _fit_landing(
        pos_mm=sites[1].catch_site_mm() + np.array([40.0, 0.0, 0.0]),
        vel_mm_s=LAND_VEL, t_land_abs_s=float(catch.t_abs_s) + 0.06)
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(fitted))
    x.tick(sch.skills[0].dispatch_s())
    lines = x.tick(catch.dispatch_s())

    terminal = inst.calls[1][1]
    assert np.allclose(terminal.landing_mm, fitted.pos_mm)
    assert terminal.t_land_s == pytest.approx(fitted.t_land_abs_s)
    assert any('source=tracker' in ln for ln in lines)


def test_an_unfitted_landing_ranks_BELOW_the_schedule_prior(sites):
    """Step 2 beats step 3.  The Kalman fallback's crossing runs 0.06-0.20 s
    late and grows later through the descent (2026-09-17), so as an aim it is
    worse than the landing the throw was COMMANDED to achieve — the prior is
    at least unbiased in time.  The unfitted landing is not discarded, only
    outranked (see the next test)."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    catch = sch.skills[1]
    unfitted = ex.Landing(
        pos_mm=sites[1].catch_site_mm() + np.array([40.0, 0.0, 0.0]),
        vel_mm_s=LAND_VEL, t_land_abs_s=float(catch.t_abs_s) + 0.06)
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(unfitted))
    x.tick(sch.skills[0].dispatch_s())
    lines = x.tick(catch.dispatch_s())

    pos, t_land = _predicted(sites, sch)
    terminal = inst.calls[1][1]
    assert np.allclose(terminal.landing_mm, pos)
    assert terminal.t_land_s == pytest.approx(t_land)
    assert any('source=schedule' in ln for ln in lines)


def test_an_unfitted_landing_aims_the_one_catch_nothing_else_can(sites):
    """Step 3: a ball released before ``t0`` (columns' very first catch) has
    no prior at all, so a late Kalman crossing beats ``NO_LANDING`` — the aim
    says which source it came from, because the operator reading the log
    needs to know this catch was aimed at an unfitted estimate."""
    p1, p2 = sites
    t_land = T0_ABS + 0.6
    sch = Schedule(
        pattern='self_toss',
        skills=(Skill(kind=sg.CATCH, ball_id=7, site=p2, t_abs_s=t_land,
                      window_s=0.6),),
        flight_s=FLIGHT_S, beat_s=0.578, transit_s=0.6, dwell_s=0.30,
        t0_abs_s=T0_ABS)
    unfitted = ex.Landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                          t_land_abs_s=t_land)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(unfitted))
    catch = sch.skills[0]
    lines = x.tick(catch.dispatch_s())

    assert [c[0] for c in inst.calls] == [sg.CATCH]
    assert np.allclose(inst.calls[0][1].landing_mm, unfitted.pos_mm)
    assert any('source=tracker (no converged fit)' in ln for ln in lines)
    assert not x.attempt_ended


def test_schedule_aim_dispatches_a_standalone_catch_at_its_own_instant(sites):
    """THE 2026-09-15 FIX, still the open-loop A/B arm.  A STANDALONE catch
    (no carried throw) whose ball was released earlier in THIS schedule
    dispatches at its scheduled instant, aimed at the landing that release
    was commanded to achieve — and under `schedule` the tracker is never
    asked at all (`_angry_tracker` below is what pins that).  The tracker aim
    reaches the same terminal when the fit has not converged yet
    (:func:`test_a_catch_the_tracker_cannot_see_is_aimed_from_the_schedule_prior`);
    what `schedule` gives up is the refine."""
    sch = _schedule(sites, catch_window_s=0.6)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=_angry_tracker,
                         catch_aim_source=ex.AIM_SCHEDULE)
    x.tick(sch.skills[0].dispatch_s())
    catch = sch.skills[1]

    lines = x.tick(catch.dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    assert inst.calls[1][2] == pytest.approx(catch.dispatch_s())
    pos, t_land = _predicted(sites, sch)
    terminal = inst.calls[1][1]
    assert np.allclose(terminal.landing_mm, pos)
    assert terminal.t_land_s == pytest.approx(t_land)
    assert any('source=schedule' in ln and 't_land=' in ln for ln in lines)
    # The rest of the schedule still runs, and nothing ends the attempt.
    x.tick(sch.skills[2].dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH, sg.REST]
    assert not x.attempt_ended and x.end_code == ''


def test_schedule_aim_never_re_aims_from_the_tracker(sites):
    """No tracker call at all under `schedule` — not at dispatch, not as a
    refine.  A landing that MOVED (which under `tracker` triggers a re-send,
    :func:`test_a_moved_landing_is_re_sent_and_a_refused_re_send_does_not_end_the_attempt`)
    changes nothing here: the schedule's commanded landing IS the aim."""
    sch = _schedule(sites)
    inst = _FakeInstaller()
    moved = _fit_landing(pos_mm=sites[1].catch_site_mm() + np.array([50., 0., 0.]),
                       vel_mm_s=LAND_VEL,
                       t_land_abs_s=sch.skills[1].t_abs_s + 0.05)
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(moved),
                         catch_aim_source=ex.AIM_SCHEDULE)
    catch = sch.skills[1]
    t = sch.skills[0].dispatch_s()
    while t < float(catch.t_abs_s):
        x.tick(t)
        t += 0.02
    catches = [c for c in inst.calls if c[0] == sg.CATCH]
    assert len(catches) == 1                     # committed once, never re-aimed
    assert np.allclose(catches[0][1].landing_mm, _predicted(sites, sch)[0])


def test_a_catch_the_schedule_cannot_aim_still_waits_for_the_tracker(sites):
    """The one catch an open-loop aim has nothing to aim with: columns' very
    first catch, of a ball released before ``t0``.  Not a carve-out — the
    absence of any alternative — so it keeps the wait-then-``NO_LANDING``
    behaviour every catch had before this unit."""
    p1, p2 = sites
    t_land = T0_ABS + 0.6
    sch = Schedule(
        pattern='self_toss',
        skills=(Skill(kind=sg.CATCH, ball_id=7, site=p2, t_abs_s=t_land,
                      window_s=0.6),),
        flight_s=FLIGHT_S, beat_s=0.578, transit_s=0.6, dwell_s=0.30,
        t0_abs_s=T0_ABS)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: None,
                         catch_aim_source=ex.AIM_SCHEDULE)
    catch = sch.skills[0]
    deadline = (float(catch.t_abs_s) - ex.CATCH_DEADLINE_WINDOW_S
               - float(catch.lead_s))
    x.tick(catch.dispatch_s())
    assert inst.calls == [] and not x.attempt_ended
    x.tick(deadline)
    assert x.attempt_ended and x.end_code == ex.NO_LANDING


# ── the landing observation freezes at the crossing (2026-09-16, the 16:22
# apex-ladder sitting) ─────────────────────────────────────────────────────
#
# THE DEFECT: `_advance_outcomes` wrote `best_landing` on EVERY tick whose
# estimate merely cleared `OUTCOME_GUARD_S` and post-dated the release, so the
# LAST estimate before the row finalised won. A chained self-toss catches and
# RE-THROWS the same physical ball on ONE continuous tracker track, so from
# the catch onwards that id's estimate is the NEXT flight's landing — and the
# 0.70 s worst-case verdict window landed the row's close AFTER the next
# release. armB-090 attempt 1 recorded 2.2317 / 2.2310 / 1.1554 s flights for
# a 0.8569 s command (physically impossible: a 0.9 m toss is 0.857 s), the
# learner read them as "far too slow" and shrank the command to 0.686 s, and
# attempt 3 ended ABORTED_NO_RELEASE with the ball still in the cup.


def _land(site, t_land, dx_mm=0.0, t_release=None):
    """A landing estimate whose ARRIVAL SPEED matches the flight it claims.

    Since 2026-09-18 the outcome is the apex the arrival speed implies, so a
    fixed ``LAND_VEL`` would make every estimate — this flight's, the next
    flight's, a wild one — report the same apex, and the band would have
    nothing to bite on. A no-drag symmetric flight of ``T`` arrives at
    ``g·T/2``, which is the relation the executor's own band assumes."""
    t_rel = ROS_T0 if t_release is None else t_release
    vz = -(float(t_land) - float(t_rel)) / 2.0 * 9806.0
    return _fit_landing(pos_mm=site.catch_site_mm() + np.array([dx_mm, 0.0, 0.0]),
                      vel_mm_s=np.array([0.0, 0.0, vz]), t_land_abs_s=t_land)


#: The release-to-catch rise (m), mirroring ``executor._CATCH_RISE_M``: since
#: the catch-high plane change (2026-10-05) the executor reads a landing's
#: observed apex through ``schedule.apex_from_crossing`` (rise-aware), not
#: the plain symmetric ``sc.apex_m(T)`` -- those two formulas only agree at
#: zero rise. A test deriving an EXPECTED observed apex from one of
#: :func:`_land`'s fabricated flights must go through the same inverse.
_CATCH_RISE_M = (si.CATCH_CUP_Z_MM - si.RELEASE_CUP_Z_MM) / 1000.0


def _land_apex_m(t_land, t_release=None):
    """The observed apex (m) that :func:`_land`'s fabricated landing for
    ``(t_land, t_release)`` implies, through the SAME rise-aware formula
    ``executor._observed_apex_m`` uses on the real ``Landing``."""
    t_rel = ROS_T0 if t_release is None else t_release
    vz_m_s = -(float(t_land) - float(t_rel)) / 2.0 * 9.806
    return sc.apex_from_crossing(vz_m_s, _CATCH_RISE_M)


def test_an_impossible_crossing_is_refused_as_an_observation_not_raised(sites):
    """``apex_from_crossing`` refuses a non-descending crossing; inside the
    tick that must read as "not this throw's flight" (NaN -> out of band ->
    no row), never an exception (2026-10-05: ``apex_from_vz``'s ``abs()``
    used to admit it silently)."""
    p1, _p2 = sites
    up = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=np.array([0.0, 0.0, 250.0]),
                      t_land_abs_s=ROS_T0 + FLIGHT_S)
    assert np.isnan(ex._observed_apex_m(up))
    pend = ex._PendingOutcome(
        ball_id=0, x=np.zeros(4), u=np.array([0.0, 0.0, APEX_M]),
        t_release_s=ROS_T0, t_land_scheduled_s=ROS_T0 + FLIGHT_S,
        target_xy_mm=p1.catch_site_mm()[:2], t_next_release_s=None)
    assert ex.SkillExecutor._consider_landing(pend, up, ROS_T0 + FLIGHT_S) is False
    assert pend.best_landing is None and pend.n_rejected == 1


def test_the_landing_observation_freezes_at_the_next_release(sites):
    """A fitted estimate that only converges AFTER the scheduled crossing still
    becomes the row (2026-09-20), while an estimate served once this ball's
    NEXT release has passed is refused -- the freeze moved from the crossing
    to the next release."""
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    t_next = t_sched + 1.0                      # this ball's next release
    pend = ex._PendingOutcome(
        ball_id=0, x=np.zeros(4), u=np.array([0.0, 0.0, APEX_M]),
        t_release_s=ROS_T0, t_land_scheduled_s=t_sched,
        target_xy_mm=p1.catch_site_mm()[:2], t_next_release_s=t_next)
    late_fit = _land(p1, t_sched + 0.03, dx_mm=6.0)
    assert ex.SkillExecutor._consider_landing(pend, late_fit, t_sched + 0.20)
    assert pend.best_landing is late_fit
    later = _land(p1, t_sched + 0.03, dx_mm=5.0)
    assert not ex.SkillExecutor._consider_landing(
        pend, later, t_next - ex.OUTCOME_NEXT_RELEASE_EPS_S)
    assert pend.best_landing is late_fit



def test_a_chained_re_throw_cannot_contaminate_its_own_previous_row(sites):
    """The sitting's actual shape: THROW, then a CATCH carrying a re-throw
    0.30 s later, on one tracker track. The launch throw's row must read its
    OWN flight, and must still read ``caught=True`` — the catch happened."""
    sch = _schedule_with_then_throw(sites)
    p1, _p2 = sites
    t_throw = sch.skills[0].t_abs_s
    t_land = t_throw + FLIGHT_S
    t_rethrow = sch.skills[1].then_throw.t_release_abs_s
    # aimed at P1 (the throw's target); each estimate's arrival speed is its
    # OWN flight's, so the two report different apexes as the plant would.
    first = _land(p1, t_land + 0.04, dx_mm=8.0, t_release=t_throw)
    second = _land(p1, t_rethrow + FLIGHT_S, dx_mm=321.0, t_release=t_rethrow)
    clock = {'t': t_throw}

    def tracker(_ball_id):
        return first if clock['t'] <= t_land + 0.04 else second

    def observer(_ball_id, t):
        # SEATED from the arrival until the re-release — a chained catch.
        return (ex.CAUGHT_EVIDENCE if t_land - 0.02 <= t < t_rethrow
                else 'EMPTY')

    experiences = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=tracker,
                         observer=observer, on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_rethrow + 2.0:
        clock['t'] = t
        x.tick(t)
        t += 0.025

    launch_rows = [e for e in experiences
                   if e.t_abs_s == pytest.approx(t_throw)]
    assert len(launch_rows) == 1
    # Through the rise-aware inverse (``_land_apex_m``, catch-high 2026-10-05)
    # -- the plain symmetric ``sc.apex_m(FLIGHT_S + 0.04)`` no longer matches
    # since release and catch no longer sit at the same height.
    assert launch_rows[0].y[2] == pytest.approx(
        _land_apex_m(t_land + 0.04, t_release=t_throw))
    assert launch_rows[0].y[0] == pytest.approx(0.008)
    assert launch_rows[0].caught is True


def _drive_row_then_next_flight(sites, *, own_fit):
    """Real compiled THROW -> CATCH-with-re-throw schedule. The tracker serves
    the row's own fit (only when ``own_fit``), then the same ball's NEXT
    flight (321 mm off, a beat later) which the identity gate refuses, all
    BEFORE the re-release. Returns ``(lines, pend, first, second)``."""
    sch = _schedule_with_then_throw(sites)
    p1, _p2 = sites
    t_throw = sch.skills[0].t_abs_s
    t_land = t_throw + FLIGHT_S
    t_rethrow = sch.skills[1].then_throw.t_release_abs_s
    first = _land(p1, t_land + 0.04, dx_mm=8.0, t_release=t_throw)
    second = _land(p1, t_rethrow + FLIGHT_S, dx_mm=321.0, t_release=t_rethrow)
    t_switch = t_land + 0.10
    assert t_switch < t_rethrow
    clock = {'t': t_throw}

    def tracker(_ball_id):
        if clock['t'] < t_switch:
            return first if own_fit else None
        return second

    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=tracker,
                         observer=lambda _b, _t: 'EMPTY',
                         on_experience=lambda _e: None)
    lines, pend = [], None
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_rethrow - 0.05:
        clock['t'] = t
        lines.extend(x.tick(t))
        for cand in x._pending_outcomes:
            if cand.t_release_s == pytest.approx(t_throw):
                pend = cand
        t += 0.025
    assert pend is not None
    return lines, pend, first, second


def test_a_row_with_its_own_fit_logs_no_refusal_for_the_next_flights_fit(sites):
    """BUG-69: once the row holds its own fit, the gate still refuses the next
    flight's fit (it never becomes a landing) but says nothing and does not
    touch the rejected bookkeeping -- "no evidence or row from it" was false."""
    lines, pend, first, _second = _drive_row_then_next_flight(
        sites, own_fit=True)
    assert pend.best_landing is first
    assert pend.n_rejected == 0
    assert pend.rejected_reason == '' and pend.rejected_apex_m is None
    assert not [ln for ln in lines if 'TRACKER-IDENTITY-REFUSED throw' in ln]


def test_a_row_with_no_fit_still_logs_the_refusal_and_takes_no_landing(sites):
    """The Throw 3 shape: no fit of its own, then the next flight's fit. The
    refusal line is true here and the bookkeeping stands; no landing taken."""
    lines, pend, _first, _second = _drive_row_then_next_flight(
        sites, own_fit=False)
    assert pend.best_landing is None
    assert pend.n_rejected >= 1
    assert pend.rejected_reason.startswith('not this release')
    refused = [ln for ln in lines if 'TRACKER-IDENTITY-REFUSED throw' in ln]
    assert len(refused) == 1                       # once per throw


def test_an_out_of_band_estimate_is_refused_at_admission(sites):
    """The band is applied at ADMISSION as well as at finalise, so a garbage
    estimate can never become the row's landing — and therefore can never
    move the freeze instant either (an accepted "lands 30 ms from now" would
    close the row 30 ms after the release: three genuine 2026-09-16 rows
    became 0.02-0.05 s flights that way in the first replay)."""
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    pend = ex._PendingOutcome(
        ball_id=0, x=np.zeros(4), u=np.array([0.0, 0.0, APEX_M]),
        t_release_s=ROS_T0, t_land_scheduled_s=t_sched,
        target_xy_mm=p1.catch_site_mm()[:2])
    good = _land(p1, t_sched, dx_mm=5.0)
    wild = _land(p1, t_sched + 1.2, dx_mm=900.0)
    assert ex.SkillExecutor._consider_landing(pend, good, t_sched - 0.20)
    assert not ex.SkillExecutor._consider_landing(pend, wild, t_sched - 0.15)
    assert pend.best_landing is good
    assert pend.n_rejected == 1
    # Rise-aware (catch-high 2026-10-05): see ``_land_apex_m``.
    assert pend.rejected_apex_m == pytest.approx(_land_apex_m(t_sched + 1.2))
    # ... and the ordinary refinement (the LAST admissible estimate wins) IS
    # accepted.
    better = _land(p1, t_sched, dx_mm=5.5)
    assert ex.SkillExecutor._consider_landing(pend, better, t_sched - 0.05)
    assert pend.best_landing is better
    # Past the crossing a FITTED estimate is still this flight's parabola and
    # is admitted (2026-09-20; the freeze sits at the next release, and this
    # single-throw row has none); the wild one is still refused by the band.
    assert ex.SkillExecutor._consider_landing(pend, good, t_sched + 0.01)
    assert not ex.SkillExecutor._consider_landing(pend, wild, t_sched + 0.30)
    assert pend.best_landing is good


def test_a_landing_with_no_converged_fit_never_becomes_a_row(sites):
    """2026-09-18: only a CONVERGED ballistic fit may become a learner row.
    16 of the 22 rows written on 2026-09-17 had none, and the Kalman
    fallback's crossing runs 0.06-0.20 s late with its apex biased the same
    way — a row built on it teaches the learner a plant that does not exist.

    The estimate here is otherwise perfect (this flight, in band, sampled
    before the crossing), so ``from_fit`` is the only thing refusing it."""
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    unfitted = dataclasses.replace(_land(p1, t_sched, dx_mm=5.0),
                                   from_fit=False)
    experiences = []
    lines = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: unfitted,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_sched + 2.0:
        lines.extend(x.tick(t))
        t += 0.025
    assert experiences == []
    out = [ln for ln in lines if 'OUTCOME' in ln]
    assert len(out) == 1
    assert 'no converged ballistic fit' in out[0]
    # The same estimate WITH a fit is a row — nothing else was refusing it.
    ok_rows = []
    y = ex.SkillExecutor(_single_throw_schedule(p1, ball_id=0, t_release=ROS_T0),
                         _FakeInstaller(),
                         tracker=lambda b: _land(p1, t_sched, dx_mm=5.0),
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=ok_rows.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_sched + 2.0:
        y.tick(t)
        t += 0.025
    assert len(ok_rows) == 1


def test_a_landing_without_a_converged_fit_never_becomes_a_row(sites):
    """Since 2026-09-18 the row's three numbers are read off the tracker's
    converged ballistic fit; a Kalman-fallback landing (``from_fit=False``)
    is refused at admission with the one sentence the log carries, and it
    does not move the freeze instant either. 2026-09-17 23:49 memory line 13
    recorded EXACTLY the commanded flight because the fallback echoed the
    announcement; this is the row that must not exist."""
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    pend = ex._PendingOutcome(
        ball_id=0, x=np.zeros(4), u=np.array([0.0, 0.0, APEX_M]),
        t_release_s=ROS_T0, t_land_scheduled_s=t_sched,
        target_xy_mm=p1.catch_site_mm()[:2])
    kf_only = dataclasses.replace(_land(p1, t_sched, dx_mm=5.0), from_fit=False)
    assert not ex.SkillExecutor._consider_landing(pend, kf_only, t_sched - 0.20)
    assert pend.best_landing is None
    assert pend.n_rejected == 1
    assert 'no converged ballistic fit' in pend.rejected_reason
    # The freeze instant is still the scheduled one: nothing moved it.
    assert ex.SkillExecutor._landing_instant(pend) == pytest.approx(t_sched)
    fitted = _land(p1, t_sched, dx_mm=5.0)
    assert ex.SkillExecutor._consider_landing(pend, fitted, t_sched - 0.10)
    assert pend.best_landing is fitted


def test_an_observed_flight_outside_the_band_leaves_no_row(sites):
    """Belt and braces (``memory.APEX_RATIO_BAND``): an apex that is not a
    near-unit multiple of the commanded one is not an observation of this
    throw, so the row is DROPPED with the reason named. A 2.23 s flight
    against a 0.857 s command — armB-090 row 1, 2026-09-16 — arrives 2.6x too
    fast, i.e. at 6.8x the commanded apex.

    Since 2026-10-04 a landing that far off in TIME is refused earlier, by the
    association gate (`tracked_landing_refusal`); this estimate keeps the
    band's own subject by landing ON the scheduled instant with the arrival
    speed of that 2.23 s flight -- in time, physically not this throw."""
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    wild = _land(p1, t_sched, t_release=t_sched - 2.2317)
    experiences = []
    lines = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: wild,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_sched + 2.0:
        lines.extend(x.tick(t))
        t += 0.025
    assert experiences == []
    out = [ln for ln in lines if 'OUTCOME' in ln]
    assert len(out) == 1
    # 6.090 m: rise-aware (see ``_land_apex_m``), at the live 830 mm catch
    # plane. This is neither the pre-rise-aware 830 mm figure (6.105 m) nor
    # the rise-aware 930 mm figure measured 2026-10-05 during catch-high
    # (6.140 m) -- the rise-aware computation and the 830 -> 930 -> 830
    # catch-plane moves were never both exercised at 830 mm until now
    # (re-measured 2026-10-06, catch plane returned to 830). The band bounds
    # stay [0.225, 2.305] (0.25x/2.56x of the commanded 0.900 m), unaffected
    # by the rise.
    assert 'no row: observed apex 6.090 m outside [0.225, 2.305] of ' \
           'commanded 0.900 m' in out[0]


def test_a_plant_throwing_25_percent_fast_is_still_IN_band(sites):
    """The band's other side: the measured 2026-09-16 plant (apex 1.38 m on a
    0.9 m command, i.e. flight 1.238x commanded and apex 1.53x) must produce
    a row — that bias is exactly what the learner exists to absorb."""
    p1, _p2 = sites
    t_sched = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    fast = _land(p1, ROS_T0 + 1.238 * FLIGHT_S)
    experiences = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: fast,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_sched + 2.0:
        x.tick(t)
        t += 0.025
    assert len(experiences) == 1
    # Rise-aware (catch-high 2026-10-05): the plain symmetric ``1.238**2 *
    # APEX_M`` only matched at zero rise; see ``_land_apex_m``.
    assert experiences[0].y[2] == pytest.approx(
        _land_apex_m(ROS_T0 + 1.238 * FLIGHT_S))


def test_the_window_closes_at_the_seat_close_past_this_balls_next_release():
    """``_outcome_window`` closes its SEATED evidence at the row's
    ``t_seat_close_s`` -- :data:`ex.SEAT_AFTER_RELEASE_S` PAST the next
    release (R5 sitting 6, 2026-10-06) -- never before it, and never past the
    nominal :data:`ex.CAUGHT_WINDOW_S` close. Until 2026-10-06 it closed
    :data:`ex.OUTCOME_NEXT_RELEASE_EPS_S` BEFORE the release; the cup sensor
    at the 930 mm catch seats around the release, so that close read three
    of five real catches as misses. The tracker freeze keeps the old margin
    (:func:`test_the_landing_freezes_at_this_balls_next_release`)."""
    mk = lambda t_next, t_obs=None: ex._PendingOutcome(
        ball_id=0, x=np.zeros(4), u=np.array([0.0, 0.0, 10.0]),
        t_release_s=0.0, t_land_scheduled_s=10.0, target_xy_mm=np.zeros(2),
        t_next_release_s=t_next,
        t_seat_close_s=(None if t_next is None
                        else t_next + ex.SEAT_AFTER_RELEASE_S),
        best_landing=(None if t_obs is None else _land_at(t_obs)))
    after = ex.SEAT_AFTER_RELEASE_S
    assert after == ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S   # one bound, two verdicts
    # No next release: unchanged, the window is the landing plus the window.
    assert ex.SkillExecutor._outcome_window(mk(None))[1] == pytest.approx(
        10.0 + ex.CAUGHT_WINDOW_S)
    # A next release INSIDE the nominal window pulls the close back to the
    # seat close -- PAST the release, not before it.
    assert ex.SkillExecutor._outcome_window(mk(10.2))[1] == pytest.approx(
        10.2 + after)
    assert ex.SkillExecutor._outcome_window(mk(10.2))[1] > 10.2
    # ... and that holds against an observed landing that would have deferred
    # the close even further (the 2026-09-16 exposure).
    assert ex.SkillExecutor._outcome_window(mk(10.2, t_obs=10.19))[1] == \
        pytest.approx(10.2 + after)
    # A next release beyond it changes nothing.
    assert ex.SkillExecutor._outcome_window(mk(11.0))[1] == pytest.approx(
        10.0 + ex.CAUGHT_WINDOW_S)
    # A re-release that crowds the landing: the open still follows
    # `_landing_instant` (the release less its eps), the close the seat
    # close, and the window is never inverted.
    crowded = ex.SkillExecutor._outcome_window(mk(9.5))
    assert crowded[1] == pytest.approx(9.5 + after)
    assert crowded[0] == pytest.approx(
        9.5 - ex.OUTCOME_NEXT_RELEASE_EPS_S - ex.CAUGHT_LEAD_S)
    assert crowded[0] < crowded[1]
    # A row registered WITHOUT a seat close (a caller that never set one)
    # keeps the nominal close: the field, not the next release, is the bound.
    bare = ex._PendingOutcome(
        ball_id=0, x=np.zeros(4), u=np.array([0.0, 0.0, 10.0]),
        t_release_s=0.0, t_land_scheduled_s=10.0, target_xy_mm=np.zeros(2),
        t_next_release_s=10.2)
    assert ex.SkillExecutor._outcome_window(bare)[1] == pytest.approx(
        10.0 + ex.CAUGHT_WINDOW_S)


def test_the_seat_close_mirrors_the_missed_catch_rules_bounds(sites):
    """``_seat_close`` is the MISSED_CATCH rule's close for the OUTCOME row:
    the next release plus :data:`ex.SEAT_AFTER_RELEASE_S`, pulled back
    :data:`ex.MISSED_CATCH_OTHER_LANDING_GUARD_S` before the other ball's
    next landing, ``None`` for a ball never thrown again."""
    sch = _schedule_with_then_throw(sites)
    tt = sch.skills[1].then_throw
    r = float(tt.t_release_abs_s)
    land = float(sch.skills[1].t_abs_s)
    # One ball, re-thrown once: the next release plus the margin.
    assert ex._seat_close(sch, 0, land, r) == pytest.approx(
        r + ex.SEAT_AFTER_RELEASE_S)
    # Never thrown again: no seat close.
    assert ex._seat_close(sch, 0, land, None) is None
    # The other ball landing soon after pulls the close back in front of it.
    other = Skill(kind=sg.CATCH, ball_id=1, site=sites[1],
                  t_abs_s=r + 0.05, window_s=0.3)
    crowded = dataclasses.replace(sch, skills=tuple(sch.skills) + (other,))
    assert ex._seat_close(crowded, 0, land, r) == pytest.approx(
        r + 0.05 - ex.MISSED_CATCH_OTHER_LANDING_GUARD_S)
    # A landing of the SAME ball is not "the other ball".
    same = Skill(kind=sg.CATCH, ball_id=0, site=sites[1],
                 t_abs_s=r + 0.05, window_s=0.3)
    same_sch = dataclasses.replace(sch, skills=tuple(sch.skills) + (same,))
    assert ex._seat_close(same_sch, 0, land, r) == pytest.approx(
        r + ex.SEAT_AFTER_RELEASE_S)


def _land_at(t_land, t_release=0.0):
    """A timing-only landing: its arrival speed follows the flight it claims
    (see :func:`_land`), so the apex band never refuses a genuine estimate
    these time-sweep tests mean to admit."""
    vz = -(float(t_land) - float(t_release)) / 2.0 * 9806.0
    return _fit_landing(pos_mm=np.zeros(3),
                      vel_mm_s=np.array([0.0, 0.0, vz]), t_land_abs_s=t_land)


def test_the_next_release_lookup_finds_a_carried_throw(sites):
    """``_next_release`` mirrors ``_previous_release``: a CATCH's
    ``then_throw`` IS this ball's next release, and the last row has none."""
    sch = _schedule_with_then_throw(sites)
    tt = sch.skills[1].then_throw
    assert ex._next_release(sch, 0, 0) == pytest.approx(tt.t_release_abs_s)
    assert ex._next_release(sch, 1, 0) is None
    assert ex._next_release(sch, 0, 1) is None          # a different ball


def test_a_crowded_schedule_freezes_at_the_next_release_not_the_schedule():
    """BLOCKING case (audit, 2026-09-16): a schedule whose re-release falls
    BEFORE the scheduled landing (a beat shorter than the commanded flight, or
    a plant arriving late) must not leave a gap in which the NEXT flight's
    estimate is still admissible.

    ``_bound_by_next_release`` closes the verdict at the re-release; if the
    FREEZE still sat at the later scheduled landing, every tick in between
    would keep accepting the next flight's landing. Both stop at the same
    instant. Swept across the whole interval, tick by tick, and then checked
    at the row level: no row carries it.
    """
    t_sched, t_next, t_wild = 10.0, 9.5, 15.0
    eps = ex.OUTCOME_NEXT_RELEASE_EPS_S
    pend = ex._PendingOutcome(
        ball_id=0, x=np.zeros(4), u=np.array([0.0, 0.0, sc.apex_m(10.0)]),
        t_release_s=0.0, t_land_scheduled_s=t_sched,
        target_xy_mm=np.zeros(2), t_next_release_s=t_next)
    wild = _land_at(t_wild)
    t = 0.0
    while t <= t_sched + 1.0:
        assert not ex.SkillExecutor._consider_landing(pend, wild, t), t
        t += 0.025
    assert pend.best_landing is None
    assert ex.SkillExecutor._landing_instant(pend) == pytest.approx(t_next - eps)
    # ... and the freeze is the earliest of the three: a GENUINE estimate is
    # still admitted while the ball is in the air before the re-release.
    good = _land_at(t_next - eps - 0.01)
    assert ex.SkillExecutor._consider_landing(pend, good, t_next - eps - 0.20)
    assert not ex.SkillExecutor._consider_landing(pend, good, t_next - eps)


def test_a_crowded_schedule_row_never_carries_the_next_flight(sites):
    """The row-level half of the sweep above: an executor running a chained
    schedule whose re-release crowds the landing writes no row built on the
    next flight's estimate."""
    p1, _p2 = sites
    sch = _schedule_with_then_throw(sites)
    t_throw = sch.skills[0].t_abs_s
    t_rethrow = sch.skills[1].then_throw.t_release_abs_s
    # A synthetic tracker that only ever offers the NEXT flight's landing.
    # ``t_release=t_rethrow`` (2026-10-05): without it ``_land`` falls back to
    # the module's absolute-epoch ``ROS_T0``, and against this schedule's
    # small ``T0_ABS``-relative clock that is a huge ASCENDING "flight" --
    # harmless under the old ``apex_from_vz`` (``abs()``-only), but the
    # rise-aware ``apex_from_crossing`` the executor now reads outcomes
    # through (catch-high 2026-10-05) correctly raises on a non-descending
    # crossing. Pin the release to make this landing merely wild, not broken.
    wild = _land(p1, t_rethrow + FLIGHT_S, dx_mm=321.0, t_release=t_rethrow)
    experiences = []
    lines = []
    # `AIM_SCHEDULE` (the LIVE default): the tracker feeds outcome capture
    # only, so this stays a test about the row and not about catch re-aiming
    # (a wild landing offered to the refine path moves the catch terminal past
    # its own carried release, which `CatchTerminal` rightly refuses).
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: wild,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         catch_aim_source=ex.AIM_SCHEDULE,
                         on_experience=experiences.append)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_rethrow + 2.0:
        lines.extend(x.tick(t))
        t += 0.025
    launch_rows = [e for e in experiences
                   if e.t_abs_s == pytest.approx(t_throw)]
    assert launch_rows == []
    assert any('OUTCOME' in ln and 'no row' in ln for ln in lines)


def test_a_refused_re_send_ends_re_aiming_for_that_catch(sites):
    """The sixth re-send fence (2026-09-20): once a re-solve is refused on a
    limit, the committed aim stands and later fitted estimates are not asked
    again -- the dive only tightens toward touch-down, and on 2026-09-18 16:16
    18 of 21 timing-only re-sends were refused LIMIT_JERK, each a solve."""
    sch = _schedule(sites)
    land0 = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                         t_land_abs_s=sch.skills[1].t_abs_s)
    box = {'landing': land0}
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    n0 = len(inst.calls)
    inst.verdicts.append(ex.InstallResult(False, 'LIMIT_JERK', 'nope', 0.0))
    box['landing'] = _fit_landing(pos_mm=land0.pos_mm, vel_mm_s=LAND_VEL,
                                  t_land_abs_s=sch.skills[1].t_abs_s + 0.040)
    lines = x.tick(sch.skills[1].dispatch_s() + 0.05)
    assert len(inst.calls) == n0 + 1
    assert any('RESEND-REFUSED' in ln and 'no further re-aim' in ln for ln in lines)
    # A later, further-moved fitted estimate is NOT asked again for this catch.
    box['landing'] = _fit_landing(pos_mm=land0.pos_mm, vel_mm_s=LAND_VEL,
                                  t_land_abs_s=sch.skills[1].t_abs_s + 0.080)
    x.tick(sch.skills[1].dispatch_s() + 0.10)
    assert len(inst.calls) == n0 + 1
    assert not x.attempt_ended


# ---------------------------------------------------------------------------
# R4 (2026-09-23) — a re-send declines BEFORE the solve inside the
# cup-contact window (plan § 0 carry-in)
# ---------------------------------------------------------------------------

def test_resend_live_catch_declines_before_the_solve_inside_the_contact_window(
        sites):
    """A re-send whose splice base would open inside the cup-contact window
    (:data:`ex.CUP_CONTACT_WINDOW_LEAD_S`) must be declined WITHOUT calling
    the installer -- a solve there can only refuse ``CUP_CONTACT_ACC``, so
    paying for it is a wasted solve on the orchestrator thread.  Chosen so
    NEITHER of the two pre-existing timing fences (``catch_freeze_s``,
    the window floor) fires first: the remaining window at the re-send
    instant (0.11 s) sits strictly between :data:`ex.MIN_WINDOW_S` (0.10 s)
    and :data:`ex.CUP_CONTACT_WINDOW_LEAD_S` (0.125 s)."""
    sch = _schedule(sites, catch_window_s=0.6)
    catch_skill = sch.skills[1]
    t_land = float(catch_skill.t_abs_s)
    committed = _fit_landing(pos_mm=sites[1].catch_site_mm(), vel_mm_s=LAND_VEL,
                             t_land_abs_s=t_land)
    box = {'landing': committed}
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    x.tick(catch_skill.dispatch_s())
    n0 = len(inst.calls)
    assert n0 == 2   # THROW committed, CATCH committed on the fit landing.

    # Move the fit landing well beyond tolerance (50 mm > resend_pos_tol_mm),
    # keeping its touch-down at t_land so the re-send instant below lands the
    # splice base exactly inside the contact window.
    box['landing'] = _fit_landing(
        pos_mm=sites[1].catch_site_mm() + np.array([50.0, 0.0, 0.0]),
        vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    lead_s = float(catch_skill.lead_s)
    assert lead_s == pytest.approx(sc.LEAD_S)   # this test's arithmetic assumes it
    t_resend = t_land - lead_s - 0.11   # remaining window at dispatch+lead = 0.11 s
    remaining = t_land - (t_resend + lead_s)
    assert ex.MIN_WINDOW_S < remaining < ex.CUP_CONTACT_WINDOW_LEAD_S
    lines = x.tick(t_resend)
    assert len(inst.calls) == n0          # the installer was NEVER called again
    assert any('CONTACT-WINDOW' in ln for ln in lines)


# ---------------------------------------------------------------------------
# BUG-75 (2026-11-29) -- a SECOND re-aim with under 0.20 s left after its
# splice is declined before the solve (SECOND-WINDOW)
# ---------------------------------------------------------------------------

def _second_reaim_rig(sites, first_remaining_s):
    """A committed CATCH, re-aimed at most once: the fit moves the landing
    50 mm and a tick at ``remaining`` = ``first_remaining_s`` (time between
    the re-send's raw splice and touch-down) asks for the FIRST re-aim; pass
    ``None`` to skip it.  Returns ``(executor, installer, box, t_at)`` with
    ``t_at(remaining)`` the tick instant that leaves that much window, and
    ``box['landing']`` moved 50 mm from the installed aim, so the next tick
    asks: a second re-aim, or with ``None`` the first."""
    sch = _schedule(sites, catch_window_s=0.6)
    catch_skill = sch.skills[1]
    t_land = float(catch_skill.t_abs_s)
    assert float(catch_skill.lead_s) == pytest.approx(sc.LEAD_S)
    site = sites[1].catch_site_mm()

    def fit(dx):
        return _fit_landing(pos_mm=site + np.array([dx, 0.0, 0.0]),
                            vel_mm_s=LAND_VEL, t_land_abs_s=t_land)

    def t_at(remaining):
        return t_land - sc.LEAD_S - remaining

    box = {'landing': fit(0.0)}
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    x.tick(catch_skill.dispatch_s())
    assert len(inst.calls) == 2
    if first_remaining_s is not None:
        box['landing'] = fit(50.0)
        x.tick(t_at(first_remaining_s))
        assert len(inst.calls) == 3 and x._resend_counts[1] == 1
        box['landing'] = fit(0.0)
    else:
        box['landing'] = fit(50.0)
    return x, inst, box, t_at


def test_the_second_reaim_window_is_the_measured_020_s():
    """The number is the owner's TKT-113 choice; it sits above the
    contact-window fence, so between 0.125 and 0.20 s the new fence is the
    one that binds (below 0.125 s CONTACT-WINDOW declines first)."""
    assert ex.RESEND_SECOND_MIN_WINDOW_S == pytest.approx(0.20)
    assert ex.RESEND_SECOND_MIN_WINDOW_S > ex.CUP_CONTACT_WINDOW_LEAD_S


def test_a_late_second_reaim_is_declined_before_the_solve(sites):
    """0.19 s left after the splice, one re-aim already installed: no
    installer call, no cap count, the catch stays live, one SECOND-WINDOW
    line (once per catch)."""
    x, inst, box, t_at = _second_reaim_rig(sites, first_remaining_s=0.30)
    n0 = len(inst.calls)
    lines = x.tick(t_at(0.19))
    assert len(inst.calls) == n0
    assert len([ln for ln in lines
                if 'RESEND-SKIPPED SECOND-WINDOW skill 1' in ln]) == 1
    assert x._resend_counts[1] == 1
    assert x._live_catch is not None
    later = x.tick(t_at(0.16))
    assert len(inst.calls) == n0
    assert not any('SECOND-WINDOW' in ln for ln in later)


def test_a_second_reaim_with_window_to_spare_still_solves(sites):
    """0.21 s left: the fence does not bind and the second re-aim is
    installed, as before."""
    x, inst, box, t_at = _second_reaim_rig(sites, first_remaining_s=0.30)
    n0 = len(inst.calls)
    lines = x.tick(t_at(0.21))
    assert len(inst.calls) == n0 + 1
    assert x._resend_counts[1] == 2
    assert any('re-aim 2 of 2' in ln for ln in lines)
    assert not any('SECOND-WINDOW' in ln for ln in lines)


def test_a_late_first_reaim_is_not_fenced_by_the_second_window(sites):
    """The fence is for SECOND re-aims only: a first ask with the same
    0.19 s left still reaches the solve (CONTACT-WINDOW at 0.125 s is its
    fence)."""
    x, inst, box, t_at = _second_reaim_rig(sites, first_remaining_s=None)
    n0 = len(inst.calls)
    lines = x.tick(t_at(0.19))
    assert len(inst.calls) == n0 + 1
    assert x._resend_counts[1] == 1
    assert not any('SECOND-WINDOW' in ln for ln in lines)


# ---------------------------------------------------------------------------
# R4 reload (Unit U3): Skill.landing_prior / hold_tilt / rest_tilt /
# rest_site_mm threading -- fake-installer, no real solve (plan § 0 D4).
# ---------------------------------------------------------------------------

def _reload_schedule(sites, tilt=(0.0, -0.20943951023931956)):
    """PRE-TILT REST -> held CATCH (with a landing_prior, no schedule
    release) -- the smallest slice of ``schedule.compile_reload``'s shape
    this file needs to exercise the executor's own field-threading, built by
    hand (this file's convention) rather than through the real compiler."""
    p1, _p2 = sites
    pretilt_site = sg.hold_axis_site(p1.catch_site_mm(), tilt, si.REST_CUP_Z_MM)
    t_pretilt_end = T0_ABS + 1.5
    t_land = t_pretilt_end + 0.5
    prior = sc.LandingPrior(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                            t_land_abs_s=t_land)
    skills = (
        Skill(kind=sg.REST, ball_id=0, site=p1, t_abs_s=t_pretilt_end,
              window_s=1.5, rest_tilt=tilt, rest_site_mm=pretilt_site,
              holds_ball=False),
        Skill(kind=sg.CATCH, ball_id=0, site=p1, t_abs_s=t_land,
              window_s=0.5, hold_tilt=tilt, rest_site_mm=pretilt_site,
              landing_prior=prior),
    )
    return Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S,
                    beat_s=2.0, transit_s=0.5, dwell_s=0.30, t0_abs_s=T0_ABS)


def test_the_pretilt_rest_terminal_carries_its_tilt_and_off_axis_site(sites):
    sch = _reload_schedule(sites)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst)
    x.tick(sch.skills[0].dispatch_s())
    kind, terminal, _t, ball_id = inst.calls[0]
    assert kind == sg.REST and ball_id == 0
    assert terminal.tilt == pytest.approx(sch.skills[0].rest_tilt)
    assert terminal.holds_ball is False
    assert np.array_equal(terminal.rest_site_mm, sch.skills[0].rest_site_mm)
    # Off the plain site (U2 cross-unit contract): NOT site.rest_site_mm().
    assert not np.allclose(terminal.rest_site_mm, sites[0].rest_site_mm())


def test_a_catch_with_no_schedule_release_is_aimed_by_its_landing_prior(sites):
    """The reload catch has NO previous release in this schedule --
    ``_previous_release`` finds nothing -- so without ``landing_prior`` it
    would wait on the tracker (and this test gives it none) and eventually
    end ``NO_LANDING``.  With it, dispatch succeeds on the FIRST tick, aimed
    at exactly the announced landing, and carries ``hold_tilt`` on the
    terminal."""
    sch = _reload_schedule(sites)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: None)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.REST, sg.CATCH]
    kind, terminal, _t, ball_id = inst.calls[1]
    prior = sch.skills[1].landing_prior
    assert np.array_equal(terminal.landing_mm, prior.pos_mm)
    assert np.array_equal(terminal.landing_vel_mm_s, prior.vel_mm_s)
    assert terminal.t_land_s == pytest.approx(prior.t_land_abs_s)
    assert terminal.hold_tilt == pytest.approx(sch.skills[1].hold_tilt)
    assert terminal.then_throw is None
    assert np.array_equal(terminal.rest_site_mm, sch.skills[1].rest_site_mm)
    assert not x.attempt_ended


def test_a_catch_terminal_carries_receive_tilt_from_its_skill(sites):
    """``receive_tilt`` threads from ``Skill`` to the ``CatchTerminal`` the
    same way ``hold_tilt`` does -- the executor's half of R5's BB-fed
    columns feed-catch contract (``schedule.compile_columns(feed=...)``
    sets it, ``_catch_terminal`` must pass it through unchanged)."""
    p1, _p2 = sites
    t_land = T0_ABS + 0.6
    prior = sc.LandingPrior(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                            t_land_abs_s=t_land)
    skills = (
        Skill(kind=sg.CATCH, ball_id=0, site=p1, t_abs_s=t_land, window_s=0.5,
              landing_prior=prior, receive_tilt=(0.0, 0.0)),
    )
    sch = Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S,
                   beat_s=2.0, transit_s=0.5, dwell_s=0.30, t0_abs_s=T0_ABS)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: None)
    catch_skill = sch.skills[0]
    landing = ex.Landing(pos_mm=prior.pos_mm, vel_mm_s=prior.vel_mm_s,
                         t_land_abs_s=prior.t_land_abs_s)
    terminal = x._catch_terminal(0, catch_skill, landing)
    assert terminal.receive_tilt == (0.0, 0.0)


def test_a_held_axis_catch_terminal_recomputes_rest_site_from_the_given_landing(
        sites):
    """Regression (Unit U3 Part 2, 2026-09-23): `_catch_terminal`'s
    ``rest_site_mm`` used to be the SKILL's PINNED (compile-time) value even
    when the ``landing`` it builds a terminal FOR has moved (a live tracker
    re-send under ``AIM_TRACKER``) -- the pinned xy then sits off the NEW
    axis line through the moved landing and the QP refuses the SETTLE site
    ``CATCH_AXIS`` (found probing ``sim/skills_gate.py --reload``: a held-axis
    catch's dispatch reported the seed 3.06e5 mm off axis; since 2026-10-19 the
    SEED may be off the line -- the capture move, I-CATCH-6, see
    ``tests/motion/test_skills_capture_replay.py`` -- but the rest it settles to
    still must not be). ``_catch_terminal``
    must RE-DERIVE ``rest_site_mm`` from whatever ``landing`` it is
    actually given, at the skill's own ``hold_tilt`` and z -- a dispatch
    with the UNMOVED ``landing_prior`` (no resend yet) must still recompute
    to the identical point (no behaviour change there)."""
    sch = _reload_schedule(sites)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: None)
    catch_skill = sch.skills[1]

    # No resend: the given landing IS the compile-time landing_prior --
    # must recompute to the SAME rest site (the fix is a no-op here).
    same = ex.Landing(pos_mm=catch_skill.landing_prior.pos_mm,
                      vel_mm_s=catch_skill.landing_prior.vel_mm_s,
                      t_land_abs_s=catch_skill.landing_prior.t_land_abs_s)
    unmoved_terminal = x._catch_terminal(1, catch_skill, same)
    assert np.allclose(unmoved_terminal.rest_site_mm,
                       catch_skill.rest_site_mm)

    # A resend-style moved landing: rest_site_mm must move WITH it, onto
    # the new axis line -- not stay pinned to the old one.
    moved = ex.Landing(
        pos_mm=catch_skill.landing_prior.pos_mm + np.array([50.0, 0.0, 0.0]),
        vel_mm_s=catch_skill.landing_prior.vel_mm_s,
        t_land_abs_s=catch_skill.landing_prior.t_land_abs_s)
    moved_terminal = x._catch_terminal(1, catch_skill, moved)
    expected = sg.hold_axis_site(moved.pos_mm, catch_skill.hold_tilt,
                                 float(catch_skill.rest_site_mm[2]))
    assert np.allclose(moved_terminal.rest_site_mm, expected)
    # NOT the pinned compile-time value -- that would be off the NEW axis.
    assert not np.allclose(moved_terminal.rest_site_mm,
                          catch_skill.rest_site_mm)


def test_a_tracker_fit_far_off_the_announced_landing_time_is_ignored_for_a_reload_catch(
        sites):
    """A tracker landing for an EXTERNALLY announced ball (the reload's
    ``landing_prior``) is trusted only inside
    :data:`executor.EXTERNAL_LANDING_TIME_BAND_S` of the announced instant.
    MEASURED 2026-09-23 (``sim/skills_gate.py --reload``, seed 0, the live
    ``AIM_TRACKER`` default): the tracker's immature fit of a 4 s synthetic
    flight aimed the reload CATCH at x = 306 078 mm; the lateral clamp bounds
    the position but nothing bounded the TIME, and a fit half a second off
    moves the whole window. Ball Butler's announced landing instant is the
    fact the FSM's catches were timed on for two months; a fit that disagrees
    with it by more than the band is the fit's error, not the announcement's.
    Inside the band the fit refines the catch exactly as for any other ball."""
    sch = _reload_schedule(sites)
    prior = sch.skills[1].landing_prior
    far = ex.Landing(pos_mm=prior.pos_mm, vel_mm_s=prior.vel_mm_s,
                     t_land_abs_s=prior.t_land_abs_s + 0.5, from_fit=True)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda ball_id: far,
                         catch_aim_source=ex.AIM_TRACKER)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    kind, terminal, _t, _b = inst.calls[1]
    assert kind == sg.CATCH
    assert terminal.t_land_s == pytest.approx(prior.t_land_abs_s), \
        'a fit 0.5 s off the announcement must not move the catch'
    near = ex.Landing(pos_mm=prior.pos_mm, vel_mm_s=prior.vel_mm_s,
                      t_land_abs_s=prior.t_land_abs_s + 0.05, from_fit=True)
    inst2 = _FakeInstaller()
    x2 = ex.SkillExecutor(sch, inst2, tracker=lambda ball_id: near,
                          catch_aim_source=ex.AIM_TRACKER)
    x2.tick(sch.skills[0].dispatch_s())
    x2.tick(sch.skills[1].dispatch_s())
    _k, terminal2, _t2, _b2 = inst2.calls[1]
    assert terminal2.t_land_s == pytest.approx(prior.t_land_abs_s + 0.05), \
        'a fit inside the band refines the catch'


# ---------------------------------------------------------------------------
# A CATCH's carried throw releases from WHERE THE BALL WAS CAUGHT
# (unit A, 2026-09-28) -- the real chain, because the claim is about the
# PLANNED MOTION between the catch and the release, not about a dataclass.
# ---------------------------------------------------------------------------

def _carried_chain(sites_t, landing_offset_mm, limits, geom,
                   authority_m=0.020, n_throws=2, t0=10.0, cfg=None):
    """Install a ``compile_one_ball`` schedule through the REAL chain with
    every tracker landing offset from its site by ``landing_offset_mm``;
    return ``(schedule, executor, records)``.

    Harness shape copied from the probe that measured the defect
    (``probe_r4_planned_release_motion.py``, 2026-09-28): the real
    :func:`ex.install_segment`, a fitted-landing tracker, the live
    :data:`ex.AIM_TRACKER` aim and the R4 launch's 20 mm lateral authority, so
    what the assertions read is the plan the robot would fly. The tracker
    answers the earliest landing not yet in the past, which is enough for one
    ball: a self-toss has exactly one flight open at a time.
    """
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=sites_t, apex_m=0.9, dwell_s=0.30,
                          n_throws=n_throws), t0_abs_s=t0)
    offset = np.asarray(landing_offset_mm, dtype=float)
    landings, prev_site = {}, None
    for i, sk in enumerate(sched.skills):
        if sk.kind == sg.THROW:
            prev_site = sk.site
        if sk.kind == sg.CATCH:
            v0 = ballistics_bc.launch_velocity(
                prev_site.throw_site_mm(), sk.site.catch_site_mm(),
                sched.flight_s)
            landings[i] = _fit_landing(
                pos_mm=np.asarray(sk.site.catch_site_mm(), dtype=float) + offset,
                vel_mm_s=ballistics_bc.arrival_velocity(v0, sched.flight_s),
                t_land_abs_s=float(sk.t_abs_s))
            if sk.then_throw is not None:
                prev_site = sk.site
    clock = {'t': t0 - sc.FLOOR_LIFT_S - 1.0}

    def tracker(ball_id):
        for i in sorted(landings):
            if landings[i].t_land_abs_s > clock['t'] - 0.05:
                return landings[i]
        return None

    state = {'record': None}
    records = []

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = (_rest_state(sites_t[0].rest_site_mm()) if rec is None else None)
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, cfg=cfg, limits=limits,
            geom=geom)
        assert res.accepted, '%s %s: %s' % (kind, res.code, res.message)
        state['record'] = new_rec
        records.append(new_rec)
        return res

    execu = ex.SkillExecutor(sched, installer, tracker=tracker,
                             catch_aim_source=ex.AIM_TRACKER,
                             lateral_authority_m=authority_m)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 0.5
    t = clock['t']
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += DT / 10.0
    assert not execu.attempt_ended, execu.end_code
    return sched, execu, records, landings


def _carried_catch_idx(sched) -> int:
    """The index of the first CATCH that carries a throw."""
    for i, sk in enumerate(sched.skills):
        if sk.kind == sg.CATCH and sk.then_throw is not None:
            return i
    raise AssertionError('no catch-with-throw in this schedule')


def _release_view(sched, records, idx):
    """``(record, catch_knot, release_knot)`` for the carried release of CATCH
    ``idx``: the LAST installed record whose span covers that release, i.e.
    the one a re-aim leaves streaming."""
    sk = sched.skills[idx]
    t_rel = float(sk.then_throw.t_release_abs_s)
    covering = [r for r in records if r.t0_s <= t_rel < r.end_s]
    assert covering, 'no record covers the carried release at %.3f' % t_rel
    rec = covering[-1]
    k_rel = int(round((t_rel - rec.t0_s) / DT))
    k_land = int(round((float(sk.t_abs_s) - rec.t0_s) / DT))
    return rec, k_land, k_rel


def _cup_xy(record, k) -> np.ndarray:
    plan = record.plan
    return np.asarray(uc.cup_state_from_platform(
        plan.pose[k], plan.hand_rev[k]), dtype=float)[:2]


def _cup_vel(record, k) -> np.ndarray:
    plan = record.plan
    return np.asarray(uc.cup_velocity_from_platform(
        plan.pose[k], plan.pose_vel[k], plan.hand_rev[k],
        plan.hand_vel_rps[k]), dtype=float)


@pytest.fixture(scope='module')
def reaimed_self_toss(limits_r3, geom):
    """A two-throw self-toss whose every landing is +20 mm in y -- the full
    lateral authority, which is what the 2026-09-27 22:37 sitting's quarantined
    memory actually commanded."""
    return _carried_chain((si.columns_sites(SEPARATION_MM)[0],),
                          (0.0, 20.0, 0.0), limits_r3, geom)


def test_a_carried_release_happens_where_the_ball_was_caught(reaimed_self_toss):
    """Unit A's invariant: the release of a throw carried out of a CATCH is at
    the CAUGHT xy, not the site's.

    Measured reason (2026-09-27 22:37 R4 sitting, bag
    ``2026-09-27_22-37-26``): with the release pinned to the site, every throw
    that followed a laterally re-aimed catch missed by +32..+114 mm in y and
    the chains dropped, because the plan translated the platform the 20 mm
    back to the site during the 0.35 s dwell with the ball riding the hand
    down. Here the release is at the landing, so there is nothing to translate.
    """
    sched, execu, records, landings = reaimed_self_toss
    idx = _carried_catch_idx(sched)
    site = sched.skills[idx].site
    landing_xy = np.asarray(landings[idx].pos_mm, dtype=float)[:2]
    assert np.allclose(landing_xy, site.catch_site_mm()[:2] + [0.0, 20.0])

    # Where the PLAN puts the cup when the ball leaves it -- asserted before
    # the bookkeeping below so this test's fail-before is the geometry itself.
    rec, _k_land, k_rel = _release_view(sched, records, idx)
    assert np.allclose(_cup_xy(rec, k_rel), landing_xy, atol=0.05), \
        'the cup must be AT the caught xy when the ball leaves it'
    assert not np.allclose(_cup_xy(rec, k_rel), site.throw_site_mm()[:2],
                           atol=1.0), 'and NOT back at the site'
    # ... and the release position recorded for the priors is the same point.
    assert np.allclose(execu._carried_release_mm[idx],
                       np.append(landing_xy, site.throw_site_mm()[2]))


def test_the_cup_does_not_translate_between_a_catch_and_its_carried_release(
        reaimed_self_toss):
    """The physical rule the release position exists to keep: the platform
    does not translate while it holds a ball between a catch and the release
    that follows it.

    Pinned numbers, MEASURED 2026-09-28 (``probe_A_cupvel.py``, this schedule):
    the cup wanders at most 1.27 mm from the caught xy across the 12 dwell
    knots (a spline bulge between the touch-down state and the release state,
    not a translation), and the platform centroid's lateral speed peaks at
    7.09 mm/s -- that residual is the banking compensation of the 0.32 deg
    release bank the offset release asks for, not a drag-back. Before this
    unit, the SAME schedule through the SAME chain dragged the cup the full
    20.00 mm back to the site at up to 102.5 mm/s, centroid 104.6 mm/s (the
    fail-before run of this test, 2026-09-28) -- which is the ~100 mm/s the
    bag measured in the field. The only lateral velocity left at release is
    the intended
    ballistic one: the throw still targets the SITE, so the launch carries
    ``offset / flight`` = 23.3 mm/s of +y-to-site drift -- 20 mm absorbed as
    <= 25 mm/s, the trade this unit accepts.
    """
    sched, _execu, records, landings = reaimed_self_toss
    idx = _carried_catch_idx(sched)
    landing_xy = np.asarray(landings[idx].pos_mm, dtype=float)[:2]
    rec, k_land, k_rel = _release_view(sched, records, idx)
    assert k_rel - k_land == 12, 'the 0.30 s dwell at 40 Hz'

    wander = max(float(np.max(np.abs(_cup_xy(rec, k) - landing_xy)))
                 for k in range(k_land, k_rel + 1))
    assert wander < 2.0, 'cup wandered %.2f mm from the caught xy' % wander

    lateral = np.abs(np.asarray(rec.plan.pose_vel)[k_land:k_rel + 1, :2])
    assert float(np.max(lateral)) < 15.0, \
        'centroid lateral speed peaked at %.1f mm/s' % float(np.max(lateral))

    v_rel = _cup_vel(rec, k_rel)
    assert v_rel[1] == pytest.approx(-20.0 / sched.flight_s, abs=0.2)
    assert abs(v_rel[1]) < 25.0 and abs(v_rel[0]) < 1.0


def test_the_next_catch_s_priors_fly_from_the_offset_release(reaimed_self_toss):
    """The schedule-derived prior for the NEXT catch of the same ball is
    built from the release the plan USES, not from the site
    (:meth:`ex.SkillExecutor._release_pos_mm`) -- otherwise the executor would
    announce a vertical flight for a throw the planner banked.

    MEASURED 2026-09-28: the commanded landing POSITION is unchanged (it is
    the target the pattern names, by construction) and the ballistic arrival
    VELOCITY gains -23.34 mm/s in y (= -20 mm / 0.8569 s, zero for a release
    at the site). Neither depends on the catch plane."""
    sched, execu, _records, landings = reaimed_self_toss
    idx = _carried_catch_idx(sched)
    nxt = [j for j in range(idx + 1, len(sched.skills))
           if sched.skills[j].kind == sg.CATCH][0]
    skill = sched.skills[nxt]

    prior = execu._predicted_landing(nxt, skill)
    assert np.allclose(prior.pos_mm, skill.site.catch_site_mm())
    assert prior.vel_mm_s[1] == pytest.approx(-20.0 / sched.flight_s, abs=1e-6)
    assert prior.vel_mm_s[1] == pytest.approx(-23.3405, abs=1e-3)


def test_a_hop_catch_releases_from_the_caught_position_too(limits_r5, geom):
    """The same rule across sites: a 250 mm hop's CATCH at P2, carrying the
    throw back to P1, releases from the +15 mm x landing it caught -- the hop
    shape whose 3/3 throws overshot the far site by +87..+104 mm at the
    2026-09-27 sitting (a LATE release into a plan already re-accelerating,
    unit B's half of that defect; this half stops the release point itself
    from moving).

    Moved from ``limits_r3`` to ``limits_r5`` 2026-10-05: at the R3 hand-acc
    cap (3500 rev/s^2) this CATCH now refuses HAND_LIMIT_ACC (3668.7 > 3500)
    once ``sites.CATCH_CUP_Z_MM`` moves 830 -> 930 mm -- a higher catch plane
    needs more hand deceleration on arrival. This test only needs the install
    to succeed to check the release-position invariant, so it moves to the
    R5 hand cap (3900) rather than loosen anything.

    Pinned ``planner_mode='level'`` at +15 mm, plus a ``pose`` (the default
    since 2026-10-30) twin at +10 mm: +15 mm at dwell 0.30 sits ON this
    window's feasibility edge for BOTH planners (probe 2026-10-30: level OK at
    15, both refuse INFEASIBLE at 16 and 20; pose OK at 0-14 and -15, and at
    +15 ends ``UNVERIFIED`` with equality residual 8.0e-03), and it is outside
    the hop box swept until 2026-11-06 (x +-1 mm at apex 0.9, dwell 0.27), so
    the executor's clip never dispatched it live.  The invariant is planner-agnostic."""
    p1, p2 = si.columns_sites(250.0)
    for dx, mode in ((15.0, 'level'), (10.0, 'pose')):
        sched, execu, records, landings = _carried_chain(
            (p1, p2), (dx, 0.0, 0.0), limits_r5, geom,
            cfg=sg.SegmentConfig(planner_mode=mode))
        _assert_hop_release_from_caught(sched, execu, records, landings, p2,
                                        125.0 + dx)


def _assert_hop_release_from_caught(sched, execu, records, landings, p2, x_mm):
    idx = _carried_catch_idx(sched)
    assert sched.skills[idx].site.name == 'P2'
    assert sched.skills[idx].then_throw.target.name == 'P1'
    landing_xy = np.asarray(landings[idx].pos_mm, dtype=float)[:2]
    assert np.allclose(landing_xy, [x_mm, 0.0])
    rec, _k_land, k_rel = _release_view(sched, records, idx)
    assert np.allclose(_cup_xy(rec, k_rel), landing_xy, atol=0.05)
    assert np.allclose(execu._carried_release_mm[idx],
                       np.append(landing_xy, p2.throw_site_mm()[2]))


def test_a_landing_on_the_site_leaves_the_carried_release_bit_identical(
        limits_r3, geom):
    """Plan § 0's determinism clause: a catch that lands ON its site plans
    EXACTLY what it planned before this unit. The release position is built
    from the clamped landing, and a landing on the site clamps to the site's
    own xy bit for bit -- so ``site_mm`` is ``throw_site_mm()`` by value
    equality, not approximately, and the whole segment (which is what every
    other pin in this file measures) is untouched."""
    site = si.columns_sites(SEPARATION_MM)[0]
    sched, execu, records, landings = _carried_chain(
        (site,), (0.0, 0.0, 0.0), limits_r3, geom)
    idx = _carried_catch_idx(sched)
    assert (execu._carried_release_mm[idx].tolist()
            == site.throw_site_mm().tolist())
    rec, k_land, k_rel = _release_view(sched, records, idx)
    assert np.allclose(_cup_xy(rec, k_rel), site.throw_site_mm()[:2],
                       atol=1e-9)
    # No lateral motion at all while the ball is held, and none commanded at
    # release: the pre-unit plan for an un-re-aimed catch, unchanged.
    assert float(np.max(np.abs(
        np.asarray(rec.plan.pose_vel)[k_land:k_rel + 1, :2]))) == 0.0
    assert float(np.max(np.abs(_cup_vel(rec, k_rel)[:2]))) == 0.0
    nxt = [j for j in range(idx + 1, len(sched.skills))
           if sched.skills[j].kind == sg.CATCH][0]
    prior = execu._predicted_landing(nxt, sched.skills[nxt])
    assert prior.vel_mm_s[0] == 0.0 and prior.vel_mm_s[1] == 0.0


# ---------------------------------------------------------------------------
# The release offset IS the learner state x[2:4] (unit A follow-up, 2026-09-28)
# ---------------------------------------------------------------------------

def _offset_dispatch(landing_offset_mm, authority_m=0.020, sites=None,
                     roles='alternate', learner=None):
    """Dispatch a two-throw self-toss against a FAKE installer with every
    tracker landing offset by ``landing_offset_mm``; return
    ``(schedule, executor, rows)`` with ``rows`` the Experience sink.

    No solves: what is under test is the STATE the learner is queried with and
    the state the row carries, both of which are executor policy."""
    sites = (si.columns_sites(SEPARATION_MM)[0],) if sites is None else sites
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=tuple(sites), apex_m=0.9, dwell_s=0.30,
                          n_throws=2, roles=roles), t0_abs_s=T0_ABS)
    offset = np.asarray(landing_offset_mm, dtype=float)
    landings = {}
    for i, sk in enumerate(sched.skills):
        if sk.kind == sg.CATCH:
            landings[i] = _fit_landing(
                pos_mm=np.asarray(sk.site.catch_site_mm(), dtype=float) + offset,
                vel_mm_s=LAND_VEL.copy(), t_land_abs_s=float(sk.t_abs_s))
    rows = []
    x = ex.SkillExecutor(
        sched, _FakeInstaller(),
        tracker=lambda ball_id: landings[min(landings)],
        catch_aim_source=ex.AIM_TRACKER, lateral_authority_m=authority_m,
        on_experience=rows.append, learner=learner)
    for sk in sched.skills:
        x.tick(sk.dispatch_s())
    return sched, x, rows


def test_the_learner_state_carries_the_release_offset_of_a_carried_throw():
    """``x[2:4]`` is the release offset in metres — ``memory.Experience``'s
    "seat-offset xy of the ball just caught", measured since 2026-09-28
    instead of pinned at zero.

    WHY: with it pinned, the release position was plant state the learner's
    static ``u -> y`` map could not represent, and ~23 % of every offset came
    back as an opposite-sign landing error (the offset is flown back as
    lateral velocity; an 11 % fast launch over an 11 % longer flight delivers
    ~1.23x of it). Until 2026-11-06 the old Learner's local affine fit had a
    ``delta_x`` slope term for exactly this and a 1 m kernel bandwidth on the
    offset half (2026-10-12); the P1 Learner keys its kernel on the release
    Site instead and the offset is closed by the fly-back."""
    sched, x, _rows = _offset_dispatch((0.0, 20.0, 0.0))
    site = sched.skills[1].site
    throw_idx = 1
    catch_idx = _carried_catch_idx(sched)
    assert sched.skills[throw_idx].kind == sg.THROW

    x_throw = x._u_cache[throw_idx][0]
    assert x_throw[2] == 0.0 and x_throw[3] == 0.0, \
        'a THROW releases from rest AT its site: no offset to carry'
    x_catch = x._u_cache[catch_idx][0]
    assert np.allclose(x_catch[:2], np.asarray(site.cup_mm)[:2] / 1000.0)
    assert x_catch[2] == pytest.approx(0.0, abs=1e-12)
    assert x_catch[3] == pytest.approx(0.020, abs=1e-12), \
        'the carried release is 20 mm off the site in +y'


def test_the_experience_row_carries_the_LATEST_release_offset():
    """The row learns from the throw that actually flew: ``x[2:4]`` is re-read
    from ``_carried_release_mm`` at registration, not taken from the cached
    query state, so a re-send that re-derives the release from a refined
    landing is reflected. The QUERY keeps the first dispatch's offset (the
    command may not change late in a transit), and the cache must keep saying
    so — the two differ by at most the re-aim delta (<= 20 mm)."""
    sched, x, _rows = _offset_dispatch((0.0, 20.0, 0.0))
    catch_idx = _carried_catch_idx(sched)
    skill = sched.skills[catch_idx]
    pend = [p for p in x._pending_outcomes
            if p.t_release_s == pytest.approx(
                float(skill.then_throw.t_release_abs_s))]
    assert len(pend) == 1
    assert pend[0].x[3] == pytest.approx(0.020, abs=1e-12)

    # What a re-send does: re-derive the terminal from a refined landing, then
    # (as `_dispatch` does for a fresh dispatch) register the outcome.
    moved = _fit_landing(
        pos_mm=np.asarray(skill.site.catch_site_mm(), dtype=float)
        + np.array([0.0, 8.0, 0.0]),
        vel_mm_s=LAND_VEL.copy(), t_land_abs_s=float(skill.t_abs_s))
    x._catch_terminal(catch_idx, skill, moved)
    x._register_outcome(catch_idx, skill)
    assert x._pending_outcomes[-1].x[3] == pytest.approx(0.008, abs=1e-12)
    assert x._u_cache[catch_idx][0][3] == pytest.approx(0.020, abs=1e-12), \
        'the cached QUERY state is what the learner was asked, unchanged'


def _reaim_carried(refuse_reaim, reaim_offset_mm=(0.0, 15.0, 0.0)):
    """BUG-81's production path: a one-Site self-toss whose carried CATCH is
    dispatched on a fit AT the Site, then re-aimed by the tracker's
    ``_resend_live_catch`` to a fit ``reaim_offset_mm`` off it, the re-send
    ACCEPTED or REFUSED by the installer. Returns ``(schedule, executor,
    rows, catch_idx, next_catch_idx, lines, before)`` where ``before`` holds what the
    executor recorded just before the re-send (release, next Catch's
    priors)."""
    site = si.columns_sites(SEPARATION_MM)[0]
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=(site,), apex_m=0.9, dwell_s=0.30,
                          n_throws=2, roles='alternate'), t0_abs_s=T0_ABS)
    catch_idx = _carried_catch_idx(sched)
    skill = sched.skills[catch_idx]
    nxt = [j for j in range(catch_idx + 1, len(sched.skills))
           if sched.skills[j].kind == sg.CATCH][0]
    box = {'pos': np.asarray(skill.site.catch_site_mm(), dtype=float),
           'refuse': False}

    def tracker(_ball_id):
        return _fit_landing(pos_mm=box['pos'].copy(), vel_mm_s=LAND_VEL.copy(),
                            t_land_abs_s=float(skill.t_abs_s))

    def installer(kind, terminal, t_now_s, ball_id=None):
        if box['refuse']:
            return ex.InstallResult(False, 'LIMIT_JERK', 'nope', 0.0)
        return ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0)

    rows = []
    x = ex.SkillExecutor(sched, installer, tracker=tracker,
                         catch_aim_source=ex.AIM_TRACKER,
                         lateral_authority_m=0.030, on_experience=rows.append)
    for sk in sched.skills[:catch_idx + 1]:
        x.tick(sk.dispatch_s())
    assert x._live_catch is not None and x._live_catch[0] == catch_idx
    before = dict(release=x._release_pos_mm(catch_idx).copy(),
                  predicted=x._predicted_landing(nxt, sched.skills[nxt]),
                  prior=x._prior_landing(nxt, sched.skills[nxt])[0])
    box['pos'] = box['pos'] + np.asarray(reaim_offset_mm, dtype=float)
    box['refuse'] = bool(refuse_reaim)
    lines = x.tick(sched.skills[catch_idx].dispatch_s() + 0.05)
    return sched, x, rows, catch_idx, nxt, lines, before


def _finalised_row(x, rows, catch_idx):
    """Finalise the carried Throw's pending row as a caught, fitted flight
    and return the Experience ``_finalise_outcome`` hands to the Memory."""
    t_rel = float(x.schedule.skills[catch_idx].then_throw.t_release_abs_s)
    pend, = [p for p in x._pending_outcomes
             if p.t_release_s == pytest.approx(t_rel)]
    pend.best_landing = _fit_landing(
        pos_mm=np.asarray(x.schedule.skills[catch_idx].site.catch_site_mm(),
                          dtype=float),
        vel_mm_s=LAND_VEL.copy(), t_land_abs_s=float(pend.t_land_scheduled_s))
    pend.caught_seen = True
    x._finalise_outcome(pend, float(pend.t_land_scheduled_s) + 1.0)
    row, = rows
    return row


def test_an_accepted_tracker_re_aim_moves_the_memory_rows_release(tmp_path):
    """BUG-81 F1: the Memory row records the release the Throw USED. The row
    is registered at the Catch's dispatch; an ACCEPTED re-send afterwards
    moves the release the plan flies (the caught xy, I-CARRY-1), so the
    pending row must follow it. Before 2026-11-06 it kept the dispatch aim
    (the Site, on all 92 re-aimed P2 rows). Release z, the release velocity
    (the Learner's kernel key) and the cached command do not move."""
    sched, x, rows, ci, _nxt, lines, before = _reaim_carried(False)
    assert any(' RESEND skill %d' % ci in ln for ln in lines), lines
    site = sched.skills[ci].site
    np.testing.assert_allclose(before['release'][:2], site.cup_mm[:2],
                               atol=1e-9)
    u_before = x._u_cache[ci]
    ctx_q = x._ctx_cache[ci]
    row = _finalised_row(x, rows, ci)
    want_rel = np.array([site.cup_mm[0], site.cup_mm[1] + 15.0,
                         site.throw_site_mm()[2]]) / 1000.0
    np.testing.assert_allclose(row.release_m, want_rel, atol=1e-12)
    np.testing.assert_allclose(row.seat_offset_m, [0.0, 0.015], atol=1e-12)
    np.testing.assert_allclose(row.release_vel_mps, ctx_q.release_vel_mps)
    np.testing.assert_allclose(row.u, [u_before[1][0], u_before[1][1],
                                       u_before[2]])
    # what the Memory file stores: rel_x/rel_y/seat_x/seat_y are the re-aim
    memory = mem.Memory(str(tmp_path / 'memory_v2.csv'))
    memory.append(row)
    back, = mem.Memory(str(tmp_path / 'memory_v2.csv')).rows()
    np.testing.assert_allclose(back.release_m, want_rel, atol=1e-6)


def test_a_refused_re_send_leaves_the_row_and_the_next_catch_prior_as_installed():
    """BUG-81 F1 + F2: a REFUSED re-send leaves the installed plan flying the
    earlier release, so (F2) the release record goes back to it -- the next
    Catch of this ball builds its dispatch prior from the release that flies,
    not from the refused aim (23 of 98 P2 rows had one) -- and (F1) the row
    keeps the last ACCEPTED release."""
    sched, x, rows, ci, nxt, lines, before = _reaim_carried(True)
    assert any('RESEND-REFUSED' in ln for ln in lines), lines
    after_pred = x._predicted_landing(nxt, sched.skills[nxt])
    after_prior = x._prior_landing(nxt, sched.skills[nxt])[0]
    for a, b in ((after_pred, before['predicted']),
                 (after_prior, before['prior'])):
        assert np.array_equal(a.pos_mm, b.pos_mm)
        assert np.array_equal(a.vel_mm_s, b.vel_mm_s)
        assert a.t_land_abs_s == b.t_land_abs_s
    assert np.array_equal(x._release_pos_mm(ci), before['release'])
    row = _finalised_row(x, rows, ci)
    np.testing.assert_allclose(row.release_m[:2],
                               before['release'][:2] / 1000.0, atol=1e-12)
    np.testing.assert_allclose(row.seat_offset_m, [0.0, 0.0], atol=1e-12)


def test_a_landing_on_the_site_leaves_the_learner_state_bit_identical():
    """Determinism (plan § 0): an un-re-aimed catch queries the learner with
    EXACTLY the state it did before this unit — ``(site xy, 0, 0)`` by value
    equality, so no memory row and no command can move for a pattern running
    on its sites."""
    sched, x, _rows = _offset_dispatch((0.0, 0.0, 0.0))
    site = sched.skills[1].site
    expected = [float(site.cup_mm[0]) / 1000.0,
                float(site.cup_mm[1]) / 1000.0, 0.0, 0.0]
    for idx in (1, _carried_catch_idx(sched)):
        assert x._u_cache[idx][0].tolist() == expected
    catch_idx = _carried_catch_idx(sched)
    pend = [p for p in x._pending_outcomes
            if p.t_release_s == pytest.approx(
                float(sched.skills[catch_idx].then_throw.t_release_abs_s))]
    assert pend[0].x.tolist() == expected


# ---------------------------------------------------------------------------
# The release offset flies back exactly: the aim pre-compensates it by the
# learner's own apex ratio (main session, 2026-09-28, after unit A's gate rows)
# ---------------------------------------------------------------------------

def _offset_dispatch_with_apex_gain(landing_offset_mm, u_apex, sites=None,
                                    roles='alternate'):
    """As ``_offset_dispatch`` but with a fake learner that commands ``u_apex``
    for every throw (a plant that throws ``apex_d / u_apex`` high)."""
    sites = (si.columns_sites(SEPARATION_MM)[0],) if sites is None else sites
    sched = sc.compile_one_ball(
        sc.OneBallPattern(sites=tuple(sites), apex_m=0.9, dwell_s=0.30,
                          n_throws=2, roles=roles), t0_abs_s=T0_ABS)
    offset = np.asarray(landing_offset_mm, dtype=float)
    landings = {}
    for i, sk in enumerate(sched.skills):
        if sk.kind == sg.CATCH:
            landings[i] = _fit_landing(
                pos_mm=np.asarray(sk.site.catch_site_mm(), dtype=float) + offset,
                vel_mm_s=LAND_VEL.copy(), t_land_abs_s=float(sk.t_abs_s))
    learner = SimpleNamespace(
        command=lambda x, y_d: np.array([float(y_d[0]), float(y_d[1]),
                                         float(u_apex)]))
    x = ex.SkillExecutor(
        sched, _FakeInstaller(),
        tracker=lambda ball_id: landings[min(landings)],
        catch_aim_source=ex.AIM_TRACKER, lateral_authority_m=0.020,
        learner=learner)
    for sk in sched.skills:
        x.tick(sk.dispatch_s())
    return sched, x


def test_a_carried_release_offset_is_pre_compensated_by_the_apex_ratio():
    """A plant the learner has measured at apex gain g = 0.9 / 0.75 = 1.2
    stretches every ballistic displacement by 1.2, the offset's fly-back
    included: to have a 20 mm release offset land ON the target the aim moves
    20 * (1 - 1/1.2) = 3.333 mm toward the release side, so the planned -16.67
    mm becomes the -20 mm the ball needs. Without it (unit A's first gate run)
    ~(g - 1) of every offset returned as an opposite-sign landing error and the
    learner hunted the pattern 50 mm off the site."""
    sched, x = _offset_dispatch_with_apex_gain((0.0, 20.0, 0.0), u_apex=0.75)
    catch_idx = _carried_catch_idx(sched)
    tt = x._catch_terminal(catch_idx, sched.skills[catch_idx],
                           x.tracker(0)).then_throw
    target = np.asarray(sched.skills[catch_idx].then_throw.target.catch_site_mm(),
                        dtype=float)
    assert tt.site_mm[1] == pytest.approx(target[1] + 20.0)
    assert tt.target_mm[0] == pytest.approx(target[0], abs=1e-9)
    assert tt.target_mm[1] == pytest.approx(target[1] + 20.0 * (1.0 - 0.75 / 0.9),
                                            abs=1e-9)
    # The planned lateral displacement is -r/g, which the plant's g returns as -r.
    planned = tt.target_mm[1] - tt.site_mm[1]
    assert planned * (0.9 / 0.75) == pytest.approx(-20.0, abs=1e-9)


def test_no_apex_gain_or_no_offset_leaves_the_carried_aim_untouched():
    """Cold memory (u_apex == apex_d, g = 1) or a landing on the site: the
    shift is exactly zero, so unit A's bit-identity pins still hold."""
    sched, x = _offset_dispatch_with_apex_gain((0.0, 20.0, 0.0), u_apex=0.9)
    catch_idx = _carried_catch_idx(sched)
    tt = x._catch_terminal(catch_idx, sched.skills[catch_idx],
                           x.tracker(0)).then_throw
    target = np.asarray(sched.skills[catch_idx].then_throw.target.catch_site_mm(),
                        dtype=float)
    assert tt.target_mm.tolist() == target.tolist()
    sched2, x2 = _offset_dispatch_with_apex_gain((0.0, 0.0, 0.0), u_apex=0.75)
    tt2 = x2._catch_terminal(catch_idx, sched2.skills[catch_idx],
                             x2.tracker(0)).then_throw
    assert tt2.target_mm.tolist() == target.tolist()


# ── operator throw reports (``jugglebot.motion.skills.report``) ──────────────
#
# One ThrowReport per finalised release, row or no row; the attempt's end
# reason in words (``end_message`` / ``end_kind``). They feed the operator's
# screen lines and the Juggle result's counts — never a learner row.

def _commanded_arrival_vel(site):
    """The arrival velocity of the flight the planner commands from
    ``site``: release at its throw height, land on its catch plane FLIGHT_S
    later — so a landing ``d`` seconds late with THIS velocity is the same
    flight released ``d`` seconds late."""
    g = 9806.0
    z_rel, z_land = site.throw_site_mm()[2], site.catch_site_mm()[2]
    v0 = (z_land - z_rel + 0.5 * g * FLIGHT_S ** 2) / FLIGHT_S
    return np.array([0.0, 0.0, v0 - g * FLIGHT_S])

def test_every_finalised_release_gets_one_throw_report(sites):
    """Two THROWs, both caught, landing 10 ms late / 20 ms early on the
    commanded flight's own arrival velocity — i.e. released that late/early,
    so each release error IS that offset."""
    p1, p2 = sites
    t1, t2 = ROS_T0, ROS_T0 + 2.0
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t1, window_s=LAUNCH_S,
              y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.THROW, ball_id=1, site=p2, t_abs_s=t2, window_s=LAUNCH_S,
              y_d=(np.zeros(2), APEX_M), target=p2),
    )
    sch = Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S,
                   beat_s=FLIGHT_S, transit_s=FLIGHT_S, dwell_s=0.3,
                   t0_abs_s=t1 - LAUNCH_S)
    landings = {
        0: _fit_landing(pos_mm=p1.catch_site_mm() + np.array([5.0, -3.0, 0.0]),
                        vel_mm_s=_commanded_arrival_vel(p1),
                        t_land_abs_s=t1 + FLIGHT_S + 0.01),
        1: _fit_landing(pos_mm=p2.catch_site_mm() + np.array([-2.0, 1.0, 0.0]),
                        vel_mm_s=_commanded_arrival_vel(p2),
                        t_land_abs_s=t2 + FLIGHT_S - 0.02),
    }
    x = ex.SkillExecutor(sch, _FakeInstaller(),
                         tracker=lambda b: landings.get(b),
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=lambda e: None)
    assert x.n_throws == 2
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t2 + FLIGHT_S + ex.CAUGHT_WINDOW_S + 1.0:
        x.tick(t)
        t += 0.01

    assert [r.throw_no for r in x.reports] == [1, 2]
    assert all(r.n_throws == 2 and r.row and r.caught is True
               for r in x.reports)
    r0, r1 = x.reports
    assert r0.landing_err_mm == pytest.approx((5.0, -3.0))
    assert r0.apex_m == pytest.approx(ex._observed_apex_m(landings[0]))
    assert r0.release_err_s == pytest.approx(0.010, abs=1e-6)
    assert r1.release_err_s == pytest.approx(-0.020, abs=1e-6)
    assert r0.arrival_err_s is None            # no CATCH met these flights
    assert r0.seat_s is not None and r0.seat_s < 0.0   # seated from the open


def test_a_blind_flight_still_gets_a_report_naming_why_there_is_no_row(sites):
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: None,
                         on_experience=lambda e: None)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < ROS_T0 + FLIGHT_S + ex.CAUGHT_WINDOW_S + 0.05:
        x.tick(t)
        t += 0.02
    (r,) = x.reports
    assert (r.row, r.no_row_reason) == (
        False, 'no landing estimate was ever observed')
    assert r.caught is None and r.apex_m is None      # no observer, no fit
    assert r.release_err_s is None and r.landing_err_mm is None


def _caught_catch_run(sites, second_fit_dt_s, verdicts=()):
    """THROW -> CATCH -> REST; the fit first says ``t_land`` then, once the
    catch is committed, ``t_land + second_fit_dt_s`` — returns the executor
    after it is done."""
    p1, _p2 = sites
    sch = _schedule(sites)
    t_land = sch.skills[1].t_abs_s
    vel = _commanded_arrival_vel(p1)
    box = {'landing': _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=vel,
                                   t_land_abs_s=t_land)}
    x = ex.SkillExecutor(sch, _FakeInstaller(verdicts),
                         tracker=lambda b: box['landing'],
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=lambda e: None, lateral_authority_m=0.0)
    x.tick(sch.skills[0].dispatch_s())
    t_catch = sch.skills[1].dispatch_s()
    x.tick(t_catch)
    box['landing'] = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=vel,
                                  t_land_abs_s=t_land + second_fit_dt_s)
    t = t_catch + 0.05
    while t < t_land + ex.CAUGHT_WINDOW_S + 1.5:
        x.tick(t)
        t += 0.01
    assert x.done
    return x


def test_arrival_is_measured_against_the_catch_s_final_aim(sites):
    """The fit moves the landing 30 ms late after the catch is committed; the
    re-aim follows it, so the ball arrives exactly when the catch was last
    aimed (arrival 0) — one accepted re-aim."""
    x = _caught_catch_run(sites, 0.030)
    (r,) = x.reports
    assert r.reaims == 1 and r.reaim_refused == ''
    assert r.arrival_err_s == pytest.approx(0.0, abs=1e-6)
    assert r.release_err_s == pytest.approx(0.030, abs=1e-6)


def test_a_refused_re_aim_is_reported_and_arrival_is_against_the_standing_aim(
        sites):
    refusal = ex.InstallResult(
        False, 'LIMIT_JERK', 'REJECTED_CYCLE_INFEASIBLE(LIMIT_JERK: peak leg '
        'jerk 257921 mm/s³ > 150000)', 0.0)
    ok = ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0)
    x = _caught_catch_run(sites, 0.030, verdicts=(ok, ok, refusal))
    (r,) = x.reports
    assert r.reaims == 0 and r.reaim_refused == 'LIMIT_JERK'
    assert r.arrival_err_s == pytest.approx(0.030, abs=1e-6)
    assert not x.attempt_ended                  # a refused RE-aim ends nothing


def test_an_install_refusal_records_its_reason_and_skill_kind(sites):
    message = ('REJECTED_CYCLE_INFEASIBLE(LIMIT_JERK: peak leg jerk 152393 '
               'mm/s³ > 150000)')
    ok = ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0)
    refusal = ex.InstallResult(False, 'LIMIT_JERK', message, 0.0)
    sch = _schedule(sites)
    x = ex.SkillExecutor(sch, _FakeInstaller((ok, refusal)),
                         tracker=_tracker(_fit_landing(
                             pos_mm=sites[0].catch_site_mm(),
                             vel_mm_s=LAND_VEL,
                             t_land_abs_s=sch.skills[1].t_abs_s)))
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    assert x.end_code == 'LIMIT_JERK'
    assert (x.end_kind, x.end_message) == (sg.CATCH, message)


def test_no_release_names_the_throw_that_never_left(sites):
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=lambda b: None,
        observer=lambda ball_id, t: bp.EVIDENCE_SEATED,   # never EMPTY
        observations=lambda t: _obs(), on_experience=lambda e: None)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[0].t_abs_s + ex.RELEASE_GRACE_S + 0.01)
    assert x.end_code == ex.ABORTED_NO_RELEASE
    assert x.end_message.startswith('throw 1/1 never left the hand')
    assert x.reports == []            # dropped: nothing flew to report


# ---------------------------------------------------------------------------
# R5: plan_columns_first_cycle -- the pre-throw feasibility check for a
# Ball-Butler-fed columns start (`schedule.compile_columns(feed=...)`'s
# first two skills, planned offline exactly as `SkillExecutor` would build
# and dispatch them). Reuses THIS module's own `limits`/`sites`/`geom`
# fixtures -- session 300/5000/200000/3500 mm-space, separation 100 mm --
# which already sit at the R5 operating point
# `level_pinned_feed_report.md`/`probe_bbfed_columns.py` (scratchpad,
# 2026-09-30) were built against.
# ---------------------------------------------------------------------------

#: BB's real arrival at P2 (`bbfed_columns_probe.md`'s figure, scratchpad):
#: 5.628 m/s, 11.892 deg off vertical.
_BBFED_ARRIVAL_MM_S = np.array([1058.0, 475.0, -5507.0])


def _bbfed_schedule(sites, dx_mm: float = 0.0, dy_mm: float = 0.0,
                    holding_start: bool = False):
    """A `compile_columns(feed=...)` schedule at the R5 operating point (apex
    ~0.9 m, dwell 0.30 s, 6 throws), BB's real arrival landing at P2 offset
    by `(dx_mm, dy_mm)` -- the announced-landing displacement Ball Butler's
    aim scatter produces."""
    p1, p2 = sites
    pattern = sc.Pattern(sites=(p1, p2), apex_m=APEX_M, dwell_s=0.30,
                         n_throws=6)
    landing_mm = p2.catch_site_mm() + np.array([dx_mm, dy_mm, 0.0])
    feed = sc.LandingPrior(pos_mm=landing_mm, vel_mm_s=_BBFED_ARRIVAL_MM_S,
                           t_land_abs_s=T0_ABS)
    return sc.compile_columns(pattern, feed=feed, holding_start=holding_start)


def test_plan_columns_first_cycle_accepts_the_nominal_bb_feed(
        limits, geom, sites):
    """The acceptance case (`level_pinned_feed_report.md` sec "Verdict",
    scratchpad): at BB's real arrival landing exactly on P2 (undisplaced),
    both ball A's THROW from rest at P1 and the level-pinned feed
    CATCH-with-throw of B at P2 plan cleanly -- no refusal."""
    schedule = _bbfed_schedule(sites)
    assert ex.plan_columns_first_cycle(schedule, limits, geom=geom) is None


def test_plan_columns_first_cycle_refuses_a_feed_displaced_toward_the_far_site(
        limits, geom, sites):
    """A landing displaced in +x (away from ball A's own release site P1,
    extending the platform's required transit) refuses LIMIT_VEL -- the
    real cliff `level_pinned_feed_report.md` sec 3 measured, Ball Butler's
    aim scatter (+/-8 mm after its volley re-fit, up to 27 mm biased before
    it) is squarely inside it.

    **+30 mm, not the report's +20 mm** (deliberate, re-probed empirically
    -- CLAUDE.md's "empirical probe before... a threshold"): that report's
    +/-20 mm scan hand-built `ThrowAfterCatch.site_mm` pinned to the SITE,
    but `plan_columns_first_cycle` goes through the real
    `SkillExecutor._catch_terminal`, whose 2026-09-28 "the release rides
    the CAUGHT xy, not the site" rule (its own docstring) removes a
    return-to-centre move the +20 mm case no longer has to make within the
    dwell. Reprobed 2026-09-30 (`probe_feed_check.py`, scratchpad,
    `OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1`): +20 mm is FEASIBLE through
    the real terminal construction (0 mm through +20 mm all plan clean);
    +30 mm is the smallest round displacement that reliably refuses
    (LIMIT_VEL at 323.8 mm/s, 108% of the 300 mm/s cap -- inside the task's
    own measured 102-109% band, just at a larger offset)."""
    schedule = _bbfed_schedule(sites, dx_mm=30.0)
    result = ex.plan_columns_first_cycle(schedule, limits, geom=geom)
    assert result is not None
    assert 'LIMIT_VEL' in result, result


def test_plan_columns_first_cycle_accepts_the_holding_start(limits, geom, sites):
    """The Holding start (owner decision, 2026-10-05, R5 sitting-6 prep): THROW
    0 releases cross-site, from the feed site (P2) where the bridge REST now
    parks ball A, straight into the level-pinned feed CATCH at the SAME
    site -- no transit needed at all, so this plans at least as cleanly as
    the nominal (undisplaced) transit-entry case above."""
    schedule = _bbfed_schedule(sites, holding_start=True)
    throw0 = next(s for s in schedule.skills if s.kind == sg.THROW)
    p1, p2 = sites
    assert throw0.entry_hop is True
    assert throw0.site.name == p2.name
    assert throw0.target.name == p1.name
    assert ex.plan_columns_first_cycle(schedule, limits, geom=geom) is None


def test_plan_columns_first_cycle_needs_a_throw_and_a_feed_catch(sites):
    """A schedule with neither a plain THROW nor a `landing_prior`-carrying
    CATCH is a programming error, not a refusal -- raises rather than
    silently reading the wrong skills."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=T0_ABS + LAUNCH_S)
    only_catch = dataclasses.replace(sch.skills[0], kind=sg.CATCH,
                                     landing_prior=None, y_d=None, target=None)
    bad = dataclasses.replace(sch, skills=(only_catch,))
    with pytest.raises(ValueError):
        ex.plan_columns_first_cycle(bad, None)


# ---------------------------------------------------------------------------
# Brief H (2026-10-11, bag 2026-10-11_11-27-53): a receive_tilt-pinned catch
# only matches the arrival along the cup axis now (`unified_cycle.
# _events_for`) -- before the fix the matched-velocity TARGET stayed the
# raw arrival, so a level-pinned Holding start feed catch still chased a hard
# sideways arrival with the platform (89% of the jerk cap, ~4 Hz ring).
# Mirrors `plan_columns_first_cycle`'s own construction exactly (same
# THROW/CATCH terminal builders, same `_terminal_on_segment_clock` origin),
# since that function itself discards the numeric peaks.
# ---------------------------------------------------------------------------

#: A1 -- the fed ball's measured touch-down (23-26 deg off vertical).
_A1_ARRIVAL_MM_S = np.array([1279.0, 545.0, -3280.0])


@pytest.fixture(scope='module')
def a1_hop_fed_catch(limits_r5, sites_r5, geom):
    """The Holding start feed CATCH for A1's arrival -- apex 0.90 m, dwell
    ``R5_DWELL_S``, separation ``R5_SEPARATION_MM``, the R5 catch-high
    sitting limits (``limits_r5``) -- matching ``f_matrix.txt``'s FIX=1
    VEL=1279,545,-3280 LAND=0,0 row (scratchpad, Brief H) exactly."""
    p1, p2 = sites_r5
    pattern = sc.Pattern(sites=(p1, p2), apex_m=0.90, dwell_s=R5_DWELL_S,
                         n_throws=6, phantom_balls=(0,))
    feed = sc.LandingPrior(pos_mm=p2.catch_site_mm(), vel_mm_s=_A1_ARRIVAL_MM_S,
                           t_land_abs_s=T0_ABS)
    schedule = sc.compile_columns(pattern, feed=feed, holding_start=True)
    dry = ex.SkillExecutor(schedule, ex._never_install)
    throw_idx, throw_skill = next((i, s) for i, s in enumerate(schedule.skills)
                                  if s.kind == sg.THROW)
    feed_idx, feed_skill = next((i, s) for i, s in enumerate(schedule.skills)
                               if s.landing_prior is not None)
    seed = ex._rest_state_at(throw_skill.site.rest_site_mm())
    throw_terminal = ex._terminal_on_segment_clock(
        sg.THROW, dry._throw_terminal(throw_idx, throw_skill),
        float(throw_skill.t_abs_s) - float(throw_skill.window_s))
    seg1 = sg.plan_segment(sg.THROW, seed, throw_terminal, sg.SegmentConfig(),
                           limits_r5, geom)
    lp = feed_skill.landing_prior
    landing = ex.Landing(pos_mm=lp.pos_mm, vel_mm_s=lp.vel_mm_s,
                         t_land_abs_s=lp.t_land_abs_s)
    catch_terminal = ex._terminal_on_segment_clock(
        sg.CATCH, dry._catch_terminal(feed_idx, feed_skill, landing),
        float(feed_skill.t_abs_s) - float(feed_skill.window_s))
    return sg.plan_segment(sg.CATCH, seg1.release_state, catch_terminal,
                           sg.SegmentConfig(), limits_r5, geom)


def _cup_lateral_touchdown_to_release(seg):
    """``(max |dxy| mm touchdown->release, |vxy| mm/s AT touchdown)`` of the
    cup opening -- the same measurement ``f_replan.py``'s ``report()``
    printed offline (Brief H scratchpad), 60 samples across the span."""
    cp = seg.meta.cup_plan
    ts = np.linspace(seg.event_t_s, seg.release_t_s, 60)
    pos = np.array([np.asarray(cp.sample(t)[0]) * 1000.0 for t in ts])
    d = pos[:, :2] - pos[0, :2]
    _, v_td = cp.sample(seg.event_t_s)[:2]
    v_td = np.asarray(v_td) * 1000.0
    return float(np.max(np.hypot(*d.T))), float(np.hypot(v_td[0], v_td[1]))


def test_a_level_pinned_hop_fed_catch_matches_a1s_arrival_axially_not_laterally(
        a1_hop_fed_catch):
    """2026-10-11 (bag 2026-10-11_11-27-53, ``columns_1ball_fed`` x4): before
    the fix (measured through THIS construction against ``git show HEAD``
    at the pre-fix commit) A1's arrival read cup |dxy| touchdown->release
    10.71 mm and |vxy| at touchdown 320.97 mm/s -- within rounding of the
    offline ``f_matrix.txt`` FIX=0 VEL=1279,545,-3280 LAND=0,0 row (10.32 mm
    / 321 mm/s, a slightly different Holding start construction) -- the legs
    chasing a 23-26 deg sideways arrival. After: 0.215 mm / 9.52 mm/s.
    Projecting the matched-velocity TARGET onto the pinned cup axis
    (``tg.cup_axis(rx, ry)``, in ``unified_cycle._events_for``) collapses
    both to near zero.

    ``CatchMark`` must still report the RAW arrival -- it is built from
    ``goals.catch_vel_mm_s`` directly (``unified_cycle._meta_for``), never
    from the event the QP solves against."""
    dxy, vxy_td = _cup_lateral_touchdown_to_release(a1_hop_fed_catch)
    assert dxy <= 1.0, dxy
    assert vxy_td <= 20.0, vxy_td
    np.testing.assert_allclose(a1_hop_fed_catch.meta.catches[0].vel_mm_s,
                               _A1_ARRIVAL_MM_S)


def test_a_level_pinned_hop_fed_catch_keeps_leg_jerk_well_inside_the_cap(
        a1_hop_fed_catch, limits_r5):
    """Before the fix (git show HEAD at the pre-fix commit) this read peak
    leg jerk 179118 mm/s^3, 89.6% of the 200000 cap -- matching the bag's
    measured 89% and the offline ``f_matrix.txt`` FIX=0
    VEL=1279,545,-3280 LAND=0,0 row (177898, 89%) within rounding. The
    axial-only match reads 56056 (28.0%, FIX=1 same row 56209/28%)."""
    jerk_frac = (a1_hop_fed_catch.meta.report.peak_leg_jerk_mmps3
                / limits_r5.leg_jerk_mmps3)
    assert jerk_frac <= 0.5, jerk_frac


# ---------------------------------------------------------------------------
# The two-ball association contract, executor half (2026-10-04)
# ---------------------------------------------------------------------------
#
# INVARIANT: a tracker estimate is used for a release (catch aim, re-aim,
# release evidence, OUTCOME row) only if it can be THAT release's flight;
# otherwise the catch keeps the schedule. On 2026-10-02 the robot's
# correlator handed each columns ball the OTHER ball's track (fixed upstream
# in `ball_possession`, keyed on (source, throw_time)); these tests pin the
# executor's physical cross-check against exactly that input.

def test_the_identity_band_is_a_third_of_the_beat():
    assert ex.tracked_landing_band_s(0.579) == pytest.approx(0.193)
    # No 0.2 s ceiling on a one-ball beat (see the constant's comment).
    assert ex.tracked_landing_band_s(1.157) == pytest.approx(1.157 / 3.0)
    assert ex.tracked_landing_band_s(None) == ex.TRACKED_LANDING_TIME_BAND_S
    assert ex.tracked_landing_band_s(0.0) == ex.TRACKED_LANDING_TIME_BAND_S


def test_an_estimate_one_beat_early_is_refused_and_a_genuine_one_is_not():
    beat = 0.579
    band = ex.tracked_landing_band_s(beat)
    sched_xy = np.array([-50.0, 0.0])
    t_sched = 100.0
    other = _fit_landing(pos_mm=np.array([50.0, 0.0, 830.0]),
                         vel_mm_s=np.array([0.0, 0.0, -4200.0]),
                         t_land_abs_s=t_sched - beat)
    why = ex.tracked_landing_refusal(other, t_sched, sched_xy, band)
    assert why is not None and '-0.579 s' in why
    # The release lag's worst measured case (0.137 s) plus a 100 mm lateral
    # bias is still this ball.
    genuine = _fit_landing(pos_mm=np.array([50.0, 0.0, 830.0]),
                           vel_mm_s=np.array([0.0, 0.0, -4200.0]),
                           t_land_abs_s=t_sched + 0.137)
    assert ex.tracked_landing_refusal(genuine, t_sched, sched_xy, band) is None
    # The -830.8 mm feed-ball read (U1 § 6 defect 1) is refused on xy alone,
    # time included.
    garbage = _fit_landing(pos_mm=np.array([-880.8, 0.0, 830.0]),
                           vel_mm_s=np.array([0.0, 0.0, -4200.0]),
                           t_land_abs_s=t_sched)
    why = ex.tracked_landing_refusal(garbage, t_sched, sched_xy, band)
    assert why is not None and 'identity bound' in why


def test_a_columns_catch_handed_the_other_balls_flight_keeps_the_schedule(
        limits_r5, geom):
    """THE sitting-3 input, end to end: a real ``compile_columns`` schedule
    through the real planner, with a tracker cross-wired exactly as HEAD's
    correlator was -- each schedule ball is served the OTHER ball's converged
    fit. Without the gate, the first catch aimed on it is planned a beat
    early and the real install refuses (sitting 3: WINDOW_TOO_SHORT on every
    fed-columns attempt); with it every catch keeps the schedule, the attempt
    runs to the end, each refusal is named once per skill, and no OUTCOME row
    is written from the wrong ball's flight. Moved to the R5 operating point
    2026-10-05 (only a feasible schedule is needed here; the R2 point's final
    CATCH refuses LIMIT_JERK once the catch plane moved 830 -> 930 mm)."""
    sites_ = si.columns_sites(R5_SEPARATION_MM)
    sched = sc.compile_columns(
        sc.Pattern(sites=sites_, apex_m=R5_APEX_M, dwell_s=R5_DWELL_S,
                  n_throws=6), T0_ABS)
    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = {}
    for sk in sched.skills:
        if sk.kind == sg.CATCH:
            landings.setdefault(sk.ball_id, []).append(_fit_landing(
                pos_mm=sk.site.catch_site_mm(), vel_mm_s=arrival.copy(),
                t_land_abs_s=float(sk.t_abs_s)))
    clock = {'t': T0_ABS - 1.0}

    # Ball 1's FIRST catch is of a ball released before t0 (no prior, nothing
    # in this schedule to gate against -- the feed catch carries a
    # `landing_prior` on the robot): served honestly, so the crossed input
    # starts at the first catch the schedule itself threw.
    t_first_b = min(float(sk.t_abs_s) for sk in sched.skills
                    if sk.kind == sg.CATCH and sk.ball_id == 1)

    def crossed_tracker(ball_id):
        own = int(ball_id) == 1 and clock['t'] < t_first_b + 0.05
        for land in landings.get(int(ball_id) if own else 1 - int(ball_id), ()):
            if land.t_land_abs_s > clock['t'] - 0.05:
                return land
        return None

    state = {'record': None, 'catches': []}

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = (_rest_state(sites_[0].rest_site_mm()) if rec is None else None)
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits_r5, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        state['record'] = new_rec
        if kind == sg.CATCH:
            state['catches'].append((ball_id, float(terminal.t_land_s)))
        return res

    experiences = []
    execu = ex.SkillExecutor(sched, installer, tracker=crossed_tracker,
                             catch_aim_source=ex.AIM_TRACKER,
                             observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                             on_experience=experiences.append)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 1.5
    t = clock['t']
    lines = []
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        lines.extend(execu.tick(t))
        t += DT / 10.0

    assert not execu.attempt_ended, execu.end_code
    assert not any('WINDOW_TOO_SHORT' in ln for ln in lines)
    # Every catch was installed on its OWN scheduled landing instant.
    sched_land = sorted(float(sk.t_abs_s) for sk in sched.skills
                        if sk.kind == sg.CATCH)
    got = sorted(t_land for _b, t_land in state['catches'])
    assert got and all(min(abs(g - s) for s in sched_land) < 1e-6 for g in got)
    refused = [ln for ln in lines if 'TRACKER-IDENTITY-REFUSED skill' in ln]
    assert refused
    # Once per skill, not once per tick.
    keys = [ln.split('TRACKER-IDENTITY-REFUSED skill ')[1].split()[0]
            for ln in refused]
    assert len(keys) == len(set(keys))
    # The wrong ball's flight is never a row.
    assert experiences == []
    assert any('TRACKER-IDENTITY-REFUSED throw' in ln for ln in lines)


# ---------------------------------------------------------------------------
# Q4 (R5 sitting 4, 2026-10-04 evening, report_a1.md): RELEASE_SEAT_EPS_S --
# a SEATED sample seen only AFTER the release+epsilon window must never arm
# `seated_seen`.
# ---------------------------------------------------------------------------

def test_another_balls_seat_after_the_release_never_confirms_it(sites):
    """EMPTY through the release and past :data:`ex.RELEASE_SEAT_EPS_S`, then
    a 25 ms SEATED blip well AFTER that epsilon (another ball's arrival, or
    this one's own late settle chatter), then EMPTY again inside
    :data:`ex.RELEASE_GRACE_S` -- BEFORE the Q4 fix this SEATED sample armed
    ``seated_seen`` and the following EMPTY falsely confirmed the release;
    with the fix ``seated_seen`` never arms, so no evidence is ever found
    and the grace deadline aborts ``ABORTED_NO_RELEASE`` instead."""
    p1, _p2 = sites
    t_release = ROS_T0
    sch = _single_throw_schedule(p1, ball_id=0, t_release=t_release)
    inst = _FakeInstaller()
    experiences = []
    assert ex.RELEASE_SEAT_EPS_S < 0.20       # the blip below sits past it

    def observer(ball_id, t):
        if t_release + 0.20 <= t < t_release + 0.225:
            return bp.EVIDENCE_SEATED
        return bp.EVIDENCE_EMPTY

    x = ex.SkillExecutor(
        sch, inst, tracker=None, observer=observer,
        observations=lambda t: _obs(), on_experience=experiences.append)

    x.tick(sch.skills[0].dispatch_s())        # before release: EMPTY
    x.tick(t_release + 0.05)                  # still EMPTY, still < eps
    x.tick(t_release + 0.21)                  # the blip: SEATED, past eps
    x.tick(t_release + 0.30)                  # EMPTY again -- must NOT confirm
    lines = x.tick(t_release + ex.RELEASE_GRACE_S + 0.01)

    assert x.attempt_ended and x.end_code == ex.ABORTED_NO_RELEASE
    assert ex.ABORTED_NO_RELEASE in lines[0]
    assert experiences == []


# ---------------------------------------------------------------------------
# Q3 (R5 sitting 4, 2026-10-04 evening, report_a1.md): the MISSED_CATCH
# evidence rule.
# ---------------------------------------------------------------------------

def _feed_catch_schedule(sites, t_open_rel_s=-0.40, dwell_s=0.30):
    """A's THROW (arms ``t_open`` with a release before the feed's landing)
    -> B's feed CATCH, aimed by a ``landing_prior`` (no schedule release of
    its own -- the real feed shape) and carrying a ``then_throw`` (R) ->
    B's own NEXT catch (undispatched, well after the decision instant -- the
    row this rule must DROP, Q1 fault (b)) -> A's own next catch (the D3
    survivor) -> a closing REST. Mirrors the sitting-4 shape (B fed to P1
    while A cycles through P2) closely enough to exercise
    ``_register_catch``/``_advance_catch_evidence`` for real, through a fake
    ``seat_window`` the test controls directly.

    ``t_open_rel_s``/``dwell_s`` (B1c, sitting 4): A's own throw-1 release
    and B's carried-release dwell are PARAMETERISED, not fixed, so
    :func:`test_missed_catch_fixture_replay` can build a schedule per real
    attempt whose OWN ``_register_catch`` arithmetic reproduces that
    attempt's real ``t_open_rel_s``/``t_close_rel_s`` (``missed_catch_
    20261004.csv``) exactly, rather than querying real per-attempt samples
    through one fixed synthetic window. Defaults reproduce this function's
    ORIGINAL fixed numbers (``t_open`` at ``L - 0.40``, dwell ``0.30``) for
    every other caller unchanged.

    Returns ``(schedule, L, R, t_land_a)``."""
    p1, p2 = sites
    L = T0_ABS + 0.5                          # B's feed catch landing
    # `_register_catch`'s own t_open = latest_release + OPEN_AFTER_RELEASE_S
    # -- inverted here so THIS schedule's t_open comes out at `t_open_rel_s`.
    t_throw_a = L + t_open_rel_s - ex.MISSED_CATCH_OPEN_AFTER_RELEASE_S
    R = L + dwell_s                          # B's carried throw release
    # Far enough past the decision instant that it is still UNDISPATCHED
    # when MISSED_CATCH fires (its own `dispatch_s()` runs ~0.7 s ahead of
    # `t_abs_s` here, same lead the executor assigns any CATCH) -- this is
    # the row the rule must drop, not one it races to beat.
    t_b_next = R + 2.0                       # B's own next catch (dropped)
    t_land_a = R + 1.0                       # A's own next catch (survivor)
    prior = sc.LandingPrior(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                            t_land_abs_s=L)
    tt = sc.ThenThrow(t_release_abs_s=R, y_d=(np.zeros(2), APEX_M), target=p1)
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw_a,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p2),
        Skill(kind=sg.CATCH, ball_id=1, site=p1, t_abs_s=L, window_s=0.5,
              landing_prior=prior, then_throw=tt),
        Skill(kind=sg.CATCH, ball_id=1, site=p1, t_abs_s=t_b_next,
              window_s=0.5),
        Skill(kind=sg.CATCH, ball_id=0, site=p2, t_abs_s=t_land_a,
              window_s=0.5),
        Skill(kind=sg.REST, ball_id=0, site=p2,
              t_abs_s=t_land_a + sg.REST_TAIL_S, window_s=sg.REST_TAIL_S),
    )
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                  beat_s=0.578, transit_s=0.278, dwell_s=dwell_s,
                  t0_abs_s=t_throw_a)
    return sch, L, R, t_land_a


def _observer_confirms_a_only(ball_id, t):
    """Confirms ball 0's (A's) own release via possession evidence (SEATED
    through its release, then EMPTY) so ``_feed_catch_schedule``'s opening
    THROW never trips its OWN ``ABORTED_NO_RELEASE`` deadline while a test
    drives time past it -- ball 1's row is deliberately left unconfirmed
    (always EMPTY), the MISSED_CATCH rule's own row to drop."""
    if ball_id == 0:
        return (bp.EVIDENCE_SEATED if t <= T0_ABS else bp.EVIDENCE_EMPTY)
    return bp.EVIDENCE_EMPTY


def _drive_to_decision(sch, seat_window, t_decide, observer=None):
    inst = _FakeInstaller()
    experiences = []
    x = ex.SkillExecutor(
        sch, inst, tracker=None,
        observer=(observer if observer is not None
                 else _observer_confirms_a_only),
        observations=lambda t: _obs(), on_experience=experiences.append,
        seat_window=seat_window)
    lines = []
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_decide:
        lines.extend(x.tick(t))
        t += 0.02
    lines.extend(x.tick(t_decide))
    return x, lines, experiences


def test_missed_catch_names_the_lost_ball_with_its_throw_and_the_last_fit(sites):
    """2026-11-02 debrief: an END MISSED_CATCH is followed by one MISSED-BALL line
    naming the lost ball, the skill that threw it, its scheduled release, and the
    tracker's last fit (or NO FIT).  Pure formatter + the live executor path."""
    line = ex.lost_ball_line(
        12.5, 1, 7, (None, 10.25, None, None, 5), 11.0,
        ex.Landing(pos_mm=np.array([12.34, -5.67, 0.0]),
                   vel_mm_s=np.zeros(3), t_land_abs_s=11.02, from_fit=True))
    assert 'MISSED-BALL' in line and 'skill 7' in line
    assert 'thrown by skill 5, scheduled release 10.250 (0.750 s before' in line
    assert 'tracker last fit: landing (12.3, -5.7) mm at +0.020 s' in line
    assert ex.lost_ball_line(1.0, 0, 3, None, 2.0, None).endswith(
        'thrown before this schedule; tracker last fit: NO FIT')
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: ex.SeatWindow(
        n_valid=int(round((t1 - t0) * 100)), n_seated=0, max_gap_s=0.01)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    _x, lines, _e = _drive_to_decision(sch, seat_window, t_decide)
    lost = [ln for ln in lines if 'MISSED-BALL' in ln]
    assert len(lost) == 1 and 'NO FIT' in lost[0]
    assert 'scheduled release' in lost[0] or 'before this schedule' in lost[0]
    print(lost[0])


def test_missed_catch_fires_on_an_empty_cup_and_keeps_the_survivor(sites):
    """``seat_window`` reports a sample-complete, LIVE, never-seated window
    -- (40, 0, 0.01) -- for every query. MISSED_CATCH fires at
    ``R + MISSED_CATCH_CLOSE_AFTER_RELEASE_S + MISSED_CATCH_DECIDE_LAG_S``
    (``R + 0.15``, Q3's own worked example): B's own next catch is dropped
    from the schedule (never installed), A's survivor catch is kept with
    its carried throw stripped, and ticking well past
    ``RELEASE_GRACE_S``/``CAUGHT_WINDOW_S`` never raises
    ``ABORTED_NO_RELEASE``/``DROPPED_SURVIVOR_STOPPED`` for B's now-dropped
    carried-throw row (Q1 fault (b))."""
    sch, _L, R, t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)), n_seated=0,
                                               max_gap_s=0.01)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, lines, experiences = _drive_to_decision(sch, seat_window, t_decide)

    assert x.end_code == ex.MISSED_CATCH
    assert any(ex.MISSED_CATCH in ln and 'CATCH' in ln for ln in lines)
    assert x.attempt_ended is False
    # B's own next catch is gone; A's survivor catch is kept, throw stripped.
    kinds_balls = [(sk.kind, sk.ball_id) for sk in x.schedule.skills]
    assert (sg.CATCH, 1) not in kinds_balls[2:]   # B's next catch dropped
    survivor = [sk for sk in x.schedule.skills
               if sk.kind == sg.CATCH and sk.ball_id == 0]
    assert len(survivor) == 1 and survivor[0].then_throw is None
    # Drive well past every later deadline this attempt could still trip.
    t = t_decide
    t_end = t_land_a + ex.CAUGHT_WINDOW_S + 1.0
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02
    assert ex.ABORTED_NO_RELEASE not in ''.join(lines)
    assert ex.DROPPED_SURVIVOR_STOPPED not in ''.join(lines)
    assert x.end_code == ex.MISSED_CATCH          # never overwritten
    assert experiences == []                      # B's carried throw: no row


def test_a_missed_catch_on_a_feed_catch_is_exposed_as_a_missed_feed(sites):
    """FEAT-47: the MISSED_CATCH that fires on Ball Butler's Feed Catch (the
    skill carrying ``landing_prior``) is recorded in ``missed_feed_catches``
    -- a read-only fact the node counts as a drop; no decision reads it."""
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: ex.SeatWindow(
        n_valid=int(round((t1 - t0) * 100)), n_seated=0, max_gap_s=0.01)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, _lines, _e = _drive_to_decision(sch, seat_window, t_decide)
    assert x.end_code == ex.MISSED_CATCH
    assert x.missed_feed_catches == 1


def test_a_missed_catch_on_a_throws_catch_is_not_a_missed_feed(sites):
    """FEAT-47: a MISSED_CATCH on a plain Catch (the Throw's own ball, no
    ``landing_prior``) leaves ``missed_feed_catches`` at 0."""
    p1, p2 = sites
    t_throw = T0_ABS + 0.5
    L = t_throw + FLIGHT_S
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p2),
        Skill(kind=sg.CATCH, ball_id=0, site=p2, t_abs_s=L, window_s=0.5),
        Skill(kind=sg.REST, ball_id=0, site=p2, t_abs_s=L + sg.REST_TAIL_S,
              window_s=sg.REST_TAIL_S),
    )
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                   beat_s=0.578, transit_s=0.278, dwell_s=0.30,
                   t0_abs_s=t_throw)
    seat_window = lambda t0, t1: ex.SeatWindow(
        n_valid=int(round((t1 - t0) * 100)), n_seated=0, max_gap_s=0.01)
    t_decide = L + ex.MISSED_CATCH_CLOSE_AFTER_LANDING_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, _lines, _e = _drive_to_decision(
        sch, seat_window, t_decide,
        observer=lambda ball_id, t: bp.EVIDENCE_SEATED if t <= t_throw
        else bp.EVIDENCE_EMPTY)
    assert x.end_code == ex.MISSED_CATCH, x.end_code
    assert x.missed_feed_catches == 0


def _empty_cup_window(t0, t1):
    return ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)), n_seated=0,
                         max_gap_s=0.01)


def _lost_throw_run(sites, *, carried, seat_window=_empty_cup_window,
                    extra_s=1.5):
    """THROW(P1, ball 0) then its CATCH(P2), optionally carrying a re-throw
    (``carried``), the cup always EMPTY. Returns the executor after ticking
    well past the verdict (40 Hz-ish, 20 ms)."""
    p1, p2 = sites
    t_throw = T0_ABS + 0.5
    L = t_throw + FLIGHT_S
    tt = (sc.ThenThrow(t_release_abs_s=L + 0.30, y_d=(np.zeros(2), APEX_M),
                       target=p1) if carried else None)
    skills = [
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p2),
        Skill(kind=sg.CATCH, ball_id=0, site=p2, t_abs_s=L, window_s=0.5,
              then_throw=tt),
        Skill(kind=sg.REST, ball_id=0, site=p2, t_abs_s=L + sg.REST_TAIL_S,
              window_s=sg.REST_TAIL_S),
    ]
    sch = Schedule(pattern='columns', skills=tuple(skills), flight_s=FLIGHT_S,
                   beat_s=0.578, transit_s=0.278, dwell_s=0.30,
                   t0_abs_s=t_throw)
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=None,
        observer=lambda b, t: (bp.EVIDENCE_SEATED if t <= t_throw
                               else bp.EVIDENCE_EMPTY),
        observations=lambda t: _obs(), on_experience=lambda e: None,
        seat_window=seat_window)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = L + (0.30 if carried else 0.0) + extra_s
    while t < t_end:
        x.tick(t)
        t += 0.02
    return x


def test_a_cup_empty_miss_counts_the_lost_throw_once_and_it_has_no_report(sites):
    """FEAT-47: the MISSED_CATCH verdict drops the lost ball's outcome row, so
    the Throw has no ThrowReport; ``missed_catch_drops`` is the recorded fact
    the node adds to the drops count."""
    x = _lost_throw_run(sites, carried=False)
    assert x.end_code == ex.MISSED_CATCH
    assert x.missed_catch_drops == 1
    assert x.reports == []
    assert x.missed_feed_catches == 0


def test_the_carried_throw_of_an_empty_cup_is_not_a_lost_ball(sites):
    """FEAT-47: a Catch carrying a re-throw registers two rows for the ball
    (the inbound flight, released before the landing, and the carried Throw,
    released after it). The empty Cup lost ONE ball: the carried row is not
    counted (1, not 2)."""
    x = _lost_throw_run(sites, carried=True)
    assert x.end_code == ex.MISSED_CATCH
    assert x.missed_catch_drops == 1
    assert x.reports == []


def test_a_feed_catch_miss_counts_no_lost_throw_here(sites):
    """FEAT-47: the Feed Catch has no inbound row (Ball Butler's Feed is not
    a Jugglebot Throw); only its carried Throw's row is pending, and it is not
    counted. The Feed is counted by ``missed_feed_catches`` alone."""
    sch, _L, R, _t = _feed_catch_schedule(sites)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, _lines, _e = _drive_to_decision(sch, _empty_cup_window, t_decide)
    assert x.missed_feed_catches == 1
    assert x.missed_catch_drops == 0


def test_a_row_that_finalised_before_the_miss_rule_is_not_counted_twice(sites):
    """FEAT-47, the double-count trap: when the outcome row finalised first
    (caught False, a ThrowReport exists), it is no longer pending when the
    MISSED_CATCH verdict drops the ball's rows, so it adds nothing. A long
    carried dwell keeps the miss rule's decision instant past the plain
    outcome close."""
    p1, p2 = sites
    t_throw = T0_ABS + 0.5
    L = t_throw + FLIGHT_S
    R = L + 2.0                                   # long dwell
    tt = sc.ThenThrow(t_release_abs_s=R, y_d=(np.zeros(2), APEX_M), target=p1)
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p2),
        Skill(kind=sg.CATCH, ball_id=0, site=p2, t_abs_s=L, window_s=0.5,
              then_throw=tt),
        Skill(kind=sg.REST, ball_id=0, site=p2, t_abs_s=R + sg.REST_TAIL_S,
              window_s=sg.REST_TAIL_S),
    )
    sch = Schedule(pattern='columns', skills=skills, flight_s=FLIGHT_S,
                   beat_s=0.578, transit_s=0.278, dwell_s=2.0,
                   t0_abs_s=t_throw)
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=None,
        observer=lambda b, t: (bp.EVIDENCE_SEATED if t <= t_throw
                               else bp.EVIDENCE_EMPTY),
        observations=lambda t: _obs(), on_experience=lambda e: None,
        seat_window=_empty_cup_window)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < R + 1.5:
        x.tick(t)
        t += 0.02
    assert x.end_code == ex.MISSED_CATCH
    assert [r.caught for r in x.reports] == [False]
    assert x.missed_catch_drops == 0


def _inbound_lost_schedule(sites):
    """``_feed_catch_schedule`` with B's Catch fed by a Jugglebot THROW of ball 1
    (an inbound flight, so B's Catch has an outcome row of its own to lose)
    instead of a Ball Butler ``landing_prior``. A's own next Catch is the D3
    survivor. Returns ``(schedule, R, t_land_a)``."""
    sch, L, R, t_land_a = _feed_catch_schedule(sites)
    p1, p2 = sites
    skills = list(sch.skills)
    skills[1] = dataclasses.replace(skills[1], landing_prior=None)
    skills.insert(1, Skill(kind=sg.THROW, ball_id=1, site=p2,
                           t_abs_s=L - FLIGHT_S, window_s=LAUNCH_S,
                           y_d=(np.zeros(2), APEX_M), target=p1))
    return dataclasses.replace(sch, skills=tuple(skills)), R, t_land_a


def _run_inbound_lost(sites, seat_window, a_seated_after_s=float('inf')):
    sch, R, t_land_a = _inbound_lost_schedule(sites)
    t_b = float(sch.skills[1].t_abs_s)

    def observer(ball_id, t):
        if ball_id == 0:
            return (bp.EVIDENCE_SEATED
                    if t <= T0_ABS or t > a_seated_after_s
                    else bp.EVIDENCE_EMPTY)
        return bp.EVIDENCE_SEATED if t <= t_b else bp.EVIDENCE_EMPTY

    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=None,
                         observer=observer, observations=lambda t: _obs(),
                         on_experience=lambda e: None, seat_window=seat_window)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_land_a + 2.0:
        x.tick(t)
        t += 0.02
    return x, R, t_land_a


def test_the_survivor_ending_counts_the_lost_ball_once(sites):
    """FEAT-47: ball B's Catch reads EMPTY while ball A still has its own Catch
    (the survivor ending): B's inbound Throw is counted once, its carried
    Throw is not, and no END is added."""
    x, _R, _tl = _run_inbound_lost(sites, _empty_cup_window)
    assert x.end_code == ex.MISSED_CATCH
    assert x.missed_catch_drops == 1
    assert x.missed_feed_catches == 0
    assert [r.caught for r in x.reports] == [False]   # A's own, not B's
    # Both balls lost (A's own Catch also reads EMPTY): the node's total is 2.
    assert _rp.drop_count(x.reports, missed_catches=x.missed_catch_drops) == 2


def test_the_survivor_ending_leaves_the_caught_survivor_alone(sites):
    """FEAT-47: the same survivor ending with ball A then SEATED in the Cup at
    its own landing: B's lost Throw is counted once, A's report is caught True
    and adds nothing (so the goal's drops are exactly 1)."""
    L = T0_ABS + 0.5                              # B's feed landing, as above
    t_a_seat = L + 0.60                           # after B's window closes

    def window(t0, t1):
        seated = 1 if t1 > t_a_seat else 0
        return ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)),
                             n_seated=seated, max_gap_s=0.01,
                             t_first_seated_s=(max(t0, t_a_seat)
                                               if seated else None))

    x, _R, _tl = _run_inbound_lost(sites, window, a_seated_after_s=t_a_seat)
    assert x.end_code == ex.MISSED_CATCH
    assert x.missed_catch_drops == 1
    assert [r.caught for r in x.reports] == [True]


def test_a_lost_throw_is_counted_when_the_attempt_had_already_ended(sites):
    """FEAT-47: the verdict of a Catch whose window closes after a later skill
    already ended the Attempt (the 'attempt already ended' branch) still drops
    the ball's rows, so the lost Throw is still counted."""
    sch, R, _tl = _inbound_lost_schedule(sites)
    t_b = float(sch.skills[1].t_abs_s)
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=None,
        observer=lambda b, t: (bp.EVIDENCE_SEATED
                               if t <= (T0_ABS if b == 0 else t_b)
                               else bp.EVIDENCE_EMPTY),
        observations=lambda t: _obs(), on_experience=lambda e: None,
        seat_window=_empty_cup_window)
    t_close = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_close - 0.05:
        x.tick(t)
        t += 0.02
    assert x._pending_catches and not x.attempt_ended
    x.attempt_ended = True
    x.end_code = 'LIMIT_JERK'
    x.end_kind = sg.CATCH
    lines = []
    while t < t_close + ex.MISSED_CATCH_DECIDE_LAG_S + 0.5:
        lines.extend(x.tick(t))
        t += 0.02
    assert any('attempt already ended' in ln for ln in lines)
    assert x.end_code == 'LIMIT_JERK'
    assert x.missed_catch_drops == 1


def test_an_attempt_ended_by_a_later_skill_still_resolves_an_open_catch_window(sites):
    """Audit finding (2026-10-04): `done` waits on every open `_PendingCatch`,
    and `_advance_catch_evidence` used to run only while the attempt was
    live -- so a LATER skill's refusal (a sibling ball's LIMIT_JERK, a mode
    change) that ended the attempt before an EARLIER catch's window closed
    left that row open forever: `done` never came True, the Juggle goal hung,
    and every later start was refused. Now the window keeps being visited
    after the end: the verdict resolves the row (and the ball's outcome
    rows) without dispatching anything, and `done` comes True."""
    sch, _L, R, t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)), n_seated=0,
                                               max_gap_s=0.01)
    t_close = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S
    # Drive until the feed catch is registered but its window is still open,
    # then end the attempt the way a later refusal does.
    x, lines, _exp = _drive_to_decision(sch, seat_window, t_close - 0.05)
    assert x._pending_catches, 'the feed catch must be registered and open'
    assert not x.attempt_ended
    x.attempt_ended = True
    x.end_code = 'LIMIT_JERK'           # the installer's refusal code, as a later skill would set it
    x.end_kind = sg.CATCH
    assert not x.done                     # the open window holds `done` back
    t = t_close - 0.05
    while t < t_close + ex.MISSED_CATCH_DECIDE_LAG_S + 0.5:
        lines.extend(x.tick(t))
        t += 0.02
    assert x._pending_catches == []       # the window resolved after the end
    # Ball A's own throw-1 outcome row finalises on its own clock
    # (CAUGHT_WINDOW_S after its landing) exactly as before this change;
    # once it has, nothing holds `done` back.
    t_end = t_land_a + ex.CAUGHT_WINDOW_S + 1.0
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02
    assert x.done
    assert x.end_code == 'LIMIT_JERK'     # the earlier end is never overwritten
    assert any('attempt already ended' in ln for ln in lines)
    assert not any(ln.startswith('%.3f END' % t) for ln in lines)  # nothing re-ended


def test_missed_catch_one_seated_sample_vetoes(sites):
    """A single SEATED sample anywhere in the window (``n_seated=1``) vetoes
    the miss, the safe direction -- a real but messy catch must never read
    as MISSED_CATCH."""
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)), n_seated=1,
                                               max_gap_s=0.01)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, lines, _exp = _drive_to_decision(sch, seat_window, t_decide + 0.1)

    assert x.end_code != ex.MISSED_CATCH
    assert ex.MISSED_CATCH not in ''.join(lines)
    # Never a silent abstention (sitting 7b L1990): the veto names its numbers.
    assert 'CATCH-EVIDENCE-ABSTAIN' in ''.join(lines)
    assert '1 SEATED' in ''.join(lines)


def test_missed_catch_gappy_window_abstains_with_a_logged_reason(sites):
    """A window with a gap wider than MISSED_CATCH_MAX_GAP_S is not LIVE:
    no verdict, and the abstention is logged with the gap (sitting 7b L1990
    left a missed catch that neither ended the pattern nor said why)."""
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)), n_seated=0,
                                               max_gap_s=0.7)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, lines, _exp = _drive_to_decision(sch, seat_window, t_decide + 0.1)

    assert x.end_code != ex.MISSED_CATCH
    text = ''.join(lines)
    assert 'CATCH-EVIDENCE-ABSTAIN' in text
    assert 'window NOT LIVE' in text and 'max gap 700 ms' in text


def test_missed_catch_late_real_seat_is_not_a_miss(sites):
    """A seat at ``R + 0.03`` -- well inside the catch's own close
    (``R + MISSED_CATCH_CLOSE_AFTER_RELEASE_S``) -- is a late but real catch,
    not a miss: one SEATED sample in the window is enough to veto,
    regardless of how late inside the window it fell."""
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)), n_seated=1,
                                               max_gap_s=0.01)
    assert R + 0.03 < R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, lines, _exp = _drive_to_decision(sch, seat_window, t_decide + 0.1)

    assert x.end_code != ex.MISSED_CATCH
    assert ex.MISSED_CATCH not in ''.join(lines)


def test_missed_catch_blind_window_is_silent(sites):
    """``seat_window`` returning ``None`` (the buffer does not cover the
    window) is BLIND -- no verdict either way, not a miss."""
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    seat_window = lambda t0, t1: None
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, lines, _exp = _drive_to_decision(sch, seat_window, t_decide + 0.1)

    assert x.end_code != ex.MISSED_CATCH
    assert ex.MISSED_CATCH not in ''.join(lines)
    assert 'CATCH-EVIDENCE-BLIND' in ''.join(lines)


def test_missed_catch_never_arms_for_a_phantom_ball(sites):
    """``Schedule.is_phantom`` is checked, unconditionally, at registration
    (beside ``test_a_phantom_balls_release_registers_no_outcome_row``): even
    an always-empty ``seat_window`` never fires MISSED_CATCH for a phantom
    ball's catch."""
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    sch = dataclasses.replace(sch, phantom_balls=(1,))
    seat_window = lambda t0, t1: ex.SeatWindow(n_valid=int(round((t1 - t0) * 100)), n_seated=0,
                                               max_gap_s=0.01)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, lines, _exp = _drive_to_decision(sch, seat_window, t_decide + 0.1)

    assert x.end_code != ex.MISSED_CATCH
    assert ex.MISSED_CATCH not in ''.join(lines)


def test_missed_catch_rule_off_without_a_seat_window(sites):
    """``seat_window=None`` (the default): the rule never arms at all, even
    on a schedule shaped exactly like the fires-on-a-miss case -- R2/R3
    callers and the sim gate (unless it wires one) are unaffected."""
    sch, _L, R, _t_land_a = _feed_catch_schedule(sites)
    t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S
    x, lines, _exp = _drive_to_decision(sch, None, t_decide + 0.1)

    assert x.end_code != ex.MISSED_CATCH
    assert ex.MISSED_CATCH not in ''.join(lines)


def test_missed_catch_fixture_replay(sites):
    """Replay ``tests/motion/fixtures/missed_catch_20261004.csv``
    (``tools/probes/missed_catch_fixture.py``, provenance in its docstring:
    the 2026-10-04 sitting's own per-attempt facts, report_a1.md Q1) through
    the real ``_register_catch``/``_advance_catch_evidence`` path, one
    ``_feed_catch_schedule`` per attempt with its ``seat_window`` backed by
    that attempt's own sample rows.

    B1c (sitting 4): builds the synthetic schedule PER ATTEMPT
    (``_feed_catch_schedule``'s new ``t_open_rel_s``/``dwell_s`` params) so
    ``_register_catch``'s OWN arithmetic reproduces that attempt's real
    ``t_open_rel_s``/``t_close_rel_s`` (the fixture's columns, computed by
    the generator with the same arithmetic): the ``(t0, t1)`` the rule then
    passes into ``seat_window`` ARE, to within the generator's `%.4f`
    rounding, ``L + t_open_rel_s``/``L + t_close_rel_s``, so filtering the
    CSV's own ``t_rel_s`` rows by ``t0 - L``/``t1 - L`` (as the ORIGINAL
    version did) now queries the REAL window instead of one fixed window
    every attempt. (B1's version queried every attempt over the SAME fixed
    window -- [-0.40, +0.42] from the synthetic schedule's old fixed
    numbers -- and fired 0/14 on real misses, because that fixed window
    does not match any real attempt's own; passing the CSV's bounds straight
    into ``seat_window`` without also moving the schedule was tried and
    rejected here too: it desyncs the LIVENESS check, whose ``expected``
    sample count is still ``_register_catch``'s own ``t_close_s -
    t_open_s`` span -- a real ~0.586 s window read against a stale ~0.82 s
    synthetic span undercounts live and the row goes BLIND, not MISSED.)
    ``dwell_s`` is derived from each attempt's own ``t_close_rel_s`` (not
    hardcoded), so a future attempt where the OTHER ball's landing guard
    binds instead of the dwell term would show up as a mismatched decision,
    not a silently wrong window. Must fire MISSED_CATCH on all 14 'miss'
    attempts and never on the 8 'caught' ones."""
    import csv
    import os
    path = os.path.join(os.path.dirname(__file__), 'fixtures',
                       'missed_catch_20261004.csv')
    by_attempt = {}
    windows = {}
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            key = (row['attempt'], row['label'])
            by_attempt.setdefault(key, []).append(
                (float(row['t_rel_s']), row['valid'] == 'True',
                 row['raw'] == 'True', row['held'] == 'True'))
            windows[key] = (float(row['t_open_rel_s']),
                           float(row['t_close_rel_s']))
    assert len(by_attempt) == 22
    n_fired = {'miss': 0, 'caught': 0}
    for (attempt, label), rows in by_attempt.items():
        t_open_rel_s, t_close_rel_s = windows[(attempt, label)]
        dwell_s = t_close_rel_s - ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S
        sch, L, R, _t_land_a = _feed_catch_schedule(
            sites, t_open_rel_s=t_open_rel_s, dwell_s=dwell_s)
        t_throw_a = L + t_open_rel_s - ex.MISSED_CATCH_OPEN_AFTER_RELEASE_S

        def observer(ball_id, t, t_throw_a=t_throw_a):
            if ball_id == 0:
                return (bp.EVIDENCE_SEATED if t <= t_throw_a
                       else bp.EVIDENCE_EMPTY)
            return bp.EVIDENCE_EMPTY

        def seat_window(t0, t1, rows=rows, L=L):
            samples = [r for r in rows if t0 - L <= r[0] <= t1 - L]
            if not samples:
                return None
            n_valid = sum(1 for _t, valid, _r, _h in samples if valid)
            # Raw bit only (B1c) -- see executor.SeatWindow's docstring.
            n_seated = sum(1 for _t, valid, raw, _h in samples
                          if valid and raw)
            times = sorted(t for t, valid, _r, _h in samples if valid)
            gaps = [b - a for a, b in zip(times, times[1:])]
            return ex.SeatWindow(n_valid=n_valid, n_seated=n_seated,
                                 max_gap_s=(max(gaps) if gaps else 0.0))

        t_decide = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
            + ex.MISSED_CATCH_DECIDE_LAG_S
        x, lines, _exp = _drive_to_decision(sch, seat_window, t_decide + 0.1,
                                            observer=observer)
        fired = x.end_code == ex.MISSED_CATCH
        if fired:
            n_fired[label] += 1
        assert fired == (label == 'miss'), (
            '%s attempt %s: fired=%s' % (label, attempt, fired))
    assert n_fired == {'miss': 14, 'caught': 0}


# ---------------------------------------------------------------------------
# R5 sitting 6 (2026-10-05): three start-state refusals, ten attempts, no throw
# (logbook 2026-10-06-skill-stack-r5-sitting-6-start-state-refusals)
# ---------------------------------------------------------------------------

def _columns_1ball_no_reload(sites_r5, hand_rev_now, t0=ROS_T0):
    """The schedule ``SkillNode._run_columns_1ball`` compiles for
    ``reload=False`` at the R5 point, with the node's default site pick (the
    phantom at the feed site P1, ball A at P2)."""
    phantom_site, a_site = sites_r5
    pattern = sc.Pattern(sites=(a_site, phantom_site), apex_m=R5_APEX_M,
                         dwell_s=R5_DWELL_S, n_throws=6, phantom_balls=(1,))
    sched = sc.compile_rest_columns(
        pattern, phantom_site, sc.floor_lift_s(hand_rev_now), t0)
    return a_site, sched


def _install_rest_then_throw_0(a_site, sched, seed, lookahead_s, limits, geom):
    """Skill 0 (the opening REST) from ``seed``, then THROW 0 off the record
    that leaves — both through ``install_segment`` with the ROS handler's own
    ``reserve_fresh_lead=True``, each dispatched ``lookahead_s`` early as the
    executor's tick does on the robot."""
    rest0 = sched.skills[0]
    throw0 = next(s for s in sched.skills if s.kind == sg.THROW)
    assert rest0.kind == sg.REST
    record, res_rest, seg_rest = ex.install_segment(
        None, seed, sg.REST,
        sg.RestTerminal(rest_site_mm=a_site.rest_site_mm(),
                        t_rest_s=rest0.t_abs_s, holds_ball=True),
        rest0.dispatch_s() - lookahead_s, limits=limits, geom=geom,
        reserve_fresh_lead=True)
    if not res_rest.accepted:
        return res_rest, None, seg_rest, None
    _record2, res_throw, seg_throw = ex.install_segment(
        record, None, sg.THROW,
        sg.ThrowTerminal(site_mm=a_site.throw_site_mm(),
                         target_mm=a_site.catch_site_mm(),
                         flight_s=sched.flight_s, t_release_s=throw0.t_abs_s),
        throw0.dispatch_s() - lookahead_s, limits=limits, geom=geom,
        reserve_fresh_lead=True)
    return res_rest, res_throw, seg_rest, seg_throw


def _activate_park() -> uc.CycleState:
    """Where ACTIVATE leaves the machine: centred, level, hand at 0.0 rev —
    the cup 10 mm under the planner floor."""
    return uc.CycleState.at_rest(
        np.array([0.0, 0.0, float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM), 0.0, 0.0, 0.0]),
        float(hw.JB_OP_HAND_ACTIVATE_POSITION_REV), cr.RealizeConfig())


@pytest.mark.parametrize('lookahead_s', [0.0, 0.05])
def test_no_reload_columns_1ball_installs_from_the_activate_park(
        limits_r5, geom, sites_r5, lookahead_s):
    """Seven attempts of 2026-10-05 ended ``INFEASIBLE`` at THROW 0 ("unbounded
    dual step admitting inequality 13"): the first Juggle after ACTIVATE,
    hand-seated ball, hand parked at 0.0 rev. With the opening REST the same
    start installs — the REST from the park, then THROW 0 from the REST, both
    as a fresh origin (exact dispatch) and as a splice into the REST's final
    knots (dispatched one look-ahead early, as the robot does).

    Recipe confirmed by probe before this test was written (2026-10-06,
    ``scratchpad/probe_rest_columns_install.py``, the R5 limits, t0 at 100 s
    and at a ROS epoch, look-ahead 0/25/50/75 ms): every REST and THROW 0
    accepted, hand acceleration 3449 rev/s² against 3900."""
    a_site, sched = _columns_1ball_no_reload(
        sites_r5, float(hw.JB_OP_HAND_ACTIVATE_POSITION_REV))
    res_rest, res_throw, _seg_rest, seg_throw = _install_rest_then_throw_0(
        a_site, sched, _activate_park(), lookahead_s, limits_r5, geom)
    assert res_rest.accepted, res_rest.message
    assert res_throw is not None and res_throw.accepted, res_throw.message
    assert (seg_throw.meta.report.peak_hand_acc_rps2
            <= limits_r5.hand_acc_limit_rps2)


def test_throw_0_planned_straight_from_the_activate_park_is_now_accepted_so_the_rest_only_levels_and_lifts(
        limits_r5, geom, sites_r5):
    """The opening REST is no longer needed because the THROW from the park is
    infeasible: since 2026-10-31 the box floor is the park + 2 mm, so the THROW
    planned first, seeded from the park itself, installs.  The REST is kept for
    levelling a tilted hold and placing the cup at the site (I-PLAN-8), and this
    test asserts the acceptance so a floor change that revives the refusal is
    seen.

    History: before 2026-10-31 the cup started 10 mm under the floor, had to
    regain it within one knot, and the ball-stays-seated bound then forbade the
    braking that needs; that THROW had no solution.  Reproduced 2026-10-06
    (``scratchpad/probe_s6_throw0.py --hand 0.0``): refused at 0.0 and 0.10 rev,
    installed from 0.18 rev up.

    Only acceptance is asserted, not a refusal code: which path an infeasible QP
    refuses through depends on the BLAS (``cup_cycle._verify``'s docstring)."""
    a_site, sched = _columns_1ball_no_reload(
        sites_r5, float(hw.JB_OP_HAND_ACTIVATE_POSITION_REV))
    throw0 = next(s for s in sched.skills if s.kind == sg.THROW)
    _record, res, seg = ex.install_segment(
        None, _activate_park(), sg.THROW,
        sg.ThrowTerminal(site_mm=a_site.throw_site_mm(),
                         target_mm=a_site.catch_site_mm(),
                         flight_s=sched.flight_s, t_release_s=throw0.t_abs_s),
        throw0.dispatch_s(), limits=limits_r5, geom=geom,
        reserve_fresh_lead=True)
    # 2026-10-31: accepted (floor 0.06 rev above the park, was 0.307).  The opening
    # REST stays in the schedule regardless: it also levels a tilted hold.
    assert res.accepted and seg is not None


def test_no_reload_columns_1ball_installs_from_a_tilted_receive_hold(
        limits_r5, geom, sites_r5):
    """Two attempts of 2026-10-05 ended ``LIMIT_JERK`` (254 659 mm/s³ against
    200 000) at THROW 0: a reload catch had just died and left the platform
    in its tilted receive hold, off-site, ball in the cup, and the throw had
    to level it inside its own 0.4 s launch window. The opening REST levels it
    first — here from the worst hold the node can command (the 12° hold-tilt
    cap), at the pose the bag showed — well inside the jerk limit, and THROW 0
    then starts level.

    Probe (2026-10-06, ``scratchpad/probe_rest_from_tilt.py``): REST leg jerk
    74 504-99 229 mm/s³ across 6-11.99° of start tilt; THROW 0 accepted at
    every one."""
    hand_rev = 0.2668
    a_site, sched = _columns_1ball_no_reload(sites_r5, hand_rev)
    axis = np.array([0.0691, -0.2073])
    rot = axis / np.linalg.norm(axis) * np.radians(11.99)
    seed = uc.CycleState.at_rest(
        np.array([99.0, 12.0, float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM),
                  rot[0], rot[1], 0.0]), hand_rev, cr.RealizeConfig())
    res_rest, res_throw, seg_rest, _seg_throw = _install_rest_then_throw_0(
        a_site, sched, seed, 0.05, limits_r5, geom)
    assert res_rest.accepted, res_rest.message
    assert (seg_rest.meta.report.peak_leg_jerk_mmps3
            <= 0.6 * limits_r5.leg_jerk_mmps3)
    assert res_throw is not None and res_throw.accepted, res_throw.message


_STALE_HAND = ('commanded state moved during planning (hand position drift '
               '1.2600 rev > 1.0000) — retry')


def _stale():
    return ex.InstallResult(False, feas.STALE_STATE, _STALE_HAND, 0.0)


def _rest_then_throw_schedule(sites, throw_due_with_the_rest=False):
    """A REST over 1.0 s, then a THROW. With ``throw_due_with_the_rest`` the
    THROW's dispatch instant falls inside the REST's lead window, so both are
    due on the same ticks."""
    p1, _p2 = sites
    rest_start = T0_ABS + 1.0
    rest = Skill(kind=sg.REST, ball_id=0, site=p1, t_abs_s=rest_start + 1.0,
                 window_s=1.0)
    # `+ (FRESH_THROW_LEAD_S - LEAD_S)`: the THROW dispatches by its own
    # 13-knot lead since 2026-10-16, so this keeps its dispatch ON the REST's
    # (both due on the same ticks) rather than ahead of it.
    t_throw = (rest_start + LAUNCH_S + (ex.FRESH_THROW_LEAD_S - ex.LEAD_S)
               if throw_due_with_the_rest
               else rest_start + 1.0 + LAUNCH_S)
    throw = Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_throw,
                  window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1)
    return rest, throw, Schedule(
        pattern='self_toss', skills=(rest, throw), flight_s=FLIGHT_S,
        beat_s=FLIGHT_S, transit_s=FLIGHT_S, dwell_s=0.3, t0_abs_s=T0_ABS)


def _tick_until(x, t_start, t_end, dt=0.025):
    lines, t = [], t_start
    while t < t_end and not x.attempt_ended:
        lines.extend(x.tick(t))
        t += dt
    return lines


def test_a_rest_refused_stale_state_is_retried_until_it_installs(sites):
    """The one reload attempt of 2026-10-05 caught Ball Butler's ball and then
    ended ``STALE_STATE`` at the levelling REST: dispatched a lead before its
    scheduled start, it is seeded from the hand still descending after the
    catch, and at the 930 mm plane that hand was at 34.7 rev/s — a 36 ms solve
    read as 1.26 rev against the install guard's 1.0. The guard is right to
    refuse and says "retry"; the executor now does, because a REST carries no
    event and its end is pinned. Two refusals then an acceptance: the attempt
    lives, the REST is installed once, and only the accepted result is kept."""
    rest, _throw, sch = _rest_then_throw_schedule(sites)
    inst = _FakeInstaller([_stale(), _stale()])
    x = ex.SkillExecutor(sch, inst)
    lines = _tick_until(x, rest.dispatch_s() - 0.01,
                        rest.t_abs_s - rest.window_s + 0.2)
    assert not x.attempt_ended
    rest_calls = [c for c in inst.calls if c[0] == sg.REST]
    assert len(rest_calls) == 3
    assert rest_calls[0][2] < rest_calls[1][2] < rest_calls[2][2]
    # every try stays inside the lead window: the REST never starts later than
    # the schedule said it would, so its window is never shorter than certified
    assert rest_calls[-1][2] < rest.t_abs_s - rest.window_s
    assert 0 in x.dispatched
    assert [(i, r.accepted) for i, _s, r in x.results] == [(0, True)]
    assert sum('REST-RETRY skill 0' in ln for ln in lines) == 2


def test_a_rest_still_refused_at_its_scheduled_start_ends_the_attempt(sites):
    """The retry is bounded by the REST's own scheduled start (``t_abs_s -
    window_s``): past it a later start would cut the window under what the
    schedule certified, so the refusal ends the attempt exactly as before."""
    rest, _throw, sch = _rest_then_throw_schedule(sites)
    inst = _FakeInstaller([_stale() for _ in range(200)])
    x = ex.SkillExecutor(sch, inst)
    scheduled_start = rest.t_abs_s - rest.window_s
    _tick_until(x, rest.dispatch_s() - 0.01, scheduled_start + 0.5)
    assert x.attempt_ended and x.end_code == feas.STALE_STATE
    assert x.end_kind == sg.REST
    times = [c[2] for c in inst.calls]
    assert all(c[0] == sg.REST for c in inst.calls)
    assert len(times) > 2
    assert times[-2] < scheduled_start <= times[-1]


def test_nothing_later_dispatches_ahead_of_a_rest_being_retried(sites):
    """Schedule order holds through the retries: a THROW already due on the
    same ticks waits for the REST, as it waits for a deferred CATCH."""
    _rest, _throw, sch = _rest_then_throw_schedule(
        sites, throw_due_with_the_rest=True)
    inst = _FakeInstaller([_stale(), _stale()])
    x = ex.SkillExecutor(sch, inst)
    _tick_until(x, sch.skills[0].dispatch_s() - 0.01, T0_ABS + 1.2)
    assert not x.attempt_ended
    assert [c[0] for c in inst.calls] == [sg.REST, sg.REST, sg.REST, sg.THROW]


def test_a_throw_refused_stale_state_still_ends_the_attempt_at_once(sites):
    """Only a REST is retried. A THROW carries the release instant the whole
    schedule is built on; it cannot start later, so its refusal is final."""
    p1, _p2 = sites
    throw = Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=T0_ABS + 1.0,
                  window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1)
    sch = Schedule(pattern='self_toss', skills=(throw,), flight_s=FLIGHT_S,
                   beat_s=FLIGHT_S, transit_s=FLIGHT_S, dwell_s=0.3,
                   t0_abs_s=T0_ABS)
    inst = _FakeInstaller([_stale()])
    x = ex.SkillExecutor(sch, inst)
    _tick_until(x, throw.dispatch_s() - 0.01, T0_ABS + 1.0)
    assert x.attempt_ended and x.end_code == feas.STALE_STATE
    assert len(inst.calls) == 1


def test_a_rest_refused_for_any_other_reason_is_not_retried(sites):
    """The retry is for the one refusal whose own message asks for it. A REST
    the planner cannot build (a limit, a tilt pin) is refused the same way a
    tick later, so it ends the attempt at once and says why."""
    rest, _throw, sch = _rest_then_throw_schedule(sites)
    inst = _FakeInstaller([ex.InstallResult(
        False, 'LIMIT_JERK', 'peak leg jerk 254659 mm/s³ > 200000', 0.0)])
    x = ex.SkillExecutor(sch, inst)
    _tick_until(x, rest.dispatch_s() - 0.01, rest.t_abs_s)
    assert x.attempt_ended and x.end_code == 'LIMIT_JERK'
    assert len(inst.calls) == 1


# ── R5 sitting 6 (2026-10-06): the seat of a catch taken high lands around
# the re-release ─────────────────────────────────────────────────────────────
#
# Bag 2026-10-06_20-19-40, columns_1ball at the 930 mm catch plane: the raw
# cup-sensor bit went SEATED +0.227 .. +0.288 s after the scheduled landing
# (the hand bottoming out and reversing into the next stroke), against a
# re-release at +0.27 s. The executor's window closed at the release less
# 10 ms, its per-tick latch fell 1-31 ms inside that close on the catches it
# scored, and three of five chained catches were reported MISSED although
# each was in the cup and was thrown again. The two rules below pin the fix:
# the SEATED evidence closes SEAT_AFTER_RELEASE_S past the release (the miss
# rule's own bound), and the sample-complete history decides the verdict.


def _chained_catch_run(sites, *, seated_from_s, seated_until_s=None,
                       seat_window=None, tick_s=0.025, phase_s=0.0):
    """THROW then a CATCH carrying a re-throw (``_schedule_with_then_throw``:
    the re-release ``R`` is ``t_land + 0.30``). The observer reads SEATED
    on ticks in ``[t_land + seated_from_s, t_land + seated_until_s]`` (the
    raw bit, relative to the SCHEDULED landing; ``None`` = open-ended) and
    EMPTY otherwise. Ticks every ``tick_s`` from ``phase_s`` past the first
    dispatch, like the node's 40 Hz loop. Returns ``(experiences,
    executor)``; the tracker serves the schedule's own landing so the row
    always has a fit."""
    sch = _schedule_with_then_throw(sites)
    p1, p2 = sites
    t_land = float(sch.skills[1].t_abs_s)
    land = _fit_landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_land)
    t_hi = (np.inf if seated_until_s is None else t_land + seated_until_s)

    def observer(ball_id, t):
        return (bp.EVIDENCE_SEATED
                if t_land + seated_from_s <= t <= t_hi else bp.EVIDENCE_EMPTY)

    experiences = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: land,
                         observer=observer, on_experience=experiences.append,
                         seat_window=seat_window)
    t = sch.skills[0].dispatch_s() - 0.01 + phase_s
    t_end = t_land + 0.30 + ex.SEAT_AFTER_RELEASE_S + 0.5
    while t < t_end:
        x.tick(t)
        t += tick_s
    return experiences, x


@pytest.mark.parametrize('seat_rel_to_release_s', [-0.043, -0.005, +0.018, +0.10])
def test_a_seat_around_the_rerelease_is_this_rows_catch(sites, seat_rel_to_release_s):
    """Sitting 6's edges, relative to the re-release ``R``: -0.043 s (the
    latest the old close could still see, with a lucky tick), -0.005 s
    (inside the old 10 ms eps -- scored MISSED), +0.018 s (attempt 3's seat
    during the next stroke -- MISSED) and +0.10 s (just inside the miss
    rule's own bound). Every one is the ball in the cup: CAUGHT."""
    seat_from = 0.30 + seat_rel_to_release_s
    experiences, _x = _chained_catch_run(sites, seated_from_s=seat_from,
                                         seated_until_s=seat_from + 0.16)
    assert len(experiences) == 1
    assert experiences[0].caught is True


def test_a_seat_past_the_seat_close_is_not_this_rows_catch(sites):
    """The evidence window still closes: a SEATED first seen past
    ``R + SEAT_AFTER_RELEASE_S`` is not attributed to this row (the ball has
    long left; with two balls it would be the other ball's arrival)."""
    experiences, _x = _chained_catch_run(
        sites, seated_from_s=0.30 + ex.SEAT_AFTER_RELEASE_S + 0.03)
    assert len(experiences) == 1
    assert experiences[0].caught is False


def test_an_empty_cup_through_the_rerelease_is_still_a_miss(sites):
    """Widening the close adds catches, never invents one: EMPTY on every
    tick through the landing, the re-release and the margin past it stays
    MISSED."""
    experiences, _x = _chained_catch_run(sites, seated_from_s=np.inf)
    assert len(experiences) == 1
    assert experiences[0].caught is False


def test_the_seat_close_is_the_executors_window_on_a_real_schedule(sites):
    """The row registered off a real THROW carries the seat close
    ``_seat_close`` computes -- the re-release plus the margin -- so the
    window a tick is measured against is the one the tests above assume."""
    sch = _schedule_with_then_throw(sites)
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: None,
                         on_experience=lambda e: None)
    x.tick(sch.skills[0].dispatch_s())
    pend = x._pending_outcomes[0]
    r = float(sch.skills[1].then_throw.t_release_abs_s)
    assert pend.t_next_release_s == pytest.approx(r)
    assert pend.t_seat_close_s == pytest.approx(r + ex.SEAT_AFTER_RELEASE_S)
    assert ex.SkillExecutor._outcome_window(pend)[1] == pytest.approx(
        r + ex.SEAT_AFTER_RELEASE_S)


def test_the_sample_complete_history_carries_a_seat_the_ticks_missed(sites):
    """A SEATED pulse shorter than one tick, between two ticks, is invisible
    to the per-tick latch; the history (``seat_window``, the miss rule's
    source) sees every sample. With it wired the verdict is CAUGHT, the seat
    phase is the history's first SEATED stamp, and the row waits one
    MISSED_CATCH_DECIDE_LAG_S past its close so that stamp has arrived."""
    sch = _schedule_with_then_throw(sites)
    t_land = float(sch.skills[1].t_abs_s)
    t_edge = t_land + 0.30 + 0.018                  # attempt 3's seat
    calls = []

    def seat_window(t0, t1):
        calls.append((t0, t1))
        n = int(round((t1 - t0) * 100))
        seated = 1 if t0 <= t_edge <= t1 else 0
        return ex.SeatWindow(n_valid=n, n_seated=seated, max_gap_s=0.01,
                             t_first_seated_s=(t_edge if seated else None))

    # The per-tick observer never sees the pulse (EMPTY on every tick).
    experiences, x = _chained_catch_run(sites, seated_from_s=np.inf,
                                        seat_window=seat_window)
    assert len(experiences) == 1
    assert experiences[0].caught is True
    assert calls and calls[-1][1] == pytest.approx(
        t_land + 0.30 + ex.SEAT_AFTER_RELEASE_S)
    assert x.reports[-1].caught is True
    assert x.reports[-1].seat_s == pytest.approx(t_edge - t_land)


def test_the_history_is_blind_when_it_does_not_cover_the_window(sites):
    """``None`` from ``seat_window`` is BLIND, not a miss: the per-tick latch
    stands as it is (here: never SEATED, so MISSED), and nothing is invented."""
    experiences, _x = _chained_catch_run(sites, seated_from_s=np.inf,
                                         seat_window=lambda t0, t1: None)
    assert len(experiences) == 1
    assert experiences[0].caught is False


def test_the_row_finalises_one_decide_lag_after_its_close_with_a_history(sites):
    """With ``seat_window`` wired the row stays open until
    ``close + MISSED_CATCH_DECIDE_LAG_S`` (so the window's last sample has
    arrived); without one it finalises on the closing tick as before."""
    sch = _schedule_with_then_throw(sites)
    p2 = sites[1]
    t_land = float(sch.skills[1].t_abs_s)
    close = t_land + 0.30 + ex.SEAT_AFTER_RELEASE_S
    land = _fit_landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                      t_land_abs_s=t_land)
    for wired in (False, True):
        experiences = []
        x = ex.SkillExecutor(
            sch, _FakeInstaller(), tracker=lambda b: land,
            observer=lambda b, t: bp.EVIDENCE_EMPTY,
            on_experience=experiences.append,
            seat_window=((lambda t0, t1: None) if wired else None))
        x.tick(sch.skills[0].dispatch_s())
        x.tick(sch.skills[1].dispatch_s())
        x.tick(close + 0.005)
        assert len(experiences) == (0 if wired else 1), wired
        x.tick(close + ex.MISSED_CATCH_DECIDE_LAG_S + 0.005)
        assert len(experiences) == 1, wired


# ---------------------------------------------------------------------------
# The catch prior is the learner's FORWARD prediction of the command actually
# sent, and the INWARD catch authority is split from the learner's (owner
# decisions 2 + 3, 2026-10-13, wave 2 unit A). Sitting 7: P1 landed +27 mm
# toward P2 because the columns box pinned the learner's lateral command, and
# every catch without a converged fit (every hop catch among them) stayed on
# the y_d prior.
# ---------------------------------------------------------------------------

from jugglebot.motion.skills import learner as lr  # noqa: E402
from jugglebot.motion.skills import memory as mem  # noqa: E402
from jugglebot.motion.skills import plant_model as pm  # noqa: E402


class _PredictingLearner(_FakeLearner):
    """:class:`_FakeLearner` plus a forward model: ``predict(x, u, y_d)``
    returns a fixed ``y_hat`` (or raises), recording each call."""

    def __init__(self, u=None, y_hat=None, predict_raises=False):
        super().__init__(u=u)
        self.y_hat = y_hat
        self.predict_raises = predict_raises
        self.predict_calls = []

    def predict(self, x, u, y_d):
        self.predict_calls.append(tuple(np.array(v, dtype=float)
                                        for v in (x, u, y_d)))
        if self.predict_raises:
            raise ValueError('boom')
        return np.array(self.y_hat, dtype=float)


def _cross_schedule(sites, hop=False):
    """THROW from P2 to P1 (or, ``hop``, an entry hop from P1 to P2), its
    CATCH at the target, then a REST -- a two-site pattern, so the catch
    site has an inward (toward the other site) and an outward side."""
    p1, p2 = sites
    sch = _schedule(sites)
    rel, tgt = (p1, p2) if hop else (p2, p1)
    throw = dataclasses.replace(sch.skills[0], site=rel, target=tgt,
                                entry_hop=hop)
    return dataclasses.replace(sch, skills=(
        throw, dataclasses.replace(sch.skills[1], site=tgt),
        dataclasses.replace(sch.skills[2], site=tgt)))


def _run_catch(sch, **kwargs):
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, **kwargs)
    lines = list(x.tick(sch.skills[0].dispatch_s()))
    lines += x.tick(sch.skills[1].dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    return inst.calls[1][1], lines, x


def test_a_pinned_learner_memory_aims_the_catch_at_the_predicted_landing(
        sites, tmp_path):
    """(a) A REAL memory whose P2 rows were all commanded at -4 mm and
    landed +16 mm (toward the target's inward side), replayed through a real
    P1 ``Learner`` whose lateral cap is 4 mm: the Learner wants ~-18 mm, more than
    the cap, the sent command sits AT the cap about the model command, and
    the dispatch prior is the Learner's predicted landing of that command --
    not y_d. (Ported 2026-11-06 from the old memory-delegate law; the
    numbers now come from the Learner itself.)"""
    p1, p2 = sites
    sch = _cross_schedule(sites)
    probe = ex.SkillExecutor(sch, _FakeInstaller())
    c0, _um = probe._throw_context(sch.skills[0], p2, p2.throw_site_mm(), p1,
                                   sch.skills[0].y_d, (0.0, 0.0))
    m = mem.Memory(str(tmp_path / 'plant' / 'memory_v2.csv'))
    # A plant model held at its identity prior (prior sd ~0 on the offsets):
    # the +20 mm is then a residual only the memory sees, as the old law's
    # was, so the 4 mm cap binds.
    learner = lr.Learner(
        model=pm.PlantModel(pm.PlantModelConfig(prior_sd_b_m=1e-6,
                                                prior_sd_s_per_m=1e-6)),
        config=lr.LearnerConfig(c_max_xy_m=0.004))
    for i in range(16):
        e = mem.Experience(
            site_xy_m=c0.site_xy_m, release_m=c0.release_m,
            release_vel_mps=c0.release_vel_mps, dwell_s=c0.dwell_s,
            seat_offset_m=(0.0, 0.0), u=np.array([-0.004, 0.0, APEX_M]),
            y=np.array([0.016, 0.0, APEX_M]), t_abs_s=1e9 + i, ball_id=0,
            release_kind='free_cup', caught=True)
        m.append(e)
        learner.observe(e)
    terminal, lines, x = _run_catch(sch, learner=learner,
                                    lateral_authority_m=0.004,
                                    catch_inward_authority_m=0.035)
    # the throw command really was pinned at the 4 mm cap (about the model
    # command; at 16 rows the evidence factor is 1 - e^-8)
    _x, u_dy, u_apex = x._u_cache[0]
    ctx = x._ctx_cache[0]
    um = learner.model_command(ctx, np.array([0.0, 0.0, APEX_M]))
    assert u_dy[0] - um[0] == pytest.approx(-0.004, abs=1e-5)
    y_hat = learner.predict(x._latest_ctx(0, ctx),
                            np.array([u_dy[0], u_dy[1], u_apex]))
    assert y_hat[0] > 0.005                       # not the y_d prior
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + 1000.0 * y_hat[:2],
                       atol=0.5)
    assert terminal.t_land_s == pytest.approx(
        float(sch.skills[0].t_abs_s) + sc.flight_s(float(y_hat[2])), abs=1e-6)
    assert any('source=schedule:learned' in ln for ln in lines)


def test_the_predicted_apex_moves_the_catch_time_and_inward_35_mm_passes(
        sites):
    """The prior carries the predicted APEX's flight time, and a +27 mm
    inward prediction (sitting 7's P1 bias) passes the 35 mm inward clamp."""
    p1, _p2 = sites
    learner = _PredictingLearner(y_hat=[0.027, 0.0, APEX_M + 0.03])
    sch = _cross_schedule(sites)
    terminal, lines, _x = _run_catch(sch, learner=learner,
                                     lateral_authority_m=0.020,
                                     catch_outward_authority_m=0.010,
                                     catch_inward_authority_m=0.035)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([27.0, 0.0]))
    assert terminal.t_land_s == pytest.approx(
        float(sch.skills[0].t_abs_s) + sc.flight_s(APEX_M + 0.03))
    assert not any('AIM-LATERAL-CLAMPED' in ln for ln in lines)
    # the forward model was asked about the command actually sent
    (qx, qu, qyd), = learner.predict_calls
    assert np.allclose(qu, [0.0, 0.0, APEX_M])
    assert np.allclose(qyd, [0.0, 0.0, APEX_M])


def test_without_the_inward_split_the_old_20_mm_cuts_the_prior(sites):
    """The reason for the split: inward == lateral (None) clips +27 to 20."""
    p1, _p2 = sites
    learner = _PredictingLearner(y_hat=[0.027, 0.0, APEX_M])
    terminal, lines, _x = _run_catch(_cross_schedule(sites), learner=learner,
                                     lateral_authority_m=0.020)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([20.0, 0.0]))
    assert any('AIM-LATERAL-CLAMPED' in ln and 'INWARD side' in ln
               for ln in lines)


@pytest.mark.parametrize('learner', [
    None,
    _FakeLearner(),                                   # no predict at all
    _PredictingLearner(y_hat=[0.02, 0.0, APEX_M], predict_raises=True),
    _PredictingLearner(y_hat=[np.nan, 0.0, APEX_M]),
])
def test_no_learner_prediction_keeps_the_y_d_prior(sites, learner):
    """(b) No learner, a learner without ``predict``, a raising or
    non-finite prediction: the y_d prior, labelled plain ``schedule``."""
    p1, _p2 = sites
    sch = _cross_schedule(sites)
    terminal, lines, _x = _run_catch(sch, learner=learner,
                                     lateral_authority_m=0.020,
                                     catch_inward_authority_m=0.035)
    assert np.allclose(terminal.landing_mm, p1.catch_site_mm())
    assert terminal.t_land_s == pytest.approx(
        float(sch.skills[0].t_abs_s) + sc.flight_s(APEX_M))
    aim = [ln for ln in lines if 'CATCH-AIM' in ln]
    assert len(aim) == 1 and 'source=schedule ' in aim[0]


def test_an_announced_landing_prior_outranks_the_learner_prediction(sites):
    """Ball Butler's announcement keeps its priority over the forward model."""
    p1, _p2 = sites
    sch = _cross_schedule(sites)
    lp_pos = p1.catch_site_mm() + np.array([5.0, 0.0, 0.0])
    lp = SimpleNamespace(pos_mm=lp_pos, vel_mm_s=LAND_VEL,
                         t_land_abs_s=float(sch.skills[1].t_abs_s))
    sch = dataclasses.replace(sch, skills=(
        sch.skills[0], dataclasses.replace(sch.skills[1], landing_prior=lp),
        sch.skills[2]))
    learner = _PredictingLearner(y_hat=[0.027, 0.0, APEX_M])
    terminal, lines, _x = _run_catch(sch, learner=learner,
                                     catch_inward_authority_m=0.035)
    assert np.allclose(terminal.landing_mm, lp_pos)
    assert learner.predict_calls == []


def test_inward_catch_reaim_clamps_at_35_mm_and_outward_stays_10(sites):
    """(c) The tracker re-aim clamp: 50 mm inward keeps 35, 44.6 mm outward
    keeps 10, the across axis keeps the 20 mm lateral authority."""
    def run(offset):
        p1, _p2 = sites
        sch = _cross_schedule(sites)
        tracked = _fit_landing(
            pos_mm=p1.catch_site_mm() + np.array([offset[0], offset[1], 0.0]),
            vel_mm_s=LAND_VEL, t_land_abs_s=sch.skills[1].t_abs_s)
        terminal, lines, _x = _run_catch(
            sch, tracker=lambda b: tracked, lateral_authority_m=0.020,
            catch_outward_authority_m=0.010, catch_inward_authority_m=0.035)
        return terminal.landing_mm[:2] - p1.catch_site_mm()[:2], lines

    # P1 is at -x, P2 at +x: inward at P1 = +x, outward = -x.
    d, lines = run((50.0, -30.0))
    assert np.allclose(d, [35.0, -20.0])
    note = [ln for ln in lines if 'AIM-LATERAL-CLAMPED' in ln]
    assert len(note) == 1 and 'INWARD side, authority 35 mm' in note[0]
    d, lines = run((-44.6, 0.0))
    assert np.allclose(d, [-10.0, 0.0])
    assert any('OUTWARD side, authority 10 mm (inward 35 mm)' in ln
               for ln in lines)
    d, lines = run((30.0, 0.0))
    assert np.allclose(d, [30.0, 0.0])
    assert not any('AIM-LATERAL-CLAMPED' in ln for ln in lines)


def test_a_one_site_pattern_ignores_the_inward_authority(sites):
    """A one-site pattern has no 'inward': the 20 mm per-axis box stands."""
    p1, p2 = sites
    sch = _schedule(sites)
    sch = dataclasses.replace(sch, skills=tuple(
        dataclasses.replace(k, site=p1) for k in sch.skills))
    tracked = _fit_landing(
        pos_mm=p1.catch_site_mm() + np.array([44.6, 0.0, 0.0]),
        vel_mm_s=LAND_VEL, t_land_abs_s=sch.skills[1].t_abs_s)
    terminal, _lines, _x = _run_catch(
        sch, tracker=lambda b: tracked, lateral_authority_m=0.020,
        catch_outward_authority_m=0.010, catch_inward_authority_m=0.035)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([20.0, 0.0]))


def test_the_hop_catch_prior_uses_the_learner_prediction(sites):
    """(d) The hop borrows the P1 learner read-only; its catch now asks the
    same forward model, at the hop's own (x, u, y_d), instead of flying
    open-loop on y_d (sitting 7: one hop catch missed 38 mm off)."""
    p1, p2 = sites
    learner = _PredictingLearner(u=[0.0, 0.0, 0.871],
                                 y_hat=[-0.012, 0.004, APEX_M])
    sch = _cross_schedule(sites, hop=True)
    terminal, lines, _x = _run_catch(sch, learner=learner,
                                     lateral_authority_m=0.020,
                                     catch_inward_authority_m=0.035)
    (qx, qu, qyd), = learner.predict_calls
    assert np.allclose(qx, [p1.cup_mm[0] / 1000.0, p1.cup_mm[1] / 1000.0,
                            0.0, 0.0])
    assert np.allclose(qu, [0.0, 0.0, 0.871])
    assert np.allclose(qyd, [0.0, 0.0, APEX_M])
    # P2 at +x: -12 mm is INWARD there, inside 35 mm
    assert np.allclose(terminal.landing_mm[:2],
                       p2.catch_site_mm()[:2] + np.array([-12.0, 4.0]))
    assert any('source=schedule:learned' in ln for ln in lines)


def test_a_hop_whose_learner_query_failed_keeps_the_y_d_catch_prior(sites):
    """The hop fell back to ``u = y_d``: its command did not come through
    the learner, so the forward model is not asked about it."""
    _p1, p2 = sites
    learner = _PredictingLearner(y_hat=[-0.012, 0.0, APEX_M])
    learner._raise = True
    terminal, lines, _x = _run_catch(_cross_schedule(sites, hop=True),
                                     learner=learner,
                                     catch_inward_authority_m=0.035)
    assert learner.predict_calls == []
    assert np.allclose(terminal.landing_mm, p2.catch_site_mm())


def test_schedule_aim_source_also_uses_the_learner_prediction(sites):
    """The open-loop arm keeps its no-tracker rule but takes the better
    prior."""
    p1, _p2 = sites
    learner = _PredictingLearner(y_hat=[0.010, 0.0, APEX_M])
    terminal, lines, _x = _run_catch(
        _cross_schedule(sites), learner=learner, tracker=_angry_tracker,
        catch_aim_source=ex.AIM_SCHEDULE, catch_inward_authority_m=0.035)
    assert np.allclose(terminal.landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([10.0, 0.0]))
    assert any('source=schedule:learned' in ln for ln in lines)


# ---------------------------------------------------------------------------
# Unit A2 (2026-10-13): a refused LEARNED-prior CATCH dispatch falls back to
# the schedule's y_d landing instead of ending the attempt.
# ---------------------------------------------------------------------------

def _refusal(code='REJECTED_CYCLE_INFEASIBLE'):
    return ex.InstallResult(False, code, 'QP infeasible', 0.0)


def _ok():
    return ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0)


def _fallback_run(sites, verdicts, **kwargs):
    sch = _cross_schedule(sites)
    inst = _FakeInstaller(verdicts)
    x = ex.SkillExecutor(
        sch, inst, learner=_PredictingLearner(y_hat=[0.027, 0.0, APEX_M]),
        lateral_authority_m=0.020, catch_inward_authority_m=0.035, **kwargs)
    lines = list(x.tick(sch.skills[0].dispatch_s()))
    lines += x.tick(sch.skills[1].dispatch_s())
    return sch, inst, x, lines


def test_a_refused_learned_prior_dispatch_falls_back_to_y_d(sites):
    """(a) The learned-prior CATCH is refused, the y_d one accepted: the
    CATCH is dispatched at y_d, the FALLBACK line appears once, and the
    attempt continues."""
    p1, _p2 = sites
    sch, inst, x, lines = _fallback_run(
        sites, [_ok(), _refusal(), _ok()], catch_aim_source=ex.AIM_SCHEDULE)
    catches = [c for c in inst.calls if c[0] == sg.CATCH]
    assert len(catches) == 2
    assert np.allclose(catches[0][1].landing_mm[:2],
                       p1.catch_site_mm()[:2] + np.array([27.0, 0.0]))
    assert np.allclose(catches[1][1].landing_mm[:2], p1.catch_site_mm()[:2])
    assert sum('CATCH-AIM-FALLBACK' in ln for ln in lines) == 1
    assert any('CATCH-AIM skill' in ln and 'source=schedule ' in ln
               for ln in lines)
    assert not x.attempt_ended
    assert 1 in x.dispatched
    assert x._live_catch is not None


def test_both_learned_and_y_d_refused_ends_with_the_second_code(sites):
    """(b) Both refused: END with the SECOND refusal's code."""
    _sch, inst, x, lines = _fallback_run(
        sites, [_ok(), _refusal('REJECTED_CYCLE_INFEASIBLE'),
                _refusal('REJECTED_WINDOW_TOO_SHORT')],
        catch_aim_source=ex.AIM_SCHEDULE)
    assert len([c for c in inst.calls if c[0] == sg.CATCH]) == 2
    assert x.attempt_ended
    assert x.end_code == 'REJECTED_WINDOW_TOO_SHORT'
    assert any('END REJECTED_WINDOW_TOO_SHORT' in ln for ln in lines)


def test_a_refused_tracker_fit_catch_is_not_retried(sites):
    """(c) The tracker-fit source (step 1) is untouched: one refusal ends."""
    sch = _cross_schedule(sites)
    land = _fit_landing(pos_mm=sites[0].catch_site_mm(), vel_mm_s=LAND_VEL,
                        t_land_abs_s=sch.skills[1].t_abs_s)
    inst = _FakeInstaller([_ok(), _refusal()])
    x = ex.SkillExecutor(sch, inst, tracker=_tracker(land),
                         learner=_PredictingLearner(y_hat=[0.027, 0.0, APEX_M]))
    x.tick(sch.skills[0].dispatch_s())
    lines = x.tick(sch.skills[1].dispatch_s())
    assert len([c for c in inst.calls if c[0] == sg.CATCH]) == 1
    assert x.attempt_ended
    assert not any('CATCH-AIM-FALLBACK' in ln for ln in lines)


def test_an_identical_learned_and_y_d_aim_is_not_re_solved(sites):
    """(e) The learned prior EQUALS the y_d landing (2026-11-01: one wasted
    32 ms re-solve of the identical problem): the refusal ends the attempt on
    the first install, with its own code and no FALLBACK line."""
    sch = _cross_schedule(sites)
    inst = _FakeInstaller([_ok(), _refusal(), _ok()])
    x = ex.SkillExecutor(
        sch, inst, learner=_PredictingLearner(y_hat=[0.0, 0.0, APEX_M]),
        lateral_authority_m=0.020, catch_inward_authority_m=0.035,
        catch_aim_source=ex.AIM_SCHEDULE)
    lines = list(x.tick(sch.skills[0].dispatch_s()))
    lines += x.tick(sch.skills[1].dispatch_s())
    catches = [c for c in inst.calls if c[0] == sg.CATCH]
    assert len(catches) == 1
    assert np.allclose(catches[0][1].landing_mm[:2], sites[0].catch_site_mm()[:2])
    assert x.attempt_ended
    assert x.end_code == 'REJECTED_CYCLE_INFEASIBLE'
    assert not any('CATCH-AIM-FALLBACK' in ln for ln in lines)


def test_a_non_aim_refusal_of_the_learned_prior_does_not_fall_back(sites):
    """(d) A refusal the aim could not have caused (STALE_STATE, a timing
    fence, a latched lane) is NOT retried at y_d: one CATCH install, the
    attempt ends with THAT code, no FALLBACK line (audit 2026-10-13 --
    the second solve after a state/timing refusal is one more refusal)."""
    _sch, inst, x, lines = _fallback_run(
        sites, [_ok(), _refusal("STALE_STATE"), _ok()],
        catch_aim_source=ex.AIM_SCHEDULE)
    assert len([c for c in inst.calls if c[0] == sg.CATCH]) == 1
    assert x.attempt_ended
    assert x.end_code == "STALE_STATE"
    assert not any("CATCH-AIM-FALLBACK" in ln for ln in lines)
    assert ex._aim_dependent_refusal("LIMIT_JERK")
    assert ex._aim_dependent_refusal("REJECTED_CYCLE_INFEASIBLE")
    assert not ex._aim_dependent_refusal("WINDOW_TOO_SHORT")
    assert not ex._aim_dependent_refusal("")


# ---------------------------------------------------------------------------
# P1b (handoff-solve-chaining): the live re-send fences model the node's
# splice arithmetic -- snap-aware MIN_WINDOW / CONTACT-WINDOW and the
# non-terminal PINNED-BUDGET pre-decline
# ---------------------------------------------------------------------------

_DT = float(hw.JB_TRAJ_KNOT_DT_S)
_HANDOFF_T_REL = T0_ABS + 1.0      # the earlier throw's release instant
_HANDOFF_FLIGHT_S = 0.305          # release -> this catch's touch-down


def _handoff_catch_rig(sites, extra_knots):
    """THROW released at ``_HANDOFF_T_REL`` then a handoff CATCH (window base
    == that release) whose ``lead_s`` is the handoff lead for ``extra_knots``
    (``LEAD_KNOTS + extra``).  Returns ``(executor, installer, box, catch,
    t_land, committed, moved)`` with the catch ALREADY dispatched on
    ``committed``; set ``box['landing'] = moved`` to ask for a re-aim."""
    p1, p2 = sites
    t_rel = _HANDOFF_T_REL
    t_land = t_rel + _HANDOFF_FLIGHT_S
    lead = (sc.LEAD_KNOTS + extra_knots) * _DT
    skills = (
        Skill(kind=sg.THROW, ball_id=0, site=p1, t_abs_s=t_rel,
              window_s=LAUNCH_S, y_d=(np.zeros(2), APEX_M), target=p1),
        Skill(kind=sg.CATCH, ball_id=1, site=p2, t_abs_s=t_land,   # the other ball: no
              window_s=_HANDOFF_FLIGHT_S, lead_s=lead),   # schedule prior, fit aims it
    )
    sch = Schedule(pattern='self_toss', skills=skills, flight_s=FLIGHT_S,
                   beat_s=0.578, transit_s=_HANDOFF_FLIGHT_S, dwell_s=0.30,
                   t0_abs_s=T0_ABS)
    committed = _fit_landing(pos_mm=p2.catch_site_mm(), vel_mm_s=LAND_VEL,
                             t_land_abs_s=t_land)
    moved = _fit_landing(pos_mm=p2.catch_site_mm() + np.array([50.0, 0.0, 0.0]),
                         vel_mm_s=LAND_VEL, t_land_abs_s=t_land)
    box = {'landing': committed}
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: box['landing'])
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    assert len(inst.calls) == 2 and x._live_catch is not None
    return x, inst, box, sch.skills[1], t_land, committed, moved


def _pinned_budget(t):
    """``cliff_est - t`` exactly as the executor models it."""
    return (_HANDOFF_T_REL - sc.WIRE_READ_KNOTS * _DT - _DT / 2.0) - t


@pytest.mark.parametrize('extra', [4, 6, 8])
def test_a_pinned_resend_window_opens_at_first_install_end_and_closes_at_the_floor(
        sites, monkeypatch, extra):
    """Plan P1b / § 1.3.  A first install ends ``dispatch + 0.139 s`` (p50);
    the pinned re-aim window is then open exactly while the budget to the
    estimated cliff is >= :data:`ex.RESEND_PINNED_BUDGET_FLOOR_S` -- at 4 and
    6 extra knots the p50 first install ends AFTER the floor (never open), at
    8 it opens at first-install end and closes at the floor.  Each grid
    point is a fresh executor so one re-send cannot spend the next."""
    monkeypatch.setattr(sc, 'HANDOFF_LEAD_EXTRA_KNOTS', extra)
    assert ex.RESEND_PINNED_BUDGET_FLOOR_S == pytest.approx(
        sc.LEAD_S - sc.WIRE_READ_KNOTS * _DT)
    lead = (sc.LEAD_KNOTS + sc.HANDOFF_LEAD_EXTRA_KNOTS) * _DT
    t_dispatch = _HANDOFF_T_REL - lead
    t_install_end = t_dispatch + 0.139
    n_detach = uc.detach_knots()
    band_end = _HANDOFF_T_REL + n_detach * _DT - _DT / 2.0 - sc.LEAD_S
    fired = []
    declined = []
    for i in range(0, 120):
        t = t_dispatch + 0.0025 * i
        if t >= band_end:
            break
        x, inst, box, _c, _tl, _co, moved = _handoff_catch_rig(sites, extra)
        box['landing'] = moved
        n0 = len(inst.calls)
        lines = x.tick(t)
        if len(inst.calls) > n0:
            fired.append(t)
        elif any('PINNED-BUDGET' in ln for ln in lines):
            declined.append(t)
    in_window = [t for t in fired if t >= t_install_end - 1e-9]
    if extra == 8:
        assert in_window, 'the pinned window must be open after a p50 install'
        assert min(in_window) == pytest.approx(t_install_end, abs=0.0026)
        assert all(_pinned_budget(t) >= ex.RESEND_PINNED_BUDGET_FLOOR_S - 1e-9
                   for t in fired)
        # closes at the floor: the first declined grid point is the first
        # one with budget < floor.
        assert declined
        assert min(declined) > max(fired)
        assert _pinned_budget(min(declined)) < ex.RESEND_PINNED_BUDGET_FLOOR_S
        assert (_pinned_budget(max(fired))
                >= ex.RESEND_PINNED_BUDGET_FLOOR_S - 1e-9)
    else:
        # at 4 / 6 the floor passes before the p50 first install ends.
        assert not in_window
        assert all(t < t_install_end for t in fired)


def test_the_pinned_budget_decline_is_not_terminal(sites):
    """A PINNED-BUDGET pre-decline spends nothing: no installer call, no cap
    count, ``_live_catch`` kept, one log line -- and a later RAW re-send (past
    the snap band) still fires."""
    x, inst, box, catch, t_land, committed, moved = _handoff_catch_rig(sites, 8)
    box['landing'] = moved
    n0 = len(inst.calls)
    t_decl = (_HANDOFF_T_REL - sc.WIRE_READ_KNOTS * _DT - _DT / 2.0
              - ex.RESEND_PINNED_BUDGET_FLOOR_S + 0.010)
    assert _pinned_budget(t_decl) < ex.RESEND_PINNED_BUDGET_FLOOR_S
    lines = x.tick(t_decl)
    assert len(inst.calls) == n0
    assert len([ln for ln in lines if 'RESEND-SKIPPED PINNED-BUDGET' in ln]) == 1
    assert x._live_catch is not None
    assert x._resend_counts.get(1, 0) == 0
    # Once per catch: the same reason is not logged again.
    assert not any('PINNED-BUDGET' in ln for ln in x.tick(t_decl + 0.03))
    assert len(inst.calls) == n0
    # Past the snap band the raw path fires.
    t_raw = _HANDOFF_T_REL - 0.10
    assert x._resend_splice_instant(1, t_raw, t_land)[1] is False
    x.tick(t_raw)
    assert len(inst.calls) == n0 + 1
    assert x._resend_counts[1] == 1


def test_the_ambiguous_half_knot_declines_pinned_budget(sites):
    """Finding 5.  In the half-knot where the model says raw but the node may
    still snap (``edge - dt/2 < t + LEAD_S <= edge + dt/2``), a re-send with
    budget below the floor is declined PINNED-BUDGET (non-terminal); one
    knot later (``t + LEAD_S > edge + dt/2``) it splices raw and fires."""
    x, inst, box, catch, t_land, _c, moved = _handoff_catch_rig(sites, 8)
    box['landing'] = moved
    edge = _HANDOFF_T_REL + uc.detach_knots() * _DT
    t_amb = edge - sc.LEAD_S          # raw == edge: inside the ambiguous half
    t_s, snapped, _tr, maybe = x._resend_splice_instant(1, t_amb, t_land)
    assert snapped is False and maybe is True
    assert _pinned_budget(t_amb) < ex.RESEND_PINNED_BUDGET_FLOOR_S
    n0 = len(inst.calls)
    lines = x.tick(t_amb)
    assert len(inst.calls) == n0
    assert len([ln for ln in lines if 'PINNED-BUDGET' in ln]) == 1
    assert x._live_catch is not None and x._resend_counts.get(1, 0) == 0
    t_next = t_amb + _DT              # raw > edge + dt/2: genuinely raw
    _t, snapped2, _tr, maybe2 = x._resend_splice_instant(1, t_next, t_land)
    assert snapped2 is False and maybe2 is False
    x.tick(t_next)
    assert len(inst.calls) == n0 + 1


def test_a_resend_after_the_snap_band_splices_raw(sites):
    """Past the band the splice instant is ``t + LEAD_S`` (not the release),
    unsnapped, with the free-standing raw fences: it fires with 0.18 s of
    window and no PINNED-BUDGET line."""
    x, inst, box, catch, t_land, _c, moved = _handoff_catch_rig(sites, 8)
    box['landing'] = moved
    t = _HANDOFF_T_REL - 0.10
    t_s, snapped, t_rel, _mb = x._resend_splice_instant(1, t, t_land)
    assert snapped is False
    assert t_s == pytest.approx(t + sc.LEAD_S)
    assert t_rel == pytest.approx(_HANDOFF_T_REL)
    # and inside the band it is pinned to the release.
    # raw instant 25 ms past the release (t + LEAD_S), at every emit lead
    t_in = _HANDOFF_T_REL - sc.LEAD_S + 0.025
    t_s_in, snapped_in, _, _mb = x._resend_splice_instant(1, t_in, t_land)
    assert snapped_in is True and t_s_in == pytest.approx(_HANDOFF_T_REL)
    n0 = len(inst.calls)
    lines = x.tick(t)
    assert len(inst.calls) == n0 + 1
    assert not any('PINNED-BUDGET' in ln for ln in lines)


def test_the_fences_use_LEAD_S_not_the_handoff_lead(sites):
    """The fences are keyed on the module ``LEAD_S``, never ``skill.lead_s``.
    At ``t = t_rel - 0.10`` the old arithmetic (``t + 0.425``) lands 0.02 s
    PAST the touch-down and would end re-aiming; the node's raw knot is
    ``t + LEAD_S`` and has 0.18 s of window.  Also pins the helper's
    ``t_rel`` to ``skill.t_abs_s - skill.window_s`` for a handoff catch."""
    x, inst, box, catch, t_land, _c, moved = _handoff_catch_rig(sites, 8)
    assert float(catch.lead_s) == pytest.approx((sc.LEAD_KNOTS + 8) * _DT)
    assert float(catch.lead_s) != pytest.approx(sc.LEAD_S)
    _ts, _sn, t_rel, _mb = x._resend_splice_instant(
        1, _HANDOFF_T_REL, t_land)
    assert t_rel == pytest.approx(float(catch.t_abs_s) - float(catch.window_s))
    box['landing'] = moved
    t = _HANDOFF_T_REL - 0.10
    assert t + float(catch.lead_s) > t_land      # the old fence would end it
    n0 = len(inst.calls)
    x.tick(t)
    assert len(inst.calls) == n0 + 1
    assert x._live_catch is not None


# ---------------------------------------------------------------------------
# D2 (2026-10-19): an END that leaves the platform tilted dispatches the
# schedule's own DECAY REST (executor._plan_closing / _advance_closing).
# Fake installer; the real compile_reload shape built by hand like the
# U3 fixtures above. Defect 2: the reload attempt of 2026-10-19 11:08 ended
# CATCH_AXIS after its pre-tilt REST and the platform sat tilted ~10 deg for
# 70 s.
# ---------------------------------------------------------------------------

def _reload_with_decay_schedule(sites, tilt=(0.0, -0.20943951023931956)):
    """PRE-TILT REST -> held CATCH -> level DECAY REST, with
    ``compile_reload``'s own decay timing (``t_land + REST_TAIL +
    REST_FRESH_MARGIN + DECAY_S``)."""
    base = _reload_schedule(sites, tilt=tilt)
    pretilt, catch = base.skills
    t_land = float(catch.t_abs_s)
    decay_end = (t_land + float(sg.REST_TAIL_S) + float(sc.REST_FRESH_MARGIN_S)
                 + sc.DECAY_S)
    decay = Skill(kind=sg.REST, ball_id=0, site=sites[0], t_abs_s=decay_end,
                  window_s=sc.DECAY_S, rest_tilt=(0.0, 0.0))
    return Schedule(pattern='self_toss', skills=(pretilt, catch, decay),
                    flight_s=FLIGHT_S, beat_s=2.0, transit_s=0.5,
                    dwell_s=0.30, t0_abs_s=T0_ABS)


def _ok():
    return ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0)


def _refused(code='CATCH_AXIS'):
    return ex.InstallResult(False, code, '%s refused' % code, 0.0)


def _end_at_the_catch(sites, *, tracker=None, observations=None,
                      third=None):
    """Tick the pre-tilt REST (accepted), then the CATCH (refused
    CATCH_AXIS). Returns ``(sched, installer, executor, t_end)``."""
    sch = _reload_with_decay_schedule(sites)
    verdicts = [_ok(), _refused('CATCH_AXIS')]
    if third is not None:
        verdicts.append(third)
    inst = _FakeInstaller(verdicts)
    x = ex.SkillExecutor(sch, inst, tracker=tracker or (lambda b: None),
                         observations=observations)
    x.tick(sch.skills[0].dispatch_s())
    t_end = sch.skills[1].dispatch_s()
    x.tick(t_end)
    return sch, inst, x, t_end


def test_a_reload_that_ends_at_the_catch_decays_to_level_after_the_landing(
        sites):
    """The DEFECT-2 case. The CATCH is refused after the pre-tilt REST was
    flown: no REST is dispatched before the schedule's own decay instant
    (announced landing + REST_TAIL + margin - LEAD), exactly one level REST
    is dispatched at it, at the schedule's terminal, no THROW ever, and
    ``done`` waits for it."""
    sch, inst, x, _t = _end_at_the_catch(sites)
    decay = sch.skills[2]
    assert x.attempt_ended and x.end_code == 'CATCH_AXIS'
    assert [c[0] for c in inst.calls] == [sg.REST, sg.CATCH]
    assert not x.done                    # the decay is still owed
    assert x.closing_due_s() == pytest.approx(decay.dispatch_s())
    # The success path's own instant: announced landing + 0.35 - LEAD.
    assert decay.dispatch_s() > sch.skills[1].t_abs_s
    x.tick(decay.dispatch_s() - 0.05)
    assert len(inst.calls) == 2 and not x.done
    x.tick(decay.dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.REST, sg.CATCH, sg.REST]
    kind, terminal, t_now, _ball = inst.calls[2]
    assert terminal.tilt == (0.0, 0.0)
    assert terminal.t_rest_s == pytest.approx(decay.t_abs_s)
    assert t_now == pytest.approx(decay.dispatch_s())
    assert x.done and x.end_code == 'CATCH_AXIS'
    assert x.closing_due_s() is None
    sev_text = [(s, t) for s, t in x.notices]
    assert any(s == 'INFO' and 'will level it' in t for s, t in sev_text)
    assert any(s == 'INFO' and 'installed' in t for s, t in sev_text)
    x.tick(decay.dispatch_s() + 5.0)
    assert len(inst.calls) == 3          # once, never again


def test_the_closing_decay_waits_for_a_later_fitted_landing(sites):
    """A converged fit that puts the ball ``0.08 s`` after the announcement
    postpones the decay by that much, and its terminal moves with it."""
    state = {'landing': None}
    sch = _reload_with_decay_schedule(sites)
    prior = sch.skills[1].landing_prior
    inst = _FakeInstaller([_ok(), _refused('CATCH_AXIS')])
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: state['landing'])
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    assert x.attempt_ended
    decay = sch.skills[2]
    state['landing'] = _fit_landing(
        pos_mm=prior.pos_mm, vel_mm_s=prior.vel_mm_s,
        t_land_abs_s=prior.t_land_abs_s + 0.08)
    x.tick(decay.dispatch_s() + 0.001)
    assert len(inst.calls) == 2          # the schedule's instant has passed
    assert x.closing_due_s() == pytest.approx(decay.dispatch_s() + 0.08)
    assert any('0.080 s after the announcement' in t for _s, t in x.notices)
    x.tick(decay.dispatch_s() + 0.08)
    assert len(inst.calls) == 3
    assert inst.calls[2][1].t_rest_s == pytest.approx(decay.t_abs_s + 0.08)
    assert x.done


def test_an_unconverged_tracker_landing_does_not_postpone_the_decay(sites):
    """Only ``from_fit`` moves the decay: the Kalman fallback runs 0.06-0.20 s
    late and would hold the platform tilted for no reason."""
    sch = _reload_with_decay_schedule(sites)
    prior = sch.skills[1].landing_prior
    late = ex.Landing(pos_mm=prior.pos_mm, vel_mm_s=prior.vel_mm_s,
                      t_land_abs_s=prior.t_land_abs_s + 0.10, from_fit=False)
    inst = _FakeInstaller([_ok(), _refused('CATCH_AXIS')])
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: late)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    x.tick(sch.skills[2].dispatch_s())
    assert len(inst.calls) == 3


@pytest.mark.parametrize('field, code', [
    ('hand_lane_refused', ex.LANE_REFUSED),
    ('in_trajectory_mode', ex.ABORTED_MODE_CHANGED)])
def test_an_excluded_end_never_decays(sites, field, code):
    """LANE_REFUSED (the firmware is HOLDING the lane; the node's hand-less
    hold is the safe end) and ABORTED_MODE_CHANGED (the operator has the
    platform): the pre-tilt REST was flown and the platform is tilted, and
    nothing is dispatched anyway."""
    sch = _reload_with_decay_schedule(sites)
    state = {'obs': _obs()}
    inst = _FakeInstaller([_ok()])
    x = ex.SkillExecutor(sch, inst, observations=lambda t: state['obs'])
    x.tick(sch.skills[0].dispatch_s())
    state['obs'] = _obs(**{field: field == 'hand_lane_refused'})
    x.tick(sch.skills[0].dispatch_s() + 0.1)
    assert x.attempt_ended and x.end_code == code
    assert x.done and x.closing_due_s() is None
    state['obs'] = _obs()
    x.tick(sch.skills[2].dispatch_s() + 1.0)
    assert [c[0] for c in inst.calls] == [sg.REST]
    assert not x.notices


def test_a_stop_before_the_catch_decays_at_the_schedules_instant(sites):
    """Stop during the pre-tilt REST: the node sets ``attempt_ended`` and
    ``end_code = 'STOPPED'`` (``skill_node._stop_attempt``). The CATCH is
    never dispatched; the decay is, at its own instant."""
    sch = _reload_with_decay_schedule(sites)
    inst = _FakeInstaller([_ok()])
    x = ex.SkillExecutor(sch, inst)
    x.tick(sch.skills[0].dispatch_s())
    x.attempt_ended = True
    x.end_code = 'STOPPED'
    assert x.closing_due_s() == pytest.approx(sch.skills[2].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())            # the CATCH's own instant
    assert [c[0] for c in inst.calls] == [sg.REST]
    x.tick(sch.skills[2].dispatch_s())
    assert [c[0] for c in inst.calls] == [sg.REST, sg.REST]
    assert inst.calls[1][1].tilt == (0.0, 0.0)
    assert x.done and x.end_code == 'STOPPED'


def test_a_confirmed_ball_butler_cancel_levels_immediately(sites):
    """No ball is coming (the node's cancel receipt, release outside BB's
    wind-up): the decay need not wait for the announced landing. The pre-tilt
    REST had already reached its terminal, so it dispatches on the next tick
    and its terminal is rebased to a FULL window from now."""
    sch, inst, x, t_end = _end_at_the_catch(sites)
    decay = sch.skills[2]
    assert decay.dispatch_s() - t_end > 0.5       # a real wait without it
    x.note_ball_cancelled()
    floor = float(sch.skills[0].t_abs_s)       # the pre-tilt REST's terminal
    assert x.closing_due_s() == pytest.approx(floor)
    x.tick(floor - 0.05)                        # still slewing: not yet
    assert len(inst.calls) == 2
    t = floor + 0.01
    x.tick(t)
    assert [c[0] for c in inst.calls] == [sg.REST, sg.CATCH, sg.REST]
    kind, terminal, t_now, _ball = inst.calls[2]
    assert t_now == t < decay.dispatch_s()
    assert terminal.tilt == (0.0, 0.0)
    assert terminal.t_rest_s == pytest.approx(
        t + float(decay.lead_s) + float(decay.window_s))
    assert x.done
    assert any('cancelled -- no ball coming' in t_ for _s, t_ in x.notices)


def test_a_cancel_receipt_before_the_end_is_remembered(sites):
    """The receipt can land before the attempt ends (a Stop whose cancel
    callback wins the race): the flag is sticky."""
    sch = _reload_with_decay_schedule(sites)
    inst = _FakeInstaller([_ok()])
    x = ex.SkillExecutor(sch, inst)
    x.tick(sch.skills[0].dispatch_s())
    x.note_ball_cancelled()
    x.attempt_ended = True
    x.end_code = 'STOPPED'
    x.tick(sch.skills[0].t_abs_s + 0.01)
    assert len(inst.calls) == 2 and inst.calls[1][1].tilt == (0.0, 0.0)


@pytest.mark.parametrize('over, word', [
    ({'plan_superseded': True}, 'go_home'),
    ({'in_trajectory_mode': False}, 'disarm')])
def test_go_home_or_disarm_cancels_the_closing_decay(sites, over, word):
    """go_home / go_to_pose / hold replace the plan (``plan_superseded``,
    mode stays TRAJECTORY) and disarm leaves TRAJECTORY: a decay planned
    from wherever the operator sent the platform, back to the feed site,
    would be an unrequested move. Dropped with a WARN, ``done`` released."""
    state = {'obs': _obs()}
    sch, inst, x, _t = _end_at_the_catch(
        sites, observations=lambda t: state['obs'])
    # the END itself was observed with a healthy machine:
    assert x.attempt_ended and not x.done
    state['obs'] = _obs(**over)
    x.tick(sch.skills[2].dispatch_s() - 0.5)
    assert x.done and x.closing_due_s() is None
    assert any(s == 'WARN' and 'DECAY-ON-END cancelled' in t
               for s, t in x.notices)
    state['obs'] = _obs()
    x.tick(sch.skills[2].dispatch_s() + 1.0)
    assert len(inst.calls) == 2


def test_a_refused_closing_decay_is_logged_once_and_ends_the_wait(sites):
    sch, inst, x, _t = _end_at_the_catch(sites, third=_refused('LIMIT_JERK'))
    x.tick(sch.skills[2].dispatch_s())
    assert x.done and x.end_code == 'CATCH_AXIS'
    errs = [t for s, t in x.notices if s == 'ERROR']
    assert len(errs) == 1 and 'DECAY-ON-END refused LIMIT_JERK' in errs[0]
    assert 'go_home' in errs[0]
    x.tick(sch.skills[2].dispatch_s() + 1.0)
    assert len(inst.calls) == 3          # no automatic retry


def test_a_stale_state_decay_is_retried_until_its_scheduled_start(sites):
    sch, inst, x, _t = _end_at_the_catch(
        sites, third=_refused(feas.STALE_STATE))
    decay = sch.skills[2]
    x.tick(decay.dispatch_s())
    assert not x.done and len(inst.calls) == 3
    x.tick(decay.dispatch_s() + 0.02)
    assert x.done and len(inst.calls) == 4


def test_a_persistent_stale_state_decay_ends_the_wait_at_its_scheduled_start(
        sites):
    """The retry is bounded on the SCHEDULE (the REST's scheduled start,
    ``t_abs_s - window_s``), not on the per-tick rebased terminal, so an
    installer that answers STALE_STATE on EVERY call cannot retry forever."""
    sch = _reload_with_decay_schedule(sites)
    inst = _FakeInstaller([_ok(), _refused('CATCH_AXIS')]
                          + [_refused(feas.STALE_STATE)] * 50)
    x = ex.SkillExecutor(sch, inst)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    decay = sch.skills[2]
    bound = float(decay.t_abs_s) - float(decay.window_s)
    assert decay.dispatch_s() < bound - 0.05
    t = decay.dispatch_s()
    while t < bound - 0.02:
        x.tick(t)
        assert not x.done and not [m for s_, m in x.notices if s_ == 'ERROR']
        t += 0.025
    n_before = len(inst.calls)
    assert n_before >= 4                          # it really retried
    x.tick(bound + 0.01)                          # past the scheduled start
    assert x.done and x.end_code == 'CATCH_AXIS'
    errs = [m for s_, m in x.notices if s_ == 'ERROR']
    assert len(errs) == 1 and 'DECAY-ON-END refused STALE_STATE' in errs[0]
    x.tick(bound + 1.0)
    assert len(inst.calls) == n_before + 1        # no retry after the end


def test_a_persistent_stale_state_ball_cancelled_decay_is_bounded_too(sites):
    sch = _reload_with_decay_schedule(sites)
    inst = _FakeInstaller([_ok(), _refused('CATCH_AXIS')]
                          + [_refused(feas.STALE_STATE)] * 200)
    x = ex.SkillExecutor(sch, inst)
    x.tick(sch.skills[0].dispatch_s())
    t_end = sch.skills[1].dispatch_s()
    x.tick(t_end)
    x.note_ball_cancelled()
    floor = float(sch.skills[0].t_abs_s)
    t = floor + 0.01
    while t < floor + 0.95:
        x.tick(t)
        assert not x.done
        t += 0.025
    x.tick(floor + 1.01)
    assert x.done
    errs = [m for s_, m in x.notices if s_ == 'ERROR']
    assert len(errs) == 1 and 'DECAY-ON-END refused STALE_STATE' in errs[0]


def test_a_level_end_dispatches_nothing_extra(sites):
    """Regression: an END whose last accepted terminal is level -- or whose
    schedule decay was already dispatched and refused -- plans nothing."""
    sch = _reload_with_decay_schedule(sites)
    inst = _FakeInstaller([_ok(), _ok(), _refused('LIMIT_JERK')])
    x = ex.SkillExecutor(sch, inst)
    for k in range(3):
        x.tick(sch.skills[k].dispatch_s())
    assert x.attempt_ended and x.end_code == 'LIMIT_JERK'
    assert x.done and not x.notices
    x.tick(sch.skills[2].dispatch_s() + 2.0)
    assert len(inst.calls) == 3
    # and a refused PRE-TILT REST left nothing tilted:
    inst2 = _FakeInstaller([_refused('LIMIT_JERK')])
    x2 = ex.SkillExecutor(sch, inst2)
    x2.tick(sch.skills[0].dispatch_s())
    assert x2.attempt_ended and x2.done and not x2.notices


def test_level_on_end_false_restores_the_old_behaviour(sites):
    sch, inst, x, _t = _end_at_the_catch(sites)
    sch2 = _reload_with_decay_schedule(sites)
    inst2 = _FakeInstaller([_ok(), _refused('CATCH_AXIS')])
    x2 = ex.SkillExecutor(sch2, inst2)
    x2.level_on_end = False
    x2.tick(sch2.skills[0].dispatch_s())
    x2.tick(sch2.skills[1].dispatch_s())
    assert x2.done and x2.closing_due_s() is None


def test_a_carried_catch_or_a_throw_ahead_is_not_closed_by_the_decay(sites):
    """The decay rule is the reload's tilt-then-decay shape only: a THROW
    between the tilted terminal and the level REST means this is not it, and
    nothing is planned (the node's stop REST / hold own those ENDs)."""
    p1, p2 = sites
    base = _reload_with_decay_schedule(sites)
    pretilt, catch, decay = base.skills
    throw = Skill(kind=sg.THROW, ball_id=0, site=p1,
                  t_abs_s=decay.t_abs_s + 1.0, window_s=LAUNCH_S,
                  y_d=(np.zeros(2), APEX_M), target=p1)
    sch = Schedule(pattern='self_toss', skills=(pretilt, catch, throw, decay),
                   flight_s=FLIGHT_S, beat_s=2.0, transit_s=0.5,
                   dwell_s=0.30, t0_abs_s=T0_ABS)
    inst = _FakeInstaller([_ok(), _refused('CATCH_AXIS')])
    x = ex.SkillExecutor(sch, inst)
    x.tick(sch.skills[0].dispatch_s())
    x.tick(sch.skills[1].dispatch_s())
    assert x.attempt_ended and x.done and x.closing_due_s() is None


# ═════════════════════════════════════════════════════════════════════════════
# Catch observation (contact / settle / seat vs the tracker's crossing) and the
# DEBUG catch-time offset (2026-10-22, the future catch learner's observation
# and command channels). Verified: scoped pytest, see the logbook entry.
# ═════════════════════════════════════════════════════════════════════════════

from types import SimpleNamespace as _NS

from jugglebot.motion.skills import report as _rp


def _bare_executor(sites, **kw):
    sch, L, R, _t = _feed_catch_schedule(sites)
    return ex.SkillExecutor(sch, _FakeInstaller(), tracker=None, **kw), L


def _pend(t_cross, t_seat, t_sched=100.0):
    landing = ex.Landing(pos_mm=np.array([0.0, 0.0, 830.0]),
                         vel_mm_s=np.array([0.0, 0.0, -4000.0]),
                         t_land_abs_s=t_cross, from_fit=True)
    return _NS(best_landing=landing, release_z_mm=860.0, t_release_s=t_cross - 0.8,
               t_catch_aim_s=t_cross - 0.01, shadow_landing=False,
               caught_seen=True, ball_id=0, throw_no=1, t_seat_s=t_seat,
               t_land_scheduled_s=t_sched, reaims=0, reaim_refused='',
               target_xy_mm=[0.0, 0.0])


@pytest.mark.parametrize('contact_off_s', [+0.015, -0.020])
def test_throw_report_contact_settle_seat_are_referenced_to_the_crossing(
        sites, contact_off_s):
    """Contact AFTER the tracker's crossing reads positive, BEFORE it
    negative; settle = seat - contact; seat is measured from the crossing,
    NOT from the (40 ms earlier) scheduled landing."""
    x, _L = _bare_executor(
        sites, contact_probe=lambda t0, t1: 200.0 + contact_off_s)
    pend = _pend(t_cross=200.0, t_seat=200.30, t_sched=199.96)
    x._report(pend, row=True, apex_m=0.9)
    r = x.reports[-1]
    assert r.contact_s == pytest.approx(contact_off_s)
    assert r.settle_s == pytest.approx(0.30 - contact_off_s)
    assert r.seat_s == pytest.approx(0.30)          # vs crossing, not +0.34
    text = _rp.throw_line(r)[1]
    assert 'seat +0.30 s (vs crossing)' in text
    assert 'contact %+.0f ms' % (contact_off_s * 1000) in text
    assert 'settle %.0f ms' % ((0.30 - contact_off_s) * 1000) in text


def test_throw_report_prints_dashes_when_evidence_is_missing(sites):
    # no contact probe wired: contact/settle are '--'; seat still reads.
    x, _L = _bare_executor(sites)
    x._report(_pend(200.0, 200.3), row=True, apex_m=0.9)
    text = _rp.throw_line(x.reports[-1])[1]
    assert 'contact --  settle --' in text and 'seat +0.30 s' in text
    # probe finds no kick: same.
    x, _L = _bare_executor(sites, contact_probe=lambda a, b: None)
    x._report(_pend(200.0, 200.3), row=True, apex_m=0.9)
    assert x.reports[-1].contact_s is None and x.reports[-1].settle_s is None
    # contact found but never seated: contact prints, settle '--'.
    x, _L = _bare_executor(sites, contact_probe=lambda a, b: 200.01)
    x._report(_pend(200.0, None), row=True, apex_m=0.9)
    text = _rp.throw_line(x.reports[-1])[1]
    assert 'contact +10 ms  settle --' in text and 'seat --' in text
    # no tracker fit at all: seat has no zero -> '--'.
    x, _L = _bare_executor(sites, contact_probe=lambda a, b: 200.01)
    p = _pend(200.0, 200.3)
    p.best_landing = None
    x._report(p, row=False, no_row_reason='no landing')
    text = _rp.throw_line(x.reports[-1])[1]
    assert 'seat --  contact --  settle --' in text


def test_the_contact_probe_is_searched_around_the_crossing(sites):
    seen = []
    x, _L = _bare_executor(
        sites, contact_probe=lambda a, b: seen.append((a, b)))
    x._report(_pend(200.0, 200.3), row=True, apex_m=0.9)
    assert seen == [(pytest.approx(200.0 - ex.CONTACT_SEARCH_BEFORE_S),
                     pytest.approx(200.0 + ex.CONTACT_SEARCH_AFTER_S))]


def _feed_run(sites, *, tracker, contact_probe, t_seat_rel=0.27,
              on_tick=None, on_executor=None):
    sch, L, R, _t = _feed_catch_schedule(sites)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(
        sch, inst, tracker=tracker, observer=_observer_confirms_a_only,
        observations=lambda t: _obs(), on_experience=lambda e: None,
        seat_window=lambda t0, t1: ex.SeatWindow(
            n_valid=int(round((t1 - t0) * 100)), n_seated=1, max_gap_s=0.01,
            t_first_seated_s=L + t_seat_rel),
        contact_probe=contact_probe)
    if on_executor is not None:
        on_executor(x)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S \
        + ex.MISSED_CATCH_DECIDE_LAG_S + 0.1
    while t < t_end:
        if on_tick is not None:
            on_tick(t, L)
        x.tick(t)
        t += 0.02
    return x, L


def test_a_seated_feed_catch_gets_a_feed_line(sites):
    _sch, L, _R, _t = _feed_catch_schedule(sites)
    cross = L + 0.012
    tracker = lambda ball_id: ex.Landing(
        pos_mm=np.array([0.0, 0.0, 830.0]),
        vel_mm_s=np.array([0.0, 0.0, -5500.0]), t_land_abs_s=cross,
        from_fit=True)
    x, L = _feed_run(sites, tracker=tracker,
                     contact_probe=lambda a, b: cross + 0.014)
    assert len(x.feed_reports) == 1
    r = x.feed_reports[0]
    assert r.contact_s == pytest.approx(0.014)
    assert r.seat_s == pytest.approx(L + 0.27 - cross)
    assert r.settle_s == pytest.approx(L + 0.27 - cross - 0.014)
    line = _rp.feed_line(r)
    assert line.startswith('feed ball 1 CAUGHT') and 'contact +14 ms' in line
    assert 'settle 244 ms' in line


def test_a_feed_report_carries_its_landing_error_from_the_announced_target(sites):
    """IDEA-21: the Feed's landing score is the Fit's landing minus the
    announced landing point (`landing_prior`); without a Fit there is none."""
    sch, L, _R, _t = _feed_catch_schedule(sites)
    prior = next(s.landing_prior for s in sch.skills
                 if s.landing_prior is not None)
    cross = L + 0.012
    tracker = lambda ball_id: ex.Landing(
        pos_mm=np.array([prior.pos_mm[0] + 6.0, prior.pos_mm[1] - 8.0, 830.0]),
        vel_mm_s=np.array([0.0, 0.0, -5500.0]), t_land_abs_s=cross,
        from_fit=True)
    x, _L = _feed_run(sites, tracker=tracker,
                      contact_probe=lambda a, b: cross + 0.014)
    err = x.feed_reports[0].landing_err_mm
    assert err == pytest.approx((6.0, -8.0))
    assert _rp.landing_score_mm(err) == pytest.approx(10.0)
    x, _L = _feed_run(sites, tracker=lambda ball_id: None,
                      contact_probe=lambda a, b: None)
    assert x.feed_reports[0].landing_err_mm is None


def test_a_feed_is_scored_against_the_point_its_thrower_was_aimed_at(sites):
    """TKT-66 (a): a Columns Feed's `landing_prior` is walked forward by
    `columns_feed_bb_bias_mm` for the Catch; the SCORE is measured against
    the raw announcement (`feed_score_target_xy_mm`), and the prior the
    Catch plans against is untouched. Unset, the prior's own point is the
    target (the plain `reload` Feed)."""
    sch, L, _R, _t = _feed_catch_schedule(sites)
    prior = next(s.landing_prior for s in sch.skills
                 if s.landing_prior is not None)
    prior_pos_before = np.array(prior.pos_mm, dtype=float)
    cross = L + 0.012
    # The Fit landed 6 mm / -8 mm from the prior's point.
    fit_xy = (prior.pos_mm[0] + 6.0, prior.pos_mm[1] - 8.0)
    tracker = lambda ball_id: ex.Landing(
        pos_mm=np.array([fit_xy[0], fit_xy[1], 830.0]),
        vel_mm_s=np.array([0.0, 0.0, -5500.0]), t_land_abs_s=cross,
        from_fit=True)
    # The thrower was aimed 29/25 mm back of the (bias-walked) prior.
    aim = (float(prior.pos_mm[0]) - 29.0, float(prior.pos_mm[1]) - 25.0)

    def set_aim(x):
        x.feed_score_target_xy_mm = aim
    x, _L = _feed_run(sites, tracker=tracker, on_executor=set_aim,
                      contact_probe=lambda a, b: cross + 0.014)
    err = x.feed_reports[0].landing_err_mm
    assert err == pytest.approx((fit_xy[0] - aim[0], fit_xy[1] - aim[1]))
    assert _rp.landing_score_mm(err) == pytest.approx(
        float(np.hypot(35.0, 17.0)))
    # Unset: scored against the prior itself, exactly as before.
    x, _L = _feed_run(sites, tracker=tracker,
                      contact_probe=lambda a, b: cross + 0.014)
    assert x.feed_reports[0].landing_err_mm == pytest.approx((6.0, -8.0))
    # Report-only: the prior the executor plans with is unchanged.
    assert np.array_equal(np.asarray(prior.pos_mm, dtype=float),
                          prior_pos_before)


def _flight_only_tracker(sites, fit_t_land_off_s):
    """Provider like skill_node._tracker: answers while the ball is IN_FLIGHT
    (until the scheduled landing + 0.2 s), None after the status flip."""
    _sch, L, _R, _t = _feed_catch_schedule(sites)
    clock = {'t': 0.0}
    cross = L + fit_t_land_off_s

    def tracker(ball_id):
        if clock['t'] > L + 0.2:
            return None
        return ex.Landing(
            pos_mm=np.array([0.0, 0.0, 830.0]),
            vel_mm_s=np.array([0.0, 0.0, -5500.0]), t_land_abs_s=cross,
            from_fit=True)
    return tracker, clock, cross


def test_feed_line_uses_the_in_flight_fit_after_the_provider_goes_quiet(sites):
    # (the 0.012 s offset is inside the 0.15 s EXTERNAL_LANDING_TIME_BAND_S band)
    tracker, clock, cross = _flight_only_tracker(sites, 0.012)
    x, L = _feed_run(sites, tracker=tracker,
                     contact_probe=lambda a, b: cross + 0.014,
                     on_tick=lambda t, _L: clock.update(t=t))
    # the live call at report time (L + 0.53 s) would have returned None
    assert tracker(1) is None
    r = x.feed_reports[0]
    assert r.seat_s == pytest.approx(L + 0.27 - cross)
    assert r.contact_s == pytest.approx(0.014)
    assert r.settle_s == pytest.approx(L + 0.27 - cross - 0.014)
    line = _rp.feed_line(r)
    assert 'arrival --' not in line and 'seat --' not in line
    assert 'contact --' not in line and 'settle --' not in line


def test_feed_line_still_rejects_a_stale_latched_fit(sites):
    # The report-time 0.3 s guard on a LATCHED value.  A fit 0.35 s off would
    # be refused upstream by the 0.15 s band and never latch, so the stale
    # latch is seeded directly on the pending catch after registration.
    tracker, clock, cross = _flight_only_tracker(sites, 0.012)
    holder = {}
    seeded = []

    def on_tick(t, L):
        clock.update(t=t)
        if t > L:
            for pend in holder['x']._pending_catches:
                pend.last_fit_landing = ex.Landing(
                    pos_mm=np.array([0.0, 0.0, 830.0]),
                    vel_mm_s=np.array([0.0, 0.0, -5500.0]),
                    t_land_abs_s=L + 0.35, from_fit=True)
                seeded.append(t)
    x, _L = _feed_run(sites, tracker=tracker,
                      contact_probe=lambda a, b: cross + 0.014,
                      on_tick=on_tick,
                      on_executor=lambda e: holder.update(x=e))
    assert seeded
    line = _rp.feed_line(x.feed_reports[0])
    assert 'arrival --' in line and 'seat --' in line
    assert 'contact --  settle --' in line


def test_a_feed_catch_with_no_fit_prints_dashes(sites):
    x, _L = _feed_run(sites, tracker=None, contact_probe=lambda a, b: 1.0)
    line = _rp.feed_line(x.feed_reports[0])
    assert 'arrival --' in line and 'seat --' in line
    assert 'contact --  settle --' in line


def _catch_t_land(sites, **kw):
    sch, L, _R, _t = _feed_catch_schedule(sites)
    inst = _FakeInstaller()
    x = ex.SkillExecutor(sch, inst, tracker=None, **kw)
    t = sch.skills[0].dispatch_s() - 0.01
    while t < L:
        x.tick(t)
        t += 0.02
    return [c[1].t_land_s for c in inst.calls if c[0] == sg.CATCH][0]


def test_the_catch_time_offset_shifts_the_dispatched_catch_exactly(sites):
    base = _catch_t_land(sites)
    assert _catch_t_land(sites, catch_time_offset_s=0.0) == base   # identical
    assert _catch_t_land(sites, catch_time_offset_s=0.020) == pytest.approx(
        base + 0.020, abs=1e-12)
    assert _catch_t_land(sites, catch_time_offset_s=-0.020) == pytest.approx(
        base - 0.020, abs=1e-12)


@pytest.mark.parametrize('offset_s', [0.020, -0.020, 0.0])
def test_a_catch_time_offset_run_writes_no_learner_row(sites, offset_s):
    """A shifted catch plan can miss for the OFFSET's sake; the throw learner
    must not be trained on that. Offset != 0: no Experience, reason on the
    OUTCOME line and the report. Offset 0: the row is written as before."""
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                        t_land_abs_s=t_land)
    experiences = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: land,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=experiences.append,
                         catch_time_offset_s=offset_s)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
    lines = []
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02
    outcome = [ln for ln in lines if 'OUTCOME' in ln][0]
    assert len(x.reports) == 1
    if offset_s == 0.0:
        assert len(experiences) == 1
        assert 'catch_time_offset' not in outcome and x.reports[0].row
    else:
        assert experiences == []
        assert 'no learner row: catch_time_offset in force' in outcome
        assert not x.reports[0].row
        assert 'catch_time_offset in force' in x.reports[0].no_row_reason


def _fault_row_run(sites, fault_after_release_s, *, kind='machine_fault',
                   with_obs=True):
    """BUG-76: one Throw, a fault flag that rises ``fault_after_release_s``
    after the release (None: never). Returns (executor, rows, OUTCOME line)."""
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                        t_land_abs_s=t_land)
    t_fault = (None if fault_after_release_s is None
               else ROS_T0 + fault_after_release_s)

    def obs(t):
        up = t_fault is not None and t >= t_fault
        return ex.Observations(
            mocap_fresh=True, hand_fresh=True, levelled=True,
            ball_evidence=ex.CAUGHT_EVIDENCE, in_trajectory_mode=True,
            machine_fault=up and kind == 'machine_fault',
            guard_latched=up and kind == 'guard_latched')

    rows = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: land,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=rows.append,
                         observations=obs if with_obs else None)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
    lines = []
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02
    outcome = [ln for ln in lines if 'OUTCOME' in ln]
    assert len(outcome) == 1 and len(x.reports) == 1
    return x, rows, outcome[0]


@pytest.mark.parametrize('kind', ['machine_fault', 'guard_latched'])
def test_a_fault_inside_the_settle_after_release_writes_no_memory_row(
        sites, kind):
    """BUG-76: the Throw may have been cut short by what faulted the Hand."""
    x, rows, outcome = _fault_row_run(sites, 0.1, kind=kind)
    assert rows == []
    rep = x.reports[0]
    assert not rep.row and 'fault was seen' in rep.no_row_reason
    assert 'no row: a fault was seen' in outcome
    assert rep.caught is True                  # the verdict is not rewritten


def test_a_fault_more_than_the_settle_after_release_keeps_the_row(sites):
    x, rows, outcome = _fault_row_run(
        sites, ex.MISSED_CATCH_FAULT_SETTLE_S + 0.1)
    assert len(rows) == 1 and x.reports[0].row
    assert 'no row' not in outcome


def test_no_fault_row_is_written_and_none_without_observations(sites):
    for kw in ({}, {'with_obs': False}):
        x, rows, outcome = _fault_row_run(sites, None, **kw)
        assert len(rows) == 1 and x.reports[0].row
        assert 'no row' not in outcome and 'caught=True' in outcome
    # a fault flag is ignored when no observations are wired
    x, rows, _o = _fault_row_run(sites, 0.1, with_obs=False)
    assert len(rows) == 1 and x._fault_seen_s is None


def test_a_fault_first_seen_after_a_fault_free_end_writes_no_memory_row(sites):
    """BUG-76: the Attempt ends WITHOUT a fault (mode change just after the
    release), then ``machine_fault`` rises at release + 0.1 s while the OUTCOME
    row is pending: the standalone read in ``tick`` latches it, no row."""
    p1, _p2 = sites
    t_land = ROS_T0 + FLIGHT_S
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    land = _fit_landing(pos_mm=p1.catch_site_mm(), vel_mm_s=LAND_VEL,
                        t_land_abs_s=t_land)

    def obs(t):
        return ex.Observations(
            mocap_fresh=True, hand_fresh=True, levelled=True,
            ball_evidence=ex.CAUGHT_EVIDENCE,
            in_trajectory_mode=t < ROS_T0 + 0.03,
            machine_fault=t >= ROS_T0 + 0.1, guard_latched=False)

    rows = []
    x = ex.SkillExecutor(sch, _FakeInstaller(), tracker=lambda b: land,
                         observer=lambda b, t: ex.CAUGHT_EVIDENCE,
                         on_experience=rows.append, observations=obs)
    t = sch.skills[0].dispatch_s() - 0.01
    t_end = t_land + ex.CAUGHT_WINDOW_S + 0.05
    while t < t_end:
        x.tick(t)
        t += 0.02
    assert rows == []
    assert x._fault_seen_s is not None
    assert x._fault_seen_s >= ROS_T0 + 0.1


# ---------------------------------------------------------------------------
# REST re-splice budget scales with the window (2026-10-31, goal 13)
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('window_s, solve_measured_s', [
    (1.5, 0.080), (3.2, 0.370), (6.5, 1.360)])
def test_the_rest_solve_budget_covers_the_measured_solve_at_three_windows(
        window_s, solve_measured_s):
    """Pins ``rest_solve_budget_s`` on the three offline probe points
    (``probe_rest_solve_time.py``: 1.5 s -> 80 ms, 3.2 s -> 290-370 ms, 6.5 s
    -> 1360 ms): the budget exceeds each measured solve, and a short REST keeps
    the standard 150 ms budget (no change to normal splices)."""
    b = ex.rest_solve_budget_s(window_s)
    assert b >= solve_measured_s
    if window_s <= 1.5:
        assert b == pytest.approx(ex.LEAD_S - ex.WIRE_READ_KNOTS * DT)
    else:
        assert b == pytest.approx(1.25 * 0.080 * (window_s / 1.5) ** 2)
    assert (ex.rest_solve_budget_s(3.2), ex.rest_solve_budget_s(6.5)) == (
        pytest.approx(0.4551, abs=1e-3), pytest.approx(1.8778, abs=1e-3))


def test_the_splice_lead_is_unchanged_for_throw_catch_and_short_rests(sites):
    p1, p2 = sites
    t = 100.0
    assert ex.splice_lead_s(sg.CATCH, _catch_terminal(p2, t + 5.0), t,
                            ex.LEAD_S) == ex.LEAD_S
    short = sg.RestTerminal(rest_site_mm=p1.rest_site_mm(), t_rest_s=t + 1.75)
    assert ex.splice_lead_s(sg.REST, short, t, ex.LEAD_S) == ex.LEAD_S


@pytest.mark.parametrize('window_s', [1.5, 3.2, 6.5])
def test_a_rest_splice_lead_clears_the_modelled_solve_plus_the_wire_read(
        sites, window_s):
    p1, _p2 = sites
    t = 100.0
    term = sg.RestTerminal(rest_site_mm=p1.rest_site_mm(),
                           t_rest_s=t + ex.LEAD_S + window_s)
    lead = ex.splice_lead_s(sg.REST, term, t, ex.LEAD_S)
    assert lead >= ex.rest_solve_budget_s(window_s) + ex.WIRE_READ_KNOTS * DT \
        - 1e-9
    assert lead >= ex.LEAD_S
    assert lead / DT == pytest.approx(round(lead / DT))      # whole knots


def test_goal_13_rest_resplice_with_a_323_ms_solve_is_no_longer_too_late(
        limits, geom, sites):
    """Goal 13 (2026-10-31 482.385): a 6.5 s REST re-spliced on the throw
    announcement, solve 323 ms, wire at knot 49 (1.170 s of plan emitted,
    dispatch 0.847 s into the plan).  The fixed 158 ms budget put k_s at 40 <=
    k_wire 49: SPLICE_TOO_LATE.  The window-scaled lead puts k_s past the wire."""
    p1, _p2 = sites
    t0 = 1000.0
    record, res, _ = ex.install_segment(
        None, _rest_state(p1.rest_site_mm()), sg.REST,
        sg.RestTerminal(rest_site_mm=p1.rest_site_mm(), t_rest_s=t0 + 6.5),
        t0, limits=limits, geom=geom)
    assert res.accepted, res.message
    t_now = record.t0_s + 0.847
    t_inst = record.t0_s + 1.170
    term = sg.RestTerminal(rest_site_mm=p1.rest_site_mm(),
                           t_rest_s=record.t0_s + 6.5)
    k_wire = int(np.floor((t_inst - record.t0_s) / DT)) + ex.WIRE_READ_KNOTS
    old_ks = int(np.ceil((t_now - record.t0_s + ex.LEAD_S) / DT - 1e-9))
    assert old_ks <= k_wire                       # the old rule: refused
    k_s, _post = ex.splice_knot_for(record, sg.REST, term, t_now, ex.LEAD_S)
    assert k_s > k_wire + 10
    new, res2, _seg = ex.install_segment(
        record, None, sg.REST, term, t_now, limits=limits, geom=geom,
        t_install_s=t_inst)
    assert res2.code != ex.SPLICE_TOO_LATE, res2.message
    assert res2.splice_k == k_s or not res2.accepted


# ---------------------------------------------------------------------------
# BUG-95 (2026-11-16): the fresh decision and the splice knot read ONE lead.
# A long REST dispatched with the running record ending between the bare
# LEAD_S and its window-scaled splice lead used to splice at the record's
# CLAMPED last knot on a budget of `end_s - t_now - 75 ms`; reachable live by
# the Feed's PRE-TILT REST onto a >= ~2.2 s bridge REST when Ball Butler's
# announcement lands in the bridge's last 0.2-2.0 s
# (logbook/2026-11-16-bug-95-rest-band-installs-fresh-at-the-records-end.md).
# ---------------------------------------------------------------------------

def _bug95_band(limits, geom, sites, left_s=0.40, window_s=3.2, t0=1000.0):
    """A 3.2 s REST record from ``t0``, ``t_now`` ``left_s`` before its end,
    and a ``window_s`` REST terminal from ``t_now`` (to the other Site).  An
    off-grid ``t0`` stands in for a running record that was itself an at-rest
    REBASED fresh REST (its origin ``t_inst + 75 ms`` is not on the grid)."""
    p1, p2 = sites
    record, res, _ = ex.install_segment(
        None, _rest_state(p1.rest_site_mm()), sg.REST,
        sg.RestTerminal(rest_site_mm=p1.rest_site_mm(), t_rest_s=t0 + 3.2),
        t0, limits=limits, geom=geom)
    assert res.accepted, res.message
    t_now = record.end_s - left_s
    term = sg.RestTerminal(rest_site_mm=p2.rest_site_mm(),
                           t_rest_s=t_now + window_s)
    # In the band: the bare lead says splice, the splice lead overruns the
    # record's end (the old knot clamped onto the record's last knot).
    assert t_now + ex.LEAD_S < record.end_s
    assert t_now + ex.splice_lead_s(sg.REST, term, t_now, ex.LEAD_S) \
        >= record.end_s
    return record, term, t_now


def test_a_long_rest_in_the_band_is_fresh_from_the_records_end(
        limits, geom, sites):
    """Fast solve: fresh, origin AT the record's end (never earlier: no
    pre-emption of the running record), seeded from its terminal rest --
    the clamped splice's own origin and seed."""
    record, term, t_now = _bug95_band(limits, geom, sites)
    assert ex.install_is_fresh(record, sg.REST, term, t_now, ex.LEAD_S)
    new, res, seg = ex.install_segment(
        record, None, sg.REST, term, t_now, limits=limits, geom=geom,
        t_install_s=t_now + 0.05)
    assert res.accepted, res.message
    assert res.splice_k == 0
    assert new.t0_s == pytest.approx(record.end_s, abs=1e-12)
    np.testing.assert_allclose(seg.plan.pose[0], record.plan.pose[-1],
                               atol=1e-9)
    assert float(seg.plan.hand_rev[0]) == pytest.approx(
        float(record.plan.hand_rev[-1]), abs=1e-9)


def test_a_slow_solve_of_a_band_rest_rebases_instead_of_splice_too_late(
        limits, geom, sites):
    """The solve outruns ``end_s - t_now - 75 ms`` (the clamped splice's
    budget, 325 ms here): before BUG-95 SPLICE_TOO_LATE ended the Attempt;
    now the REST REBASES (exact-rest seed: the same motion later), and its
    origin is still never before the record's end."""
    record, term, t_now = _bug95_band(limits, geom, sites)
    # a 490 ms solve at 3/3; the 3/3 instant less WIRE_EXTRA_KNOTS*dt
    # keeps the slide at 7 knots (the slide is floor(past/dt) + WIRE + 1 and
    # WIRE_READ_KNOTS grows by the same knots, from the emit lead or from C)
    t_inst = record.end_s + 0.09 - WIRE_EXTRA_KNOTS * DT
    new, res, _seg = ex.install_segment(
        record, None, sg.REST, term, t_now, limits=limits, geom=geom,
        t_install_s=t_inst)
    assert res.code != ex.SPLICE_TOO_LATE, res.message
    assert res.accepted, res.message
    assert 'REBASED' in res.message and 'from rest' in res.message
    assert 'band REST' in res.message
    assert new.t0_s >= t_inst + ex.WIRE_READ_KNOTS * DT - 1e-9
    assert new.t0_s > record.end_s
    # 7 knots: the fewest whole knots that put knot 0 ahead of the wire
    # (floor(0.09 / dt) + WIRE_READ_KNOTS + 1), on the grid.
    assert new.t0_s - record.end_s == pytest.approx(7 * DT, abs=1e-9)


def _bug95_slide(limits, geom, sites, t_inst_past_end_s):
    """Install the band REST of :func:`_bug95_band` with the solve ending
    ``t_inst_past_end_s`` after the running record's (on-grid) end."""
    record, term, t_now = _bug95_band(limits, geom, sites)
    new, res, _seg = ex.install_segment(
        record, None, sg.REST, term, t_now, limits=limits, geom=geom,
        t_install_s=record.end_s + t_inst_past_end_s)
    return record, new, res


@pytest.mark.parametrize('past_end_s, knots', [
    (-0.351, 0), (-0.076, 0), (-0.074, 1), (-0.010, 3), (0.0, 4),
    (0.124, 8)])
def test_a_band_rest_slides_by_the_fewest_whole_knots_that_keep_knot_0_ahead(
        limits, geom, sites, past_end_s, knots):
    """BUG-95: the band REST takes the splice's own wire test with
    ``k_s = 0`` on its anchor (the record's end E). Accepted at E while knot 0
    is still ahead of the wire (``t_inst < E - 75 ms``, exactly the solves the
    old clamped splice accepted); past that it slides ``floor((t_inst -
    E)/dt) + WIRE_READ_KNOTS + 1`` whole knots, so no knot of the plan is ever
    behind the wire and the origin stays on the grid."""
    # `past_end_s` and `knots` are the 3/3 boundary pairs: the slide is
    # floor(past/dt) + WIRE_READ_KNOTS + 1, and WIRE_READ_KNOTS grows by
    # WIRE_EXTRA_KNOTS (emit lead or committed depth), so shifting the solve's end
    # EARLIER by the same knots keeps every pair on its boundary at any lead and
    # depth.  Worked at C=4: past 0.0 -> slide 0 + 4 + 1 = 5 knots, not 4 (at 4 knots
    # the wire's newest knot would be floor(-4) + 4 = 0, i.e. knot 0 behind it).
    past_end_s = past_end_s - WIRE_EXTRA_KNOTS * DT
    record, new, res = _bug95_slide(limits, geom, sites, past_end_s)
    assert res.accepted, res.message
    assert new.t0_s - record.end_s == pytest.approx(knots * DT, abs=1e-9)
    t_inst = record.end_s + past_end_s
    k_wire = int(np.floor((t_inst - new.t0_s) / DT)) + ex.WIRE_READ_KNOTS
    assert k_wire < 0, (past_end_s, k_wire)


def test_the_band_rest_slide_cap_is_eight_knots():
    """TKT-76 option 1: 0.200 s, in knots of the emitter's 25 ms grid."""
    assert ex.BAND_REST_SLIDE_CAP_KNOTS == 8
    assert ex.BAND_REST_SLIDE_CAP_KNOTS * DT == pytest.approx(0.200)


def test_a_band_rest_rebased_exactly_to_the_slide_cap_is_accepted(
        limits, geom, sites):
    """BUG-95 cap boundary, accepted side: a solve ending 120 ms past the
    record's end REBASES to end + 8 knots, exactly
    the cap (``floor(0.120/dt) + WIRE_READ_KNOTS + 1`` = 8) -- installed, on
    the grid, the same motion later."""
    record, new, res = _bug95_slide(limits, geom, sites,
                                     0.120 - WIRE_EXTRA_KNOTS * DT)
    assert res.accepted, res.message
    assert 'REBASED +0.200 s' in res.message, res.message
    assert new.t0_s - record.end_s == pytest.approx(
        ex.BAND_REST_SLIDE_CAP_KNOTS * DT, abs=1e-9)
    assert ex.band_rest_slide_refusal(ex.BAND_REST_SLIDE_CAP_KNOTS) is None


def test_a_band_rest_one_knot_past_the_slide_cap_is_refused_splice_too_late(
        limits, geom, sites):
    """BUG-95 cap boundary, refused side (fails if the cap is removed): a
    solve ending 140 ms past the record's end would REBASE to end + 9 knots,
    one knot over the cap, and is refused SPLICE_TOO_LATE -- the code the
    pre-BUG-95 clamped splice gave for this solve -- with the record kept."""
    record, new, res = _bug95_slide(limits, geom, sites,
                                     0.140 - WIRE_EXTRA_KNOTS * DT)
    assert not res.accepted
    assert res.code == ex.SPLICE_TOO_LATE, res.message
    assert 'slide cap' in res.message
    assert new is record
    code, _msg = ex.band_rest_slide_refusal(ex.BAND_REST_SLIDE_CAP_KNOTS + 1)
    assert code == ex.SPLICE_TOO_LATE


def test_a_non_band_fresh_rest_rebase_is_not_capped(limits, geom, sites):
    """The cap is the band REST's alone: a fresh REST with no running record
    REBASED +0.475 s (a 400 ms solve) installs as before (I-PLAN-12)."""
    p1, p2 = sites
    t_now = 2000.0
    new, res, _ = ex.install_segment(
        None, _rest_state(p1.rest_site_mm()), sg.REST,
        sg.RestTerminal(rest_site_mm=p2.rest_site_mm(), t_rest_s=t_now + 3.2),
        t_now, limits=limits, geom=geom, t_install_s=t_now + 0.400)
    assert res.accepted, res.message
    # 0.475 s at emit lead 0: the 400 ms solve + the wire read (WIRE_READ_KNOTS*dt)
    assert new.t0_s - t_now == pytest.approx(
        0.400 + ex.WIRE_READ_KNOTS * DT, abs=1e-9)
    assert 'band REST' not in res.message


def _on_grid(t):
    k = t / DT
    return abs(k - round(k)) < 1e-6


def test_a_band_rest_starts_on_the_knot_grid_after_an_off_grid_record(
        limits, geom, sites):
    """BUG-95 (d): the running record was an at-rest REBASED fresh REST, so
    its origin and end are off the emitter's 25 ms grid. The band REST's
    origin is rounded UP onto the grid (never before the record's end, under
    one knot after it), and a REBASE of it stays on the grid too."""
    t0 = 1000.0 + 0.0123
    assert not _on_grid(t0)
    record, term, t_now = _bug95_band(limits, geom, sites, t0=t0)
    assert not _on_grid(record.end_s)
    new, res, _ = ex.install_segment(
        record, None, sg.REST, term, t_now, limits=limits, geom=geom,
        t_install_s=t_now + 0.05)
    assert res.accepted, res.message
    assert _on_grid(new.t0_s), new.t0_s
    assert record.end_s <= new.t0_s < record.end_s + DT
    new2, res2, _ = ex.install_segment(
        record, None, sg.REST, term, t_now, limits=limits, geom=geom,
        t_install_s=record.end_s + 0.10)
    assert res2.accepted and 'REBASED' in res2.message, res2.message
    assert _on_grid(new2.t0_s), new2.t0_s


def test_a_malformed_rest_terminal_in_the_fresh_decision_is_unreachable(
        limits, geom, sites):
    """BUG-95 audit (b): ``install_is_fresh`` reads the REST terminal's
    instant (``splice_lead_s`` -> ``float(t_rest_s)``), so an instant that is
    not a number raises ``ValueError`` THERE, before any planning; inside the
    ``try`` it is the UNREACHABLE refusal, never an exception out of the
    install or the check.  (A NaN does not reach this path: ``splice_lead_s``
    absorbs it through ``max``/``min``, and the planner refuses it later.)"""
    record, term, t_now = _bug95_band(limits, geom, sites)
    # The constructor validates the instant, so corrupt a valid terminal in
    # place (a terminal mangled after construction).
    bad = sg.RestTerminal(rest_site_mm=term.rest_site_mm,
                          t_rest_s=term.t_rest_s)
    object.__setattr__(bad, 't_rest_s', 'not-a-time')
    with pytest.raises(ValueError):
        ex.install_is_fresh(record, sg.REST, bad, t_now, ex.LEAD_S)
    new, res, seg = ex.install_segment(
        record, None, sg.REST, bad, t_now, limits=limits, geom=geom)
    assert not res.accepted and res.code == ex.UNREACHABLE, res.message
    assert new is record and seg is None
    chk = ex.check_segment(record, None, sg.REST, bad, t_now,
                           limits=limits, geom=geom)
    assert not chk.planned and chk.code == ex.UNREACHABLE, chk.message


def test_check_segment_reads_the_same_fresh_decision_in_the_band(
        limits, geom, sites):
    record, term, t_now = _bug95_band(limits, geom, sites)
    chk = ex.check_segment(record, None, sg.REST, term, t_now,
                           limits=limits, geom=geom)
    assert chk.planned, chk.message
    assert 'from a fresh origin' in chk.message


@pytest.mark.parametrize('kind', [sg.REST, sg.CATCH])
def test_a_splice_never_clamps_onto_the_records_last_knot(sites, kind):
    """The invariant BUG-95 closes, swept over dispatch instants: whenever
    :func:`install_is_fresh` says splice, the knot :func:`splice_knot_for`
    places is never before ``t_now + splice_lead_s`` -- the solve keeps the
    whole budget its lead reserves (no clamp onto the record's last knot)."""
    p1, p2 = sites
    n = 129                                         # a 3.2 s record
    plan = types.SimpleNamespace(total_duration=(n - 1) * DT, dt=DT)
    meta = types.SimpleNamespace(dt=DT, n_knots=n, releases=())
    record = ex.PlanRecord(plan=plan, meta=meta, t0_s=1000.0)
    for left in np.arange(0.0, 1.2, 0.005):
        t_now = record.end_s - float(left)
        if kind == sg.REST:
            term = sg.RestTerminal(rest_site_mm=p2.rest_site_mm(),
                                   t_rest_s=t_now + 6.5)
        else:
            term = _catch_terminal(p2, t_now + 1.0)
        if ex.install_is_fresh(record, kind, term, t_now, ex.LEAD_S):
            continue
        k_s, _post = ex.splice_knot_for(record, kind, term, t_now, ex.LEAD_S)
        lead = ex.splice_lead_s(kind, term, t_now, ex.LEAD_S)
        assert record.t0_s + k_s * DT >= t_now + lead - 1e-9, (left, k_s)


# ---------------------------------------------------------------------------
# BUG-67 (owner option 4 of TKT-38): a goal that ends on a Stop books its
# FINAL Catch as unverifiable when the cup reads EMPTY over a live window.
#
# These tests drive a REAL ``sc.compile_columns`` schedule. The first version
# of this change used a hand-built fixture whose last skill was the final
# CATCH; a real compile ends ``CATCH (carrying the Stop), CATCH, REST`` and the
# predicate "the last skill" never fired on it. Do not copy a fixture that has
# no closing REST.
# ---------------------------------------------------------------------------

def _is_final_stop_catch(schedule, idx):
    """The executor's predicate, called without building an executor."""
    host = types.SimpleNamespace(schedule=schedule)
    return ex.SkillExecutor._ends_on_stop_final_catch(
        host, idx, schedule.skills[idx])


def _real_columns(n_throws=6):
    return sc.compile_columns(
        sc.Pattern(sites=si.columns_sites(R5_SEPARATION_MM),
                   apex_m=R5_APEX_M, dwell_s=R5_DWELL_S,
                   n_throws=n_throws), T0_ABS)


@pytest.mark.parametrize('n_throws', [6, 20])
def test_the_final_stop_catch_predicate_is_true_for_the_last_catch_only(
        n_throws):
    sched = _real_columns(n_throws)
    assert sc.schedule_has_shadow_landing(sched)
    assert sched.skills[-1].kind == sg.REST        # the real tail has a REST
    catches = [i for i, sk in enumerate(sched.skills) if sk.kind == sg.CATCH]
    assert sched.skills[catches[-2]].then_throw is not None   # carries the Stop
    hits = [i for i in range(len(sched.skills))
            if _is_final_stop_catch(sched, i)]
    assert hits == [catches[-1]]


def test_the_predicate_is_false_where_no_stop_ends_the_goal():
    s = si.columns_sites(R5_SEPARATION_MM)
    one = sc.compile_one_ball(sc.OneBallPattern(
        sites=(s[0],), apex_m=R5_APEX_M, dwell_s=R5_DWELL_S, n_throws=5),
        T0_ABS)
    oval = sc.compile_one_ball(sc.OneBallPattern(
        sites=s, apex_m=R5_APEX_M, dwell_s=R5_DWELL_S, n_throws=5,
        roles='fixed'), T0_ABS)
    single = sc.compile_columns(sc.Pattern(
        sites=s, apex_m=R5_APEX_M, dwell_s=R5_DWELL_S, n_throws=1), T0_ABS)
    phantom = sc.compile_columns(sc.Pattern(
        sites=s, apex_m=R5_APEX_M, dwell_s=R5_DWELL_S, n_throws=3,
        phantom_balls=(1,)), T0_ABS)
    for sched in (one, oval, single, phantom):
        assert not any(_is_final_stop_catch(sched, i)
                       for i in range(len(sched.skills)))


def _run_real_goal(sched, limits, geom, seat_window, observer,
                   t_after_last_landing=2.5, on_experience=None):
    """Tick ``sched`` through the real install chain, returning
    ``(executor, lines, dispatched_when_unverifiable_logged)``."""
    sites_ = tuple(sk.site for sk in sched.skills[:2])
    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = {}
    for sk in sched.skills:
        if sk.kind == sg.CATCH:
            landings.setdefault(sk.ball_id, []).append(_fit_landing(
                pos_mm=sk.site.catch_site_mm(), vel_mm_s=arrival.copy(),
                t_land_abs_s=float(sk.t_abs_s)))
    clock = {'t': T0_ABS - 1.0}

    def tracker(ball_id):
        for land in landings.get(ball_id, ()):
            if land.t_land_abs_s > clock['t'] - 0.05:
                return land
        return None

    state = {'record': None}

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = (_rest_state(sched.skills[0].site.rest_site_mm())
                if rec is None else None)
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        state['record'] = new_rec
        return res

    execu = ex.SkillExecutor(sched, installer, tracker=tracker,
                             observer=observer, observations=lambda t: _obs(),
                             on_experience=on_experience or (lambda e: None),
                             seat_window=seat_window)
    last_land = max(sk.t_abs_s for sk in sched.skills if sk.kind == sg.CATCH)
    lines, at_verdict = [], []
    t = clock['t']
    while t < last_land + t_after_last_landing:
        clock['t'] = t
        new = execu.tick(t)
        lines.extend(new)
        if any('CATCH-EVIDENCE-UNVERIFIABLE' in ln for ln in new):
            at_verdict.append(set(execu.dispatched))
        t += DT / 10.0
    return execu, lines, at_verdict


def _windows(empty_landings, seated_n=5):
    """A ``seat_window`` that is LIVE and never SEATED over the windows that
    contain one of ``empty_landings`` and LIVE with ``seated_n`` SEATED
    samples everywhere else."""
    def seat_window(t0, t1):
        n = int(round((t1 - t0) * 100))
        if any(t0 < lnd < t1 for lnd in empty_landings):
            return ex.SeatWindow(n_valid=n, n_seated=0, max_gap_s=0.01)
        return ex.SeatWindow(n_valid=n, n_seated=seated_n, max_gap_s=0.01,
                             t_first_seated_s=t0 + 0.05)
    return seat_window


def _seated_but(t_empty_from):
    """Per-tick possession: SEATED, except EMPTY from ``t_empty_from`` on and
    for 0.45 s after every release (so each release confirms)."""
    def observer(ball_id, t):
        return bp.EVIDENCE_EMPTY if t >= t_empty_from else ex.CAUGHT_EVIDENCE
    return observer


def test_a_real_columns_goal_ends_unverifiable_not_missed(limits_r5, geom):
    sched = _real_columns(6)
    L = float(sched.skills[-2].t_abs_s)
    rest_idx = len(sched.skills) - 1
    x, lines, at_verdict = _run_real_goal(
        sched, limits_r5, geom, _windows([L]), _seated_but(L - 0.3))
    text = '\n'.join(lines)
    assert x.end_code == '' and not x.attempt_ended, x.end_code
    assert ex.MISSED_CATCH not in text and 'MISSED-BALL' not in text
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' in text
    assert x.final_catch_unverifiable == len(sched.skills) - 2
    # The closing REST was already installed before the verdict (its
    # dispatch_s is landing + 0.125 s, the verdict landing + 0.53 s) and is
    # dispatched either way: this end moves nothing.
    assert at_verdict and rest_idx in at_verdict[0]
    assert rest_idx in x.dispatched and x.done
    final = [r for r in x.reports if r.unverified]
    assert len(final) == 1 and final[0].caught is None
    assert _rp.summarise(x.reports)[0] == sum(
        1 for r in x.reports if not r.stop and not r.unverified)


def _empty_then_seated_after(t_empty_from, t_seated_from):
    """EMPTY from ``t_empty_from``, SEATED again from ``t_seated_from`` (the
    Stop's own seat, after the final Catch's verdict)."""
    def observer(ball_id, t):
        if t_empty_from <= t < t_seated_from:
            return bp.EVIDENCE_EMPTY
        return ex.CAUGHT_EVIDENCE
    return observer


def test_a_seat_after_the_unverifiable_verdict_does_not_turn_the_row_caught(
        limits_r5, geom):
    """BUG-67 fix 1 (the 2026-11-04 shape): the Stop's own seat lands inside
    the final row's window AFTER the verdict. The booked row stays
    unverifiable (`caught` None, uncounted) and no Experience is caught."""
    sched = _real_columns(6)
    L = float(sched.skills[-2].t_abs_s)
    exps = []
    x, lines, _v = _run_real_goal(
        sched, limits_r5, geom, _windows([L]),
        _empty_then_seated_after(L - 0.3, L + 0.56),
        on_experience=exps.append)
    text = '\n'.join(lines)
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' in text
    final = [r for r in x.reports if r.unverified]
    assert len(final) == 1 and final[0].caught is None
    assert _rp.summarise(x.reports)[0] == sum(
        1 for r in x.reports if not r.stop and not r.unverified)
    assert 'caught=unverifiable' in text
    # The last Experience written is the final flight's: never caught=True.
    assert exps and exps[-1].caught is False


def test_a_final_catch_after_an_unrelated_end_is_not_booked_unverifiable(
        limits_r5, geom, monkeypatch):
    """BUG-67 fix 2: the rule runs only when no other END has fired. An END
    (here LANE_REFUSED, forced just before the final Catch's verdict) leaves
    the Catch on the path it took before the rule: not booked, no flag."""
    sched = _real_columns(6)
    L = float(sched.skills[-2].t_abs_s)
    orig_tick = ex.SkillExecutor.tick

    def tick(self, t):
        if t >= L + 0.3 and not self.attempt_ended:
            self.attempt_ended = True
            self.end_code = ex.LANE_REFUSED
            self.end_message = 'forced'
        return orig_tick(self, t)

    monkeypatch.setattr(ex.SkillExecutor, 'tick', tick)
    x, lines, _v = _run_real_goal(
        sched, limits_r5, geom, _windows([L]), _seated_but(L - 0.3))
    text = '\n'.join(lines)
    # Pre-rule path: the forced END stays LANE_REFUSED (not MISSED_CATCH, not
    # a clean goal), the final Catch is dropped, never booked.
    assert x.end_code == ex.LANE_REFUSED and x.attempt_ended
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' not in text
    assert x.final_catch_unverifiable is None
    assert all(not r.unverified for r in x.reports)
    assert _rp.record_counts(x.reports, x.end_code) == _rp.summarise(
        x.reports)


def _turned_columns(angle_deg=30.0, n_throws=6):
    return sc.compile_columns(
        sc.Pattern(sites=si.columns_sites(R5_SEPARATION_MM, angle_deg),
                   apex_m=R5_APEX_M, dwell_s=R5_DWELL_S,
                   n_throws=n_throws), T0_ABS)


def test_a_turned_columns_tail_books_the_same_final_catch(limits_r5, geom):
    """TKT-44: a `columns_sites` pair ROTATED about +z (30 deg) reaches the
    same predicate hit and the same unverifiable booking as the straight
    pair. This rotates the Sites only; it asserts no tilt (the tilted tail is
    the next test)."""
    straight, turned = _real_columns(6), _turned_columns()
    # The rotation really moves the final skills' sites (not the straight ones).
    assert (turned.skills[-2].site.catch_site_mm()
            != straight.skills[-2].site.catch_site_mm()).any()
    cs = [i for i, sk in enumerate(turned.skills) if sk.kind == sg.CATCH]
    assert [i for i in range(len(turned.skills))
            if _is_final_stop_catch(turned, i)] == [cs[-1]]
    L = float(turned.skills[-2].t_abs_s)
    x, lines, _v = _run_real_goal(
        turned, limits_r5, geom, _windows([L]), _seated_but(L - 0.3))
    text = '\n'.join(lines)
    assert x.end_code == '' and not x.attempt_ended, x.end_code
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' in text
    assert ex.MISSED_CATCH not in text
    assert x.final_catch_unverifiable == len(turned.skills) - 2
    final = [r for r in x.reports if r.unverified]
    assert len(final) == 1 and final[0].caught is None
    assert (_rp.record_counts(x.reports, 'COMPLETED')[0]
            == _rp.summarise(x.reports)[0] + 1)


def test_a_tilted_columns_tail_books_the_same_final_catch(limits_r5, geom):
    """TKT-44: a real Columns tail with a non-zero tilt really on the final
    CATCH (`receive_tilt`) and the closing REST (`rest_tilt`) books exactly as
    the untilted `test_a_real_columns_goal_ends_unverifiable_not_missed`:
    `_ends_on_stop_final_catch` reads no tilt. The tilt is small on purpose:
    `hold_tilt` on this Catch is refused (CATCH_AXIS, it follows a release)
    and 0.06/-0.04 rad `receive_tilt` is refused (LIMIT_VEL 357.6 > 350)."""
    base = _real_columns(6)
    cat_idx, rest_idx = len(base.skills) - 2, len(base.skills) - 1
    assert base.skills[cat_idx].kind == sg.CATCH
    assert base.skills[rest_idx].kind == sg.REST
    assert base.skills[cat_idx].receive_tilt is None
    assert base.skills[rest_idx].rest_tilt is None
    skills = list(base.skills)
    skills[cat_idx] = dataclasses.replace(
        skills[cat_idx], receive_tilt=(0.02, -0.01))
    skills[rest_idx] = dataclasses.replace(
        skills[rest_idx], rest_tilt=(0.02, -0.01))
    sched = dataclasses.replace(base, skills=tuple(skills))
    # The tilt really is on those two skills (and only there).
    assert sched.skills[cat_idx].receive_tilt == (0.02, -0.01)
    assert sched.skills[rest_idx].rest_tilt == (0.02, -0.01)
    assert [i for i, sk in enumerate(sched.skills)
            if sk.receive_tilt is not None or sk.rest_tilt is not None] == [
                cat_idx, rest_idx]
    assert _is_final_stop_catch(sched, cat_idx)
    L = float(sched.skills[-2].t_abs_s)
    x, lines, _v = _run_real_goal(
        sched, limits_r5, geom, _windows([L]), _seated_but(L - 0.3))
    text = '\n'.join(lines)
    assert x.end_code == '' and not x.attempt_ended, x.end_code
    assert ex.MISSED_CATCH not in text and 'MISSED-BALL' not in text
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' in text
    assert x.final_catch_unverifiable == cat_idx
    final = [r for r in x.reports if r.unverified]
    assert len(final) == 1 and final[0].caught is None


def test_a_real_columns_goal_with_a_seated_final_window_is_the_normal_veto(
        limits_r5, geom):
    sched = _real_columns(6)
    L = float(sched.skills[-2].t_abs_s)
    x, lines, _v = _run_real_goal(
        sched, limits_r5, geom, _windows([]), _seated_but(L - 0.3))
    text = '\n'.join(lines)
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' not in text
    assert x.final_catch_unverifiable is None and x.end_code == ''
    assert all(not r.unverified for r in x.reports)


def test_a_non_final_catch_of_a_real_columns_goal_is_still_a_miss(
        limits_r5, geom):
    sched = _real_columns(6)
    catches = [i for i, sk in enumerate(sched.skills) if sk.kind == sg.CATCH]
    non_final = catches[-4]                      # a plain-window catch mid-run
    L_mid = float(sched.skills[non_final].t_abs_s)
    x, lines, _v = _run_real_goal(
        sched, limits_r5, geom, _windows([L_mid]), _seated_but(1e18))
    text = '\n'.join(lines)
    assert x.end_code == ex.MISSED_CATCH, text
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' not in text
    assert x.final_catch_unverifiable is None


def test_a_real_one_ball_goal_final_catch_is_still_a_miss(limits_r5, geom):
    s = si.columns_sites(R5_SEPARATION_MM)
    sched = sc.compile_one_ball(sc.OneBallPattern(
        sites=(s[0],), apex_m=R5_APEX_M, dwell_s=R5_DWELL_S, n_throws=4),
        T0_ABS)
    L = float(max(sk.t_abs_s for sk in sched.skills if sk.kind == sg.CATCH))
    x, lines, _v = _run_real_goal(
        sched, limits_r5, geom, _windows([L]), _seated_but(L - 0.3))
    text = '\n'.join(lines)
    assert x.end_code == ex.MISSED_CATCH, text
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' not in text
    assert x.final_catch_unverifiable is None


def test_a_real_columns_final_window_that_is_not_live_abstains_as_before(
        limits_r5, geom):
    sched = _real_columns(6)
    L = float(sched.skills[-2].t_abs_s)

    def gappy(t0, t1):
        n = int(round((t1 - t0) * 100))
        if t0 < L < t1:
            return ex.SeatWindow(n_valid=n, n_seated=0, max_gap_s=0.2)
        return ex.SeatWindow(n_valid=n, n_seated=5, max_gap_s=0.01,
                             t_first_seated_s=t0 + 0.05)
    x, lines, _v = _run_real_goal(
        sched, limits_r5, geom, gappy, _seated_but(L - 0.3))
    text = '\n'.join(lines)
    assert 'window NOT LIVE' in text
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' not in text
    assert x.final_catch_unverifiable is None and x.end_code == ''


# ── BUG-183 / BUG-204: a lost Catch gets ONE verdict, on the right Catch ───
#
# 2026-12-10 18:06:32 (launch_2026-12-10_1.log L1476-1481, bag 17-47-13): Ball
# 1's Catch lost its Ball; its window held 47 telemetry messages of ~60 (NOT
# LIVE on the 100 Hz count) but 27 of 30 Cup-sensor reads, max read gap 40 ms,
# every one EMPTY.  No verdict; the next Catch of Ball 1 carried an empty Throw
# and the END named it.  2026-12-09: a second LIVE verdict on the same lost
# Ball overwrote the end line with the later Catch (BUG-204).

def _bug183_case(empty_kind, seated_n_at_lost=0):
    """``(sched, k, ball, seat_window)``: a real 20-Throw Columns goal whose
    mid Catch ``k`` (and, for ``empty_kind`` 'lost_*', every later Catch of
    the same Ball) sees the windows below; every other window is LIVE with
    5 SEATED samples."""
    sched = _real_columns(20)
    catches = [i for i, sk in enumerate(sched.skills) if sk.kind == sg.CATCH]
    k = catches[8]
    ball = sched.skills[k].ball_id
    later = [float(sched.skills[i].t_abs_s) for i in catches
             if i >= k and sched.skills[i].ball_id == ball]
    first = float(sched.skills[k].t_abs_s)

    def seat_window(t0, t1):
        span = t1 - t0
        n = int(round(span * 100))
        hit_first = t0 < first < t1
        hit_later = any(t0 < lnd < t1 for lnd in later)
        if empty_kind == 'lost_reads_live' and hit_later:
            # NOT LIVE on messages (78 %), LIVE on the sensor's reads.
            return ex.SeatWindow(
                n_valid=int(0.78 * n), n_seated=0, max_gap_s=0.047,
                n_reads=int(round(0.9 * 50 * span)), max_read_gap_s=0.04)
        if empty_kind == 'lost_messages_live' and hit_later:
            return ex.SeatWindow(n_valid=n, n_seated=0, max_gap_s=0.01)
        if empty_kind == 'lost_first_blind' and hit_later:
            if hit_first:          # two lost polls in a row: still abstains
                return ex.SeatWindow(
                    n_valid=int(0.78 * n), n_seated=0, max_gap_s=0.047,
                    n_reads=int(round(0.9 * 50 * span)), max_read_gap_s=0.06)
            return ex.SeatWindow(n_valid=n, n_seated=0, max_gap_s=0.01)
        if empty_kind == 'held_not_live' and hit_first:
            return ex.SeatWindow(
                n_valid=int(0.78 * n), n_seated=seated_n_at_lost,
                max_gap_s=0.047, n_reads=int(round(0.9 * 50 * span)),
                max_read_gap_s=0.06 if seated_n_at_lost == 0 else 0.04,
                t_first_seated_s=(t0 + 0.2) if seated_n_at_lost else None)
        return ex.SeatWindow(n_valid=n, n_seated=5, max_gap_s=0.01,
                             t_first_seated_s=t0 + 0.05)
    return sched, k, ball, seat_window


def _one_verdict_naming(x, lines, sched, k, ball):
    text = '\n'.join(lines)
    assert x.end_code == ex.MISSED_CATCH, text
    assert x.end_kind == sg.CATCH
    assert '(skill %d) produced no ball' % k in x.end_message, x.end_message
    ends = [ln for ln in lines if ' END %s' % ex.MISSED_CATCH in ln]
    assert len(ends) == 1 and '(skill %d)' % k in ends[0], ends
    lost = [ln for ln in lines if 'MISSED-BALL' in ln]
    assert len(lost) == 1 and '(the CATCH of skill %d)' % k in lost[0], lost
    # Nothing of the lost Ball is dispatched after the verdict: the survivor
    # tail keeps only the dispatched prefix of its skills (the one Catch the
    # stream had already installed), and the tail's last Catch throws nothing.
    tail_catches = [i for i, sk in enumerate(x.schedule.skills)
                    if sk.kind == sg.CATCH and sk.ball_id == ball and i > k]
    assert len(tail_catches) <= 1, tail_catches
    assert x.schedule.skills[-1].kind == sg.REST
    assert x.schedule.skills[-2].kind == sg.CATCH
    assert x.schedule.skills[-2].then_throw is None
    assert x.schedule.skills[-2].ball_id != ball
    return text


def test_bug183_a_lost_catch_not_live_on_messages_but_live_on_reads_ends(
        limits_r5, geom):
    sched, k, ball, seat_window = _bug183_case('lost_reads_live')
    x, lines, _v = _run_real_goal(sched, limits_r5, geom, seat_window,
                                  _seated_but(1e18))
    text = _one_verdict_naming(x, lines, sched, k, ball)
    assert 'CATCH-EVIDENCE-ABSTAIN the CATCH of %s (skill %d)' % (
        ex.ball_label(ball), k) not in text


def test_bug204_a_second_live_verdict_on_the_same_lost_ball_is_resolved(
        limits_r5, geom):
    sched, k, ball, seat_window = _bug183_case('lost_messages_live')
    x, lines, _v = _run_real_goal(sched, limits_r5, geom, seat_window,
                                  _seated_but(1e18))
    text = _one_verdict_naming(x, lines, sched, k, ball)
    # The same Ball's next Catch was already dispatched at the verdict
    # (dispatch ~0.8 s before its landing, verdict at R + 0.15 s).
    assert ('CATCH-EVIDENCE-RESOLVED the CATCH of %s (skill %d)'
            % (ex.ball_label(ball), k + 2)) in text
    assert 'already lost at the CATCH of skill %d' % k in text


def test_bug183_an_abstained_empty_catch_is_named_by_the_later_verdict(
        limits_r5, geom):
    """Two lost polls in a row keep the first window abstaining; the verdict
    then comes at the Ball's next Catch, and its end line says the earlier
    Catch most likely lost the Ball."""
    sched, k, ball, seat_window = _bug183_case('lost_first_blind')
    x, lines, _v = _run_real_goal(sched, limits_r5, geom, seat_window,
                                  _seated_but(1e18))
    text = '\n'.join(lines)
    assert x.end_code == ex.MISSED_CATCH, text
    assert 'max read gap 60 ms' in text
    assert '(skill %d) produced no ball' % (k + 2) in x.end_message
    assert 'its previous CATCH, skill %d, abstained' % k in x.end_message
    assert len([ln for ln in lines if 'MISSED-BALL' in ln]) == 1


@pytest.mark.parametrize('seated_n', [0, 2], ids=['abstaining', 'gappy_seated'])
def test_bug183_a_held_ball_with_a_thin_window_is_never_declared_lost(
        limits_r5, geom, seated_n):
    """A held Ball whose window is NOT LIVE on both counts (two lost polls)
    abstains as before; one whose window is gappy but SEATED is vetoed by the
    SEATED samples whatever the liveness says. Either way the Throws go on."""
    sched, k, _ball, seat_window = _bug183_case('held_not_live', seated_n)
    x, lines, _v = _run_real_goal(sched, limits_r5, geom, seat_window,
                                  _seated_but(1e18))
    text = '\n'.join(lines)
    assert ex.MISSED_CATCH not in text and 'MISSED-BALL' not in text
    assert x.end_code != ex.MISSED_CATCH
    assert 'CATCH-EVIDENCE-ABSTAIN the CATCH of' in text
    assert '(skill %d)' % k in text


def test_seat_window_live_adds_the_read_count_and_never_removes_liveness():
    span = 0.6
    msg_live = ex.SeatWindow(n_valid=60, n_seated=0, max_gap_s=0.01)
    assert ex.seat_window_live(msg_live, span)
    assert ex.seat_window_live(dataclasses.replace(
        msg_live, n_reads=1, max_read_gap_s=0.5), span)
    thin = ex.SeatWindow(n_valid=47, n_seated=0, max_gap_s=0.047)
    assert not ex.seat_window_live(thin, span)                  # unknown reads
    assert ex.seat_window_live(dataclasses.replace(
        thin, n_reads=27, max_read_gap_s=0.04), span)           # 18:06:32
    assert not ex.seat_window_live(dataclasses.replace(
        thin, n_reads=27, max_read_gap_s=0.06), span)           # 2 lost polls
    assert not ex.seat_window_live(dataclasses.replace(
        thin, n_reads=23, max_read_gap_s=0.04), span)           # under 80 %


# ── BUG-230: the previous Ball's leaving samples never vote for this Catch ──
#
# Sitting 2026-12-14 (launch 18-18-54, L7087-7097): Ball 2 was lost at the
# Catch of skill 31 (throw 28 MISSED, landed -216, +44 mm).  The window opened
# 0.10 s after Ball 1's release and held 2 raw-SEATED samples at +0.007 s from
# its open (Ball 1 still reading SEATED as it left), none later: the verdict
# abstained, the empty Cup threw, and the Attempt ended ABORTED_NO_RELEASE.
# Skill 29 (the same Ball's earlier Catch) abstained the same way on 1 sample.

def _sample_seat_window(sched, lost_ball, lost_from_s, tail_s=0.115,
                        seat_lag_s=0.05):
    """A ``seat_window`` counted from ONE 100 Hz raw-bit history:
    each Catch's Ball reads SEATED from ``L + seat_lag_s`` to its own carried
    release plus ``tail_s`` (the raw bit lagging a departing Ball, as flown);
    a plain final Catch holds to ``L + 0.5``.  Every Catch of ``lost_ball``
    landing at or after ``lost_from_s`` never seats."""
    spans = []
    for sk in sched.skills:
        if sk.kind != sg.CATCH:
            continue
        L = float(sk.t_abs_s)
        if sk.ball_id == lost_ball and L >= lost_from_s - 1e-9:
            continue
        end = (ex._carried_release_abs_s(sk) + tail_s
               if (sk.then_throw is not None or sk.point_throw is not None)
               else L + 0.5)
        spans.append((L + seat_lag_s, end))

    def seated_at(t):
        return any(a <= t <= b for a, b in spans)

    def seat_window(t0, t1):
        ts = np.arange(np.ceil(t0 * 100.0) / 100.0, t1 + 1e-9, 0.01)
        hits = [float(t) for t in ts if seated_at(float(t))]
        return ex.SeatWindow(n_valid=len(ts), n_seated=len(hits),
                             max_gap_s=0.01,
                             t_first_seated_s=hits[0] if hits else None)
    return seat_window


def test_bug230_a_lost_catch_with_the_previous_balls_tail_is_a_miss(
        limits_r5, geom):
    sched = _real_columns(20)
    catches = [i for i, sk in enumerate(sched.skills) if sk.kind == sg.CATCH]
    k = catches[8]
    ball = sched.skills[k].ball_id
    L = float(sched.skills[k].t_abs_s)
    seat_window = _sample_seat_window(sched, ball, L)
    # The fixture reproduces the flown window: SEATED samples at its open.
    t_open = ex._latest_release_before(sched, L) + \
        ex.MISSED_CATCH_OPEN_AFTER_RELEASE_S
    w = seat_window(t_open, L + 0.3)
    assert w.n_seated >= 1 and w.t_first_seated_s - t_open < 0.02, w
    x, lines, _v = _run_real_goal(sched, limits_r5, geom, seat_window,
                                  _seated_but(1e18))
    text = _one_verdict_naming(x, lines, sched, k, ball)
    assert 'CATCH-EVIDENCE-ABSTAIN the CATCH of %s (skill %d)' % (
        ex.ball_label(ball), k) not in text
    assert ('CATCH-EVIDENCE-EARLY-SEATED the CATCH of %s (skill %d)'
            % (ex.ball_label(ball), k)) in text


def test_bug230_every_true_catch_with_the_tail_is_still_caught(
        limits_r5, geom):
    """The safe direction: a 20-Throw Columns goal in which every Catch
    seats (late, at L + 0.25 s as at hand reversal, or early, 0.08 s before
    the scheduled landing) and every release leaves the same SEATED tail
    produces no MISSED_CATCH on any Catch (asserted below; the absence of an
    early-SEATED note follows by construction, since that note fires only
    when no SEATED sample votes, and is not asserted)."""
    sched = _real_columns(20)
    for lag in (0.25, -0.08):
        seat_window = _sample_seat_window(sched, lost_ball=-1,
                                          lost_from_s=1e18, seat_lag_s=lag)
        x, lines, _v = _run_real_goal(sched, limits_r5, geom, seat_window,
                                      _seated_but(1e18))
        text = '\n'.join(lines)
        assert ex.MISSED_CATCH not in text and 'MISSED-BALL' not in text, text
        assert x.end_code != ex.MISSED_CATCH
        assert x.missed_feed_catches == 0


# ── BUG-68: a fault inside a Catch's judging window is a fault, not a miss ──
#
# 2026-11-05 (launch.log L2589-2615): a Hand SPINOUT disarm fell 0.03 s before
# skill 5's window closed; the verdict fired 0.127 s BEFORE the first
# `trajectory/status` carrying mode ERROR reached the node, so the Attempt read
# "the Catch produced no ball".  `machine_fault` + a provisional MISSED_CATCH.

def _lone_feed_catch_schedule(sites):
    """`_feed_catch_schedule` minus the survivor catch (ball A's), so the
    empty-cup verdict ENDS the attempt instead of cutting to a survivor."""
    sch, L, R, _t = _feed_catch_schedule(sites)
    keep = tuple(sk for i, sk in enumerate(sch.skills) if i in (0, 1, 4))
    import dataclasses
    return dataclasses.replace(sch, skills=keep), L, R


class _FaultDriver:
    def __init__(self, sites, fault_at=None, mode_off_at=None):
        self.sch, self.L, self.R = _lone_feed_catch_schedule(sites)
        self.fault_at, self.mode_off_at = fault_at, mode_off_at
        self.guard_at = None            # /link_status fault_state latched
        self.guard_word = ''            # the fault_state word behind it
        self.lane_at = None             # sched_refused moved
        self.t_decide = (self.R + ex.MISSED_CATCH_CLOSE_AFTER_RELEASE_S
                         + ex.MISSED_CATCH_DECIDE_LAG_S)
        self.seat = lambda t0, t1: ex.SeatWindow(
            n_valid=int(round((t1 - t0) * 100)), n_seated=0, max_gap_s=0.01)
        self.x = ex.SkillExecutor(
            self.sch, _FakeInstaller(), tracker=None,
            observer=_observer_confirms_a_only, observations=self._obs,
            on_experience=lambda e: None, seat_window=self.seat)
        self.lines = []

    def _obs(self, t):
        fault = self.fault_at is not None and t >= self.fault_at
        off = fault or (self.mode_off_at is not None and t >= self.mode_off_at)
        # filtered to the dataclass's fields so a guard on the OLD code fails
        # on behaviour, not on a TypeError for a field that does not exist
        want = dict(
            machine_fault=fault, in_trajectory_mode=not off,
            guard_latched=self.guard_at is not None and t >= self.guard_at,
            guard_fault=self.guard_word,
            hand_lane_refused=(self.lane_at is not None
                               and t >= self.lane_at))
        keep = {k: v for k, v in want.items()
                if k in ex.Observations.__dataclass_fields__}
        return _obs(**keep)

    def run(self, t_from, t_to, dt=0.02):
        t = t_from
        while t <= t_to + 1e-9:
            self.lines.extend(self.x.tick(t))
            t += dt
        return t


def test_fault_visible_before_the_verdict_is_aborted_fault_not_missed(sites):
    d = _FaultDriver(sites)
    d.fault_at = d.t_decide - 0.1
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide + 0.1)
    assert d.x.end_code == ex.ABORTED_FAULT
    text = '\n'.join(d.lines)
    assert ex.MISSED_CATCH not in text and 'MISSED-BALL' not in text
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' in text
    assert d.x._pending_catches == []
    # the ball's OUTCOME rows are NOT dropped by an unverifiable window
    assert any(p.ball_id == 1 for p in d.x._pending_outcomes)


def test_fault_just_after_the_verdict_rewrites_the_code_once(sites):
    d = _FaultDriver(sites)
    d.fault_at = d.t_decide + 0.12            # the 0.127 s of 2026-11-05
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide - 0.001)
    assert d.x.end_code is None or d.x.end_code == ''
    d.lines.append('--verdict--')
    d.x.tick(d.t_decide)
    assert d.x.end_code == ex.MISSED_CATCH and d.x.attempt_ended
    assert d.x.end_kind == ex.CATCH
    assert not d.x.done                        # held through the settle
    d.run(d.t_decide + 0.02, d.t_decide + 0.5)
    assert d.x.end_code == ex.ABORTED_FAULT
    assert d.x.end_kind == ''                  # no "at the CATCH" (TKT-40)
    assert 'pre-empted' in d.x.end_message
    rewrites = [ln for ln in d.lines if 'END %s (was' % ex.ABORTED_FAULT in ln]
    assert len(rewrites) == 1 and 'stay dropped' in rewrites[0]
    assert d.x._fault_settle_until_s is None   # the settle is spent


@pytest.mark.parametrize('dispatched_first', [False, True])
def test_fault_relabel_cancels_a_waiting_decay_but_never_adds_an_install(
        sites, dispatched_first):
    """BUG-68 x I-PLAN-9: a provisional MISSED_CATCH with the closing decay
    pending. (a) A fault seen while the decay still WAITS re-labels the end
    and `_advance_closing` cancels the decay. (b) A decay already dispatched
    during the provisional end stays installed (nothing recalls a REST); the
    re-label adds no further install. White-box: the provisional end is set
    on a refused-CATCH fixture (the decay machinery is the same)."""
    state = {'obs': _obs()}
    sch, inst, x, t_end = _end_at_the_catch(
        sites, observations=lambda t: state['obs'])
    x.end_code = ex.MISSED_CATCH
    x._fault_settle_until_s = t_end + 1e6
    decay = sch.skills[2]
    if dispatched_first:
        x.tick(decay.dispatch_s())
        assert len(inst.calls) == 3 and inst.calls[2][0] == sg.REST
    else:
        x.tick(decay.dispatch_s() - 0.5)
        assert len(inst.calls) == 2 and x.closing_due_s() is not None
    n = len(inst.calls)
    state['obs'] = _obs(machine_fault=True)
    x.tick(decay.dispatch_s() + 0.1)
    assert x.end_code == ex.ABORTED_FAULT
    cancelled = any('DECAY-ON-END cancelled' in t for _s, t in x.notices)
    assert cancelled is (not dispatched_first)
    x.tick(decay.dispatch_s() + 1.0)
    assert len(inst.calls) == n
    assert x.closing_due_s() is None


def test_missed_catch_stands_when_the_fault_lands_after_the_settle(sites):
    d = _FaultDriver(sites)
    d.fault_at = d.t_decide + getattr(ex, 'MISSED_CATCH_FAULT_SETTLE_S', 0.4) + 0.1
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide + 1.5)
    assert d.x.end_code == ex.MISSED_CATCH
    assert not any(ex.ABORTED_FAULT in ln for ln in d.lines)


def test_a_genuine_miss_with_no_fault_ends_as_before_and_done_waits_the_settle(sites):
    d = _FaultDriver(sites)
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide - 0.001)
    d.x.tick(d.t_decide)
    assert d.x.end_code == ex.MISSED_CATCH and d.x.attempt_ended
    # held through the settle (outcomes cleared first so only the settle holds)
    d.x._pending_outcomes = []
    d.x.tick(d.t_decide + getattr(ex, 'MISSED_CATCH_FAULT_SETTLE_S', 0.4) - 0.05)
    assert not d.x.done
    d.x.tick(d.t_decide + getattr(ex, 'MISSED_CATCH_FAULT_SETTLE_S', 0.4) + 0.02)
    assert d.x.done and d.x.end_code == ex.MISSED_CATCH
    assert d.x.end_kind == ex.CATCH


def test_operator_disarm_without_a_fault_stays_aborted_mode_changed(sites):
    d = _FaultDriver(sites)
    d.mode_off_at = d.sch.skills[0].dispatch_s() + 0.05
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide + 0.5)
    assert d.x.end_code == ex.ABORTED_MODE_CHANGED
    assert not any(ex.ABORTED_FAULT in ln for ln in d.lines)


def test_guard_only_latch_before_the_verdict_is_aborted_fault(sites):
    """A GUARD-ONLY fault keeps the streaming mode (no `machine_fault`);
    `/link_status` fault_state is the signal."""
    d = _FaultDriver(sites)
    d.guard_at = d.t_decide - 0.1
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide + 0.1)
    assert d.x.end_code == ex.ABORTED_FAULT
    text = '\n'.join(d.lines)
    assert ex.MISSED_CATCH not in text
    assert 'CATCH-EVIDENCE-UNVERIFIABLE' in text and 'guard latched' in text
    assert any(p.ball_id == 1 for p in d.x._pending_outcomes)


def test_the_hosts_recovering_word_is_not_called_a_guard_latch():
    """Wording only: `RECOVERING` is the bridge's host word (Hand jam or
    guard-recovery park), the end code is still ABORTED_FAULT."""
    rec = ex.Observations(True, True, True, bp.EVIDENCE_SEATED, True,
                          guard_latched=True, guard_fault='RECOVERING')
    fw = ex.Observations(True, True, True, bp.EVIDENCE_SEATED, True,
                         guard_latched=True, guard_fault='MAX_DEVIATION')
    assert 'host recovery' in ex.guard_latch_text(rec)
    assert 'no firmware Guard latch' in ex.guard_latch_text(rec)
    assert 'guard latched' not in ex.fault_cause(rec)
    assert ex.guard_latch_text(fw) == 'the Teensy guard latched (fault_state)'
    assert 'guard latched' in ex.fault_cause(fw)


def test_a_recovering_word_ends_aborted_fault_without_naming_a_guard_latch(sites):
    d = _FaultDriver(sites)
    d.guard_at = d.t_decide - 0.1
    d.guard_word = 'RECOVERING'
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide + 0.1)
    assert d.x.end_code == ex.ABORTED_FAULT
    assert 'host recovery is in progress' in d.x.end_message
    assert 'no firmware Guard latch' in d.x.end_message
    assert 'guard latched' not in d.x.end_message


def test_guard_latch_just_after_the_verdict_rewrites_naming_the_guard(sites):
    d = _FaultDriver(sites)
    d.guard_at = d.t_decide + 0.013          # bag: 503.780 vs verdict 503.767
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide - 0.001)
    d.x.tick(d.t_decide)
    assert d.x.end_code == ex.MISSED_CATCH
    d.run(d.t_decide + 0.02, d.t_decide + 0.3)
    assert d.x.end_code == ex.ABORTED_FAULT
    assert 'guard latched' in d.x.end_message


def test_a_guard_latch_never_pre_empts_lane_refused(sites):
    """Both true on one tick: LANE_REFUSED wins (its END arms the forced hold)
    and a later latch never rewrites it."""
    d = _FaultDriver(sites)
    t_both = d.sch.skills[0].dispatch_s() + 0.05
    d.lane_at = d.guard_at = t_both
    d.run(d.sch.skills[0].dispatch_s() - 0.01, t_both + 0.6)
    assert d.x.end_code == ex.LANE_REFUSED
    assert not any(ex.ABORTED_FAULT in ln for ln in d.lines)


def test_fault_first_seen_inside_the_verdict_still_ends_the_attempt(sites):
    """The tick's own observation is clean but the evidence pass's reads a
    fault: the row is dropped UNVERIFIABLE AND the attempt ENDS (never carries
    on with no verdict)."""
    d = _FaultDriver(sites)
    d.run(d.sch.skills[0].dispatch_s() - 0.01, d.t_decide - 0.001)
    calls = []
    clean = d.x.observations

    def flip(t):
        calls.append(t)
        o = clean(t)
        if len(calls) >= 2:
            return _obs(machine_fault=True, in_trajectory_mode=False)
        return o
    d.x.observations = flip
    lines = d.x.tick(d.t_decide)
    assert d.x.attempt_ended and d.x.end_code == ex.ABORTED_FAULT
    assert any('CATCH-EVIDENCE-UNVERIFIABLE' in ln for ln in lines)
    assert not any('MISSED-BALL' in ln for ln in lines)


# ── BUG-33 (owner decision 2026-11-20): an empty-Cup Throw with no release
# evidence ends as the missed Catch it follows ──────────────────────────────
# The carried throw of `_schedule_with_then_throw` (THROW 0, then CATCH 1 with
# a then_throw). The CATCH's own verdict window is made BLIND here (its
# `seat_window` answer is None, so it abstains -- the real way a lost Ball's
# Catch leaves no verdict); the release-evidence span is answered by the case.

def _empty_cup_run(sites, window_for_span, observer=None, wire_seat=True):
    sch = _schedule_with_then_throw(sites)
    throw, catch = sch.skills[0], sch.skills[1]
    t_rel = float(catch.then_throw.t_release_abs_s)
    t0 = float(throw.t_abs_s) + ex.MISSED_CATCH_OPEN_AFTER_RELEASE_S
    t1 = t_rel + ex.RELEASE_SEAT_EPS_S

    def seat_window(a, b):
        if abs(a - t0) < 1e-9 and abs(b - t1) < 1e-9:
            return window_for_span(a, b)
        return None                     # every other window is blind

    if observer is None:
        def observer(ball_id, t):
            return (bp.EVIDENCE_EMPTY if t >= throw.t_abs_s
                    else bp.EVIDENCE_SEATED)
    installer = _FakeInstaller()
    experiences = []
    x = ex.SkillExecutor(
        sch, installer, tracker=lambda b: None, observer=observer,
        observations=lambda t: _obs(), on_experience=experiences.append,
        seat_window=seat_window if wire_seat else None)
    lines = []
    t = throw.dispatch_s() - 0.05
    t_end = t_rel + ex.RELEASE_GRACE_S + 0.05
    while t < t_end:
        lines.extend(x.tick(t))
        t += 0.02
    return x, lines, installer, experiences


def _live_empty(a, b):
    return ex.SeatWindow(n_valid=int(round((b - a) * 100)), n_seated=0,
                         max_gap_s=0.01)


def test_an_empty_cup_throw_ends_as_the_missed_catch_naming_the_lost_flight(
        sites):
    x, lines, _inst, exps = _empty_cup_run(sites, _live_empty)
    assert x.attempt_ended and x.end_code == ex.MISSED_CATCH
    assert x.end_kind == ex.CATCH
    assert 'the Cup was empty at throw 2/' in x.end_message
    assert '(skill 1) produced no ball' in x.end_message
    assert any('END MISSED_CATCH' in ln and 'never left the hand' in ln
               for ln in lines)
    # the existing lost-ball line, naming who threw the lost flight
    assert any('MISSED-BALL' in ln and 'thrown by skill 0' in ln
               for ln in lines)
    assert not any('ABORTED_NO_RELEASE' in ln for ln in lines)
    sev, text = _rp.end_line('self_toss', x.end_code, x.end_message, [],
                            end_kind=x.end_kind)
    assert 'ENDED (MISSED_CATCH) at the CATCH:' in text and sev == 'ERROR'
    assert len(exps) <= 1               # the carried throw's row is dropped


def test_an_empty_cup_throw_with_no_lost_flight_record_says_so(sites):
    # Throw 0's flight is SEATED (caught) until just past the landing, so no
    # uncaught flight exists to name; the Cup then reads EMPTY.
    sch = _schedule_with_then_throw(sites)
    t_throw = float(sch.skills[0].t_abs_s)
    t_land = float(sch.skills[1].t_abs_s)

    def observer(ball_id, t):
        if t < t_throw or t_land - 0.20 <= t < t_land + 0.10:
            return bp.EVIDENCE_SEATED
        return bp.EVIDENCE_EMPTY

    x, lines, _inst, _e = _empty_cup_run(sites, _live_empty,
                                         observer=observer)
    assert x.attempt_ended and x.end_code == ex.MISSED_CATCH
    assert 'no lost flight was recorded' in x.end_message
    assert x.end_kind == ''
    assert any('MISSED-BALL' in ln and 'no lost flight was recorded' in ln
               for ln in lines)


@pytest.mark.parametrize('window', [
    ex.SeatWindow(n_valid=40, n_seated=3, max_gap_s=0.01),     # a Ball held
    ex.SeatWindow(n_valid=5, n_seated=0, max_gap_s=0.01),      # too thin
    ex.SeatWindow(n_valid=900, n_seated=0, max_gap_s=0.30),    # a gap
    None,                                                      # blind
], ids=['ball-held', 'thin', 'gappy', 'blind'])
def test_a_held_or_unreadable_cup_keeps_aborted_no_release(sites, window):
    x, lines, _i, _e = _empty_cup_run(
        sites, (lambda a, b: window) if window is not None
        else (lambda a, b: None))
    assert x.attempt_ended and x.end_code == ex.ABORTED_NO_RELEASE
    assert any('END ABORTED_NO_RELEASE' in ln for ln in lines)


def test_with_no_cup_history_wired_the_end_stays_aborted_no_release(sites):
    x, _l, _i, _e = _empty_cup_run(sites, _live_empty, wire_seat=False)
    assert x.end_code == ex.ABORTED_NO_RELEASE


def test_the_empty_cup_relabel_changes_no_motion_or_bookkeeping(sites):
    """The relabelled end and today's ABORTED_NO_RELEASE end differ only in
    code, text and the lost-ball line: same installs, same dispatched set,
    same counters, no fault-settle window, same done state."""
    new, _ln, inst_new, exps_new = _empty_cup_run(sites, _live_empty)
    old, _lo, inst_old, exps_old = _empty_cup_run(
        sites, lambda a, b: ex.SeatWindow(n_valid=0, n_seated=0,
                                          max_gap_s=0.0))
    assert new.end_code == ex.MISSED_CATCH
    assert old.end_code == ex.ABORTED_NO_RELEASE
    assert repr(inst_new.calls) == repr(inst_old.calls)
    assert len(inst_new.calls) >= 2
    assert new.dispatched == old.dispatched
    assert (new.missed_catch_drops, new.missed_feed_catches,
            new.missed_human_catches) == (old.missed_catch_drops,
                                          old.missed_feed_catches,
                                          old.missed_human_catches)
    assert new._fault_settle_until_s is None and old._fault_settle_until_s is None
    assert new.done == old.done
    assert len(exps_new) == len(exps_old)
    assert [e.t_abs_s for e in exps_new] == [e.t_abs_s for e in exps_old]


def _end_by_refusal_then_run_out(sites, observer, tracker):
    """A single THROW dispatched, the lane refused BEFORE its release, then
    ticked well past the finalise window (BUG-167). Returns (x, experiences,
    all log lines)."""
    p1, _p2 = sites
    sch = _single_throw_schedule(p1, ball_id=0, t_release=ROS_T0)
    state = {'refused': False}
    experiences = []
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=tracker, observer=observer,
        observations=lambda t: _obs(hand_lane_refused=state['refused']),
        on_experience=experiences.append)
    lines = list(x.tick(sch.skills[0].dispatch_s()))
    state['refused'] = True
    t = ROS_T0 - 0.2
    while t < ROS_T0 + sc.flight_s(APEX_M) + 3.0:
        lines.extend(x.tick(t))
        t += 0.025
    return x, experiences, lines


def test_a_throw_that_never_released_after_a_lane_refused_end_is_not_counted(
        sites):
    """BUG-167 (2026-11-30): a Throw dispatched before a LANE_REFUSED end but
    scheduled to release after it never left the Hand (the cup still reads
    SEATED, the previous ball); it used to finalise CAUGHT off that SEATED
    read. No release evidence at the end: no ThrowReport (so no Catch, no
    drop, no ledger count), no Memory row, and the OUTCOME line says why."""
    x, experiences, lines = _end_by_refusal_then_run_out(
        sites, observer=lambda b, t: bp.EVIDENCE_SEATED,
        tracker=lambda b: None)
    assert x.attempt_ended and x.end_code == ex.LANE_REFUSED
    assert x.reports == []
    assert experiences == []
    assert any('never released' in ln for ln in lines), lines
    assert x.done


def test_a_throw_released_before_the_end_is_still_counted_after_it(sites):
    """The control: the same refused end, but the cup read EMPTY after the
    SEATED read at the release (the ball left) -- the release is confirmed
    AFTER the end too (`_confirm_releases_after_end`), so the Throw keeps its
    report."""
    def observer(b, t):
        return (bp.EVIDENCE_SEATED if t <= ROS_T0 + ex.RELEASE_SEAT_EPS_S
                else bp.EVIDENCE_EMPTY)
    x, _experiences, lines = _end_by_refusal_then_run_out(
        sites, observer=observer, tracker=lambda b: None)
    assert x.end_code == ex.LANE_REFUSED
    assert len(x.reports) == 1, lines
    assert x.reports[0].caught is False       # the ball flew; the cup never saw it


def test_a_lost_ball_whose_row_the_release_rule_dropped_is_still_booked(sites):
    """BUG-225 (sitting 2026-12-13, Attempt 3, skill 103): Ball 2's Throw never
    showed release evidence (no Fit; in this recipe the sensor never reads it
    leave, which matches the logged signature but was not read from the bag), so the
    release-evidence rule dropped its row with a survivor still to catch
    (DROPPED_SURVIVOR_STOPPED) and booked nothing. Its already-dispatched
    CATCH then read the Cup EMPTY: MISSED_CATCH, 'NO FIT'. The lost Ball is
    a Throw and a drop (``missed_catch_drops`` 1, not 0). Probe recipe
    (2026-12-15): the inbound-lost schedule, ball 1's observer always SEATED,
    tracker None -> DROP at release + 0.5 s, then END MISSED_CATCH at the
    CATCH with ``missed_catch_drops == 0`` before the fix."""
    sch, _R, t_land_a = _inbound_lost_schedule(sites)
    x = ex.SkillExecutor(
        sch, _FakeInstaller(), tracker=None,
        observer=lambda b, t: ((bp.EVIDENCE_SEATED if t <= T0_ABS
                                else bp.EVIDENCE_EMPTY) if b == 0
                               else bp.EVIDENCE_SEATED),
        observations=lambda t: _obs(), on_experience=lambda e: None,
        seat_window=_empty_cup_window)
    lines = []
    t = sch.skills[0].dispatch_s() - 0.01
    while t < t_land_a + 2.0:
        lines.extend(x.tick(t))
        t += 0.02
    assert any('DROPPED_SURVIVOR_STOPPED' in ln for ln in lines)
    assert any('tracker last fit: NO FIT' in ln for ln in lines)
    assert x.end_code == ex.MISSED_CATCH
    assert x.missed_catch_drops == 1
    # Ball 1 (the survivor) is the only ThrowReport; the lost Ball has none.
    assert len(x.reports) == 1 and x.reports[0].ball_id == 0
    assert _rp.drop_count(x.reports, missed_catches=x.missed_catch_drops) == 2
    # The Juggle result's Throws figure counts the lost Ball too (the Item's
    # 102/103, not 102/102): one ThrowReport plus the one missed Catch.
    throws, _caught = _rp.summarise(x.reports,
                                    missed_catches=x.missed_catch_drops)
    assert throws == 2
