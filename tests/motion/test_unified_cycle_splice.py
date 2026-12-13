"""``unified_cycle.state_at_knot`` / ``splice_at`` — the interior-knot seam.

WHAT THESE TESTS DEFEND
-----------------------
R1 could only ever chain onto a plan's LAST knot (``extend``) or re-aim its
catch (``replan_tail``).  R2 dispatches skills on a wall clock, so a segment
must be able to join a plan that is *already streaming*, at an interior knot.
That seam is the six-leg continuity boundary: the head below it has been sent to
the can-bridge already, and anything that rewrites it is a step command on the
wire at 500 Hz interpolation.  Four claims, one test class each:

* **The head is untouchable.**  ``splice_at`` keeps ``pose[:k_s+1]`` bit for bit
  on all four channels — ``np.array_equal``, not ``allclose``.
* **There is ONE splice, not two.**  ``splice_at`` at the terminal knot IS
  ``extend``, bit for bit, so the module has a single concatenation and a single
  gate range rather than a second copy that can drift.
* **There is ONE splice SEED, not two.**  ``state_at_knot`` is exactly the state
  ``replan_tail`` has always built inline; the refactor is pinned by comparing
  against the former expression, written out here by hand.
* **The refusals name a physical fact.**  A seam that is merely close, a splice
  inside a ball's detach cone, a splice with no head.

Operating point: the owner's R2 point (2026-09-12, ``brief_common.md``) — apex
0.9 m (``flight_s`` 0.857 s), separation 100 mm, leg 300/5000/200000, hand acc
3500 rev/s².  The 250/3000/150000 point ``test_unified_cycle.py`` uses REFUSES
every interior splice tried here with ``LIMIT_JERK``/``LIMIT_ACC`` (measured
2026-09-12, scratchpad probe, run twice with identical output: k_s ∈ {28, 32,
40} on the 1.6 s launch+landing chain at 250/3000/150000 → 154 510 mm/s³ against
the 150 000 cap and worse) — the envelope ``replan_tail``'s docstring already
documents, not a defect here.

Unmarked and parallel-safe: pure planner code, no filesystem, no ports.

Plan: ``plans/archived/two-ball-skill-stack.md`` § 2.4 (R2 unit D1).
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

import jugglebot.hardware_config as hw
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as si
from jugglebot.motion.trajectory import cup_realize as cr
from jugglebot.motion.trajectory import feasibility as fz
from jugglebot.motion.trajectory.cycle_plan import CyclePlan
from jugglebot.motion.trajectory.limits import TrajectoryLimits

#: The R2 operating point, § 0 of the plan.
FLIGHT_S = 0.857
LAUNCH_S = 0.4
SEPARATION_MM = 100.0
SESSION_LEG_VEL = 300.0
SESSION_LEG_ACC = 5000.0
SESSION_LEG_JERK = 200000.0
SESSION_HAND_ACC = 3500.0

#: A splice knot past the launch's release (knot 16 at ``LAUNCH_S``) and past
#: its two detach knots — the first knot at which a new window may open.
K_SPLICE = 20


@pytest.fixture(scope='module')
def geom():
    return StewartGeometry()


@pytest.fixture(scope='module')
def limits():
    return TrajectoryLimits.from_config(hw).with_sitting_limits(
        leg_vel_mmps=SESSION_LEG_VEL, leg_acc_mmps2=SESSION_LEG_ACC,
        leg_jerk_mmps3=SESSION_LEG_JERK, hand_acc_rps2=SESSION_HAND_ACC)


@pytest.fixture(scope='module')
def sites():
    return si.columns_sites(SEPARATION_MM)


def _rest_state(cup_mm) -> uc.CycleState:
    """A resting state whose cup opening sits at ``cup_mm`` (the
    ``test_unified_cycle._rest_state`` fixture, same construction)."""
    cfg = cr.RealizeConfig()
    slider_mm = float(cup_mm[2]) - cfg.cup_z_base_mm
    rev = (slider_mm - cfg.slider_rev_zero_mm) / 1000.0 * cr.HAND_REV_PER_M
    pose = np.array([cup_mm[0], cup_mm[1], cfg.active_z_mm, 0.0, 0.0, 0.0])
    return uc.CycleState.at_rest(pose, rev, cfg)


@pytest.fixture(scope='module')
def halves(limits, geom, sites):
    """A LAUNCH and the SETTLE chained off its release — the two windows a
    THROW segment is made of, kept apart so ``extend`` and ``splice_at`` can be
    run over the SAME pair."""
    p1, _p2 = sites
    rest_mm = np.array([p1.cup_mm[0], p1.cup_mm[1], uc.SETTLE_CUP_Z_MM])
    goals_a = uc.CycleGoals(period_s=LAUNCH_S,
                            throw_site_mm=p1.throw_site_mm(),
                            throw_target_mm=p1.catch_site_mm(),
                            flight_s=FLIGHT_S, settle_site_mm=rest_mm)
    plan_a, meta_a = uc.plan_launch(goals_a, _rest_state(p1.rest_site_mm()),
                                    limits, geom)
    seed_b = uc.release_state_from_meta(meta_a, plan_a)
    goals_b = uc.CycleGoals(period_s=sg.REST_TAIL_S, settle_site_mm=rest_mm)
    plan_b, meta_b = uc.plan_settle(goals_b, seed_b, limits, geom)
    return plan_a, meta_a, plan_b, meta_b


@pytest.fixture(scope='module')
def throw(halves, limits, geom):
    """The rest-terminal THROW the interior splices are made against."""
    plan_a, meta_a, plan_b, meta_b = halves
    return uc.extend(plan_a, meta_a, plan_b, meta_b, limits, geom)


@pytest.fixture(scope='module')
def catch_segment(throw, limits, geom, sites):
    """A CATCH planned from knot :data:`K_SPLICE` of the THROW — what the
    executor would install a transit later."""
    plan, meta = throw
    _p1, p2 = sites
    seed = uc.state_at_knot(plan, meta, K_SPLICE)
    t_land = LAUNCH_S + FLIGHT_S - K_SPLICE * float(plan.dt)
    terminal = sg.CatchTerminal(
        landing_mm=p2.catch_site_mm(),
        landing_vel_mm_s=np.array([0.0, 0.0, -FLIGHT_S / 2.0 * 9806.0]),
        t_land_s=t_land, rest_site_mm=p2.rest_site_mm())
    return sg.plan_segment(sg.CATCH, seed, terminal, sg.SegmentConfig(),
                           limits, geom)


# ---------------------------------------------------------------------------
# ONE splice seed
# ---------------------------------------------------------------------------

def test_release_state_at_the_terminal_knot_is_release_state_from_meta(halves):
    """One path, pinned field for field.

    ``release_state_from_meta`` is the chain's handoff at a window's LAST knot;
    ``release_state_at_knot`` is the same handoff at an interior release knot,
    which is what a ring's splice lands on.  Two spellings of "the state just
    after a ball left the cup" would be two places to forget the detach axis or
    the ``g`` acceleration — and the cone those pin is the only thing keeping a
    thrown ball from being shoved off the lip.  So the interior one IS the
    implementation and this test pins the terminal case to it.
    """
    plan_a, meta_a, _plan_b, _meta_b = halves
    want = uc.release_state_from_meta(meta_a, plan_a)
    got = uc.release_state_at_knot(plan_a, meta_a, int(plan_a.n_knots) - 1)
    for field in dataclasses.fields(uc.CycleState):
        a = getattr(want, field.name)
        b = getattr(got, field.name)
        if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
            assert np.array_equal(np.asarray(a), np.asarray(b)), field.name
        else:
            assert a == b, field.name
    assert got.post_release is True
    assert got.detach_axis is not None
    brake = meta_a.releases[-1].brake_accel_mm_s2     # C-HAND-5: g when None
    assert np.array_equal(got.cup_accel_mm_s2,
                          uc._G_MM_S2 if brake is None else brake)


def test_release_state_at_knot_refuses_a_knot_with_no_release(throw):
    """A caller asking for a post-release seed where no ball left has mislaid a
    mark — and the window it would build carries a detach cone for a throw that
    never happened."""
    plan, meta = throw
    with pytest.raises(ValueError, match='carries no release'):
        uc.release_state_at_knot(plan, meta, K_SPLICE)


def test_splicing_AT_a_release_knot_keeps_the_release_in_the_head(
        throw, limits, geom, sites):
    """The ring's own handoff: a segment seeded post-release joins AT the
    release knot, which is the SEAM and not part of the discarded tail — so the
    mark survives in the spliced meta and the ball that just left the cup is
    still recorded as thrown.

    The detach refusal still stands for ``k_rel < k_s <= k_rel + n_detach``
    (the test below); the equal case is ``extend``'s own contract, which every
    ordinary LAUNCH+SETTLE join already is.
    """
    plan, meta = throw
    _p1, p2 = sites
    dt = float(plan.dt)
    k_rel = int(round(float(meta.releases[0].t_s) / dt))
    seed = uc.release_state_at_knot(plan, meta, k_rel)
    assert seed.post_release is True
    t_land = LAUNCH_S + FLIGHT_S - k_rel * dt
    terminal = sg.CatchTerminal(
        landing_mm=p2.catch_site_mm(),
        landing_vel_mm_s=np.array([0.0, 0.0, -FLIGHT_S / 2.0 * 9806.0]),
        t_land_s=t_land, rest_site_mm=p2.rest_site_mm())
    seg = sg.plan_segment(sg.CATCH, seed, terminal, sg.SegmentConfig(),
                          limits, geom)

    spliced, new_meta = uc.splice_at(plan, meta, k_rel, seg.plan, seg.meta,
                                     limits, geom)

    assert np.array_equal(spliced.pose[:k_rel + 1], plan.pose[:k_rel + 1])
    assert len(new_meta.releases) == 1
    assert new_meta.releases[0].t_s == pytest.approx(k_rel * dt, abs=0.5 * dt)
    assert new_meta.report.ok, new_meta.report.reasons


def test_state_at_knot_is_replan_tails_former_tail_state(throw):
    """The extracted seed is the inline one, field for field and bit for bit.

    ``replan_tail`` built this expression inline until R2; the refactor is only
    safe if the extracted function is the SAME state, so the former expression
    is written out here by hand and compared exactly.  The one addition is
    ``levelling_correction``, which the inline version left at ``None``: it is
    read only by ``plan_cycle`` (the splice path's new consumer) and never by
    ``to_cup_state`` (``replan_tail``'s only consumer), so carrying it changes
    nothing on the re-plan path and is what makes the splice path inherit the
    frame its predecessor was built in — row E8's in-flight rule.
    """
    plan, meta = throw
    k = K_SPLICE
    cup0 = meta.cup_plan
    former = uc.CycleState(
        pose=plan.pose[k].copy(), pose_vel=plan.pose_vel[k].copy(),
        pose_accel=np.zeros(6), hand_rev=float(plan.hand_rev[k]),
        hand_vel_rps=float(plan.hand_vel_rps[k]),
        detach_axis=None, post_release=False,
        cup_pos_mm=cup0.pos[k] * 1000.0,
        cup_vel_mm_s=cup0.vel[k] * 1000.0,
        cup_accel_mm_s2=cup0.acc[k] * 1000.0)

    got = uc.state_at_knot(plan, meta, k)

    assert np.array_equal(got.pose, former.pose)
    assert np.array_equal(got.pose_vel, former.pose_vel)
    assert np.array_equal(got.pose_accel, former.pose_accel)
    assert got.hand_rev == former.hand_rev
    assert got.hand_vel_rps == former.hand_vel_rps
    assert got.detach_axis is None and got.post_release is False
    assert np.array_equal(got.cup_pos_mm, former.cup_pos_mm)
    assert np.array_equal(got.cup_vel_mm_s, former.cup_vel_mm_s)
    assert np.array_equal(got.cup_accel_mm_s2, former.cup_accel_mm_s2)
    assert got.levelling_correction is meta.levelling_correction
    # And the cup state the QP actually sees is identical too.
    a, b = got.to_cup_state(), former.to_cup_state()
    assert np.array_equal(a.pos, b.pos) and np.array_equal(a.vel, b.vel)
    assert np.array_equal(a.acc, b.acc)


def test_state_at_knot_refuses_a_meta_with_no_cup_track(throw):
    """Without the source cup track there is no exact acceleration to seed from,
    and inferring one would put finite-difference noise into the detach rows."""
    plan, meta = throw
    with pytest.raises(uc.CycleInfeasible) as excinfo:
        uc.state_at_knot(plan, dataclasses.replace(meta, cup_plan=None), 4)
    assert excinfo.value.code == uc.REPLAN_WINDOW


# ---------------------------------------------------------------------------
# ONE splice
# ---------------------------------------------------------------------------

def test_splice_at_the_terminal_knot_is_extend_bit_for_bit(halves, throw,
                                                           limits, geom):
    """``k_s == n_knots - 1`` reduces to today's ``extend``, exactly.

    This is what makes "no second concatenation, no second gate range" a
    checkable claim rather than a comment: if ``splice_at`` ever grew its own
    join, this test would be the first thing to notice.
    """
    plan_a, meta_a, plan_b, meta_b = halves
    want_plan, want_meta = throw

    got_plan, got_meta = uc.splice_at(plan_a, meta_a, plan_a.n_knots - 1,
                                      plan_b, meta_b, limits, geom)

    assert np.array_equal(got_plan.pose, want_plan.pose)
    assert np.array_equal(got_plan.pose_vel, want_plan.pose_vel)
    assert np.array_equal(got_plan.hand_rev, want_plan.hand_rev)
    assert np.array_equal(got_plan.hand_vel_rps, want_plan.hand_vel_rps)
    assert got_plan.catch_k == want_plan.catch_k
    assert got_plan.n_knots == want_plan.n_knots
    assert np.array_equal(got_meta.tilts, want_meta.tilts)
    assert [m.t_s for m in got_meta.releases] == [m.t_s for m in
                                                  want_meta.releases]
    assert got_meta.duration_s == want_meta.duration_s
    # The ONE deliberate difference: the kind, and the solve-cost fields (a
    # splice reports ITS OWN install cost, not the chain's cumulative one).
    assert got_meta.kind == uc.SPLICED
    assert want_meta.kind == uc.JOINED
    assert got_meta.plan_wall_s < want_meta.plan_wall_s


def test_splice_at_an_interior_knot_keeps_the_head_and_re_bases_the_marks(
        throw, catch_segment, limits, geom):
    """The head is bit-identical, the duplicate knot is dropped, and the
    segment's own catch arrives on the JOINT clock, shifted by ``k_s·dt``.

    The head claim is the safety one: knots ``0..k_s`` are at or before
    ``t0 + k_s·dt``, which is what the emitter has already handed the wire.

    **RE-BASELINED 2026-09-23 (R4 U4).**  The two VELOCITY pins stop one knot
    short of the seam, at ``[:k_s]`` instead of ``[:k_s + 1]``, because
    ``_seam_velocity`` now re-derives knot ``k_s``'s velocity from the JOINED
    series: the inherited value was a finite difference taken against a knot in
    the tail the splice discards (measured ``ry = −0.0100 rad/s`` against a
    series rising at ``+0.0062``, a 402 mm/s² Hermite jump in x — see that
    function).  ``k_s`` is ``WIRE_READ_KNOTS`` ahead of the emitter by
    construction, so its velocity has not been sent; every knot the wire HAS
    read is still pinned here, and the seam's POSITION pins are unchanged.
    """
    plan, meta = throw
    seg = catch_segment
    k_s = K_SPLICE
    dt = float(plan.dt)

    spliced, new_meta = uc.splice_at(plan, meta, k_s, seg.plan, seg.meta,
                                     limits, geom)

    assert np.array_equal(spliced.pose[:k_s + 1], plan.pose[:k_s + 1])
    assert np.array_equal(spliced.pose_vel[:k_s], plan.pose_vel[:k_s])
    assert np.array_equal(spliced.hand_rev[:k_s + 1], plan.hand_rev[:k_s + 1])
    assert np.array_equal(spliced.hand_vel_rps[:k_s],
                          plan.hand_vel_rps[:k_s])
    # One knot dropped at the seam, not two and not none.
    assert spliced.n_knots == k_s + seg.plan.n_knots
    assert new_meta.n_knots == spliced.n_knots
    assert new_meta.duration_s == pytest.approx((spliced.n_knots - 1) * dt)
    assert new_meta.kind == uc.SPLICED
    assert new_meta.report.ok, new_meta.report.reasons

    # The launch's release survives in the head; the segment's catch is re-based.
    assert len(new_meta.releases) == 1
    assert new_meta.releases[0].t_s == pytest.approx(LAUNCH_S)
    assert len(new_meta.catches) == 1
    assert new_meta.catches[0].t_s == pytest.approx(
        k_s * dt + seg.meta.catches[0].t_s)
    assert new_meta.catches[0].knot == seg.meta.catches[0].knot + k_s
    # A spliced plan is itself splice-able: it carries a joint cup track.
    assert new_meta.cup_plan is not None
    assert new_meta.cup_plan.pos.shape[0] == spliced.n_knots
    assert new_meta.cup_plan.jerk.shape[0] == spliced.n_knots - 1
    # ...and the frame is the HEAD's, not re-read from anywhere (row E8).
    assert new_meta.levelling_correction is meta.levelling_correction


def test_the_seam_knots_velocity_is_the_joined_series_derivative(
        throw, catch_segment, limits, geom):
    """The seam knot's velocity is the JOINED series' — not the head's stale one.

    ``decompose`` differences the tilt/axis/dz series with a CENTRAL stencil
    inside a series, so the head's velocity at the seam was taken against a knot
    belonging to the tail the splice DISCARDS.  Measured on the R4 250 mm hop
    (2026-09-23, ``scratchpad/probe_r4_seam_vel_channels.py``): ``ry =
    −0.0100 rad/s`` where the joined tilt series RISES at ``+0.0062`` (left) and
    ``+0.0008`` (right) rad/s — the wrong sign for the curve it is attached to —
    and the emitter's Hermite jumped ``402.1 mm/s²`` in x and ``2.916 rad/s²`` in
    tilt at that one knot (0.56× the whole tilt-accel budget, the 5th largest of
    142 knots).  Re-derived: ``98.7 mm/s²`` and ``1.4 rad/s²``.

    Two independent claims, because the implementation takes a 3-knot window and
    a reader has to be able to check that shortcut:

    1. every channel agrees with a decompose of the WHOLE joined series (a 3-knot
       window makes ``_knot_derivative`` central at its middle knot, which is the
       full-series value — this is what pins that equivalence), and
    2. the tilt channel equals the plain central difference of the joined tilt
       series, which is the statement in physical terms.

    ``replan_tail`` has always installed exactly this value at ITS seam.
    """
    plan, meta = throw
    seg = catch_segment
    k_s = K_SPLICE
    dt = float(plan.dt)

    spliced, new_meta = uc.splice_at(plan, meta, k_s, seg.plan, seg.meta,
                                     limits, geom)

    whole = cr.decompose(new_meta.cup_plan, new_meta.tilts,
                         uc.build_realize_config(limits))
    assert np.allclose(spliced.pose_vel[k_s], whole.pose_vel[k_s], atol=1e-9)
    # The Hand is the one channel whose interior rate is NOT a local stencil
    # since BUG-146 (2026-11-28): the drop term's interior rates are the
    # clamped spline over the whole series, which the 3-knot window only
    # approximates (measured 7.3e-7 rev/s here; as a C2 step, 320 x that =
    # 2.3e-4 rev/s^2 against the 4.5 tolerance).  1e-5 rev/s is 400x under
    # I-PLAN-11's 0.0041 rev/s Hand seam baseline, so a stale-head rate still
    # fails here.
    assert spliced.hand_vel_rps[k_s] == pytest.approx(
        float(whole.slider_vel_rev_s[k_s]), abs=1e-5)

    central = (spliced.pose[k_s + 1, 3:5] - spliced.pose[k_s - 1, 3:5]) / (2.0 * dt)
    assert np.allclose(spliced.pose_vel[k_s, 3:5], central, atol=1e-9)


def test_splice_at_the_seam_knot_matches_the_segments_knot_zero(throw,
                                                                catch_segment):
    """The segment planned from ``state_at_knot`` really does open ON the head's
    knot ``k_s`` — all seven channels, to the seam tolerance ``_seam_check``
    applies.  If this drifts, every splice becomes a step on six legs."""
    plan, _meta = throw
    seg = catch_segment
    k_s = K_SPLICE
    assert np.max(np.abs(seg.plan.pose[0] - plan.pose[k_s])) < 1e-9
    assert abs(float(seg.plan.hand_rev[0]) - float(plan.hand_rev[k_s])) < 1e-9


# ---------------------------------------------------------------------------
# The refusals
# ---------------------------------------------------------------------------

def test_splice_at_refuses_a_seam_that_does_not_share_the_knot(
        throw, catch_segment, limits, geom):
    """A millimetre of pose gap at the seam is a millimetre step on six legs
    inside one 25 ms knot — the one thing this stack never emits."""
    plan, meta = throw
    seg = catch_segment
    bad_pose = seg.plan.pose.copy()
    bad_pose[0, 0] += 1.0
    bad = CyclePlan(pose=bad_pose, pose_vel=seg.plan.pose_vel,
                    hand_rev=seg.plan.hand_rev,
                    hand_vel_rps=seg.plan.hand_vel_rps, dt=seg.plan.dt,
                    catch_k=seg.plan.catch_k)
    with pytest.raises(uc.CycleInfeasible) as excinfo:
        uc.splice_at(plan, meta, K_SPLICE, bad, seg.meta, limits, geom)
    assert excinfo.value.code == uc.CHAIN_DISCONTINUITY


@pytest.mark.parametrize('k_s', [17, 18])
def test_splice_at_refuses_inside_a_releases_detach_cone(throw, catch_segment,
                                                          limits, geom, k_s):
    """Knots ``k_rel+1 .. k_rel+n_detach`` pin the cup's acceleration DIRECTION
    to the axis the ball left along.  A window opened there is solved with
    ``post_release=False`` and loses those rows — a lateral shove delivered to a
    ball already in the air, and ``validate_cycle`` cannot see it (what is left
    is a perfectly smooth track).

    The release is at knot 16 (``LAUNCH_S`` / dt) and ``n_detach`` is 2, so 17
    and 18 are the cone and 19 is the first legal knot.  The refusal is reached
    before the seam check, so the segment's own seam is irrelevant here.
    """
    plan, meta = throw
    with pytest.raises(uc.CycleInfeasible) as excinfo:
        uc.splice_at(plan, meta, k_s, catch_segment.plan, catch_segment.meta,
                     limits, geom)
    assert excinfo.value.code == uc.REPLAN_WINDOW
    assert 'detach' in ' '.join(excinfo.value.reasons)


# ---------------------------------------------------------------------------
# The first bound applies only to a plan that follows a release (2026-12-14)
# ---------------------------------------------------------------------------
def _without_follows_release(meta):
    """``meta`` rebuilt by a constructor that does not state
    ``follows_release`` (as ``magazine_throw`` does): the field's default."""
    return uc.CycleMeta(**{f.name: getattr(meta, f.name)
                           for f in dataclasses.fields(meta)
                           if f.name != 'follows_release'})


def test_follows_release_is_the_seeds_post_release_and_defaults_true(halves,
                                                                     throw):
    """The LAUNCH from rest follows no release; the SETTLE seeded at its
    release does; the joined THROW's knots 1..n are the LAUNCH's, so it
    follows none; a meta that does not state the field reads True."""
    _pa, meta_a, _pb, meta_b = halves
    assert meta_a.follows_release is False
    assert meta_b.follows_release is True
    assert throw[1].follows_release is False
    assert _without_follows_release(meta_a).follows_release is True


@pytest.mark.parametrize('k_s', [1, 2])
def test_the_first_bound_still_refuses_a_plan_that_follows_a_release(
        halves, k_s):
    """A SETTLE seeded at a release carries the cone/hold rows on knots
    1..``protected_release_knots()``: a splice there is refused, by name."""
    _pa, _ma, plan_b, meta_b = halves
    assert uc.protected_release_knots() == 2
    with pytest.raises(uc.CycleInfeasible) as excinfo:
        uc._refuse_splice_into_a_detach_cone(meta_b, k_s, float(plan_b.dt),
                                             int(plan_b.n_knots))
    assert excinfo.value.code == uc.REPLAN_WINDOW
    assert 'detach knots' in ' '.join(excinfo.value.reasons)
    uc._refuse_splice_into_a_detach_cone(meta_b, 3, float(plan_b.dt),
                                         int(plan_b.n_knots))


@pytest.mark.parametrize('k_s', [1, 2])
def test_the_first_bound_refuses_a_plan_that_does_not_state_the_flag(
        throw, k_s):
    """Fail closed: the same from-rest THROW, its meta rebuilt without the
    field, is refused at knots 1..2 exactly as before 2026-12-14."""
    plan, meta = throw
    with pytest.raises(uc.CycleInfeasible) as excinfo:
        uc._refuse_splice_into_a_detach_cone(
            _without_follows_release(meta), k_s, float(plan.dt),
            int(plan.n_knots))
    assert excinfo.value.code == uc.REPLAN_WINDOW
    assert 'detach knots' in ' '.join(excinfo.value.reasons)


def test_a_from_rest_plan_splices_at_knot_2_and_keeps_its_head(throw, limits,
                                                               geom, sites):
    """A plan whose seed followed no release has no cone at knots 1..2, so a
    splice at knot 2 is judged like any other: seam check and gate on the
    spliced whole.  The head (knots 0..2) is bit for bit the source, the
    joined plan still follows no release, and the head's own release (knot
    16) is still protected by the second bound (see
    ``test_splice_at_refuses_inside_a_releases_detach_cone``)."""
    plan, meta = throw
    p1, _p2 = sites
    k_s = 2
    seed = uc.state_at_knot(plan, meta, k_s)
    assert seed.post_release is False
    goals = uc.CycleGoals(period_s=sg.REST_TAIL_S, settle_site_mm=np.array(
        [p1.cup_mm[0], p1.cup_mm[1], uc.SETTLE_CUP_Z_MM]))
    seg_plan, seg_meta = uc.plan_settle(goals, seed, limits, geom)
    assert seg_meta.follows_release is False
    got_plan, got_meta = uc.splice_at(plan, meta, k_s, seg_plan, seg_meta,
                                      limits, geom)
    for name in ('pose', 'hand_rev'):
        assert np.array_equal(getattr(got_plan, name)[:k_s + 1],
                              getattr(plan, name)[:k_s + 1])
    assert np.array_equal(got_plan.pose_vel[:k_s], plan.pose_vel[:k_s])
    assert got_meta.follows_release is False
    assert got_meta.report.ok


@pytest.mark.parametrize('k_s,needle', [(0, 'head'), (10 ** 6, 'knot')])
def test_splice_at_refuses_a_knot_that_is_not_on_the_plan(throw, catch_segment,
                                                          limits, geom,
                                                          k_s, needle):
    """Knot 0 would leave no head to keep; past the terminal knot there is
    nothing to splice onto."""
    plan, meta = throw
    with pytest.raises(uc.CycleInfeasible) as excinfo:
        uc.splice_at(plan, meta, k_s, catch_segment.plan, catch_segment.meta,
                     limits, geom)
    assert excinfo.value.code == uc.REPLAN_WINDOW
    assert needle in ' '.join(excinfo.value.reasons)


def _with_pose(plan, pose):
    return CyclePlan(pose=pose, pose_vel=plan.pose_vel, hand_rev=plan.hand_rev,
                     hand_vel_rps=plan.hand_vel_rps, dt=plan.dt,
                     catch_k=plan.catch_k, catch_evidence=plan.catch_evidence)


def test_splice_at_refuses_a_pose_overlay_its_cup_track_does_not_carry(
        throw, catch_segment, limits, geom):
    """I-PLAN-10 enforcement: ``splice_at`` re-derives the seam velocity from
    ``meta.cup_plan``, so a pose overlay that left the derived track stale
    (the 2026-10-19 I-CATCH-5 bump) is refused ``CHAIN_DISCONTINUITY`` naming
    ``meta.cup_plan`` instead of reaching the gate as a mystery LIMIT_JERK.

    Recipe (probed 2026-10-19 on the ``throw`` / ``catch_segment`` fixtures,
    k_s = 20): add a constant x offset to ``plan.pose[k_s + 1:]`` WITHOUT
    touching ``meta.cup_plan`` (the seam knot itself stays shared, so
    ``_seam_check`` passes).  Measured: 5.0 mm -> refused ("decomposes to
    -50.0000 but plan.pose holds -45.0000", knot 21); 2e-3 mm -> refused (above
    the 1e-3 mm tolerance); 5e-4 mm -> accepted; 0 -> accepted.  Positions are
    compared, not velocities, because the re-derived seam velocity differs from
    the stored one by a ~1.9 mm/s baseline on a healthy plan.  A pure extend
    (k_s == n - 1) re-derives nothing and is not checked.
    """
    plan, meta = throw
    seg = catch_segment

    def overlaid(off):
        pose = plan.pose.copy()
        pose[K_SPLICE + 1:, 0] += off
        return _with_pose(plan, pose)

    for off in (5.0, 2e-3):
        with pytest.raises(uc.CycleInfeasible) as excinfo:
            uc.splice_at(overlaid(off), meta, K_SPLICE, seg.plan, seg.meta,
                         limits, geom)
        assert excinfo.value.code == uc.CHAIN_DISCONTINUITY
        assert 'meta.cup_plan' in ' '.join(excinfo.value.reasons), off

    # Below the 1 um tolerance (and the untouched control) is accepted.
    for off in (5e-4, 0.0):
        _spliced, new_meta = uc.splice_at(overlaid(off), meta, K_SPLICE,
                                          seg.plan, seg.meta, limits, geom)
        assert new_meta.report.ok, new_meta.report.reasons

    # Not checked at the terminal knot: nothing is re-derived on a pure extend.
    # Driven through the real path: a stale overlay on the plan's LAST knot,
    # spliced at k_s == n - 1, must not be refused for `meta.cup_plan` (it may
    # be refused for something else, e.g. the seam no longer being shared).
    k_end = plan.n_knots - 1
    pose = plan.pose.copy()
    pose[k_end, 0] += 5.0   # an overlay the cup track does not carry, at the tail
    try:
        uc.splice_at(_with_pose(plan, pose), meta, k_end, seg.plan, seg.meta,
                     limits, geom)
    except uc.CycleInfeasible as exc:
        assert 'meta.cup_plan' not in ' '.join(exc.reasons), exc.reasons


def test_a_truncated_head_splice_gates_the_straddle_at_k_s_minus_1(
        throw, catch_segment, limits, geom):
    """I-PLAN-10 corollary: a splice re-derives V[k_s], which moves the
    acceleration jump at k_s - 1, so its gate view must start at k_s - 2
    (``extend_gate_range(..., head_truncated=True)``), one knot earlier than a
    pure extend's k_s - 1.

    Recipe (probed 2026-10-19, ``throw`` + ``catch_segment``, k_s = 20,
    stencil 1): on the spliced plan add d mm/s to ``pose_vel[k_s - 1, 0]`` (the
    "ONE KNOT WIDER" pair of ``test_unified_cycle.py``).  Measured: d = 10 ->
    both views OK; d = 20 -> the k_s - 1 view is OK, the k_s - 2 view is refused
    LIMIT_JERK; d = 40 -> both refuse.  So d = 20 is the defect only the wider
    view sees.
    """
    plan, meta = throw
    seg = catch_segment
    head, _hmeta = uc._head_view(plan, meta, K_SPLICE)
    assert uc.extend_gate_range(head, seg.plan, head_truncated=True)[0] == K_SPLICE - 2
    assert uc.extend_gate_range(head, seg.plan, head_truncated=False)[0] == K_SPLICE - 1
    # The n_gated count grows with the earlier start, consistently.
    assert (uc.extend_gate_range(head, seg.plan, head_truncated=True)[1]
            == uc.extend_gate_range(head, seg.plan)[1] + 1)

    spliced, _m = uc.splice_at(plan, meta, K_SPLICE, seg.plan, seg.meta,
                               limits, geom)
    vel = spliced.pose_vel.copy()
    vel[K_SPLICE - 1, 0] += 20.0
    step = CyclePlan(pose=spliced.pose, pose_vel=vel, hand_rev=spliced.hand_rev,
                     hand_vel_rps=spliced.hand_vel_rps, dt=spliced.dt,
                     catch_k=spliced.catch_k,
                     catch_evidence=spliced.catch_evidence)
    k_from = uc.extend_gate_range(head, seg.plan, head_truncated=True)[0]
    narrow = fz.validate_cycle(uc._gate_view(step, K_SPLICE - 1), limits, geom)
    wide = fz.validate_cycle(uc._gate_view(step, k_from), limits, geom)
    assert narrow.ok, narrow.reasons
    assert not wide.ok and wide.code == fz.LIMIT_JERK, wide.reasons


def test_the_joined_gate_starts_at_the_range_splice_at_and_extend_forward(
        halves, throw, catch_segment, limits, geom, monkeypatch):
    """The ``head_truncated`` flag reaches the gate through the REAL path
    (``splice_at`` -> ``extend`` -> ``_gate_joined`` -> ``extend_gate_range``),
    not just through ``extend_gate_range`` called on its own.

    Recipe (probed 2026-10-19): wrap ``uc._gate_from_knot`` (the narrowest seam
    receiving ``k_from``) to record ``k_from`` and call through.  A truncating
    ``splice_at`` at k_s = K_SPLICE records K_SPLICE - 2; a pure extend
    (``splice_at`` at n - 1 of the untruncated first half) records n - 2, i.e.
    its seam knot - 1.
    """
    seen = []
    real = uc._gate_from_knot

    def spy(plan, k_from, *a, **kw):
        seen.append(int(k_from))
        return real(plan, k_from, *a, **kw)

    monkeypatch.setattr(uc, '_gate_from_knot', spy)

    plan, meta = throw
    seg = catch_segment
    uc.splice_at(plan, meta, K_SPLICE, seg.plan, seg.meta, limits, geom)
    assert seen == [K_SPLICE - 2], seen

    del seen[:]
    plan_a, meta_a, plan_b, meta_b = halves
    k_end = plan_a.n_knots - 1
    uc.splice_at(plan_a, meta_a, k_end, plan_b, meta_b, limits, geom)
    assert seen == [k_end - 1], seen
