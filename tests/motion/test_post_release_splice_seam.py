"""I-PLAN-20: a Splice anywhere in a joined Segment's post-release window is
Hand C2 at its seam, and its seam Hand rate is the clamped spline over the
Knots the joined plan carries.

The chained exchange (I-EXCH-5) splices the next lob's plain Catch onto the
streaming joined Segment of Ball B after B's release, while B's Hand comes off
its post-release peak and the Platform un-tilts from the release Tilt (8.6 deg
at the wait Site).  Before the BUG-223 fix the seam Knot took the Hand rate of
a 3-Knot ``decompose`` window, which missed the rate the two neighbouring
Knots are smooth against by up to 0.018 rev/s there.  ``validate_cycle`` Pass
5 reads 320 x that as a Hand knot-acceleration step: 4.80 / 5.49 / 4.92
rev/s^2 at the Knots 0.075 / 0.100 / 0.125 s after the release Knot (span
0.42 s to the touch-down), over the 4.5 rev/s^2 tolerance, so every such
Splice was refused ``HAND_LIMIT_C2`` and the chain had to wait 0.15 s after
B's release.  The Hand path itself was smooth: the same Splices carry
-466 rev/s^2 on both sides of the seam.

Measured 2026-12-15 (``scratchpad/deb9/seam/window.py``, uncommitted; real
planner, wait Site, Dwell 0.45 s, the launch release shape, live limits):
with the fix every Knot from the release Knot + 3 to the record's end - 1
plans at spans 0.30 / 0.42 / 0.50 s, the seam step is below 1e-11 rev/s^2 and
the largest step on a neighbouring Knot is 1.66 rev/s^2 (2.97-3.04 before).
The three Knots at and after the release Knot stay refused: the release Knot
needs a release seed, and the next two are the protected block of I-PLAN-11.

Unmarked and parallel-safe: pure planner code, no filesystem, no ports.
"""
from __future__ import annotations

import numpy as np
import pytest

from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as st
from jugglebot.motion.trajectory import cup_realize as cr
from jugglebot.motion.trajectory import feasibility as fz

from tests.launch_shape import launch_release_acc_step
from tests.motion.test_hand_drop_rate_c2 import _hermite_jump

DT = 0.025
DWELL = 0.45
W = np.array([-50.0, 0.0])
POINT = np.array([448.0, 440.0, 1100.0])
LATENCY = 0.115
#: Splice to touch-down (s) of the plain Catch each Knot is tried with.
SPAN_S = 0.42
#: Below this a Hand knot-acceleration step is float noise (rev/s^2).
SEAM_C2_NOISE = 1e-6


class _Chain:
    """Ball B's joined Segment at the wait Site (plain Catch, then the joined
    upgrade), as ``nominate.walk_chained_exchange`` builds it."""

    def __init__(self):
        self.cfg = sg.SegmentConfig(planner_mode='pose',
                                    release_acc_step=launch_release_acc_step())
        self.limits, self.geom = nom.default_limits(), nom._default_geom()
        self.seed = nom.rest_state(np.array([W[0], W[1], st.REST_CUP_Z_MM]))
        self.land = np.array([W[0], W[1], st.CATCH_CUP_Z_MM])
        self.vel = nom._joined_lob_vel(POINT, W)
        reaim = hc.HumanCatchPolicy(home_xy_mm=W).reaim_min_lead_s
        t_now = 100.0
        t_b = t_now + nom.JOINED_LEAD_S
        emit = nom._UpgradeEmitter(self.seed, self.cfg, self.limits, self.geom,
                                   LATENCY, None)
        plain = sc.compile_human_catch(self.land, self.vel, t_b, t_now,
                                       nom.JOINED_LOOKAHEAD_S)
        exb = ex.SkillExecutor(plain, emit.installer,
                               dispatch_lookahead_s=nom.JOINED_LOOKAHEAD_S)
        exb.tick(t_now + 1e-6)
        up = exb.upgrade_live_catch(
            t_now + 1e-6 + LATENCY,
            xc.joined_point_throw(self.land, t_b, POINT, 1.0, DWELL, W, 0.40),
            min_lead_s=reaim)
        assert up.accepted, up.message
        self.record = emit.record
        rel = self.record.meta.releases
        assert len(rel) == 1
        self.k_rel = int(round(float(rel[-1].t_s) / DT))
        self.n = int(self.record.plan.n_knots)

    def plain_catch_at(self, k_s, span_s=SPAN_S):
        """C's plain Catch asked so its Splice is Knot ``k_s`` of B's record
        and its touch-down ``span_s`` later.  Returns (install result, record
        or None)."""
        t_splice = self.record.t0_s + k_s * DT
        t_c = t_splice + span_s
        # the Splice is the first Knot at or after the ask + LEAD_S
        t_p = t_splice - sc.LEAD_S - 0.001
        t_rel = self.record.t0_s + self.k_rel * DT
        plain = sc.compile_human_catch(
            self.land, self.vel, t_c, t_p, nom.JOINED_LOOKAHEAD_S,
            catch_open_abs_s=t_rel + xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S)
        emit = nom._UpgradeEmitter(self.seed, self.cfg, self.limits, self.geom,
                                   LATENCY, None)
        emit.record = self.record
        exc = ex.SkillExecutor(plain, emit.installer,
                               dispatch_lookahead_s=nom.JOINED_LOOKAHEAD_S)
        exc.tick(t_p + 1e-6)
        assert emit.calls, 'the plain Catch was never asked'
        res = emit.calls[-1][1]
        return res, (emit.record if res.accepted else None)


@pytest.fixture(scope='module')
def chain():
    return _Chain()


def test_the_chain_fixture_is_the_case_the_map_was_made_on(chain):
    """B releases at Knot 34 of a 51-Knot record, tilted 8.6 deg, with no
    declared release step (the launch default is the continuous release), so
    every Splice after it is a truncated-head Splice in a tilted series."""
    assert (chain.k_rel, chain.n) == (34, 51)
    tilt = np.degrees(np.linalg.norm(chain.record.meta.tilts[chain.k_rel]))
    assert tilt == pytest.approx(8.63, abs=0.05)
    assert not chain.record.plan.release_step_knots


#: Every Knot from the first one outside the protected block (release Knot +
#: ``protected_release_knots()`` + 1) to the last one that still truncates B.
POST_RELEASE_KNOTS = list(range(37, 50))


@pytest.mark.parametrize('k_s', POST_RELEASE_KNOTS)
def test_a_plain_catch_spliced_after_the_release_is_hand_c2_at_the_seam(
        chain, k_s):
    """Accepted at Knot ``k_s``; the seam Hand rate IS the 3-Knot clamped
    spline over the joined Hand Knots with the neighbours' carried rates; the
    Hand acceleration is continuous at the seam to float noise; the plan
    passes the unchanged gate whole; nothing at or before the seam moves
    except the seam Knot's rate."""
    assert k_s > chain.k_rel + uc.protected_release_knots()
    res, rec = chain.plain_catch_at(k_s)
    assert res.accepted, '%s: %s' % (res.code, res.message)
    assert res.splice_k == k_s
    plan, head = rec.plan, chain.record.plan

    want = cr._clamped_spline_rates(
        np.array(plan.hand_rev[k_s - 1:k_s + 2], dtype=float), DT,
        float(plan.hand_vel_rps[k_s - 1]), float(plan.hand_vel_rps[k_s + 1]))[1]
    assert float(plan.hand_vel_rps[k_s]) == pytest.approx(want, abs=1e-12)

    jump = _hermite_jump(plan.hand_rev, plan.hand_vel_rps)   # jump[k-1] = knot k
    assert abs(float(jump[k_s - 1])) < SEAM_C2_NOISE
    tol = fz.HAND_C2_TOL_MARGIN * float(chain.limits.hand_acc_limit_rps2)
    assert abs(float(jump[k_s - 2])) < tol and abs(float(jump[k_s])) < tol
    rep = fz.validate_cycle(plan, chain.limits, chain.geom)
    assert rep.code == fz.OK, rep.reasons

    # The head is carried bit for bit and the seam position is pinned.
    assert np.array_equal(plan.pose[:k_s + 1], head.pose[:k_s + 1])
    assert np.array_equal(plan.hand_rev[:k_s + 1], head.hand_rev[:k_s + 1])
    assert np.array_equal(plan.pose_vel[:k_s], head.pose_vel[:k_s])
    assert np.array_equal(plan.hand_vel_rps[:k_s], head.hand_vel_rps[:k_s])
    # The pose rate at the seam is still the window's re-derivation.
    window_pv, _hv = uc._seam_velocity(rec.meta.cup_plan, rec.meta.tilts, k_s,
                                       chain.limits)
    assert np.array_equal(plan.pose_vel[k_s], window_pv)


@pytest.mark.parametrize('k_s, floor', [(37, 4.7), (38, 5.3), (39, 4.8)])
def test_the_windows_hand_rate_would_step_past_the_gate_at_these_knots(
        chain, k_s, floor):
    """The regression guard: with the 3-Knot window's Hand rate at the seam
    (the rule before BUG-223) the same joined Knots carry a Hand step over
    the gate's tolerance, which is what refused these Splices
    ``HAND_LIMIT_C2`` (measured 4.80 / 5.49 / 4.92 rev/s^2).  The Knot
    positions are the same in both: only the seam rate differs, by under
    0.02 rev/s."""
    res, rec = chain.plain_catch_at(k_s)
    assert res.accepted
    plan = rec.plan
    _pv, window_hv = uc._seam_velocity(rec.meta.cup_plan, rec.meta.tilts, k_s,
                                       chain.limits)
    assert abs(window_hv - float(plan.hand_vel_rps[k_s])) < 0.02
    old = np.array(plan.hand_vel_rps, dtype=float)
    old[k_s] = window_hv
    jump = _hermite_jump(plan.hand_rev, old)
    tol = fz.HAND_C2_TOL_MARGIN * float(chain.limits.hand_acc_limit_rps2)
    assert abs(float(jump[k_s - 1])) > floor > tol


@pytest.mark.parametrize('k_s', [34, 35, 36])
def test_the_release_knot_and_the_protected_block_stay_refused(chain, k_s):
    """Not this contract's to open: a Splice AT the release Knot is seeded
    without the release state and the cup QP has no solution, and the two
    Knots after it are the protected block (I-PLAN-11), which ``splice_at``
    refuses by name whatever the segment is."""
    res, rec = chain.plain_catch_at(k_s)
    assert not res.accepted and rec is None
    if k_s > chain.k_rel:
        with pytest.raises(uc.CycleInfeasible) as err:
            uc._refuse_splice_into_a_detach_cone(chain.record.meta, k_s, DT,
                                                 chain.n)
        assert err.value.code == uc.REPLAN_WINDOW
