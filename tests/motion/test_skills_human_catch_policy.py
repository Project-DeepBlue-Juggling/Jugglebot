"""``motion/skills/human_catch.HumanCatchPolicy`` -- rules A-H of the
human_catch Pattern (PWAY-11 P2, U4; ``design-human-catch.md`` section 2.3) and
the design's two walk-throughs (section 3).

The walk-through tests are pinned to what the reach SWEEP actually shows
(``tools/probes/human_catch_reach.py``, run 2026-11-18, wait Site (-50, 0) mm,
Sitting limits 600 / 8000 / 200000 mm/s, apex 1.9 m), not to the design's rough
guesses; each cites the sweep cell it pins.  Facts the sweep established:

* the first plan has a HARD lead floor near 0.51 s (lead 0.50 refuses even a
  zero move ``CATCH_CLOSING_SPEED``; 0.525 accepts);
* at the design's proposed first-plan lead 0.55 the reach is only 20-50 mm
  (jerk, margin), against about 69 mm in the design; at 0.60 s it is 100 mm in
  every direction;
* from 0.60 s on the reach is bounded by the cup WORKSPACE box (``|xy| <= 150
  mm`` per axis, ``SETTLE_SITE``), not by the legs: from W = (-50, 0) that is
  +200 mm in +x, 100 in -x, 150 in y.  A Landing at 300 mm is refused for the
  box at EVERY lead, not for ``LIMIT_VEL`` as the design guessed;
* a re-aim below about 0.50 s of lead is refused for jerk whatever its size.

The real-planner tests solve one Segment each (0.03-2 s, more on a loaded
box); the pure-policy tests do not.
"""

from __future__ import annotations

import importlib.util
import re
import math
import os

import numpy as np
import pytest

from jugglebot.motion.skills import human_catch as hc
from jugglebot.motion.trajectory.cup_cycle import CupCycleConfig

_PROBE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                      'tools', 'probes', 'human_catch_reach.py')

HOME = (-50.0, 0.0)
VEL = (0.0, 0.0, -4580.0)


def _probe():
    spec = importlib.util.spec_from_file_location('human_catch_reach', _PROBE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _evt(x, y, t_land, tid=1, seq=0, rev=0, age=0.0, final=False):
    return hc.HumanThrowEvt(track_id=tid, flight_seq=seq, revision=rev,
                            landing_mm=(x, y, 830.0), landing_vel_mm_s=VEL,
                            landing_time_s=t_land, fit_age_s=age, final=final)


def _waiting(**kw):
    # plan_lead_s inf: the design's original rule B (plan at once); the plan
    # window has its own tests at the end of this file (U5a)
    kw.setdefault('plan_lead_s', math.inf)
    p = hc.HumanCatchPolicy(home_xy_mm=HOME, **kw)
    p.opening_done()
    return p


# -- constructor: every decision is a parameter at the design's value --------

def test_defaults_are_the_designs_proposed_values():
    p = hc.HumanCatchPolicy()
    assert p.first_lead_s == 0.55                 # D3
    assert p.plan_lead_s == 0.62                  # U5a plan window (DECIDED)
    assert p.assoc_radius_mm == 400.0             # D4
    assert p.reaim_authority_mm == 50.0           # D5
    assert p.resend_max == 2                      # D6
    assert (p.mean_n, p.wait_radius_mm, p.wait_deadband_mm) == (5, 0.0, 20.0)  # D7 DECIDED fixed
    assert (p.clear_s, p.return_s) == (0.3, 1.0)  # D8 DECIDED 2026-11-21
    assert p.nominal_apex_m == 1.9                # D9
    assert p.writes_memory is False               # rule G
    np.testing.assert_allclose(p.nominal_arrival_vel_mm_s(),
                               [0, 0, -4580.0], atol=10.0)


def test_the_workspace_mirror_matches_the_planners_box():
    assert hc.HumanCatchPolicy().workspace_half_mm == pytest.approx(
        1000.0 * CupCycleConfig().workspace_xy_m)


@pytest.mark.parametrize('kw', [dict(first_lead_s=-1.0),
                                dict(assoc_radius_mm=float('nan')),
                                dict(mean_n=0), dict(resend_max=-1),
                                dict(nominal_apex_m=0.5),
                                dict(home_xy_mm=(400.0, 0.0))])
def test_a_bad_parameter_is_refused(kw):
    with pytest.raises(ValueError):
        hc.HumanCatchPolicy(**kw)


def test_the_pattern_starts_in_opening_and_waits_after_the_opening_rest():
    p = hc.HumanCatchPolicy(home_xy_mm=HOME)
    assert p.phase == hc.OPENING
    d = p.on_event(_evt(-50, 0, 1.0), now_s=0.3)
    assert d.kind == hc.IGNORE and d.reason == hc.BUSY
    p.opening_done()
    assert p.phase == hc.WAITING


# -- rule A: association ------------------------------------------------------

def test_a_landing_beyond_the_radius_is_not_thrown_at_the_robot():
    p = _waiting()
    d = p.on_event(_evt(-50 + 401.0, 0.0, 1.0), now_s=0.0)
    assert d.kind == hc.IGNORE and d.reason == hc.NOT_AT_ROBOT
    assert d.log and 'not thrown at the robot' in d.log
    assert p.phase == hc.WAITING
    # and it never pulls the wait Site
    assert p.mean_landing_xy() is None


def test_a_second_ball_during_a_catch_is_busy_and_cannot_steal_it():
    p = _waiting()
    assert p.on_event(_evt(-50, 0, 0.8, tid=1), now_s=0.0).kind == hc.PLAN
    assert p.phase == hc.CATCHING
    d = p.on_event(_evt(-40, 10, 0.9, tid=2), now_s=0.1)
    assert d.kind == hc.IGNORE and d.reason == hc.BUSY
    assert p.claimed_key == (1, 0)


# -- rule B: first plan ---------------------------------------------------------

def test_revision_zero_with_enough_lead_and_a_fresh_fit_is_planned():
    p = _waiting()
    d = p.on_event(_evt(-20, 30, 0.70, age=0.03), now_s=0.0)
    assert d.kind == hc.PLAN and d.key == (1, 0)
    assert d.lead_s == pytest.approx(0.70)
    assert d.dist_mm == pytest.approx(np.hypot(30, 30))
    assert p.phase == hc.CATCHING and p.claimed == 1


def test_a_lead_below_the_first_plan_lead_is_declined_for_good():
    p = _waiting()
    d = p.on_event(_evt(-50, 0, 0.549), now_s=0.0)
    assert d.reason == hc.LEAD_TOO_SHORT
    # a later revision does not get a second chance: the lead only shrinks,
    # and the key stays declined even if a (hypothetical) lead were long
    d2 = p.on_event(_evt(-50, 0, 5.0, rev=1), now_s=0.1)
    assert d2.kind == hc.IGNORE and d2.reason == hc.KEY_DECLINED
    assert p.phase == hc.WAITING and p.claimed == 0


def test_the_lead_boundary_is_inclusive():
    p = _waiting()
    assert p.on_event(_evt(-50, 0, 0.55), now_s=0.0).kind == hc.PLAN


def test_only_revision_zero_may_start_a_catch():
    p = _waiting()
    d = p.on_event(_evt(-50, 0, 0.9, rev=1), now_s=0.0)
    assert d.reason == hc.NOT_FIRST_REVISION


def test_a_stale_fit_is_declined():
    p = _waiting()
    d = p.on_event(_evt(-50, 0, 0.9, age=0.06), now_s=0.0)
    assert d.reason == hc.STALE_FIT


def test_each_decline_is_logged_once_per_key_with_its_reason():
    p = _waiting()
    d1 = p.on_event(_evt(-50, 0, 0.40, rev=0), now_s=0.0)
    d2 = p.on_event(_evt(-50, 0, 0.40, rev=1), now_s=0.02)
    d3 = p.on_event(_evt(-50, 0, 0.40, rev=2), now_s=0.04)
    assert d1.log and 'lead 0.400' in d1.log and 'id 1 seq 0' in d1.log
    assert d2.log and d3.log is None        # KEY_DECLINED logged once, then quiet
    assert [d.reason for d in p.declines] == [
        hc.LEAD_TOO_SHORT, hc.KEY_DECLINED, hc.KEY_DECLINED]


def test_a_new_flight_of_the_same_track_is_a_new_key():
    p = _waiting()
    p.on_event(_evt(-50, 0, 0.40, tid=7, seq=0), now_s=0.0)
    assert p.on_event(_evt(-50, 0, 1.0, tid=7, seq=1), now_s=0.0).kind == hc.PLAN


# -- rule E: continue or end (an allowlist) --------------------------------------

def _catching():
    p = _waiting()
    assert p.on_event(_evt(-50, 0, 0.8), now_s=0.0).kind == hc.PLAN
    return p


@pytest.mark.parametrize('code', ['MISSED_CATCH', 'NO_LANDING',
                                  'LIMIT_VEL', 'UNVERIFIED', 'HAND_STROKE',
                                  'LIMIT_ACC', 'LIMIT_JERK', 'WORKSPACE',
                                  'WINDOW_TOO_SHORT', 'ORIGIN_TOO_LATE',
                                  'SPLICE_TOO_LATE', 'STALE_STATE',
                                  'CATCH_CLOSING_SPEED', 'SETTLE_SITE',
                                  # 2026-12-12: a validate_cycle code, refused
                                  # before anything is sent (it ended the
                                  # Attempt before)
                                  'HAND_LIMIT_C2'])
def test_allowlisted_codes_continue_the_attempt(code):
    p = _catching()
    out = p.on_executor_done(code, moved=False)
    assert out.next == hc.TO_WAITING and p.phase == hc.WAITING
    p = _catching()
    out = p.on_executor_done(code, moved=True)
    assert out.next == hc.TO_RETURNING and p.phase == hc.RETURNING


@pytest.mark.parametrize('code', ['STOPPED', 'ABORTED_FAULT',
                                  'ABORTED_MODE_CHANGED', 'LANE_REFUSED',
                                  'REJECTED_MOCAP_STALE', 'REJECTED_NO_BALL',
                                  'REJECTED_BALL_IN_HAND', 'SOMETHING_NEW', '',
                                  'REJECTED_CYCLE_INFEASIBLE', 'WRONG_MODE',
                                  'GUARD_LATCHED', 'SUPERSEDED_BY_HOLD',
                                  'SERVICE_TIMEOUT', 'SERVICE_UNAVAILABLE',
                                  'REJECTED_SITE_OUTSIDE_WORKSPACE', 'MARGIN'])
def test_every_other_code_including_an_unknown_one_ends_the_attempt(code):
    p = _catching()
    out = p.on_executor_done(code, moved=True)
    assert out.next == hc.END_ATTEMPT
    assert out.log and 'HUMAN-CATCH-ENDED' in out.log


def test_a_caught_ball_goes_to_holding():
    p = _catching()
    assert p.on_executor_done('COMPLETED').next == hc.TO_HOLDING
    assert p.phase == hc.HOLDING


def test_the_continue_codes_are_defined_names_in_the_code_base():
    """The allowlist may only name codes that exist: a typo would make a real
    refusal end the Attempt silently."""
    from jugglebot.motion.skills import executor as ex
    named = {'MISSED_CATCH': ex.MISSED_CATCH, 'NO_LANDING': ex.NO_LANDING,
             'ORIGIN_TOO_LATE': ex.ORIGIN_TOO_LATE,
             'SPLICE_TOO_LATE': ex.SPLICE_TOO_LATE,
             'WINDOW_TOO_SHORT': ex.WINDOW_TOO_SHORT,
             'UNREACHABLE': ex.UNREACHABLE}
    for name, value in named.items():
        assert name == value and name in hc.CONTINUE_CODES
    # U5a (verified 2026-11-18): every listed code is a constant some layer
    # of the install path really returns as InstallResult.code; the
    # REJECTED_CYCLE_INFEASIBLE wrapper is only ever the MESSAGE
    import inspect
    from jugglebot.motion import unified_cycle as uc
    from jugglebot.motion.trajectory import cup_cycle as cc
    from jugglebot.motion.trajectory import feasibility as feas
    cup_reasons = set(re.findall(r"reason='([A-Z_]+)'", inspect.getsource(cc)))
    cup_reasons |= {'INFEASIBLE', 'SINGULAR'}
    feas_codes = {getattr(feas, n) for n in dir(feas)
                  if n.isupper() and isinstance(getattr(feas, n), str)}
    known = (set(named) | cup_reasons | feas_codes
             | {uc.TILT_PIN, uc.POSE_WINDOW, uc.REPLAN_WINDOW})
    assert hc.CONTINUE_CODES <= known, hc.CONTINUE_CODES - known
    assert uc.OUTCOME_CODE not in hc.CONTINUE_CODES


# -- rule F: the debounced cup ------------------------------------------------------

def _holding():
    p = _catching()
    p.on_executor_done('COMPLETED')
    return p


def test_holding_clears_after_continuous_empty():
    p = _holding()
    assert not p.observe_cup(hc.CUP_SEATED, 10.0)
    assert not p.observe_cup(hc.CUP_EMPTY, 10.1)
    assert not p.observe_cup(hc.CUP_EMPTY, 10.39)   # clear_s 0.3 (D8, DECIDED)
    assert p.observe_cup(hc.CUP_EMPTY, 10.41)
    assert p.phase == hc.RETURNING


def test_a_seated_sample_restarts_the_debounce():
    p = _holding()
    p.observe_cup(hc.CUP_EMPTY, 10.0)
    p.observe_cup(hc.CUP_SEATED, 10.3)
    assert not p.observe_cup(hc.CUP_EMPTY, 10.4)
    assert not p.observe_cup(hc.CUP_EMPTY, 10.69)
    assert p.observe_cup(hc.CUP_EMPTY, 10.71)


def test_unknown_never_counts_as_empty_so_a_dead_sensor_holds():
    p = _holding()
    for k in range(200):
        assert not p.observe_cup(hc.CUP_UNKNOWN, 10.0 + 0.1 * k)
    assert p.phase == hc.HOLDING
    # and UNKNOWN breaks a running EMPTY streak
    p.observe_cup(hc.CUP_EMPTY, 40.0)
    p.observe_cup(hc.CUP_UNKNOWN, 40.3)
    assert not p.observe_cup(hc.CUP_EMPTY, 40.6)


def test_the_cup_is_only_read_in_holding():
    p = _waiting()
    assert p.observe_cup(hc.CUP_EMPTY, 1.0) is False
    assert p.observe_cup(hc.CUP_EMPTY, 9.0) is False
    assert p.phase == hc.WAITING


# -- the wait Site -----------------------------------------------------------------------

def _land(p, xy, tid):
    """Register a Landing as a declined-for-lead event (it informs W only)."""
    return p.on_event(_evt(xy[0], xy[1], 0.1, tid=tid), now_s=0.0)


def test_with_no_landings_the_wait_site_is_home():
    p = _waiting()
    np.testing.assert_array_equal(p.target_wait_xy_mm(), HOME)


def test_the_wait_site_is_the_mean_of_the_last_five_landings():
    p = _waiting(wait_radius_mm=500.0)
    pts = [(-50 + 10 * k, 5.0 * k) for k in range(8)]
    for i, xy in enumerate(pts):
        _land(p, xy, tid=i + 1)
    expect = np.mean(pts[-5:], axis=0)
    np.testing.assert_allclose(p.mean_landing_xy(), expect)
    np.testing.assert_allclose(p.target_wait_xy_mm(), expect)


def test_the_latest_revision_of_a_key_replaces_its_landing():
    p = _waiting(wait_radius_mm=500.0)
    p.on_event(_evt(-50, 0, 0.1, rev=0), now_s=0.0)
    p.on_event(_evt(-10, 0, 0.1, rev=1), now_s=0.0)
    np.testing.assert_allclose(p.mean_landing_xy(), [-10.0, 0.0])


def test_the_wait_site_is_clamped_about_home_and_into_the_workspace():
    p = _waiting(wait_radius_mm=150.0)               # radius 150, box 150
    for i in range(5):
        _land(p, (100.0, 120.0), tid=i + 1)          # mean far from home
    t = p.target_wait_xy_mm()
    assert np.linalg.norm(t - np.array(HOME)) <= 150.0 + 1e-9
    assert np.all(np.abs(t) <= 150.0 + 1e-9)
    q = _waiting(wait_radius_mm=0.0)                 # a fixed Site
    for i in range(5):
        _land(q, (100.0, 120.0), tid=i + 1)
    np.testing.assert_array_equal(q.target_wait_xy_mm(), HOME)


def test_the_default_wait_site_is_fixed_whatever_the_landings():
    # D7 DECIDED (owner, 2026-11-21): wait_radius_mm 0 by default, so the
    # mean never moves W; the moving Site stays reachable via the parameter.
    p = _waiting()
    for i in range(5):
        _land(p, (100.0, 120.0), tid=i + 1)
    np.testing.assert_array_equal(p.target_wait_xy_mm(), HOME)
    xy, moved = p.begin_return()
    assert not moved
    np.testing.assert_array_equal(xy, HOME)
    np.testing.assert_array_equal(p.wait_xy_mm, HOME)


def test_the_moving_wait_site_still_works_when_the_radius_is_set():
    p = _waiting(wait_radius_mm=150.0)
    for i in range(5):
        _land(p, (-50.0 + 100.0, 0.0), tid=i + 1)    # mean +100 mm in x
    xy, moved = p.begin_return()
    assert moved
    np.testing.assert_allclose(xy, [50.0, 0.0])
    np.testing.assert_allclose(p.wait_xy_mm, [50.0, 0.0])


def test_the_wait_site_moves_only_in_returning_and_past_the_deadband():
    p = _waiting(wait_radius_mm=500.0)
    _land(p, (-50.0 + 19.0, 0.0), tid=1)             # 19 mm < 20 mm deadband
    xy, moved = p.begin_return()
    assert not moved
    np.testing.assert_array_equal(xy, HOME)
    np.testing.assert_array_equal(p.wait_xy_mm, HOME)
    _land(p, (-50.0 + 61.0, 0.0), tid=2)             # mean +40 mm
    xy, moved = p.begin_return()
    assert moved
    np.testing.assert_allclose(xy, [-10.0, 0.0])
    np.testing.assert_allclose(p.wait_xy_mm, [-10.0, 0.0])


def test_a_landing_declined_as_not_at_robot_does_not_move_the_wait_site():
    p = _waiting()
    _land(p, (-50.0 + 450.0, 0.0), tid=1)
    assert p.mean_landing_xy() is None


# -- n_throws / goal end ---------------------------------------------------------------

def test_a_bounded_attempt_finishes_between_throws_never_inside_one():
    p = _waiting(n_throws=2)
    p.on_event(_evt(-50, 0, 0.8, tid=1), now_s=0.0)
    assert not p.finished()                          # CATCHING
    p.on_executor_done('MISSED_CATCH')
    assert not p.finished()                          # RETURNING
    p.begin_return()
    p.return_done()
    assert not p.finished()                          # 1 of 2
    p.on_event(_evt(-50, 0, 0.8, tid=2), now_s=0.0)
    p.on_executor_done('LIMIT_JERK', moved=False)
    assert p.finished()


# -- the Landing is never blended with the prior (Pattern prior = a gate) ------------

def test_the_decision_does_not_touch_the_landing():
    """The policy hands the node the event, not a blended Landing: the aim is
    the event's, whatever the running mean says."""
    p = _waiting()
    for i in range(5):
        _land(p, (-100.0, 40.0), tid=10 + i)
    e = _evt(-3.14159, 77.7, 0.9, tid=99)
    d = p.on_event(e, now_s=0.0)
    assert d.kind == hc.PLAN
    assert e.landing_mm[0] == -3.14159 and e.landing_mm[1] == 77.7


# -- the walk-throughs, pinned to the sweep (real planner) ------------------------------

def test_walkthrough_1_first_plan_150mm_at_lead_070_is_admissible_in_x():
    """Design section 3 case 1, step 2.  Sweep (apex 1.9, W (-50, 0), lead
    0.70): +x reach 200 mm, so 150 mm in +x is ADMISSIBLE (the design guessed
    'near the edge'); in -x the box (x >= -150) stops it at 100 mm."""
    reach = _probe()
    p = _waiting()
    d = p.on_event(_evt(-50 + 150.0, 0.0, 0.70, age=0.0), now_s=0.0)
    assert d.kind == hc.PLAN and d.lead_s == pytest.approx(0.70)
    r = reach.check_reach(150.0, 0.0, 0.70)
    assert r.ok and r.code == 'OK', (r.code, r.margin)
    r_minus = reach.check_reach(-150.0, 0.0, 0.70)
    assert not r_minus.ok and r_minus.code == 'SETTLE_SITE'


def test_walkthrough_1_the_40mm_refinement_at_lead_045_is_refused_for_jerk():
    """Design step 4.  Sweep (re-aim, first plan 0 and 100 mm at lead 0.70):
    EVERY re-aim of 10-100 mm with 0.45 s left is refused (leg jerk, up to
    LIMIT_ACC / INFEASIBLE at 0.35 s); the design's guess of a jerk refusal
    stands.  The first Segment flies on (rule: a refused re-aim ends
    re-aiming for that Catch, it moves nothing)."""
    reach = _probe()
    r = reach.check_reaim(150.0, 0.70, 0.45, 40.0)
    assert r is not None            # the 150 mm first plan installs
    assert not r.ok and r.code in ('LIMIT_JERK', 'MARGIN'), (r.code,
                                                            r.margin)
    assert r.limiting == 'jerk'


def test_walkthrough_1_a_refinement_with_more_lead_left_is_admissible():
    """The same 40 mm shift with 0.55 s of lead left is accepted (sweep: all
    10-100 mm shifts at 0.55 and 0.60 s pass the gate; the node's own fences
    -- 0.25 s freeze, 0.35 s contact window -- are separate)."""
    reach = _probe()
    r = reach.check_reaim(100.0, 0.70, 0.55, 40.0)
    assert r is not None and r.ok, (r and (r.code, r.margin))


def test_walkthrough_1_policy_end_to_end_then_the_missed_ball_returns():
    p = _waiting()
    assert p.on_event(_evt(100.0, 0.0, 0.70), now_s=0.0).kind == hc.PLAN
    out = p.on_executor_done('MISSED_CATCH', moved=True)
    assert out.next == hc.TO_RETURNING
    # the Landing 150 mm from home entered the running mean
    np.testing.assert_allclose(p.mean_landing_xy(), [100.0, 0.0])


def test_walkthrough_2_a_300mm_landing_is_planned_by_the_policy_and_refused_by_the_box():
    """Design section 3 case 2.  The policy does NOT decline it (300 <= 400,
    rule A); the install's gate refuses it -- but for ``SETTLE_SITE`` (the
    +-150 mm cup workspace box, sweep: refused at every lead 0.45-0.80 in
    every direction beyond the box), not ``LIMIT_VEL`` as the design guessed.
    Nothing is sent; the Attempt goes on; the Landing still enters the mean."""
    reach = _probe()
    p = _waiting()
    d = p.on_event(_evt(-50 + 300.0, 0.0, 0.70), now_s=0.0)
    assert d.kind == hc.PLAN and d.dist_mm == pytest.approx(300.0)
    r = reach.check_reach(300.0, 0.0, 0.70)
    assert not r.ok and r.code == 'SETTLE_SITE'
    assert r.wall_s < 1.0                       # refused before any solve
    out = p.on_executor_done(r.code, moved=False)  # the bare gate code (U5a, verified)
    assert out.next == hc.TO_WAITING and p.phase == hc.WAITING
    np.testing.assert_allclose(p.mean_landing_xy(), [250.0, 0.0])
    # W walks toward the owner, but never out of the box or 150 mm of home
    t = p.target_wait_xy_mm()
    assert np.linalg.norm(t - np.array(HOME)) <= 150.0 + 1e-9
    assert np.all(np.abs(t) <= 150.0 + 1e-9)


# -- what the sweep says about D3 (the first-plan lead) ----------------------------------

def test_the_first_plan_lead_floor_is_just_under_the_proposed_d3():
    """Sweep: lead 0.50 refuses even a ZERO move (``CATCH_CLOSING_SPEED``);
    0.55, the proposed D3, accepts it but only about 20-50 mm of move (jerk);
    0.60 accepts 100 mm in all eight directions."""
    reach = _probe()
    r50 = reach.check_reach(0.0, 0.0, 0.50)
    assert not r50.ok and r50.code == 'CATCH_CLOSING_SPEED'
    assert reach.check_reach(0.0, 0.0, 0.55).ok
    assert not reach.check_reach(100.0, 0.0, 0.55).ok       # beyond the 0.55 reach
    for ang in (0.0, 90.0, 180.0, 270.0):
        dx, dy = 100.0 * np.cos(np.radians(ang)), 100.0 * np.sin(np.radians(ang))
        assert reach.check_reach(dx, dy, 0.60).ok, ang


# -- the plan window (U5a, coordinator 2026-11-18: PROPOSED plan_lead_s) -------

def test_an_early_event_is_held_and_planned_once_from_the_latest_revision():
    p = _waiting(plan_lead_s=0.62)
    d = p.on_event(_evt(-50, 0, 1.0, rev=0), now_s=0.0)        # lead 1.0
    assert d.kind == hc.PENDING and d.log and 'HUMAN-CATCH-PENDING' in d.log
    assert p.phase == hc.WAITING and p.claimed == 0
    assert p.poll(0.30) is None                                # lead 0.70
    d = p.on_event(_evt(-20, 10, 1.01, rev=3), now_s=0.32)
    assert d.kind == hc.PENDING and d.log is None
    # an older revision arriving late never replaces a newer one
    p.on_event(_evt(-90, 0, 1.0, rev=2), now_s=0.33)
    d = p.poll(0.40)                                           # lead 0.61
    assert d.kind == hc.PLAN and d.evt.revision == 3
    assert d.evt.landing_mm[:2] == (-20, 10)
    assert p.phase == hc.CATCHING and p.claimed == 1
    assert p.poll(0.45) is None                                # once
    assert p.on_event(_evt(-20, 10, 1.01, rev=4), 0.45).reason == hc.KEY_CLAIMED


def test_an_event_inside_the_window_is_planned_at_once():
    p = _waiting(plan_lead_s=0.62)
    d = p.on_event(_evt(-50, 0, 0.60), now_s=0.0)
    assert d.kind == hc.PLAN and d.evt.revision == 0
    assert p.phase == hc.CATCHING


def test_an_event_below_the_floor_is_declined_and_logged_once():
    p = _waiting(plan_lead_s=0.62)
    d = p.on_event(_evt(-50, 0, 0.50), now_s=0.0)
    assert d.kind == hc.IGNORE and d.reason == hc.LEAD_TOO_SHORT and d.log
    later = [p.on_event(_evt(-50, 0, 0.50, rev=r), now_s=0.01 * r)
             for r in (1, 2, 3)]
    assert all(x.kind == hc.IGNORE for x in later)
    lines = [x.log for x in [d] + later if x.log]
    assert sum('first-plan lead' in ln for ln in lines) == 1, lines
    assert p.claimed == 0 and p.phase == hc.WAITING


def test_a_held_key_first_polled_below_the_floor_is_declined_once():
    p = _waiting(plan_lead_s=0.62)
    assert p.on_event(_evt(-50, 0, 1.0), now_s=0.0).kind == hc.PENDING
    d = p.poll(0.50)                                           # lead 0.50
    assert d.kind == hc.IGNORE and d.reason == hc.LEAD_TOO_SHORT and d.log
    assert p.poll(0.51) is None and p.claimed == 0


def test_a_held_key_makes_a_second_ball_busy():
    p = _waiting(plan_lead_s=0.62)
    p.on_event(_evt(-50, 0, 1.0, tid=1), now_s=0.0)
    d = p.on_event(_evt(-50, 0, 1.0, tid=2), now_s=0.0)
    assert d.kind == hc.IGNORE and d.reason == hc.BUSY


def test_the_plan_window_cannot_open_below_the_floor():
    with pytest.raises(ValueError):
        hc.HumanCatchPolicy(first_lead_s=0.55, plan_lead_s=0.5)


# -- the edge aim (owner, 2026-11-27, plan human-partner-juggling.md P3) ------------------

def _plan(p, x, y, lead=0.62, **kw):
    d = p.on_event(_evt(x, y, lead, **kw), now_s=0.0)
    assert d.kind == hc.PLAN, d
    return d


def test_the_edge_aim_default_is_the_cups_capture_radius():
    """DECIDED 35 mm, sourced from the Cup radius (``hand_radius_mm``): if
    either moves, this asks whether the other should."""
    import jugglebot.hardware_config as hw
    assert hc.HumanCatchPolicy().edge_aim_mm == 35.0
    assert hc.HumanCatchPolicy().edge_aim_mm == float(hw.GEOM_HAND_RADIUS_MM)


@pytest.mark.parametrize('fit, edge', [
    ((160.0, 0.0), (150.0, 0.0)),          # +x, 10 mm out
    ((-50.0, -180.0), (-50.0, -150.0)),    # -y, 30 mm out
    ((-185.0, 20.0), (-150.0, 20.0)),      # -x, exactly 35 mm out (inclusive)
    ((151.0, 145.0), (150.0, 145.0)),      # the 2026-11-27 bag's first refused lob
])
def test_a_fit_up_to_35mm_outside_aims_at_the_nearest_edge_point(fit, edge):
    p = _waiting()
    d = _plan(p, *fit)
    assert d.evt.landing_mm == pytest.approx((edge[0], edge[1], 830.0), abs=1e-12)
    assert d.evt.landing_vel_mm_s == VEL and d.evt.landing_time_s == 0.62
    assert d.fit_mm == (fit[0], fit[1], 830.0)
    assert d.outside_mm == pytest.approx(np.hypot(fit[0] - edge[0], fit[1] - edge[1]))
    assert d.log.startswith('HUMAN-CATCH-EDGE-AIM id 1 seq 0 rev 0: Fit Landing (%.0f, %.0f) mm'
                            % fit)
    assert 'aims at the box edge (%.0f, %.0f) mm' % edge in d.log
    assert p.edge_aims == 1 and p.phase == hc.CATCHING


def test_a_corner_counts_the_distance_to_the_box_not_each_axis():
    # (170, 170): 28.3 mm from the corner -> the corner
    d = _plan(_waiting(), 170.0, 170.0)
    assert d.evt.landing_mm[:2] == (150.0, 150.0)
    assert d.outside_mm == pytest.approx(20.0 * math.sqrt(2.0))
    # (175, -180): 25 and 30 mm per axis, 39.1 mm from the corner -> refused as before
    e = _evt(175.0, -180.0, 0.62)
    d = _waiting().on_event(e, now_s=0.0)
    assert d.evt is e and d.log is None and d.fit_mm is None


def test_a_fit_35_1mm_outside_is_passed_on_unchanged_and_the_box_refuses_it():
    """Farther out than ``edge_aim_mm`` the policy hands on the Fit itself,
    so the install's gate refuses it ``SETTLE_SITE`` exactly as before (the
    real planner, the reach probe's context)."""
    reach = _probe()
    p = _waiting()
    e = _evt(185.1, 0.0, 0.62)
    d = p.on_event(e, now_s=0.0)
    assert d.kind == hc.PLAN and d.evt is e and d.log is None
    assert d.outside_mm == 0.0 and p.edge_aims == 0
    r = reach.check_reach(185.1 - HOME[0], 0.0, 0.62)
    assert not r.ok and r.code == 'SETTLE_SITE'


def test_inside_the_box_the_aim_is_the_fit_itself():
    for x, y in ((149.9, -150.0), (150.0, 150.0), (-3.0, 77.7)):
        e = _evt(x, y, 0.62)
        d = _waiting().on_event(e, now_s=0.0)
        assert d.evt is e and d.log is None and d.fit_mm is None


def test_an_edge_aim_plans_from_the_latest_revision_at_the_window():
    p = _waiting(plan_lead_s=0.62)
    assert p.on_event(_evt(140.0, 0.0, 0.80), now_s=0.0).kind == hc.PENDING
    assert p.on_event(_evt(170.0, 0.0, 0.80, rev=1), now_s=0.05).kind == hc.PENDING
    d = p.poll(0.20)                     # lead 0.60, inside the window
    assert d.kind == hc.PLAN and d.evt.revision == 1
    assert d.evt.landing_mm[:2] == (150.0, 0.0) and 'EDGE-AIM' in d.log


def test_the_edge_aimed_catch_passes_the_real_gate_where_the_fit_is_refused():
    """The aim exactly on the box edge passes ``_gate_settle_site`` (``>``, not
    ``>=``) and the command-time admissibility check (real planner)."""
    reach = _probe()
    d = _plan(_waiting(), 160.0, 0.0)
    ok = reach.check_reach(d.evt.landing_mm[0] - HOME[0], d.evt.landing_mm[1], 0.62)
    assert ok.ok and ok.code == 'OK', (ok.code, ok.margin)
    raw = reach.check_reach(160.0 - HOME[0], 0.0, 0.62)
    assert not raw.ok and raw.code == 'SETTLE_SITE'


def test_a_reaim_target_gets_the_same_rule_and_is_logged_once_per_throw():
    p = _waiting()
    _plan(p, 0.0, 0.0)
    a, line = p.reaim_target(_evt(165.0, 10.0, 0.62, rev=1), 0.0)
    assert a.landing_mm[:2] == (150.0, 10.0) and a.revision == 1
    assert line.startswith('HUMAN-CATCH-EDGE-REAIM id 1 seq 0 rev 1: Fit Landing (165, 10) mm')
    a2, line2 = p.reaim_target(_evt(170.0, 10.0, 0.62, rev=2), 0.0)
    assert a2.landing_mm[:2] == (150.0, 10.0) and line2 is None
    far = _evt(190.0, 10.0, 0.62, rev=3)                  # 40 mm out: unchanged
    assert p.reaim_target(far, 0.0) == (far, None)
    inside = _evt(100.0, 10.0, 0.62, rev=4)
    assert p.reaim_target(inside, 0.0) == (inside, None)


def test_edge_aim_zero_is_the_old_behaviour_and_a_bad_value_refuses():
    e = _evt(151.0, 0.0, 0.62)
    d = _waiting(edge_aim_mm=0.0).on_event(e, now_s=0.0)
    assert d.evt is e and d.log is None
    for bad in (-1.0, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            hc.HumanCatchPolicy(edge_aim_mm=bad)


def test_the_clip_lives_in_the_policy_only_compile_and_gate_are_unchanged():
    """Every other Pattern's SETTLE_SITE behaviour is untouched: the settle
    gate still refuses a hair past the box and passes its edge, and
    ``compile_human_catch`` still puts the Site at the Landing it is given,
    bit for bit, outside the box too (it never clips)."""
    from jugglebot.motion.skills import schedule as sc
    from jugglebot.motion.trajectory import cup_cycle as cc
    cfg = CupCycleConfig()
    z = 0.5 * (cfg.z_min_m + cfg.z_max_m)
    cc._gate_settle_site(np.array([0.15, -0.15, z]), cfg)
    for xy in ((0.1500001, 0.0), (0.0, -0.1500001)):
        with pytest.raises(cc.CupCycleInfeasible) as ei:
            cc._gate_settle_site(np.array([xy[0], xy[1], z]), cfg)
        assert ei.value.reason == 'SETTLE_SITE'
    s = sc.compile_human_catch(np.array([171.3, -160.7, 830.0]), np.array(VEL),
                               10.62, 10.0, 0.035)
    assert tuple(s.skills[0].site.cup_mm[:2]) == (171.3, -160.7)
    assert tuple(s.skills[0].landing_prior.pos_mm[:2]) == (171.3, -160.7)


# -- landing_drag_k: the lob Fit's drag-like bias correction (IDEA-16) ---------

_LOB_VEL = (-700.0, -500.0, -4300.0)   # a lob travelling away from the thrower


def _lob(x, y, t_land, tid=1, rev=0):
    return hc.HumanThrowEvt(track_id=tid, flight_seq=0, revision=rev,
                            landing_mm=(x, y, 830.0), landing_vel_mm_s=_LOB_VEL,
                            landing_time_s=t_land)


def test_drag_k_defaults_to_zero_and_leaves_the_event_itself():
    p = _waiting()
    assert p.landing_drag_k == 0.0
    e = _lob(-20.0, 30.0, 0.6)
    d = p.on_event(e, now_s=0.0)
    assert d.kind == hc.PLAN and d.evt is e          # bit for bit: same object
    assert p.reaim_target(_lob(-25.0, 31.0, 0.6, rev=1), 0.1)[0].landing_mm \
        == (-25.0, 31.0, 830.0)


def test_drag_k_moves_the_first_aim_back_along_the_lateral_velocity():
    k, lead = 0.05, 0.6
    p = _waiting(landing_drag_k=k)
    d = p.on_event(_lob(-20.0, 30.0, lead), now_s=0.0)
    assert d.kind == hc.PLAN
    np.testing.assert_allclose(
        d.evt.landing_mm, (-20.0 + k * 700.0 * lead, 30.0 + k * 500.0 * lead,
                           830.0))
    assert d.evt.landing_vel_mm_s == _LOB_VEL and d.evt.landing_time_s == lead


def test_drag_k_runs_before_the_edge_aim():
    """A Fit 10 mm outside the box whose correction brings it inside is aimed
    at the corrected point, not clipped; one the correction leaves outside is
    clipped from the corrected point."""
    k, lead = 0.05, 0.6                       # +21 mm in x, +15 in y
    p = _waiting(landing_drag_k=k)
    d = p.on_event(_lob(-160.0, 0.0, lead, tid=1), now_s=0.0)
    assert d.log is None and d.evt.landing_mm[0] == pytest.approx(-139.0)
    p2 = _waiting(landing_drag_k=k)
    d2 = p2.on_event(_lob(-190.0, 0.0, lead, tid=2), now_s=0.0)
    assert 'EDGE-AIM' in d2.log and d2.evt.landing_mm[0] == -150.0
    assert d2.outside_mm == pytest.approx(19.0)


def test_drag_k_on_a_reaim_uses_the_lead_left_and_vanishes_at_touch_down():
    k = 0.05
    p = _waiting(landing_drag_k=k)
    p.on_event(_lob(-20.0, 30.0, 1.0), now_s=0.4)
    late = p.reaim_target(_lob(-20.0, 30.0, 1.0, rev=3), 0.8)[0]
    np.testing.assert_allclose(late.landing_mm[:2],
                               (-20.0 + k * 700.0 * 0.2, 30.0 + k * 500.0 * 0.2))
    at = p.reaim_target(_lob(-20.0, 30.0, 1.0, rev=4), 1.0)[0]
    assert at.landing_mm == (-20.0, 30.0, 830.0)


@pytest.mark.parametrize('k', [-0.01, float('nan'), float('inf')])
def test_a_bad_drag_k_is_refused(k):
    with pytest.raises(ValueError):
        hc.HumanCatchPolicy(landing_drag_k=k)


# -- the re-aim rule and the lob summary line (IDEA-16, 2026-12-01) -----------

def test_reaim_rule_defaults_and_validation():
    p = _waiting()
    assert p.reaim_min_lead_s == 0.43 and p.max_reaims_per_throw == 1
    with pytest.raises(ValueError):
        hc.HumanCatchPolicy(home_xy_mm=HOME, reaim_min_lead_s=-0.1)
    with pytest.raises(ValueError):
        hc.HumanCatchPolicy(home_xy_mm=HOME, max_reaims_per_throw=-1)


def test_a_reaim_ask_below_the_min_lead_is_declined_once_with_a_line():
    p = _waiting()
    cur = _lob(-20.0, 30.0, 0.6)
    p.on_event(cur, now_s=0.0)
    ask = _lob(-5.0, 30.0, 0.6, rev=1)                      # 15 mm move
    reason, line = p.reaim_declined(ask, 0.20)              # lead 0.40 s
    assert reason == 'LEAD'
    assert line.startswith('HUMAN-CATCH-REAIM-DECLINED LEAD id 1 seq 0 rev 1: lead 0.400 s')
    again = p.reaim_declined(_lob(-4.0, 30.0, 0.6, rev=2), 0.21, 0, cur)
    assert again == ('LEAD', None)                          # once per Throw
    assert p.reaims_declined[(1, 0)] == 1


def test_a_decline_for_a_move_inside_the_ask_tolerance_prints_nothing():
    p = _waiting()
    cur = _lob(-20.0, 30.0, 0.6)
    p.on_event(cur, now_s=0.0)
    assert p.reaim_declined(_lob(-15.0, 30.0, 0.6, rev=1), 0.2, 0, cur) \
        == ('LEAD', None)
    assert (1, 0) not in p.reaims_declined


def test_a_reaim_ask_at_or_above_the_min_lead_is_not_declined():
    p = _waiting()
    assert p.reaim_declined(_lob(-5.0, 30.0, 0.6, rev=1), 0.06) == (None, None)
    assert p.reaim_declined(_lob(-5.0, 30.0, 0.6, rev=1), 0.0) == (None, None)


def test_a_second_reaim_is_declined_by_count_and_count_wins_over_lead():
    p = _waiting()
    reason, line = p.reaim_declined(_lob(-5.0, 30.0, 0.9, rev=1), 0.0, 1)
    assert reason == 'COUNT' and 'installed 1 of 1' in line
    assert p.reaim_declined(_lob(-5.0, 30.0, 0.6, rev=1), 0.5, 1)[0] == 'COUNT'


def test_the_rule_off_restores_the_old_behaviour():
    p = _waiting(reaim_min_lead_s=0.0, max_reaims_per_throw=10 ** 6)
    for installed in (0, 1, 2, 5):
        for now in (0.0, 0.3, 0.59):
            assert p.reaim_declined(_lob(-5.0, 30.0, 0.6, rev=1), now,
                                    installed) == (None, None)


def test_first_lead_is_the_lead_at_the_keys_first_event():
    p = _waiting()
    p.on_event(_lob(-20.0, 30.0, 0.8), now_s=0.1)
    p.on_event(_lob(-19.0, 30.0, 0.8, rev=1), now_s=0.4)
    assert p.lead_at_first_event((1, 0)) == pytest.approx(0.7)
    assert p.lead_at_first_event((9, 9)) is None


def test_the_claim_carries_the_raw_plan_fit():
    p = _waiting(landing_drag_k=0.05)
    d = p.on_event(_lob(-20.0, 30.0, 0.6), now_s=0.0)
    assert d.plan_fit_mm == (-20.0, 30.0, 830.0) and d.evt.landing_mm != d.plan_fit_mm


def test_format_lob_line_full_and_with_fields_left_out():
    full = hc.format_lob_line((7, 0), 'CAUGHT', lead_first_s=0.7312,
                              lead_plan_s=0.6, fit_err_plan_mm=41.6,
                              aim_xy=(-112.4, -22.9), reaims_installed=1,
                              reaims_asked=2, arrival_deg=11.04,
                              landing_xy=(-101.0, -20.2))
    assert full == ('HUMAN-CATCH-LOB id=7 seq=0 outcome=CAUGHT lead_first_s=0.731 '
                    'lead_plan_s=0.600 fit_err_plan_mm=42 aim=(-112,-23) '
                    'reaims=1/2 arrival_deg=11.0 landing=(-101,-20)')
    bare = hc.format_lob_line((7, 1), 'REFUSED_SETTLE_SITE')
    assert bare == 'HUMAN-CATCH-LOB id=7 seq=1 outcome=REFUSED_SETTLE_SITE reaims=0/0'
    assert hc.arrival_deg_from_vel((0.0, 0.0, -4000.0)) == 0.0
    assert hc.arrival_deg_from_vel((0.0, 0.0, 0.0)) is None


# -- FEAT-74 P3: the held Tilt ------------------------------------------------

def test_tilt_defaults_to_level_and_is_exactly_zero():
    pol = hc.HumanCatchPolicy()
    assert pol.tilt_deg == 0.0 and pol.tilt_az_deg == 36.0
    assert pol.held_tilt_rad() == (0.0, 0.0)
    assert pol.tilted is False


@pytest.mark.parametrize('az', [0.0, 36.0, 90.0, 180.0, 270.0, -45.0])
@pytest.mark.parametrize('deg', [2.0, 8.0, 12.0])
def test_held_tilt_leans_the_cup_axis_toward_the_azimuth(deg, az):
    """Sign convention: a positive Tilt toward ``az`` puts the Cup axis'
    horizontal part along (cos az, sin az), at ``deg`` off vertical."""
    from jugglebot.motion.trajectory import tilt_geometry as tg
    pol = hc.HumanCatchPolicy(tilt_deg=deg, tilt_az_deg=az)
    axis = tg.cup_axis(*pol.held_tilt_rad())
    assert pol.tilted is True
    assert math.degrees(math.acos(axis[2])) == pytest.approx(deg, abs=1e-6)
    want = np.array([math.cos(math.radians(az)), math.sin(math.radians(az))])
    assert np.allclose(axis[:2] / np.linalg.norm(axis[:2]), want, atol=1e-9)


@pytest.mark.parametrize('bad', [-0.1, 12.0001, float('nan'), float('inf')])
def test_tilt_deg_is_validated_against_the_planner_cap(bad):
    from jugglebot.motion.trajectory import tilt_geometry as tg
    assert tg.MAX_TILT_DEG == 12.0
    with pytest.raises(ValueError, match='tilt_deg'):
        hc.HumanCatchPolicy(tilt_deg=bad)
    hc.HumanCatchPolicy(tilt_deg=tg.MAX_TILT_DEG)      # the cap itself is fine


def test_tilt_az_must_be_finite():
    with pytest.raises(ValueError, match='tilt_az_deg'):
        hc.HumanCatchPolicy(tilt_deg=4.0, tilt_az_deg=float('nan'))


# -- the learned Landing correction (I-LEARN-3, 2026-12-06) -------------------

class _FakeLaw:
    """A law that moves every revision by a fixed (dx, dy) and records what
    it was asked."""

    def __init__(self, dx, dy):
        self.d = (dx, dy)
        self.asked = []

    def correction(self, lg_s, span_s, vel_xy):
        self.asked.append((lg_s, span_s, tuple(vel_xy)))
        return self.d[0], self.d[1], 0.9


def _learned_lob(x, y, t_land, tid=1, rev=0, t_last=0.0, span=0.3):
    return hc.HumanThrowEvt(track_id=tid, flight_seq=0, revision=rev,
                            landing_mm=(x, y, 830.0),
                            landing_vel_mm_s=_LOB_VEL,
                            landing_time_s=t_land, span_s=span,
                            t_last_s=t_last)


def test_learned_landing_off_or_empty_is_the_fit_bit_for_bit():
    from jugglebot.motion.skills import human_catch_learner as hcl
    for law in (None, hcl.HumanCatchLaw.fit([])):
        p = _waiting(landing_law=law)
        e = _learned_lob(-20.0, 30.0, 0.6)
        d = p.on_event(e, now_s=0.0)
        assert d.kind == hc.PLAN and d.evt is e
        # no law: no line; an empty law: the one per-Throw line says so
        assert (d.log is None if law is None else
                'not corrected: correction inactive' in d.log)
        r = _learned_lob(-25.0, 31.0, 0.6, rev=1)
        assert p.reaim_target(r, 0.1)[0] is r
    assert hc.HumanCatchPolicy().landing_law is None


def test_learned_landing_moves_the_aim_and_reads_the_revision_not_now():
    law = _FakeLaw(-12.0, 25.0)
    p = _waiting(landing_law=law)
    d = p.on_event(_learned_lob(-20.0, 30.0, 0.6, t_last=-0.02), now_s=0.0)
    assert d.evt.landing_mm == (-32.0, 55.0, 830.0)
    assert d.plan_fit_mm == (-20.0, 30.0, 830.0)
    assert 'HUMAN-CATCH-LEARNED' in d.log and '(-12.0, +25.0)' in d.log
    assert law.asked[-1] == (pytest.approx(0.62), 0.3, _LOB_VEL[:2])
    # the same revision at two different times: the same lead from its
    # last sample, the same aim
    r = _learned_lob(-21.0, 30.0, 0.6, rev=1, t_last=0.05)
    a1 = p.reaim_target(r, 0.10)[0]
    a2 = p.reaim_target(r, 0.30)[0]
    assert a1.landing_mm == a2.landing_mm == (-33.0, 55.0, 830.0)
    assert law.asked[-1][0] == law.asked[-2][0] == pytest.approx(0.55)


def test_learned_landing_nan_timing_corrects_nothing():
    from jugglebot.motion.skills import human_catch_learner as hcl
    rows = []
    for k in range(5):
        for i, lg in enumerate((0.3, 0.5, 0.7)):
            rows.append(hcl.HumanCatchRow(
                t_abs_s=10.0 * k, track_id=k, flight_seq=0, revision=i,
                lg_s=lg, span_s=0.3, head_x=-0.8137977, head_y=-0.5812841,
                err_along_mm=-20.0, err_across_mm=-30.0,
                truth_extrap_ms=8.0))
    law = hcl.HumanCatchLaw.fit(rows)
    assert law.n_throws == 5
    p = _waiting(landing_law=law)
    e = _lob(-20.0, 30.0, 0.6)             # no span_s / t_last_s: NaN
    assert p.on_event(e, now_s=0.0).evt is e


def test_learned_landing_runs_before_the_drag_k_and_the_edge_aim():
    """A Fit outside the box that the correction brings inside is aimed at
    the corrected point; one inside that the correction pushes out by under
    edge_aim_mm is clipped to the edge; farther out it is passed on for the
    gate to refuse SETTLE_SITE.  The box itself never moves."""
    p = _waiting(landing_law=_FakeLaw(+20.0, 0.0))
    d = p.on_event(_learned_lob(-160.0, 0.0, 0.6, tid=1), now_s=0.0)
    assert d.evt.landing_mm[0] == pytest.approx(-140.0) and d.outside_mm == 0
    p2 = _waiting(landing_law=_FakeLaw(-20.0, 0.0))
    d2 = p2.on_event(_learned_lob(-140.0, 0.0, 0.6, tid=2), now_s=0.0)
    assert d2.evt.landing_mm[0] == -150.0
    assert d2.outside_mm == pytest.approx(10.0)
    assert 'EDGE-AIM' in d2.log and 'HUMAN-CATCH-LEARNED' in d2.log
    p3 = _waiting(landing_law=_FakeLaw(-60.0, 0.0))
    d3 = p3.on_event(_learned_lob(-140.0, 0.0, 0.6, tid=3), now_s=0.0)
    # BUG-208: the Fit (-140) was plannable, so the 50 mm push out of the box
    # is bounded to the box edge instead of being refused as -200
    assert d3.evt.landing_mm[0] == pytest.approx(-150.0) and p3.correction_bounded == 1
    k = 0.05
    p4 = _waiting(landing_law=_FakeLaw(-10.0, 0.0), landing_drag_k=k)
    d4 = p4.on_event(_learned_lob(-20.0, 30.0, 0.6, tid=4), now_s=0.0)
    np.testing.assert_allclose(
        d4.evt.landing_mm, (-30.0 + k * 700.0 * 0.6, 30.0 + k * 500.0 * 0.6,
                            830.0))


def test_a_refit_mid_flight_keeps_the_claimed_throws_law():
    """Unit 2: a law swapped in while a Throw is claimed (another Throw's
    truth refitted it) does not move that Throw's aim or re-aims; the next
    Throw takes the new law."""
    a, b = _FakeLaw(-12.0, 25.0), _FakeLaw(+40.0, -40.0)
    p = _waiting(landing_law=a)
    d = p.on_event(_learned_lob(-20.0, 30.0, 0.6, tid=1), now_s=0.0)
    assert d.evt.landing_mm[:2] == (-32.0, 55.0)
    p.set_landing_law(b)
    assert p.landing_law is b and p.law_for((1, 0)) is a
    r = _learned_lob(-21.0, 30.0, 0.6, tid=1, rev=1, t_last=0.05)
    assert p.reaim_target(r, 0.1)[0].landing_mm[:2] == (-33.0, 55.0)
    assert p.law_for((2, 0)) is b


def test_the_learned_line_names_the_correction_along_and_across_and_the_law():
    from jugglebot.motion.skills import human_catch_learner as hcl
    rows = []
    for k in range(5):
        for i, lg in enumerate((0.3, 0.5, 0.7)):
            rows.append(hcl.HumanCatchRow(
                t_abs_s=10.0 * k, track_id=k, flight_seq=0, revision=i,
                lg_s=lg, span_s=0.3, head_x=1.0, head_y=0.0,
                err_along_mm=-20.0, err_across_mm=-30.0,
                truth_extrap_ms=8.0))
    law = hcl.HumanCatchLaw.fit(rows, hcl.LawConfig(heading_bw_deg=0.0))
    vel = (700.0, 0.0, -4580.0)
    e = hc.HumanThrowEvt(track_id=1, flight_seq=0, revision=0,
                         landing_mm=(-20.0, 30.0, 830.0),
                         landing_vel_mm_s=vel, landing_time_s=0.6,
                         span_s=0.3, t_last_s=0.0)
    d = _waiting(landing_law=law).on_event(e, now_s=0.0)
    dx, dy, _s = law.correction(0.6, 0.3, vel[:2])
    assert d.log == (
        'HUMAN-CATCH-LEARNED id 1 seq 0 rev 0: Fit Landing (-20, 30) mm '
        'corrected by (%+.1f, %+.1f) mm = along %+.1f across %+.1f mm of its '
        'heading, heading evidence 1.00; law from 5 Throws (15 rows), min 3'
        % (dx, dy, dx, dy))
    few = hcl.HumanCatchLaw.fit(rows[:6], hcl.LawConfig(heading_bw_deg=0.0))
    d2 = _waiting(landing_law=few).on_event(e, now_s=0.0)
    assert d2.evt.landing_mm == e.landing_mm
    assert d2.log.endswith('not corrected: correction inactive; law from 2 '
                           'Throws (6 rows), min 3')


class _ActiveLaw(_FakeLaw):
    """A fake law past its ``min_throws`` (``HumanCatchLaw.active``)."""
    active = True


def test_an_active_learned_law_replaces_the_drag_k():
    """Audit 2026-12-07 finding 4: the law's rows are errors of the Fit
    WITHOUT the drag term, so an ACTIVE law replaces ``landing_drag_k`` on
    the claim and on every re-aim (never both); an inactive law leaves the
    drag term on."""
    k = 0.05
    p = _waiting(landing_law=_ActiveLaw(-10.0, 0.0), landing_drag_k=k)
    d = p.on_event(_learned_lob(-20.0, 30.0, 0.6, tid=4), now_s=0.0)
    assert d.kind == hc.PLAN and p.learned_replaces_drag((4, 0))
    np.testing.assert_allclose(d.evt.landing_mm, (-30.0, 30.0, 830.0))
    aimed, _log = p.reaim_target(
        _learned_lob(-22.0, 31.0, 0.6, tid=4, rev=1), 0.1)
    np.testing.assert_allclose(aimed.landing_mm, (-32.0, 31.0, 830.0))
    inactive = _FakeLaw(-10.0, 0.0)
    inactive.active = False
    p2 = _waiting(landing_law=inactive, landing_drag_k=k)
    d2 = p2.on_event(_learned_lob(-20.0, 30.0, 0.6, tid=5), now_s=0.0)
    assert not p2.learned_replaces_drag((5, 0))
    np.testing.assert_allclose(
        d2.evt.landing_mm, (-30.0 + k * 700.0 * 0.6, 30.0 + k * 500.0 * 0.6,
                            830.0))


# -- BUG-208: a correction never turns a plannable Fit into a refusal --------

def _bounded_plan(fit, dxy, tid):
    p = _waiting(landing_law=_FakeLaw(*dxy))
    return p, p.on_event(_learned_lob(fit[0], fit[1], 0.6, tid=tid), now_s=0.0)


def test_bug208_a_fit_inside_the_box_pushed_39mm_out_aims_at_the_edge():
    # lob 30 of the Sitting of 2026-12-10: Fit (-68, 150) -> (-37, 189)
    p, d = _bounded_plan((-68.0, 150.0), (31.0, 39.0), 30)
    assert d.kind == hc.PLAN and d.evt.landing_mm == (-37.0, 150.0, 830.0)
    assert d.outside_mm == pytest.approx(39.0) and d.fit_mm == (-37.0, 189.0, 830.0)
    assert d.plan_fit_mm == (-68.0, 150.0, 830.0)
    assert 'corrected Landing (-37, 189) mm is 39.0 mm outside' in d.log
    assert 'Fit Landing (-68, 150) mm is within the 35 mm edge reach' in d.log
    assert 'box edge (-37, 150) mm (correction bounded, BUG-208)' in d.log
    assert p.edge_aims == 1 and p.correction_bounded == 1


def test_bug208_a_fit_12mm_out_pushed_61mm_out_aims_at_the_edge():
    # lob 146: Fit (6, 162) -> (26, 211)
    p, d = _bounded_plan((6.0, 162.0), (20.0, 49.0), 146)
    assert d.evt.landing_mm == (26.0, 150.0, 830.0)
    assert d.outside_mm == pytest.approx(61.0)
    assert d.plan_fit_mm == (6.0, 162.0, 830.0)
    assert 'correction bounded, BUG-208' in d.log and p.correction_bounded == 1


def test_bug208_a_fit_beyond_reach_is_still_passed_on_to_be_refused():
    p, d = _bounded_plan((6.0, 187.0), (20.0, 20.0), 7)     # Fit 37 mm out
    assert d.evt.landing_mm == (26.0, 207.0, 830.0)
    assert d.log is None or 'EDGE-AIM' not in d.log
    assert p.edge_aims == 0 and p.correction_bounded == 0


def test_bug208_a_corrected_landing_within_reach_is_the_old_edge_aim():
    p, d = _bounded_plan((6.0, 140.0), (0.0, 20.0), 8)      # corrected 10 mm out
    assert d.evt.landing_mm == (6.0, 150.0, 830.0)
    assert d.log.startswith('HUMAN-CATCH-EDGE-AIM id 8 seq 0 rev 0: Fit Landing (6, 160) mm is 10.0')
    assert 'BUG-208' not in d.log and p.correction_bounded == 0 and p.edge_aims == 1


def test_bug208_the_reaim_target_gets_the_same_bound_and_logs_it_once():
    p, d = _bounded_plan((-68.0, 150.0), (31.0, 39.0), 30)
    a, line = p.reaim_target(_learned_lob(-68.0, 150.0, 0.6, tid=30, rev=1), 0.1)
    assert a.landing_mm == (-37.0, 150.0, 830.0)
    assert line.startswith('HUMAN-CATCH-EDGE-REAIM id 30 seq 0 rev 1: corrected Landing')
    assert 'correction bounded, BUG-208' in line and line.endswith('(logged once per Throw)')
    a2, line2 = p.reaim_target(_learned_lob(-68.0, 150.0, 0.6, tid=30, rev=2), 0.1)
    assert a2.landing_mm == a.landing_mm and line2 is None


# -- rule H: the Throw back (human_exchange, PWAY-11 P4 U1) --------------------

from jugglebot.motion.skills import exchange as xc  # noqa: E402

G = xc.G_MM_S2


def _mode_off_script(p):
    """A fixed run through every rule A-G path the throw back touches (claim,
    a later revision, CAUGHT -> HOLDING, SEATED / UNKNOWN / EMPTY cup, RETURN,
    a busy event, a far event, a refused install): the trace of every
    decision, outcome and phase.  Pinned against main's module (below)."""
    tr = []

    def d(x):
        tr.append(None if x is None else (x.kind, x.reason, x.log)
                  if isinstance(x, hc.Decision) else (x.next, x.reason, x.log))

    p.opening_done()
    tr.append(p.phase)
    d(p.on_event(_evt(-40.0, 10.0, 10.8, tid=1), 10.0))
    d(p.on_event(_evt(-30.0, 10.0, 10.8, tid=1, rev=1), 10.1))
    d(p.on_event(_evt(-30.0, 10.0, 10.9, tid=2), 10.2))
    d(p.on_executor_done('COMPLETED', True, caught=True)
      if 'caught' in p.on_executor_done.__code__.co_varnames
      else p.on_executor_done('COMPLETED', True))
    tr.append(p.phase)
    for t, cup in ((11.0, 'SEATED'), (11.1, 'UNKNOWN'), (11.2, 'SEATED'),
                   (11.3, 'EMPTY'), (11.5, 'EMPTY'), (11.65, 'EMPTY')):
        tr.append((t, p.observe_cup(cup, t), p.phase))
    tr.append(tuple(float(v) for v in p.begin_return()[0]))
    p.return_done()
    d(p.on_event(_evt(900.0, 0.0, 13.0, tid=3), 12.0))
    d(p.on_event(_evt(-50.0, 0.0, 13.0, tid=4), 12.0))
    d(p.on_executor_done('SETTLE_SITE', False))
    tr.append((p.phase, p.claimed, p.finished()))
    return tr


#: :func:`_mode_off_script` run 2026-12-11 against origin/main 5745a73d's
#: ``human_catch.py`` (loaded from ``git show``, before rule H existed): the
#: throw-back mode OFF must reproduce it exactly.
_MAIN_TRACE = [
    'WAITING',
     ('PLAN', 'OK', None),
     ('IGNORE',
      'KEY_CLAIMED',
      'HUMAN-CATCH-DECLINED id 1 seq 0: a later revision of the claimed '
      'Throw'),
     ('IGNORE',
      'BUSY',
      'HUMAN-CATCH-DECLINED id 2 seq 0: phase CATCHING, one Ball at a '
      'time'),
     ('HOLDING', 'COMPLETED', None),
     'HOLDING',
     (11.0, False, 'HOLDING'),
     (11.1, False, 'HOLDING'),
     (11.2, False, 'HOLDING'),
     (11.3, False, 'HOLDING'),
     (11.5, False, 'HOLDING'),
     (11.65, True, 'RETURNING'),
     (-50.0, 0.0),
     ('IGNORE',
      'NOT_AT_ROBOT',
      'HUMAN-CATCH-DECLINED id 3 seq 0: Landing 950 mm from the wait Site '
      '> 400 (not thrown at the robot)'),
     ('PLAN', 'OK', None),
     ('WAITING',
      'SETTLE_SITE',
      'HUMAN-CATCH-REFUSED SETTLE_SITE (nothing moved)'),
     ('WAITING', 2, False)]


def test_with_the_mode_off_every_decision_is_mains_bit_for_bit():
    p = hc.HumanCatchPolicy(home_xy_mm=HOME, plan_lead_s=math.inf)
    assert p.exchange is None
    assert _mode_off_script(p) == _MAIN_TRACE
    # and nothing of rule H ever fires with the mode off
    assert not p.exchange_due(1e9, True)
    assert p.origin_line() is None and not p.origins


def _exchanging(**kw):
    hx = kw.pop('hx', xc.ExchangeConfig())
    return _waiting(exchange=hx, **kw)


def _lob_to(origin_xy, land_xy, t_land, tid=1, rev=0, vz0=3500.0):
    """A HumanThrowEvt for a lob from ``origin_xy`` at z 1100 (the default
    ``point_z_mm``) with vertical take-off ``vz0`` landing at ``land_xy``."""
    t = (vz0 + math.sqrt(vz0 * vz0 + 2.0 * G * (1100.0 - 830.0))) / G
    vx = (land_xy[0] - origin_xy[0]) / t
    vy = (land_xy[1] - origin_xy[1]) / t
    return hc.HumanThrowEvt(tid, 0, rev, (land_xy[0], land_xy[1], 830.0),
                            (vx, vy, vz0 - G * t), t_land)


def _caught(p, caught=True, t=10.0, evt=None):
    """Claim a lob from the default Partner point landing near W, then end
    its CATCH COMPLETED with verdict ``caught``."""
    p.on_event(evt if evt is not None
               else _lob_to((340.0, 225.0), (-40.0, 10.0), t + 0.8), t)
    return p.on_executor_done('COMPLETED', True, caught=caught)


@pytest.mark.parametrize('kw', [dict(tilt_deg=5.0), dict(adaptive_tilt=True)])
def test_the_throw_back_is_level_only(kw):
    with pytest.raises(ValueError, match='Level only'):
        hc.HumanCatchPolicy(exchange=xc.ExchangeConfig(), **kw)


def test_a_caught_ball_is_thrown_after_the_seated_dwell_and_the_record_end():
    p = _exchanging()
    assert _caught(p).next == hc.TO_HOLDING
    dwell = p.exchange.dwell_s
    assert not p.exchange_due(11.0, True)          # no SEATED seen yet
    p.observe_cup('SEATED', 11.0)
    assert not p.exchange_due(11.0 + dwell - 1e-6, True)
    assert not p.exchange_due(11.0 + dwell, False)  # the record still runs
    assert p.exchange_due(11.0 + dwell, True)
    thr = p.begin_throw(11.0 + dwell)
    assert thr.ok and p.phase == hc.THROWING
    # the one lob's origin, back-extrapolated from its Landing (the default
    # (340, 225) seeds only until the first lob)
    np.testing.assert_allclose(thr.point_mm, (340.0, 225.0, 1100.0), atol=1e-6)
    assert thr.release_site_mm == (-50.0, 0.0, 860.0)
    assert 'HUMAN-EXCHANGE-THROW' in thr.log
    # events during THROWING are BUSY (outside the own window: not installed)
    assert p.on_event(_lob_to((340.0, 225.0), (-50.0, 0.0), 14.0, tid=9),
                      12.0).reason == hc.BUSY
    p.throw_installed(11.2, 12.35)
    assert p.thrown == 1
    assert p.throw_done().next == hc.TO_RETURNING
    p.begin_return()
    p.return_done()
    assert p.phase == hc.WAITING


@pytest.mark.parametrize('caught', [False, None])
def test_a_not_confirmed_catch_is_never_thrown(caught):
    p = _exchanging()
    _caught(p, caught=caught)
    p.observe_cup('SEATED', 11.0)
    assert not p.exchange_due(99.0, True)
    with pytest.raises(ValueError):
        p.begin_throw(99.0)


def test_unknown_restarts_the_seated_dwell_so_it_never_throws():
    p = _exchanging()
    _caught(p)
    p.observe_cup('SEATED', 11.0)
    p.observe_cup('UNKNOWN', 11.05)
    assert not p.exchange_due(11.5, True)
    p.observe_cup('UNKNOWN', 20.0)
    assert not p.exchange_due(30.0, True)
    p.observe_cup('SEATED', 30.0)
    assert p.exchange_due(30.0 + p.exchange.dwell_s, True)


def test_empty_during_the_dwell_returns_as_today_and_never_throws():
    p = _exchanging()
    _caught(p)
    p.observe_cup('SEATED', 11.0)
    p.observe_cup('EMPTY', 11.05)
    assert not p.exchange_due(11.2, True)
    assert p.observe_cup('EMPTY', 11.05 + p.clear_s)      # rule F
    assert p.phase == hc.RETURNING
    assert not p.exchange_due(99.0, True)


@pytest.mark.parametrize('code', ['MAGAZINE_TILT', 'REJECTED_THROW_ENVELOPE',
                                  'LIMIT_JERK', 'HAND_LIMIT_C2',
                                  'REJECTED_NO_BALL', 'ORIGIN_TOO_LATE',
                                  xc.POINT_KEEPOUT])
def test_a_refused_throw_holds_the_ball_with_one_try_per_catch(code):
    p = _exchanging()
    _caught(p)
    p.observe_cup('SEATED', 11.0)
    p.begin_throw(11.0 + p.exchange.dwell_s)
    out = p.throw_refused(code)
    assert out.next == hc.TO_HOLD and p.phase == hc.HOLDING
    assert 'HUMAN-EXCHANGE-THROW-REFUSED %s' % code in out.log
    p.observe_cup('SEATED', 12.0)
    assert not p.exchange_due(99.0, True)        # no retry for this Catch
    assert p.observe_cup('EMPTY', 100.0) is False
    assert p.observe_cup('EMPTY', 100.01 + p.clear_s)   # then rule F


@pytest.mark.parametrize('code', ['REJECTED_MOCAP_STALE', 'REJECTED_NOT_LEVELLED',
                                  'REJECTED_HAND_STALE',
                                  'REJECTED_ROBOT_FRAME_UNKNOWN',
                                  'SERVICE_TIMEOUT', 'WRONG_MODE', 'NOBODY_KNOWS'])
def test_a_machine_unfit_or_unknown_throw_refusal_ends_the_attempt(code):
    p = _exchanging()
    _caught(p)
    p.observe_cup('SEATED', 11.0)
    p.begin_throw(11.0 + p.exchange.dwell_s)
    out = p.throw_refused(code)
    assert out.next == hc.END_ATTEMPT and 'HUMAN-EXCHANGE-ENDED' in out.log


def test_the_hold_codes_cover_every_magazine_refusal_and_the_bounds():
    from jugglebot.motion.skills import magazine_throw as mt
    for code in (mt.MAGAZINE_TILT, mt.MAGAZINE_UNREACHABLE, mt.MAGAZINE_WINDOW,
                 mt.MAGAZINE_NOT_AT_REST, mt.MAGAZINE_NEEDS_REST,
                 mt.MAGAZINE_ENVELOPE) + xc.REFUSALS:
        assert code in hc.EXCHANGE_HOLD_CODES
    assert not hc.EXCHANGE_HOLD_CODES & {'REJECTED_MOCAP_STALE', 'WRONG_MODE',
                                         'SERVICE_TIMEOUT', 'STOPPED'}


def _lob_from(origin_xy, z0, vel0, t_land_rel=None):
    """A lob from ``origin_xy`` at height ``z0`` with take-off ``vel0``: its
    Landing on the Catch plane (830) and the velocity there (drag-free)."""
    vz = vel0[2]
    t = (vz + math.sqrt(vz * vz + 2.0 * G * (z0 - 830.0))) / G
    land = (origin_xy[0] + vel0[0] * t, origin_xy[1] + vel0[1] * t, 830.0)
    return land, (vel0[0], vel0[1], vz - G * t)


def test_the_partner_point_follows_the_latest_revision_of_each_planned_lob():
    p = _exchanging()
    land, vel = _lob_from((400.0, 250.0), 1100.0, (-700.0, -400.0, 3500.0))
    far, fvel = _lob_from((350.0, 230.0), 1100.0, (-700.0, -400.0, 3500.0))
    # revision 0 is off; the LATEST revision of the claimed key is the one used
    e0 = hc.HumanThrowEvt(1, 0, 0, far, fvel, 10.8)
    e1 = hc.HumanThrowEvt(1, 0, 1, land, vel, 10.8)
    assert p.on_event(e0, 10.0).kind == hc.PLAN
    p.on_event(e1, 10.1)
    p.on_executor_done('COMPLETED', True, caught=True)
    np.testing.assert_allclose(p.partner.point_mm(), (400.0, 250.0, 1100.0),
                               atol=1e-6)
    assert 'HUMAN-EXCHANGE-ORIGIN id 1 seq 0: origin (400, 250)' in p.origin_line()


def test_an_out_of_bounds_partner_point_is_a_per_throw_refusal_ball_held():
    p = _exchanging()
    # (-50, 290) is 290 mm from W: too near (checked before the keep-out).
    # Not (100, 200) as before 2026-12-12: a lob from 50 mm outside the Cup
    # box is now the robot's own Ball by I-HX-OWN-1 and is never claimed
    _caught(p, evt=_lob_to((-50.0, 290.0), (-40.0, 10.0), 10.8))
    p.observe_cup('SEATED', 11.0)
    thr = p.begin_throw(11.0 + p.exchange.dwell_s)
    assert not thr.ok and thr.code == xc.POINT_TOO_NEAR
    assert '(-50, 290, 1100)' in thr.log and 'Ball held' in thr.log
    assert p.phase == hc.HOLDING and not p.exchange_due(99.0, True)
    with pytest.raises(ValueError):
        thr.terminal(12.0)


def test_a_point_beyond_the_reach_limit_is_clamped_before_the_bounds_check():
    """FEAT-83: 747 mm from W is aimed at 700 mm on the same bearing and
    height; the Throw is OK and carries the original point and the log line."""
    p = _exchanging()
    _caught(p)
    p.observe_cup('SEATED', 11.0)
    w = p.wait_xy_mm
    ang = math.radians(40.0)
    far = (w[0] + 747.0 * math.cos(ang), w[1] + 747.0 * math.sin(ang), 1050.0)
    p.partner.point_mm = lambda: far
    thr = p.begin_throw(11.0 + p.exchange.dwell_s)
    assert thr.ok and thr.code == 'OK' and p.phase == hc.THROWING
    assert thr.requested_mm == pytest.approx(far)
    assert math.hypot(thr.point_mm[0] - w[0],
                      thr.point_mm[1] - w[1]) == pytest.approx(700.0, abs=1e-4)
    assert thr.point_mm[2] == 1050.0
    assert thr.clamp_log == ('HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 747 '
                             'mm from the wait Site, aiming 700 mm along the '
                             'same bearing (47 mm short)')
    thr.terminal(12.0)       # plannable: a normal terminal, no new shape


def _thrown(p, t_install=11.2, t_release=12.35):
    _caught(p)
    p.observe_cup('SEATED', 11.0)
    p.begin_throw(11.0 + p.exchange.dwell_s)
    p.throw_installed(t_install, t_release)
    thr = p.current_throw
    return xc.own_throw_window_end_s(t_release, thr.release_site_mm[2],
                                     thr.apex_m, p.exchange.own_throw_tail_s)


def test_a_key_first_seen_in_the_own_throw_window_is_declined_for_good():
    p = _exchanging()
    t_end = _thrown(p)
    own = _evt(400.0, 300.0, 13.3, tid=7)          # far from W: no association
    d = p.on_event(own, 12.5)
    assert d.reason == hc.OWN_THROW and 'own Ball' in d.log
    assert p.is_own_throw((7, 0))
    # every later revision, even after the window, is still OWN_THROW (log once)
    p.throw_done()
    p.begin_return()
    p.return_done()
    d2 = p.on_event(_evt(-50.0, 0.0, t_end + 2.0, tid=7, rev=1), t_end + 1.0)
    assert d2.reason == hc.OWN_THROW and d2.log is None
    # a fresh key after the window is an ordinary event again
    assert p.on_event(_lob_to((340.0, 225.0), (-50.0, 0.0), t_end + 2.0,
                              tid=8), t_end + 1.0).kind == hc.PLAN


def test_a_key_seen_before_the_install_is_not_the_robots_own_throw():
    p = _exchanging()
    _caught(p)
    p.observe_cup('SEATED', 11.0)
    p.on_event(_lob_to((340.0, 225.0), (-50.0, 0.0), 13.0, tid=5),
               11.05)                                  # BUSY, before install
    p.begin_throw(11.0 + p.exchange.dwell_s)
    p.throw_installed(11.2, 12.35)
    d = p.on_event(_lob_to((340.0, 225.0), (-50.0, 0.0), 13.0, tid=5, rev=1),
                   12.5)
    assert d.reason == hc.KEY_DECLINED and not p.is_own_throw((5, 0))


def test_the_own_throw_window_closes_at_release_flight_and_tail():
    """2026-12-12: the window follows the own Ball to the FLOOR, not only to
    the Partner point: release + 1.0555 s + 0.3 s at the defaults."""
    p = _exchanging()
    t_end = _thrown(p, t_release=12.35)
    assert t_end == pytest.approx(12.35 + 1.0555 + 0.3, abs=5e-4)
    p.throw_done()
    assert p.on_event(_evt(400.0, 300.0, t_end + 1.0, tid=11),
                      t_end + 1e-6).reason == hc.NOT_AT_ROBOT
    assert p.on_event(_evt(400.0, 300.0, t_end + 1.0, tid=12),
                      t_end).reason == hc.OWN_THROW


# -- I-HX-OWN-1: an own Throw is never a human Throw, by WHERE it began ------------

#: The shapes of the 2026-12-12 Sitting (bag 2026-12-12_16-22-40, replayed by
#: tools/probes/own_throw_origin_replay.py): the robot's Throw back left the
#: Cup at the wait Site at about z 950 rising about 4.2 m/s, first seen about
#: 0.15 s later at z about 1090, its origin 4-7 mm from W; the owner's lobs
#: began 571-900 mm from W at z 1200-1440 (2026-12-11 and -12, 103 keys).
CUP_RELEASE_Z = 950.0


def _flight(origin_xyz, land_xy, t_land, vz0, tid=1, seq=0, rev=0,
            first_after_s=0.15):
    """A HumanThrowEvt for a drag-free flight from ``origin_xyz`` rising at
    ``vz0`` to ``land_xy`` on the Catch plane at ``t_land``; the Tracker's
    first sample ``first_after_s`` after the launch (``flight_start_s``)."""
    z0 = float(origin_xyz[2])
    t = (vz0 + math.sqrt(vz0 * vz0 + 2.0 * G * (z0 - 830.0))) / G
    vx = (land_xy[0] - origin_xyz[0]) / t
    vy = (land_xy[1] - origin_xyz[1]) / t
    return hc.HumanThrowEvt(tid, seq, rev, (land_xy[0], land_xy[1], 830.0),
                            (vx, vy, vz0 - G * t), t_land,
                            flight_start_s=t_land - t + first_after_s)


def _own_ball(t_land, tid=40, **kw):
    """The robot's Throw back: from the Cup at W toward the Partner point."""
    return _flight((HOME[0], HOME[1], CUP_RELEASE_Z), (380.0, 250.0), t_land,
                   4200.0, tid=tid, **kw)


def _partner_lob(t_land, tid=50, **kw):
    """An owner lob: from about 650 mm from W at z 1250, landing near W."""
    return _flight((450.0, 380.0, 1250.0), (-40.0, 10.0), t_land, 3400.0,
                   tid=tid, **kw)


def test_the_origin_classifier_separates_cup_floor_and_person():
    cfg = xc.ExchangeConfig()

    def cls(evt):
        return xc.flight_origin(evt.landing_mm, evt.landing_vel_mm_s,
                                evt.landing_time_s, evt.flight_start_s,
                                cfg.own_origin_margin_mm, cfg.own_floor_z_mm)

    own = cls(_own_ball(13.3))
    assert own.kind == xc.ORIGIN_CUP and own.robot
    assert math.hypot(own.origin_mm[0] - HOME[0],
                      own.origin_mm[1] - HOME[1]) < 30.0
    lob = cls(_partner_lob(13.3))
    assert lob.kind == xc.ORIGIN_PERSON and not lob.robot
    assert lob.box_excess_mm > 300.0
    # a bounce: up from the floor 600 mm out, over the Catch plane
    bounce = cls(_flight((600.0, 0.0, 30.0), (450.0, 0.0), 13.3, 4500.0,
                         first_after_s=0.02))
    assert bounce.kind == xc.ORIGIN_FLOOR and bounce.robot
    # no origin to judge: rising at the Landing, or not finite
    up = hc.HumanThrowEvt(1, 0, 0, (0.0, 0.0, 830.0), (0.0, 0.0, 100.0), 13.0)
    assert cls(up).kind == xc.ORIGIN_UNKNOWN
    nan = hc.HumanThrowEvt(1, 0, 0, (math.nan, 0.0, 830.0), VEL, 13.0)
    assert cls(nan).kind == xc.ORIGIN_UNKNOWN
    # the margin is the only boundary: just inside / just outside it
    edge = cfg.bounds.workspace_half_mm + cfg.own_origin_margin_mm
    for dx, kind in ((-1.0, xc.ORIGIN_CUP), (1.0, xc.ORIGIN_PERSON)):
        e = _flight((edge + dx, 0.0, 830.0), (edge + dx + 300.0, 0.0), 13.3,
                    4000.0, first_after_s=0.0)
        assert cls(e).kind == kind


@pytest.mark.parametrize('t_first', [11.0, 12.6, 20.0])
def test_own_throws_are_never_human_throws_whenever_first_seen(t_first):
    """I-HX-OWN-1: a flight that began at the Cup is declined OWN_THROW by
    identity before the install (the seated Ball the PRE carry makes
    visible), inside the window, and long after it."""
    p = _exchanging()
    _thrown(p)
    d = p.on_event(_own_ball(t_first + 1.0), t_first)
    assert d.kind == hc.IGNORE and d.reason == hc.OWN_THROW
    assert p.own_rule((40, 0)) == hc.OWN_RULE_IDENTITY
    assert 'rule identity (I-HX-OWN-1)' in d.log and 'at the Cup' in d.log
    assert (p.own_identity, p.own_window, p.own_backstop) == (1, 0, 0)


def test_a_partner_lob_in_the_air_during_the_robots_throw_is_caught_without_the_window():
    """The cascade: with the window off, a partner lob first seen inside the
    robot's own Throw window is judged by its origin alone and planned."""
    p = _exchanging(hx=xc.ExchangeConfig(own_throw_window=False))
    t_end = _thrown(p)
    p.throw_done(ready_at_w=True)        # straight to WAITING (Level, at W)
    assert p.phase == hc.WAITING
    d = p.on_event(_partner_lob(t_end - 0.2), t_end - 1.0)
    assert d.kind == hc.PLAN and not p.is_own_throw((50, 0))
    # the robot's own Ball in the same window is still its own, by identity
    d = p.on_event(_own_ball(t_end + 0.5), t_end - 0.9)
    assert d.reason == hc.OWN_THROW
    assert p.own_rule((40, 0)) == hc.OWN_RULE_IDENTITY


def test_the_window_backstop_names_itself_and_is_counted():
    """With the window on (the default, owner not yet asked), a partner lob
    first seen inside it is still declined, but the line says which rule
    fired, carries OWN-THROW-BACKSTOP, and its track is not scored as the
    robot's Throw."""
    p = _exchanging()
    t_end = _thrown(p)
    d = p.on_event(_partner_lob(t_end + 0.5, tid=51), 12.5)
    assert d.reason == hc.OWN_THROW and p.own_rule((51, 0)) == hc.OWN_RULE_WINDOW
    assert d.log.startswith('HUMAN-CATCH-DECLINED id 51 seq 0: rule window')
    assert 'OWN-THROW-BACKSTOP' in d.log and 'own Ball' in d.log
    assert (p.own_identity, p.own_window, p.own_backstop) == (0, 0, 1)
    assert p.own_track_ids(11.2) == []
    p.on_event(_own_ball(13.4), 12.6)
    assert p.own_track_ids(11.2) == [40]
    # a window decline with no origin to judge is a plain window decline
    up = hc.HumanThrowEvt(52, 0, 0, (400.0, 300.0, 830.0), (0.0, 0.0, 1.0),
                          13.0)
    d = p.on_event(up, 12.7)
    assert d.reason == hc.OWN_THROW and 'OWN-THROW-BACKSTOP' not in d.log
    assert p.own_window == 1


# -- the Throw back's end: no padded RETURN REST (owner, 2026-12-12) ------------------

def test_a_throw_back_ending_ready_at_w_goes_straight_to_waiting():
    p = _exchanging()
    _thrown(p)
    out = p.throw_done(ready_at_w=True)
    assert out.next == hc.TO_WAITING and p.phase == hc.WAITING
    assert p.current_throw is None
    # and a lob after the OWN_THROW window plans at once
    t = 20.0
    assert p.on_event(_lob_to((340.0, 225.0), (-40.0, 10.0), t + 0.6, tid=21),
                      t).kind == hc.PLAN


def test_a_throw_back_not_ready_still_returns():
    p = _exchanging()
    _thrown(p)
    assert p.throw_done(ready_at_w=False).next == hc.TO_RETURNING
    assert p.phase == hc.RETURNING
    assert p.begin_return()[1] is False


def test_a_wait_site_about_to_move_keeps_the_return_rest():
    """W moves only in `begin_return` (the RETURN REST carries the Platform
    there), so a moving W never skips it, ready or not."""
    p = _exchanging(wait_radius_mm=100.0)
    _thrown(p)
    p._landings.clear()
    p._landings[(99, 0)] = np.array([30.0, 60.0])     # mean far from W
    assert np.linalg.norm(p.target_wait_xy_mm() - p.wait_xy_mm) >= 20.0
    assert p.throw_done(ready_at_w=True).next == hc.TO_RETURNING
    assert p.phase == hc.RETURNING


def test_own_track_ids_are_this_throws_own_ball():
    p = _exchanging()
    _thrown(p, t_install=11.2, t_release=12.35)
    p.on_event(_own_ball(13.3, tid=7), 12.5)
    p.on_event(_own_ball(13.3, tid=8), 12.6)
    assert p.own_track_ids(11.2) == [7, 8]
    assert p.own_track_ids(12.55) == [8]
    assert p.own_track_ids(13.0) == []


def test_waiting_after_a_ready_throw_still_declines_the_own_ball_to_the_floor():
    """BUG-214 with the earlier WAITING: the node goes to WAITING about 0.9 s
    after the release (the record's end, about 0.81 s, + margin + a tick);
    a NEW key first seen until release + 1.356 s (the own Ball's flight to
    the floor, 1.0555 s, + the 0.3 s tail) is still OWN_THROW, and the own
    Ball as measured on 2026-12-12 (80 mm high Apex) reaches the floor at
    release + 1.138 s, 0.22 s inside."""
    p = _exchanging()
    t_rel = 12.35
    t_end = _thrown(p, t_install=t_rel - 1.25, t_release=t_rel)
    p.throw_done(ready_at_w=True)
    assert p.phase == hc.WAITING
    apex, t_apex = 1910.0, 0.514              # measured, true release clock
    t_floor = t_apex + math.sqrt(2.0 * apex / G)
    assert t_floor == pytest.approx(1.138, abs=2e-3)
    assert t_rel + 0.93 < t_rel + t_floor < t_end - 0.2
    # the dropped Ball re-acquired as a new key near the floor: still its own
    d = p.on_event(_evt(-50.0, 0.0, t_rel + 1.5, tid=31), t_rel + t_floor)
    assert d.reason == hc.OWN_THROW
    # once the window has closed a new key is an ordinary lob
    assert p.on_event(_lob_to((340.0, 225.0), (-40.0, 10.0), t_end + 0.7,
                              tid=32), t_end + 0.01).kind in (hc.PLAN,
                                                              hc.PENDING)
