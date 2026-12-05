"""``motion/skills/schedule`` — when a skill happens (plan § 2.2 / § 2.4).

Unmarked and parallel-safe: pure arithmetic, nothing touches the filesystem or
a shared clock (``t_abs_s`` is just a float here — the CAN wall clock is the
executor's concern, not this module's).

Plan: ``plans/archived/two-ball-skill-stack.md`` § 2.4.
"""

from __future__ import annotations

import dataclasses
import pickle

import numpy as np
import pytest

import jugglebot.hardware_config as hw
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as st

#: The owner's R2 operating point (plan § 0, 2026-09-12 decision):
#: apex 0.9 m (t_f 0.857 s), dwell 0.30 s -> beta 0.5785, tau 0.2785.
APEX_M = 0.9
DWELL_S = 0.30


@pytest.fixture
def cols():
    return st.columns_sites(100.0)


def test_flight_s_matches_the_owners_stated_operating_point():
    """2*sqrt(2h/g) at 0.9 m apex is the owner's stated 0.857 s, to 3 dp."""
    assert sc.flight_s(APEX_M) == pytest.approx(0.857, abs=1e-3)


def test_flight_s_rejects_a_non_positive_apex():
    with pytest.raises(ValueError, match='apex_m'):
        sc.flight_s(0.0)


@pytest.mark.parametrize('a', [0.3, 0.5, 0.6, 0.7, 0.8, 0.9, 1.2, 1.5])
def test_apex_m_is_the_exact_inverse_of_flight_s(a):
    assert sc.apex_m(sc.flight_s(a)) == pytest.approx(a, abs=1e-12)


def test_apex_m_rejects_a_non_positive_flight():
    with pytest.raises(ValueError, match='flight_s'):
        sc.apex_m(0.0)
    with pytest.raises(ValueError, match='flight_s'):
        sc.apex_m(-0.5)


# ---------------------------------------------------------------------------
# apex_from_crossing (R5 sitting 6, 2026-10-05: catch-high plane change)
# ---------------------------------------------------------------------------

def test_apex_from_crossing_matches_the_design_docs_worked_example():
    """Check value from the design doc: vz=-4.349, rise=-0.030 -> apex~0.9495
    (the doc's own rounding; this module's ``_G_SI`` matches to 3 dp)."""
    assert sc.apex_from_crossing(-4.349, -0.030) == pytest.approx(0.9495,
                                                                   abs=2e-4)


def test_apex_from_crossing_reduces_to_apex_from_vz_at_zero_rise():
    for vz in (-1.5, -3.2, -4.349, -6.0):
        assert sc.apex_from_crossing(vz, 0.0) == pytest.approx(
            sc.apex_from_vz(vz), abs=1e-12)


def test_apex_from_crossing_round_trips_a_perfect_plant():
    """For a throw planned with ``flight_s(u)`` as its release-to-crossing
    time, the crossing speed the planner's own model implies
    (``v_c = rise/T - g*T/2``) must read back to ``u`` through
    :func:`apex_from_crossing` -- this is the whole point of the function."""
    g = sc._G_SI
    for u, rise in ((0.9, -0.030), (0.95, 0.070), (0.7, 0.0), (1.1, -0.1)):
        t_f = sc.flight_s(u)
        v_c = rise / t_f - g * t_f / 2.0
        assert v_c < 0.0  # descending at the crossing, as the design assumes
        assert sc.apex_from_crossing(v_c, rise) == pytest.approx(u, abs=1e-9)


def test_apex_from_crossing_rejects_a_non_descending_crossing():
    with pytest.raises(ValueError, match='descending'):
        sc.apex_from_crossing(0.0, -0.03)
    with pytest.raises(ValueError, match='descending'):
        sc.apex_from_crossing(1.0, -0.03)


def test_apex_from_crossing_rejects_non_finite_inputs():
    with pytest.raises(ValueError, match='finite'):
        sc.apex_from_crossing(float('nan'), -0.03)
    with pytest.raises(ValueError, match='finite'):
        sc.apex_from_crossing(-4.0, float('inf'))


def test_apex_from_crossing_rejects_a_negative_discriminant():
    """No real crossing time: a ball crossing at only -0.1 m/s cannot have
    fallen 10 m below release under constant gravity -- it would have to be
    moving far faster by then."""
    with pytest.raises(ValueError, match='discriminant'):
        sc.apex_from_crossing(-0.1, -10.0)


def test_beat_and_transit_reproduce_the_owners_section_2_4_numbers():
    """beta = 0.5785, tau = 0.2785 (plan § 0) -- computed from ``flight_s``,
    not hardcoded beyond what the owner's own rounding of ``t_f`` (0.857 s,
    itself rounded to 3 dp) carries: at full precision this module's
    ``flight_s(0.9)`` is 0.85688..., so beta/tau land within 1e-4 of the
    owner's 4-dp figures rather than matching them bit for bit."""
    t_f = sc.flight_s(APEX_M)
    beta = sc.beat_s(t_f, DWELL_S)
    tau = sc.transit_s(t_f, DWELL_S)
    assert beta == pytest.approx(0.5785, abs=1e-4)
    assert tau == pytest.approx(0.2785, abs=1e-4)
    # The two halves of a throw's cycle sum back to the flight time exactly.
    assert (beta + tau) == pytest.approx(t_f, abs=1e-12)


def test_ball_label_names_schedule_ids_0_and_1_ball_1_and_ball_2():
    """Owner convention (2026-10-04): Ball 1 is schedule id 0 (ball A, the
    one already in Jugglebot's hand), Ball 2 is schedule id 1 (ball B, Ball
    Butler's feed) -- the crossover with site names (P1/P2) lives in the
    callers, not here."""
    assert sc.ball_label(0) == 'Ball 1'
    assert sc.ball_label(1) == 'Ball 2'


def test_ball_label_never_raises_for_an_id_outside_0_1_or_a_bad_input():
    """A log formatter must always get a string back -- an id outside 0/1
    falls back to ``'Ball %d' % (id + 1)``, and a value that cannot be read
    as an int falls back to a placeholder rather than raising."""
    assert sc.ball_label(2) == 'Ball 3'
    assert sc.ball_label(7) == 'Ball 8'
    assert sc.ball_label(-1) == 'Ball 0'
    assert sc.ball_label('not an id') == 'Ball ?'
    assert sc.ball_label(None) == 'Ball ?'


def test_skill_dispatch_s_subtracts_window_and_its_own_lead():
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    skill = sc.Skill(kind=sc.THROW, ball_id=0, site=site, t_abs_s=10.0,
                     window_s=0.4)
    # A THROW's default lead is the THROW lead (2026-10-16).
    assert skill.lead_s == sc.FRESH_THROW_LEAD_S
    assert skill.dispatch_s() == pytest.approx(10.0 - 0.4 - sc.FRESH_THROW_LEAD_S)
    early = dataclasses.replace(skill, lead_s=sc.HANDOFF_LEAD_S)
    assert early.dispatch_s() == pytest.approx(10.0 - 0.4 - sc.HANDOFF_LEAD_S)


def test_a_throw_dispatches_and_reserves_the_13_knot_fresh_throw_lead():
    """THE contract test for the THROW's fresh-origin budget (2026-10-16).

    2026-10-16 10:50 sitting: the first columns attempt ended
    ``ORIGIN_TOO_LATE`` at THROW 0 on a 188 ms solve against the 150 ms budget
    of the 9-knot ``LEAD_S``.  Replay of five launch logs 2026-10-13..16
    (``tools/probes/throw_fresh_lead_replay.py``, n=62 fresh THROWs): 21-140
    ms accepted + that 188 ms refusal.  13 knots leave ``(13 - 3) * dt`` =
    250 ms, 62 ms over the worst.

    The lead must be ONE number at both ends: the schedule's dispatch lead
    (``Skill.dispatch_s``) and the executor's reserved origin (``t_now +
    lead``) — any difference becomes window (the 2026-10-02 class).  Both
    read :func:`install_lead_s`; a CATCH/REST keeps ``LEAD_S``.
    """
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    # 13 at emit lead 0, 14 at lead 1: the general LEAD_KNOTS + 4 extra knots
    assert sc.FRESH_THROW_LEAD_KNOTS == (
        sc.LEAD_KNOTS + sc.FRESH_THROW_LEAD_EXTRA_KNOTS)
    assert sc.FRESH_THROW_LEAD_S == pytest.approx(
        sc.FRESH_THROW_LEAD_KNOTS * dt)
    budget_s = (sc.FRESH_THROW_LEAD_KNOTS - sc.WIRE_READ_KNOTS) * dt
    assert budget_s == pytest.approx(0.250)
    assert budget_s >= 0.188 + 0.025
    assert sc.install_lead_s(sc.THROW) == sc.FRESH_THROW_LEAD_S
    for kind in (sc.CATCH, sc.REST):
        assert sc.install_lead_s(kind) == sc.LEAD_S
    # The executor's default reserves the same per-kind lead.
    import inspect
    from jugglebot.motion.skills import executor as ex
    assert inspect.signature(ex.install_segment).parameters[
        'lead_s'].default is None
    # Every compiled launch THROW dispatches by it; its window is unchanged.
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    sched = sc.compile_one_ball(_self_pattern(site, n_throws=2), t0_abs_s=0.0)
    throw0 = [k for k in sched.skills if k.kind == sc.THROW][0]
    assert throw0.lead_s == sc.FRESH_THROW_LEAD_S
    assert throw0.dispatch_s() == pytest.approx(
        throw0.t_abs_s - throw0.window_s - sc.FRESH_THROW_LEAD_S)


def test_skill_rejects_a_negative_lead():
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    with pytest.raises(ValueError, match='lead_s'):
        sc.Skill(kind=sc.REST, ball_id=0, site=site, t_abs_s=1.0,
                 window_s=0.4, lead_s=-0.01)


def test_the_leads_are_knot_multiples_of_the_one_grid():
    """Both leads are counts of the 40 Hz knot grid, never a second copy of
    it: 9 knots general, 11 for a pinned handoff, and the 3 the wire has read
    are what turns either into a solve budget."""
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    assert sc.LEAD_S == pytest.approx(sc.LEAD_KNOTS * dt)
    assert sc.HANDOFF_LEAD_S == pytest.approx(sc.HANDOFF_LEAD_KNOTS * dt)
    assert sc.MIN_WINDOW_S == pytest.approx(sc.MIN_WINDOW_KNOTS * dt)
    # Both leads are DERIVED from the one solve budget (2026-09-18), so a
    # change to it can never move one lead without the other.
    assert sc.LEAD_KNOTS == sc.WIRE_READ_KNOTS + sc.SOLVE_BUDGET_KNOTS
    assert (sc.HANDOFF_LEAD_KNOTS
            == sc.LEAD_KNOTS + sc.HANDOFF_LEAD_EXTRA_KNOTS)
    assert sc.HANDOFF_LEAD_KNOTS > sc.LEAD_KNOTS


def _live_builds(sites, pattern):
    return (
        sc.compile_columns(pattern, t0_abs_s=10.0),
        sc.compile_columns(pattern, feed=_feed_for(sites, pattern),
                           holding_start=True),
        sc.compile_one_ball(sc.OneBallPattern(sites=sites, apex_m=0.95,
                                              dwell_s=0.27, n_throws=10),
                            10.0),
    )


def test_the_handoff_lead_buys_eight_knots_and_the_live_schedules_stay_monotone():
    """``HANDOFF_LEAD_EXTRA_KNOTS`` = 8 (2026-10-16; 4 since 2026-10-14; 2
    since 2026-09-18).

    Why 8 (``plans/archived/handoff-solve-chaining.md`` § 0.4): the replay of
    the recorded SPLICE_TOO_LATE failures had margins of 13/28 ms at 4 extra
    knots and 113/128 ms at 8; the pinned budget is ``(17 - 3)*dt`` = 350 ms.

    What it costs: every pinned CATCH dispatches 100 ms earlier than at 4, so
    the gap to the skill before it shrank to 0.200 s — 0.300 s since THROW 0
    took the 13-knot ``FRESH_THROW_LEAD_S`` (2026-10-16; law pinned in
    ``test_the_handoff_min_gap_is_500_ms_less_a_knot_per_extra_knot``).  At
    the live operating point (apex 0.95 m, sep 125 mm, dwell 0.27 s) both
    compilers must stay dispatch-monotone with at least 0.20 s between
    consecutive dispatches; the skill_node tick queues a due CATCH behind its
    predecessor's install.
    """
    assert sc.HANDOFF_LEAD_EXTRA_KNOTS == 8
    # 17 knots at emit lead 0, 18 at lead 1: LEAD_KNOTS + the extra knots
    assert sc.HANDOFF_LEAD_KNOTS == (
        sc.LEAD_KNOTS + sc.HANDOFF_LEAD_EXTRA_KNOTS)
    assert sc.HANDOFF_LEAD_S == pytest.approx(
        sc.HANDOFF_LEAD_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S))
    sites = st.columns_sites(125.0)
    pattern = sc.Pattern(sites=sites, apex_m=0.95, dwell_s=0.27, n_throws=10)
    for schedule in _live_builds(sites, pattern):
        assert any(s.lead_s == sc.HANDOFF_LEAD_S for s in schedule.skills)
        disp = [s.dispatch_s() for s in schedule.skills]
        gaps = [b - a for a, b in zip(disp, disp[1:])]
        assert min(gaps) >= 0.20 - 1e-9, (schedule.pattern, min(gaps))


def test_the_handoff_min_gap_is_500_ms_less_a_knot_per_extra_knot(monkeypatch):
    """The binding gap is THROW 0 -> the first (handoff) CATCH: ``launch_s +
    FRESH_THROW_LEAD_S - HANDOFF_LEAD_S`` = 0.400 + 0.025*FRESH_THROW_EXTRA -
    0.025*EXTRA, i.e. 0.500 - 0.025*EXTRA since 2026-10-16 (0.400 - ... while
    THROW 0 dispatched on LEAD_S).  At 8 that is 0.300 s, which also covers
    THROW 0's whole 0.250 s solve budget, so the first CATCH never queues
    behind the launch install.

    Min dispatch gap == 0.500 - 0.025*EXTRA for EXTRA in 2..10 at apex
    0.95 / dwell 0.27 / sep 125, to 1e-6 s (not the brief's 1e-9: the hardware
    knot dt is a float32 constant, 0.025 +- 1e-8 per knot) (the leads are module-level derived constants,
    so each EXTRA is installed by patching ``HANDOFF_LEAD_S``)."""
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    sites = st.columns_sites(125.0)
    pattern = sc.Pattern(sites=sites, apex_m=0.95, dwell_s=0.27, n_throws=10)
    for extra in range(2, 11):
        monkeypatch.setattr(sc, 'HANDOFF_LEAD_S',
                            (sc.LEAD_KNOTS + extra) * dt)
        for schedule in _live_builds(sites, pattern):
            disp = [s.dispatch_s() for s in schedule.skills]
            gaps = [b - a for a, b in zip(disp, disp[1:])]
            want = (0.400 + 0.025 * sc.FRESH_THROW_LEAD_EXTRA_KNOTS
                    - 0.025 * extra)
            assert want == pytest.approx(0.500 - 0.025 * extra)
            assert min(gaps) == pytest.approx(want, abs=1e-6), (extra,
                                                                min(gaps))


def test_the_splice_budget_covers_the_measured_loaded_solve():
    """THE contract test for the wire-read budget: **every** dispatch — pinned
    or not — leaves at least 0.150 s of solve budget.

    Sized on the robot, not on a bench: the 2026-09-18 sitting
    (``temp/logs/launch_r2gate_20260918_1325.log``) measured CATCH
    ``install_segment`` plan times of p50 76.4 / p90 111.0 / p95 113.4 /
    max 134.2 ms under sitting load (n=51), against a budget of 0.083-0.100 s
    — and 16 of 23 catch attempts refused ``SPLICE_TOO_LATE``.  0.150 s is
    p95 + one knot of margin, and clears the measured MAX by 16 ms.  The
    budget is what ``executor.install_segment`` measures
    (``(k_s - WIRE_READ_KNOTS) * dt - (t_now - t0)``), and its FLOOR over
    dispatch phase is ``(lead_knots - WIRE_READ_KNOTS) * dt``.
    """
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    for name, lead_knots in (('general', sc.LEAD_KNOTS),
                             ('pinned handoff', sc.HANDOFF_LEAD_KNOTS)):
        budget_s = (lead_knots - sc.WIRE_READ_KNOTS) * dt
        assert budget_s >= 0.150 - 1e-12, (
            '%s lead leaves only %.3f s of solve budget; the loaded robot '
            'solves a CATCH in up to 0.134 s' % (name, budget_s))


def test_skill_rejects_an_unknown_kind():
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    with pytest.raises(ValueError, match='kind'):
        sc.Skill(kind='NONSENSE', ball_id=0, site=site, t_abs_s=1.0,
                window_s=0.4)


def test_skill_rejects_a_non_positive_window():
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    with pytest.raises(ValueError, match='window_s'):
        sc.Skill(kind=sc.REST, ball_id=0, site=site, t_abs_s=1.0, window_s=0.0)


def test_skill_entry_hop_defaults_false():
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    skill = sc.Skill(kind=sc.THROW, ball_id=0, site=site, t_abs_s=1.0,
                     window_s=0.4)
    assert skill.entry_hop is False


def test_skill_rejects_entry_hop_on_a_non_throw():
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    with pytest.raises(ValueError, match='entry_hop'):
        sc.Skill(kind=sc.CATCH, ball_id=0, site=site, t_abs_s=1.0,
                window_s=0.4, entry_hop=True)


def test_skill_rejects_entry_hop_with_shadow_landing():
    """THROW 0 (the only throw `entry_hop` ever marks) can never be the
    columns Stop's cross-site last throw (`shadow_landing` requires
    `i == n - 1 and n >= 2`, never `i == 0`) -- the two are mutually
    exclusive by construction, enforced here too."""
    site = st.Site('P1', np.array([0.0, 0.0, 830.0]))
    with pytest.raises(ValueError, match='mutually exclusive'):
        sc.Skill(kind=sc.THROW, ball_id=0, site=site, t_abs_s=1.0,
                window_s=0.4, entry_hop=True, shadow_landing=True)


# ---------------------------------------------------------------------------
# compile_columns
# ---------------------------------------------------------------------------

def _pattern(cols, n_throws=3, **kw):
    base = dict(sites=cols, apex_m=APEX_M, dwell_s=DWELL_S, n_throws=n_throws)
    base.update(kw)
    return sc.Pattern(**base)


def test_compile_columns_orders_events_correctly_for_three_throws(cols):
    """The § 2.4 event table, FOLDED: the launch THROW from rest, then one
    CATCH per remaining throw carrying that throw, then the last (standalone)
    CATCH, then a REST at the LAST CATCH's site (the closing-REST rule,
    unchanged by the Stop redesign, E1', 2026-09-30 — the Stop now aims the
    last THROW cross-site instead of moving the REST).

    Every event of the unfolded table is still there — the fold changes how
    many SEGMENTS they are planned as, not when anything happens.  The two
    folded catches carry releases at ``t0 + beta`` and ``t0 + 2*beta``, which
    are exactly the THROW instants the unfolded table listed. The SECOND
    carried release (``t0 + 2*beta``, i.e. throw ``i = 2 = n - 1``, the last
    throw) targets P2 — the OTHER site from its own P1 — and is flagged
    ``shadow_landing`` (D2, E1'); the first carried release (``i = 1``, an
    ordinary self-toss) targets its own site P2 and is not flagged.
    """
    schedule = sc.compile_columns(_pattern(cols, n_throws=3), t0_abs_s=10.0)
    t_f = schedule.flight_s
    beta = schedule.beat_s
    tau = schedule.transit_s
    assert [(s.kind, s.site.name, s.ball_id, s.then_throw is not None)
            for s in schedule.skills] == [
        (sc.THROW, 'P1', 0, False),   # t0                  (from rest)
        (sc.CATCH, 'P2', 1, True),    # t0 + tau,  throws at t0 + beta
        (sc.CATCH, 'P1', 0, True),    # t0 + t_f,  throws at t0 + 2*beta
        (sc.CATCH, 'P2', 1, False),   # t0 + beta + t_f     (nothing follows)
        (sc.REST, 'P2', 1, False),    # the LAST CATCH's site (closing REST)
    ]
    times = [s.t_abs_s for s in schedule.skills]
    assert times[:4] == pytest.approx(
        [10.0, 10.0 + tau, 10.0 + t_f, 10.0 + beta + t_f])
    # The closing REST is two rest_tail_s past the last catch, plus margin.
    assert times[4] == pytest.approx(
        10.0 + beta + t_f + 2 * _pattern(cols).rest_tail_s
        + sc.REST_FRESH_MARGIN_S)
    carried = [s for s in schedule.skills if s.then_throw is not None]
    assert [s.then_throw.t_release_abs_s for s in carried] == pytest.approx(
        [10.0 + beta, 10.0 + 2 * beta])
    # The LAST throw's carried release (t0 + 2*beta) is the Stop: cross-site
    # target, flagged; the earlier one is an ordinary self-toss.
    assert carried[0].then_throw.target.name == 'P2'   # own site, self-toss
    assert carried[0].then_throw.shadow_landing is False
    assert carried[1].then_throw.target.name == 'P2'   # OTHER site (not P1)
    assert carried[1].then_throw.shadow_landing is True


def test_compile_columns_stop_rule_omits_the_last_throws_landing(cols):
    """``n_throws`` THROWs still happen; only ``n_throws - 1`` of their catches
    are scheduled as ordinary CATCH skills. The last throw's landing is the
    Stop (owner decision D2, 2026-09-30, R5 rescope, E1'): the throw itself is
    aimed at the OTHER site instead of getting a matching CATCH — see
    :func:`test_the_last_throw_is_cross_site_and_flagged_shadow_landing`.
    The schedule shape is otherwise unchanged from before the Stop redesign:
    after the fold that is ``n_throws + 2`` skills — the launch THROW,
    ``n_throws - 1`` catch-with-throws, the last standalone CATCH (the held
    ball), and the closing REST at that catch's site."""
    n = 4
    schedule = sc.compile_columns(_pattern(cols, n_throws=n), t0_abs_s=0.0)
    throws = [s for s in schedule.skills if s.kind == sc.THROW]
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    carried = [s for s in catches if s.then_throw is not None]
    rests = [s for s in schedule.skills if s.kind == sc.REST]
    assert len(schedule.skills) == n + 2
    assert len(throws) == 1                       # only the launch from rest
    assert len(carried) == n - 1                  # every other throw is carried
    # 1 pre-existing catch + (n - 1) matching a throw = n. None of the n
    # throws this pattern releases gets an (n+1)th CATCH.
    assert len(catches) == n
    assert len(rests) == 1
    # Exactly one catch has no throw after it, and it is the last one -- the
    # held ball, still a real catch (unaffected by the Stop rule).
    standalone = [s for s in catches if s.then_throw is None]
    assert len(standalone) == 1
    assert standalone[0].t_abs_s == max(c.t_abs_s for c in catches)
    # The closing REST is chronologically LAST -- at the held ball's own
    # site, two tails after its own catch.
    assert rests[0].t_abs_s > standalone[0].t_abs_s
    assert rests[0].site.name == standalone[0].site.name
    # Exactly one carried release is the Stop (cross-site, flagged); the rest
    # are ordinary same-site self-tosses.
    stop = [s for s in carried if s.then_throw.shadow_landing]
    assert len(stop) == 1
    assert stop[0].then_throw.target.name != stop[0].site.name
    for s in carried:
        if s is not stop[0]:
            assert s.then_throw.target.name == s.site.name
    # Dispatch order is still monotone with this shape mixed in.
    dispatches = [s.dispatch_s() for s in schedule.skills]
    assert dispatches == sorted(dispatches)


def test_the_last_throw_is_cross_site_and_flagged_shadow_landing(cols):
    """The Stop (owner decision D2, 2026-09-30, R5 rescope, E1'): the last
    throw's TARGET is the OTHER site — the one the second-to-last ball is
    caught and held at — so it lands on the ball already resting there, and
    it carries ``shadow_landing=True``. Replaces E's first design (a REST
    that had to travel 100 mm in the ~0.228 s left after the previous catch's
    tail — probed 2026-09-30, refused ``LIMIT_VEL`` at the 300 mm/s session
    cap): aiming the throw that already exists needs no travel at all."""
    n = 4
    pattern = _pattern(cols, n_throws=n)
    schedule = sc.compile_columns(pattern, t0_abs_s=20.0)
    # The last throw (i = n-1 = 3, ball 3 % 2 = 1, own site P2) is folded away
    # as a ``then_throw`` -- recover it by its release instant, the same way
    # `test_a_folded_catch_dispatches_exactly_at_the_previous_release` does.
    carried = [s for s in schedule.skills if s.then_throw is not None]
    last_release_t = max(s.then_throw.t_release_abs_s for s in carried)
    last = [s for s in carried
           if s.then_throw.t_release_abs_s == last_release_t][0]
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    last_catch = max(catches, key=lambda s: s.t_abs_s)

    assert last.site.name == 'P2'                     # own (launch) site
    assert last.then_throw.target.name == 'P1'         # the OTHER site
    assert last.then_throw.target.name == last_catch.site.name  # held there
    assert last.then_throw.shadow_landing is True
    # The closing REST is unaffected: still the pre-E1 rule, at the last
    # catch's own site.
    rest = [s for s in schedule.skills if s.kind == sc.REST][0]
    assert rest.site.name == last_catch.site.name
    assert rest.holds_ball is True
    assert rest.rest_tilt is None                      # level


def test_a_folded_catch_dispatches_exactly_at_the_previous_release(cols):
    """The whole reason the fold works: a catch-with-throw's window is the
    transit, so its dispatch is ``t_land - transit - lead`` and ``t_land -
    transit`` IS the previous release instant.  ``install_segment`` therefore
    finds the release knot (or one of the ``n_detach`` after it) under its
    splice, snaps to it and seeds POST-RELEASE — the ball just thrown keeps its
    detach cone instead of being shoved off the lip by a window solved without
    it."""
    schedule = sc.compile_columns(_pattern(cols, n_throws=4), t0_abs_s=10.0)
    releases = [10.0] + [s.then_throw.t_release_abs_s for s in schedule.skills
                          if s.then_throw is not None]
    carried = [s for s in schedule.skills if s.then_throw is not None]
    for skill, t_prev_release in zip(carried, releases):
        assert skill.window_s == pytest.approx(schedule.transit_s)
        assert skill.lead_s == sc.HANDOFF_LEAD_S
        assert skill.dispatch_s() == pytest.approx(
            t_prev_release - sc.HANDOFF_LEAD_S)


def test_a_non_catch_may_not_carry_a_then_throw(cols):
    """A throw is carried out of the ball a catch has just seated; no other
    skill has one in the cup."""
    p1, _p2 = cols
    tt = sc.ThenThrow(t_release_abs_s=1.0, y_d=(np.zeros(2), 0.857), target=p1)
    with pytest.raises(ValueError, match='only a CATCH'):
        sc.Skill(kind=sc.THROW, ball_id=0, site=p1, t_abs_s=1.0, window_s=0.4,
                 then_throw=tt)
    # A CATCH may.
    sc.Skill(kind=sc.CATCH, ball_id=0, site=p1, t_abs_s=1.0, window_s=0.4,
             then_throw=tt)


def test_then_throw_rejects_a_malformed_command(cols):
    p1, _p2 = cols
    with pytest.raises(ValueError, match='y_d'):
        sc.ThenThrow(t_release_abs_s=1.0, y_d=(np.zeros(3), 0.857), target=p1)
    with pytest.raises(ValueError, match='apex_m'):
        sc.ThenThrow(t_release_abs_s=1.0, y_d=(np.zeros(2), 0.0), target=p1)
    with pytest.raises(ValueError, match='target'):
        sc.ThenThrow(t_release_abs_s=1.0, y_d=(np.zeros(2), 0.9), target='P1')


def test_compile_columns_rest_follows_the_chronologically_last_catch(cols):
    """The closing REST follows the chronologically LAST CATCH (not
    necessarily the arithmetically-last-indexed one), at ITS site, two
    ``rest_tail_s`` after it plus the fresh-origin margin — unchanged by the
    Stop redesign (D2, E1', 2026-09-30): the last THROW is now aimed
    cross-site instead of moving the REST (see
    :func:`test_the_last_throw_is_cross_site_and_flagged_shadow_landing`)."""
    schedule = sc.compile_columns(_pattern(cols, n_throws=3), t0_abs_s=10.0)
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    rest = [s for s in schedule.skills if s.kind == sc.REST][0]
    last_catch = max(catches, key=lambda s: s.t_abs_s)
    assert rest.site.name == last_catch.site.name
    assert rest.ball_id == last_catch.ball_id
    assert rest.t_abs_s == pytest.approx(
        sc.closing_rest_t_abs(last_catch.t_abs_s,
                              _pattern(cols).rest_tail_s))
    assert rest.dispatch_s() > last_catch.t_abs_s
    assert rest.t_abs_s > last_catch.t_abs_s


@pytest.mark.parametrize('compile_fn', ['columns', 'one_ball_hop', 'one_ball_self'])
def test_the_closing_rest_is_a_fresh_origin_past_the_last_catchs_tail(compile_fn, cols):
    """The closing REST must install as a FRESH ORIGIN (``executor.install_segment``:
    ``t_now + lead >= record.end_s``), never as a splice into the last catch's
    settle tail.  MEASURED 2026-09-23 (``probe_r4_hop_schedule.py``, the 250 mm
    hop through the real install chain): with the REST's event exactly two
    tails after the touch-down its splice base landed ON the tail's terminal
    knot, the QP's ``round(period / dt)`` put the record's end up to half a knot
    later, the install took the splice branch and the seam re-gate refused
    ``LIMIT_JERK`` at 156 495 mm/s³ (R3's carried item (m), deterministic at
    250 mm).  With :data:`schedule.REST_FRESH_MARGIN_S` the dispatch instant plus
    the lead clears the tail's end by that margin, so the REST plans from rest —
    zero motion, no seam (the same probe: every skill OK, the REST in 16.6 ms).
    """
    if compile_fn == 'columns':
        schedule = sc.compile_columns(_pattern(cols, n_throws=3), t0_abs_s=10.0)
        tail = _pattern(cols).rest_tail_s
    else:
        sites = cols if compile_fn == 'one_ball_hop' else (cols[0],)
        pat = sc.OneBallPattern(sites=sites, apex_m=0.9, dwell_s=0.30, n_throws=3)
        schedule = sc.compile_one_ball(pat, t0_abs_s=10.0)
        tail = pat.rest_tail_s
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    rest = schedule.skills[-1]
    assert rest.kind == sc.REST
    last_catch = max(catches, key=lambda s: s.t_abs_s)
    # The last catch's segment ends one tail after its touch-down (plus the QP's
    # half-knot rounding at most); the REST's dispatch + lead must clear it.
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    tail_end_latest = last_catch.t_abs_s + tail + 0.5 * dt
    assert rest.dispatch_s() + rest.lead_s >= tail_end_latest + 0.5 * dt
    assert sc.REST_FRESH_MARGIN_S == pytest.approx(2 * dt)


def test_compile_columns_dispatch_is_monotone_non_decreasing(cols):
    schedule = sc.compile_columns(_pattern(cols, n_throws=5), t0_abs_s=3.0)
    dispatches = [s.dispatch_s() for s in schedule.skills]
    assert dispatches == sorted(dispatches)


def test_the_launch_throw_uses_launch_s_and_every_carried_throw_the_dwell(cols):
    """The only free-standing THROW is the launch from rest, and it plans over
    ``launch_s``.  Every later throw is carried by a catch, and the span from
    that catch's touch-down to its release is the dwell."""
    schedule = sc.compile_columns(_pattern(cols, n_throws=3, launch_s=0.4),
                                  t0_abs_s=0.0)
    throws = [s for s in schedule.skills if s.kind == sc.THROW]
    assert len(throws) == 1
    assert throws[0].window_s == pytest.approx(0.4)
    for sk in schedule.skills:
        if sk.then_throw is not None:
            assert (sk.then_throw.t_release_abs_s - sk.t_abs_s
                    ) == pytest.approx(DWELL_S)


def test_compile_columns_catch_window_is_the_transit(cols):
    schedule = sc.compile_columns(_pattern(cols, n_throws=3), t0_abs_s=0.0)
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    for c in catches:
        assert c.window_s == pytest.approx(schedule.transit_s)


def test_compile_columns_throw_y_d_is_the_identity_prior(cols):
    """The learner is off at R2: every columns throw — free-standing or carried
    by a catch — holds the zero-offset, pattern-APEX command against its
    target: its OWN site, except the Stop's last throw (D2, E1', 2026-09-30),
    whose target is the OTHER site by design (:func:`test_the_last_throw_is_
    cross_site_and_flagged_shadow_landing`)."""
    schedule = sc.compile_columns(_pattern(cols, n_throws=3), t0_abs_s=0.0)
    seen = 0
    for s in schedule.skills:
        if s.kind == sc.THROW:
            target, y_d, shadow = s.target, s.y_d, s.shadow_landing
        elif s.then_throw is not None:
            target, y_d = s.then_throw.target, s.then_throw.y_d
            shadow = s.then_throw.shadow_landing
        else:
            continue
        seen += 1
        # Own site unless this is the Stop's cross-site last throw.
        assert (target is s.site) != shadow
        landing_xy, apex = y_d
        np.testing.assert_array_equal(landing_xy, np.zeros(2))
        # The command is the pattern's APEX (2026-09-18); the schedule's
        # flight time is derived from it, never commanded alongside it.
        assert apex == pytest.approx(_pattern(cols, n_throws=3).apex_m)
        assert sc.flight_s(apex) == pytest.approx(schedule.flight_s)
    assert seen == 3


def test_compile_columns_rejects_a_dwell_at_or_past_the_flight_time(cols):
    with pytest.raises(ValueError, match='transit'):
        sc.compile_columns(_pattern(cols, dwell_s=sc.flight_s(APEX_M)),
                           t0_abs_s=0.0)


def test_compile_columns_rejects_a_non_positive_n_throws(cols):
    with pytest.raises(ValueError, match='n_throws'):
        sc.compile_columns(_pattern(cols, n_throws=0), t0_abs_s=0.0)


def test_compile_columns_rejects_a_window_below_the_four_knot_floor(cols):
    """A dwell so short the post-catch THROW's window falls under 4 knots
    (0.1 s) is refused naming the physical fact, not silently planned."""
    with pytest.raises(ValueError, match='knot floor'):
        sc.compile_columns(_pattern(cols, n_throws=2, dwell_s=0.05),
                           t0_abs_s=0.0)


# ---------------------------------------------------------------------------
# R5 (owner decision D1, 2026-09-30): the feed-triggered columns start --
# ``compile_reload_wait(holds_ball=...)`` and ``compile_columns(feed=...)``.

def test_compile_reload_wait_defaults_holds_ball_false(cols):
    """Pre-R5 behaviour, unchanged: the reload bridge's cup is empty."""
    schedule = sc.compile_reload_wait(cols[0], 1.5, 0.0)
    assert schedule.skills[0].holds_ball is False


def test_compile_reload_wait_holds_ball_true_for_the_columns_bridge(cols):
    """R5's columns bridge reuses this exact shape with ``holds_ball=True``
    (ball A is already seated -- an operator placed it, same as self-toss's
    own opening REST)."""
    schedule = sc.compile_reload_wait(cols[0], 1.5, 0.0, holds_ball=True)
    assert schedule.skills[0].holds_ball is True


def test_compile_columns_refuses_neither_t0_nor_feed(cols):
    with pytest.raises(ValueError, match='exactly one'):
        sc.compile_columns(_pattern(cols))


def test_compile_columns_refuses_both_t0_and_feed(cols):
    feed = sc.LandingPrior(pos_mm=cols[1].cup_mm, vel_mm_s=(0.0, 0.0, -2000.0),
                           t_land_abs_s=1000.0)
    with pytest.raises(ValueError, match='exactly one'):
        sc.compile_columns(_pattern(cols), t0_abs_s=1.0, feed=feed)


def test_compile_columns_feed_derives_t0_as_landing_minus_transit(cols):
    """t0 = feed.t_land_abs_s - transit_s(pattern) (brief_S2.md item 1b) --
    pinned against the module's OWN ``transit_s``/``flight_s``, not a
    restated literal, so a change to the beat/transit arithmetic cannot
    silently desync this arithmetic from it."""
    pattern = _pattern(cols)
    tau = sc.transit_s(sc.flight_s(pattern.apex_m), pattern.dwell_s)
    t_land = 1_700_000_000.0 + tau + 5.0  # an arbitrary ROS-epoch-scale instant
    feed = sc.LandingPrior(pos_mm=cols[1].cup_mm, vel_mm_s=(10.0, -5.0, -2500.0),
                           t_land_abs_s=t_land)
    schedule = sc.compile_columns(pattern, feed=feed)
    assert schedule.t0_abs_s == pytest.approx(t_land - tau, abs=1e-6)


def test_compile_columns_feed_lands_the_initial_catch_landing_prior(cols):
    """The initial CATCH of ball 1 carries ``landing_prior=feed`` unchanged
    (position/velocity/instant), and its ``t_abs_s`` is exactly
    ``feed.t_land_abs_s`` -- ``executor._predicted_landing`` already honours
    ``Skill.landing_prior`` unconditionally (R4's reload mechanism, reused
    here without modification)."""
    pattern = _pattern(cols)
    tau = sc.transit_s(sc.flight_s(pattern.apex_m), pattern.dwell_s)
    t_land = 1_700_000_042.0 + tau
    pos = np.array([cols[1].cup_mm[0] + 3.0, cols[1].cup_mm[1] - 2.0, 830.0])
    vel = np.array([10.0, -5.0, -2500.0])
    feed = sc.LandingPrior(pos_mm=pos, vel_mm_s=vel, t_land_abs_s=t_land)
    schedule = sc.compile_columns(pattern, feed=feed)
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    first = min(catches, key=lambda s: s.t_abs_s)
    assert first.landing_prior is feed
    assert first.t_abs_s == pytest.approx(t_land, abs=1e-6)
    assert first.ball_id == 1


def test_compile_columns_feed_sets_receive_tilt_level_on_the_feed_catch_only(cols):
    """The feed catch (the skill carrying ``landing_prior=feed``) gets its
    touch-down attitude pinned level -- Block A caught 6/7 real Ball Butler
    feeds at 11.9 deg off vertical with the attitude pinned level, and the
    auto-banked default refuses the transit on leg jerk
    (``level_pinned_feed_report.md``, scratchpad, 2026-09-30). Every other
    columns skill keeps ``receive_tilt=None``."""
    pattern = _pattern(cols)
    tau = sc.transit_s(sc.flight_s(pattern.apex_m), pattern.dwell_s)
    t_land = 1_700_000_099.0 + tau
    feed = sc.LandingPrior(pos_mm=cols[1].cup_mm, vel_mm_s=(1058.0, 475.0, -5507.0),
                           t_land_abs_s=t_land)
    schedule = sc.compile_columns(pattern, feed=feed)
    feed_catches = [s for s in schedule.skills if s.landing_prior is feed]
    assert len(feed_catches) == 1
    assert feed_catches[0].receive_tilt == (0.0, 0.0)
    others = [s for s in schedule.skills if s.landing_prior is not feed]
    assert others
    assert all(s.receive_tilt is None for s in others)


def test_compile_columns_without_feed_no_skill_carries_receive_tilt(cols):
    """The ``t0_abs_s`` (free-clock) branch has no real arrival to pin
    against, so every skill keeps the auto-banked default."""
    pattern = _pattern(cols)
    schedule = sc.compile_columns(pattern, t0_abs_s=10.0)
    assert all(s.receive_tilt is None for s in schedule.skills)


# ---------------------------------------------------------------------------
# R5 sitting 6 prep (owner decision, 2026-10-05): the Holding start --
# `compile_columns(..., holding_start=True)`. `scratchpad/s6/design.md` Decision 1.
# The `entry='transit'` selector was retired 2026-10-14; `holding_start=False` is
# just the plain self-toss THROW 0 (the free-`t0_abs_s` / one-ball shape).

def _feed_for(cols, pattern, t_land_offset=500.0):
    tau = sc.transit_s(sc.flight_s(pattern.apex_m), pattern.dwell_s)
    return sc.LandingPrior(pos_mm=cols[1].cup_mm, vel_mm_s=(0.0, 0.0, -5500.0),
                           t_land_abs_s=1_700_000_000.0 + t_land_offset + tau)


def test_compile_columns_entry_hop_requires_feed(cols):
    """A free-``t0_abs_s`` schedule has no real feed ball to park THROW 0
    for."""
    with pytest.raises(ValueError, match='feed'):
        sc.compile_columns(_pattern(cols), t0_abs_s=10.0, holding_start=True)


def test_compile_columns_hop_throw0_released_at_the_feed_site(cols):
    """THROW 0 = ball A released at ``sites[1]`` (the feed site) with
    ``target=sites[0]`` (ball A's own site, unchanged from the self-toss
    entry's own target) -- a cross-site throw, same apex/flight time, same
    ``t0``."""
    pattern = _pattern(cols, n_throws=3)
    feed = _feed_for(cols, pattern)
    hop = sc.compile_columns(pattern, feed=feed, holding_start=True)
    throw0 = hop.skills[0]
    assert throw0.kind == sc.THROW
    assert throw0.ball_id == 0
    assert throw0.entry_hop is True
    assert throw0.site.name == cols[1].name
    assert throw0.target.name == cols[0].name
    assert tuple(throw0.y_d[0]) == (0.0, 0.0)
    assert throw0.y_d[1] == pytest.approx(pattern.apex_m)


def test_compile_columns_hop_vs_self_toss_identical_except_throw0(cols):
    """Hop and plain self-toss (`holding_start=False`) schedules compiled from the SAME feed are identical
    except THROW 0's ``site``/``entry_hop`` -- every event time, every other
    skill's site, the folds, the leads, the Stop and the closing REST are
    all untouched (``compile_columns``'s own docstring: "Every other skill
    ... is IDENTICAL")."""
    pattern = _pattern(cols, n_throws=4)
    feed = _feed_for(cols, pattern)
    hop = sc.compile_columns(pattern, feed=feed, holding_start=True)
    transit = sc.compile_columns(pattern, feed=feed, holding_start=False)
    assert len(hop.skills) == len(transit.skills)
    throw0_hop, throw0_transit = hop.skills[0], transit.skills[0]
    assert throw0_hop.kind == sc.THROW and throw0_transit.kind == sc.THROW
    # Same event instant, same window, same target, same y_d -- only the
    # release SITE and `entry_hop` differ.
    assert throw0_hop.t_abs_s == pytest.approx(throw0_transit.t_abs_s)
    assert throw0_hop.window_s == pytest.approx(throw0_transit.window_s)
    assert throw0_hop.target.name == throw0_transit.target.name
    assert throw0_hop.site.name == cols[1].name
    assert throw0_transit.site.name == cols[0].name
    assert throw0_hop.entry_hop is True
    assert throw0_transit.entry_hop is False
    # Every other skill, field for field.
    assert [_skill_motion_fingerprint(s) for s in hop.skills[1:]] == [
        _skill_motion_fingerprint(s) for s in transit.skills[1:]]
    assert (hop.flight_s, hop.beat_s, hop.transit_s, hop.dwell_s,
           hop.t0_abs_s, hop.pattern) == (
        transit.flight_s, transit.beat_s, transit.transit_s, transit.dwell_s,
        transit.t0_abs_s, transit.pattern)


def test_compile_columns_hop_catch_after_throw0_lands_at_as_own_site(cols):
    """The catch that meets THROW 0's landing sits at ball A's own site
    (``target``, ``sites[0]``), not the feed site it was released from --
    and still folds correctly with ball A's next throw there (``n=4``: throw
    ``i=2`` is ball A's self-toss from the SAME site)."""
    pattern = _pattern(cols, n_throws=4)
    feed = _feed_for(cols, pattern)
    hop = sc.compile_columns(pattern, feed=feed, holding_start=True)
    ball0_catches = [s for s in hop.skills
                    if s.kind == sc.CATCH and s.ball_id == 0]
    assert ball0_catches
    for c in ball0_catches:
        assert c.site.name == cols[0].name


def test_compile_columns_1ball_fed_phantom_a_hop_throw0_is_entry_hop(cols):
    """``columns_1ball_fed`` (ball A a phantom) hops exactly like a real
    ball A -- ``phantom_balls`` and ``holding_start`` are orthogonal knobs."""
    pattern = _pattern(cols, n_throws=3, phantom_balls=(0,))
    feed = _feed_for(cols, pattern)
    hop = sc.compile_columns(pattern, feed=feed, holding_start=True)
    throw0 = hop.skills[0]
    assert throw0.kind == sc.THROW and throw0.ball_id == 0
    assert throw0.entry_hop is True
    assert throw0.site.name == cols[1].name
    assert hop.is_phantom(0) is True


# ── B2: `columns_1ball` — ball B a phantom (plan handoff, 2026-10-04) ──

def test_pattern_rejects_a_phantom_ball_id_outside_zero_or_one(cols):
    with pytest.raises(ValueError, match='phantom_balls'):
        _pattern(cols, phantom_balls=(2,))


def test_pattern_defaults_to_no_phantom_balls(cols):
    assert _pattern(cols).phantom_balls == ()


def test_schedule_is_phantom_reads_the_tuple_it_was_built_with(cols):
    schedule = sc.compile_columns(_pattern(cols, n_throws=2, phantom_balls=(1,)),
                                  t0_abs_s=10.0)
    assert schedule.is_phantom(1) is True
    assert schedule.is_phantom(0) is False


def test_compile_columns_carries_phantom_balls_onto_the_schedule(cols):
    """The ONE place a compiler sets `Schedule.phantom_balls` to anything
    but `()` — see that field's own docstring."""
    plain = sc.compile_columns(_pattern(cols, n_throws=3), t0_abs_s=10.0)
    phantom = sc.compile_columns(
        _pattern(cols, n_throws=3, phantom_balls=(1,)), t0_abs_s=10.0)
    assert plain.phantom_balls == ()
    assert phantom.phantom_balls == (1,)


def _skill_motion_fingerprint(sk):
    """Every field that describes PHYSICAL motion (never `Site`'s own
    object identity, which carries an ndarray and cannot go through a plain
    `==`) — the fields `test_compile_columns_phantom_balls_does_not_change_
    the_motion` diffs between a phantom and a plain compile."""
    tt = sk.then_throw
    return (sk.kind, sk.ball_id, sk.site.name, sk.t_abs_s, sk.window_s,
           tuple(sk.y_d[0]) if sk.y_d is not None else None,
           sk.y_d[1] if sk.y_d is not None else None,
           sk.target.name if sk.target is not None else None,
           sk.shadow_landing, sk.entry_hop, sk.lead_s,
           None if tt is None else
           (tt.t_release_abs_s, tuple(tt.y_d[0]), tt.y_d[1], tt.target.name,
            tt.shadow_landing))


def test_compile_columns_phantom_balls_does_not_change_the_motion(cols):
    """B2's whole design constraint: `compile_columns` is UNCHANGED in
    motion by `phantom_balls` — every skill's kind/site/ball_id/timing/y_d/
    target/shadow_landing/lead is identical with or without the flag, which
    is only ever read back through `Schedule.is_phantom` downstream (the
    executor/skill_node enforcement points), never by this compiler."""
    plain = sc.compile_columns(_pattern(cols, n_throws=4), t0_abs_s=1_700_000_000.0)
    phantom = sc.compile_columns(
        _pattern(cols, n_throws=4, phantom_balls=(1,)), t0_abs_s=1_700_000_000.0)
    assert len(plain.skills) == len(phantom.skills)
    assert [_skill_motion_fingerprint(s) for s in plain.skills] == [
        _skill_motion_fingerprint(s) for s in phantom.skills]
    assert (plain.flight_s, plain.beat_s, plain.transit_s, plain.dwell_s,
           plain.t0_abs_s, plain.pattern) == (
        phantom.flight_s, phantom.beat_s, phantom.transit_s, phantom.dwell_s,
        phantom.t0_abs_s, phantom.pattern)


# ── B2 (R5 sitting 4): `columns_1ball_fed` — ball 0 (A) a phantom, ball 1
# (B) real and fed. The OTHER half of `columns_1ball` above: `compile_columns`
# is generic over WHICH ball is named in `phantom_balls` (only
# `phantom_feed_prior`, `columns_1ball` only, assumes ball 1) — these tests
# pin that genericity against the `feed=` path `columns_1ball_fed` actually
# uses.

def test_compile_columns_fed_with_phantom_a_marks_ball_0_phantom_ball_1_not(cols):
    pattern = _pattern(cols, n_throws=2, phantom_balls=(0,))
    tau = sc.transit_s(sc.flight_s(pattern.apex_m), pattern.dwell_s)
    t_land = 1_700_000_200.0 + tau
    feed = sc.LandingPrior(pos_mm=cols[1].cup_mm, vel_mm_s=(0.0, 0.0, -2000.0),
                           t_land_abs_s=t_land)
    schedule = sc.compile_columns(pattern, feed=feed)
    assert schedule.phantom_balls == (0,)
    assert schedule.is_phantom(0) is True
    assert schedule.is_phantom(1) is False


def test_compile_columns_fed_phantom_a_does_not_change_the_motion(cols):
    """Mirrors `test_compile_columns_phantom_balls_does_not_change_the_motion`
    for the `feed=` path and the OTHER ball named: `phantom_balls=(0,)`
    changes nothing `compile_columns` itself plans."""
    tau = sc.transit_s(sc.flight_s(_pattern(cols).apex_m), _pattern(cols).dwell_s)
    t_land = 1_700_000_300.0 + tau
    feed = sc.LandingPrior(pos_mm=cols[1].cup_mm, vel_mm_s=(0.0, 0.0, -2000.0),
                           t_land_abs_s=t_land)
    # n=4 with ball 0 phantom is lengthened to 5 by the parity rule (the Stop
    # must be the phantom's), so the like-for-like plain compile is n=5.
    plain = sc.compile_columns(_pattern(cols, n_throws=5), feed=feed)
    phantom = sc.compile_columns(
        _pattern(cols, n_throws=4, phantom_balls=(0,)), feed=feed)
    assert len(plain.skills) == len(phantom.skills)
    assert [_skill_motion_fingerprint(s) for s in plain.skills] == [
        _skill_motion_fingerprint(s) for s in phantom.skills]
    assert (plain.flight_s, plain.beat_s, plain.transit_s, plain.dwell_s,
           plain.t0_abs_s, plain.pattern) == (
        phantom.flight_s, phantom.beat_s, phantom.transit_s, phantom.dwell_s,
        phantom.t0_abs_s, phantom.pattern)


def test_schedule_due_returns_only_skills_whose_dispatch_has_passed(cols):
    schedule = sc.compile_columns(_pattern(cols, n_throws=3), t0_abs_s=10.0)
    first_dispatch = schedule.skills[0].dispatch_s()
    due_before = schedule.due(first_dispatch - 1e-6)
    due_at = schedule.due(first_dispatch)
    assert due_before == ()
    assert due_at == (schedule.skills[0],)


def test_schedule_is_immutable_the_executor_tracks_dispatch_state(cols):
    schedule = sc.compile_columns(_pattern(cols, n_throws=2), t0_abs_s=0.0)
    with pytest.raises(Exception):
        schedule.skills = ()


# ---------------------------------------------------------------------------
# The dispatch lead each skill carries (Unit H1)
# ---------------------------------------------------------------------------

def test_every_catch_carries_the_handoff_lead_and_the_throw_and_rest_do_not(cols):
    """A skill whose splice knot is PINNED by the head gets the longer lead.

    A CATCH's splice base is the previous release instant, and
    ``executor._snap_to_release`` splices it AT that release knot whatever its
    dispatch — so dispatching it two knots earlier buys 50 ms of solve and
    moves nothing.  The launch THROW (a fresh origin from rest) and the REST
    (dispatched a settle tail after the last touch-down, with no release
    between) have no such pin: their splice knot tracks their dispatch, so an
    earlier dispatch buys them nothing and they keep the general lead.
    """
    schedule = sc.compile_columns(_pattern(cols, n_throws=4), t0_abs_s=10.0)
    got = [(s.kind, s.lead_s) for s in schedule.skills]
    # The launch THROW dispatches by the THROW lead (2026-10-16), the SAME
    # number the executor reserves for it (``install_lead_s``).
    assert got[0] == (sc.THROW, sc.FRESH_THROW_LEAD_S)
    assert got[-1] == (sc.REST, sc.LEAD_S)
    assert all(lead == sc.HANDOFF_LEAD_S for kind, lead in got[1:-1]
               if kind == sc.CATCH)
    assert [k for k, _ in got[1:-1]] == [sc.CATCH] * (len(got) - 2)


def test_the_standalone_last_catch_also_carries_the_handoff_lead(cols):
    """It carries no throw, but its window is still the transit, so the ball it
    is catching was released at exactly its splice base — the same pin."""
    schedule = sc.compile_columns(_pattern(cols, n_throws=4), t0_abs_s=10.0)
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    last = catches[-1]
    assert last.then_throw is None
    assert last.lead_s == sc.HANDOFF_LEAD_S


def test_the_rest_dispatches_after_the_last_catch_despite_the_shorter_lead(cols):
    """Mixed leads must not reorder the dispatch queue: the REST's lead is
    50 ms SHORTER than the catch before it, and the two-tail rule still leaves
    it a whole tail later."""
    schedule = sc.compile_columns(_pattern(cols, n_throws=4), t0_abs_s=10.0)
    rest = schedule.skills[-1]
    last_catch = [s for s in schedule.skills if s.kind == sc.CATCH][-1]
    assert rest.dispatch_s() > last_catch.dispatch_s()
    assert rest.dispatch_s() > last_catch.t_abs_s      # after the touch-down


# ─── the schedule is independent of the wall clock's magnitude ───────────────

#: t0 values the schedule must compile identically at: the test clock, the sim
#: clock, a perf_counter-sized clock, and two ROS wall-clock instants — the second
#: is the R2 gate sitting's own (2026-09-13), where a double resolves only
#: ~2.4e-7 s and the 1e-9 s comparisons inside compile_columns used to fail.
_T0S = (0.0, 10.0, 12345.678, 1789263343.563, 1789263419.5)


@pytest.mark.parametrize('t0', _T0S)
def test_the_schedule_is_the_same_at_any_wall_clock_magnitude(t0, cols):
    """Same kinds, same folds, same leads, same windows, and every instant equal
    to the t0 = 0 schedule shifted by t0 (to the double's resolution at t0).

    REGRESSION (2026-09-13, the R2 hardware-gate sitting): at t0 = 1789263419.5 a
    20-throw schedule held 24 skills with two catch/throw pairs unfolded and
    every other handoff on LEAD_S; at t0 = 10 it held the correct 22."""
    ref = sc.compile_columns(_pattern(cols, n_throws=20), t0_abs_s=0.0)
    got = sc.compile_columns(_pattern(cols, n_throws=20), t0_abs_s=t0)
    assert len(got.skills) == len(ref.skills) == 22
    tol = max(1e-9, 4.0 * abs(t0) * 2.220446049250313e-16)
    for r, g in zip(ref.skills, got.skills):
        assert (g.kind, g.ball_id, g.site.name) == (r.kind, r.ball_id, r.site.name)
        assert g.lead_s == r.lead_s
        assert g.window_s == r.window_s
        assert abs(g.t_abs_s - (r.t_abs_s + t0)) <= tol
        assert (g.then_throw is None) == (r.then_throw is None)
        if r.then_throw is not None:
            assert abs(g.then_throw.t_release_abs_s
                       - (r.then_throw.t_release_abs_s + t0)) <= tol
    assert got.t0_abs_s == t0


def test_every_catch_after_a_release_carries_the_handoff_lead_on_a_ros_clock(cols):
    """The shape that broke on the robot, stated directly: at a ROS wall-clock t0
    every CATCH follows a release and so carries HANDOFF_LEAD_S, and exactly one
    THROW (the launch from rest) survives the fold."""
    got = sc.compile_columns(_pattern(cols, n_throws=20), t0_abs_s=1789263419.5)
    catches = [s for s in got.skills if s.kind == sc.CATCH]
    assert all(s.lead_s == sc.HANDOFF_LEAD_S for s in catches)
    assert sum(1 for s in got.skills if s.kind == sc.THROW) == 1
    assert sum(1 for s in catches if s.then_throw is not None) == 19


# ---------------------------------------------------------------------------
# compile_one_ball (R3 — plan § 0 / R3 build note)
# ---------------------------------------------------------------------------

@pytest.fixture
def site():
    return st.columns_sites(100.0)[0]


def _self_pattern(site, n_throws=3, **kw):
    base = dict(sites=(site,), apex_m=APEX_M, dwell_s=DWELL_S,
               n_throws=n_throws)
    base.update(kw)
    return sc.OneBallPattern(**base)


def _hop_pattern(sites, n_throws=3, **kw):
    base = dict(sites=tuple(sites), apex_m=APEX_M, dwell_s=DWELL_S,
               n_throws=n_throws)
    base.update(kw)
    return sc.OneBallPattern(**base)


def test_compile_one_ball_orders_events_correctly_for_three_throws(site):
    """THROW from rest, two carried catch-with-throws, a standalone CATCH,
    then REST — the opening REST is skill 0."""
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=3), t0_abs_s=10.0)
    assert [(s.kind, s.ball_id, s.then_throw is not None)
            for s in schedule.skills] == [
        (sc.REST, 0, False),
        (sc.THROW, 0, False),
        (sc.CATCH, 0, True),
        (sc.CATCH, 0, True),
        (sc.CATCH, 0, False),
        (sc.REST, 0, False),
    ]
    assert all(s.site is site for s in schedule.skills)


def test_compile_one_ball_skill_count_is_n_throws_plus_three(site):
    """Unlike columns (whose last throw's landing is deliberately unscheduled),
    a self-toss has nowhere else for the ball to go: every throw is caught, so
    the skill count is ``n_throws + 3`` (opening REST, launch THROW,
    ``n_throws - 1`` folded catch-with-throws, the standalone last CATCH, the
    closing REST) rather than columns' ``n_throws + 2``."""
    for n in (1, 2, 5):
        schedule = sc.compile_one_ball(_self_pattern(site, n_throws=n),
                                        t0_abs_s=0.0)
        throws = [s for s in schedule.skills if s.kind == sc.THROW]
        catches = [s for s in schedule.skills if s.kind == sc.CATCH]
        carried = [c for c in catches if c.then_throw is not None]
        rests = [s for s in schedule.skills if s.kind == sc.REST]
        assert len(schedule.skills) == n + 3
        assert len(throws) == 1
        assert len(catches) == n
        assert len(carried) == n - 1
        assert len(rests) == 2


def test_compile_one_ball_opening_rest_makes_throw_0_a_fresh_origin(site):
    """The whole reason for the opening REST's placement: by the time THROW 0
    dispatches, ``install_segment``'s fresh test must already read true."""
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=2), t0_abs_s=10.0)
    rest0 = schedule.skills[0]
    throw0 = [s for s in schedule.skills if s.kind == sc.THROW][0]
    assert rest0.kind == sc.REST
    assert rest0.window_s == pytest.approx(sc.FLOOR_LIFT_S)
    assert rest0.t_abs_s == pytest.approx(10.0 + sc.FLOOR_LIFT_S)
    assert throw0.t_abs_s == pytest.approx(rest0.t_abs_s + throw0.window_s)
    # install_segment's fresh test, evaluated at THROW 0's own dispatch instant
    # and lead: (t_now + lead) >= record.end_s, where record.end_s IS the
    # opening REST's own event instant (a REST plan carries no extra tail).
    assert throw0.dispatch_s() + throw0.lead_s >= rest0.t_abs_s - 1e-9


def test_compile_one_ball_throw_period_is_the_whole_flight_plus_dwell(site):
    """One ball, one site: the throw-to-throw period is the WHOLE cycle
    (``t_f + dwell_s``), not columns' half-cycle ``beat_s`` (that halving is a
    property of two sites alternating — plan § 2.4 — and does not apply to a
    single hand cycling one ball)."""
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=4), t0_abs_s=0.0)
    throw_events = [s.t_abs_s for s in schedule.skills if s.kind == sc.THROW]
    carried_releases = [s.then_throw.t_release_abs_s for s in schedule.skills
                        if s.then_throw is not None]
    all_releases = sorted(throw_events + carried_releases)
    assert len(all_releases) == 4
    diffs = np.diff(all_releases)
    assert np.allclose(diffs, schedule.beat_s)
    assert schedule.beat_s == pytest.approx(schedule.flight_s + DWELL_S)
    # transit_s is filled HONESTLY for one ball: there is no "other hand" for
    # its columns meaning to describe, so it is the CATCH window (the full
    # flight), not a half-cycle.
    assert schedule.transit_s == pytest.approx(schedule.flight_s)


def test_compile_one_ball_catch_window_is_the_full_flight(site):
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=3), t0_abs_s=0.0)
    for c in [s for s in schedule.skills if s.kind == sc.CATCH]:
        assert c.window_s == pytest.approx(schedule.flight_s)


def test_compile_one_ball_never_sets_receive_tilt(site):
    """``receive_tilt`` is a columns-feed-catch-only field (plan § 0's
    R5 unit) -- self-toss/hop never touch it."""
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=3), t0_abs_s=10.0)
    assert all(s.receive_tilt is None for s in schedule.skills)


def test_compile_one_ball_every_catch_carries_the_handoff_lead(site):
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=4), t0_abs_s=10.0)
    catches = [s for s in schedule.skills if s.kind == sc.CATCH]
    rests = [s for s in schedule.skills if s.kind == sc.REST]
    throw0 = [s for s in schedule.skills if s.kind == sc.THROW][0]
    assert catches and all(c.lead_s == sc.HANDOFF_LEAD_S for c in catches)
    assert throw0.lead_s == sc.FRESH_THROW_LEAD_S
    assert all(r.lead_s == sc.LEAD_S for r in rests)


def test_compile_one_ball_the_launch_throw_uses_launch_s_and_carried_the_dwell(site):
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=3, launch_s=0.4),
                                    t0_abs_s=0.0)
    throws = [s for s in schedule.skills if s.kind == sc.THROW]
    assert len(throws) == 1
    assert throws[0].window_s == pytest.approx(0.4)
    for sk in schedule.skills:
        if sk.then_throw is not None:
            assert (sk.then_throw.t_release_abs_s - sk.t_abs_s
                    ) == pytest.approx(DWELL_S)


def test_compile_one_ball_rejects_a_non_positive_n_throws(site):
    with pytest.raises(ValueError, match='n_throws'):
        sc.compile_one_ball(_self_pattern(site, n_throws=0), t0_abs_s=0.0)


def test_compile_one_ball_dispatch_is_monotone_non_decreasing(site):
    schedule = sc.compile_one_ball(_self_pattern(site, n_throws=5), t0_abs_s=3.0)
    dispatches = [s.dispatch_s() for s in schedule.skills]
    assert dispatches == sorted(dispatches)


@pytest.mark.parametrize('t0', _T0S)
def test_compile_one_ball_is_the_same_at_any_wall_clock_magnitude(t0, site):
    """The same ROS-epoch hazard ``compile_columns`` hit (2026-09-13): every
    fold/lead/monotonicity check inside ``compile_one_ball`` compares instants
    to 1e-9 s, so this must hold at a ROS wall-clock magnitude too."""
    ref = sc.compile_one_ball(_self_pattern(site, n_throws=6), t0_abs_s=0.0)
    got = sc.compile_one_ball(_self_pattern(site, n_throws=6), t0_abs_s=t0)
    assert len(got.skills) == len(ref.skills) == 9
    tol = max(1e-9, 4.0 * abs(t0) * 2.220446049250313e-16)
    for r, g in zip(ref.skills, got.skills):
        assert (g.kind, g.ball_id, g.site.name) == (r.kind, r.ball_id, r.site.name)
        assert g.lead_s == r.lead_s
        assert g.window_s == r.window_s
        assert abs(g.t_abs_s - (r.t_abs_s + t0)) <= tol
        assert (g.then_throw is None) == (r.then_throw is None)
        if r.then_throw is not None:
            assert abs(g.then_throw.t_release_abs_s
                       - (r.then_throw.t_release_abs_s + t0)) <= tol
    assert got.t0_abs_s == t0


def test_one_site_one_ball_schedule_matches_the_pre_r4_compile_self_toss(site):
    """R4 replaced ``SelfTossPattern``/``compile_self_toss`` with
    ``OneBallPattern``/``compile_one_ball`` (owner decision D1, 2026-09-23):
    with ONE site the new compiler must produce the schedule the retired
    ``compile_self_toss`` did, bit for bit — same arithmetic, same fold, same
    lead assignment (``compile_one_ball``'s ``target_i = sites[(i+1) %
    len(sites)]`` collapses to ``site_i`` itself when ``len(sites) == 1``, so
    every number below is the SAME computation the old function ran, not a
    coincidentally-equal new one).

    Values captured 2026-09-23 from the pre-R4 code (git HEAD before this
    unit; ``schedule_old.compile_self_toss(SelfTossPattern(site=P1, apex_m=
    0.9, dwell_s=0.30, n_throws=6), t0_abs_s=1789263419.5)`` loaded standalone
    from the git blob and compared field-by-field against this unit's
    ``compile_one_ball`` with ``==``, not ``np.allclose`` — every field
    matched exactly) and pinned here as literals so a future change to
    ``compile_one_ball`` cannot silently drift the one-site case away from
    what R3 flew. ``t0_abs_s`` is a ROS-epoch magnitude (the same concern the
    wall-clock-magnitude tests above probe)."""
    schedule = sc.compile_one_ball(
        _self_pattern(site, n_throws=6), t0_abs_s=1789263419.5)
    assert schedule.pattern == 'self_toss'
    assert schedule.flight_s == 0.8568805868963759
    assert schedule.beat_s == 1.1568805868963759
    assert schedule.transit_s == schedule.flight_s
    assert schedule.dwell_s == 0.3
    assert schedule.t0_abs_s == 1789263419.5
    # (kind, ball_id, site, t_abs_s, window_s, lead_s, carried_release_t_abs_s)
    # The CATCH rows' lead is ``sc.HANDOFF_LEAD_S`` (0.275 s when captured,
    # 0.325 s since 2026-10-14): a dispatch lead, not a schedule instant, so
    # it is read from the constant rather than pinned as the captured literal.
    expected = [
        (sc.REST, 0, 'P1', 1789263421.0, 1.5, sc.LEAD_S, None),
        # THROW 0's lead: 0.225 s when captured, sc.FRESH_THROW_LEAD_S
        # (0.325 s) since 2026-10-16 — a dispatch lead, not an instant.
        (sc.THROW, 0, 'P1', 1789263421.4, 0.4, sc.FRESH_THROW_LEAD_S, None),
        (sc.CATCH, 0, 'P1', 1789263422.2568805, 0.8568805868963759, sc.HANDOFF_LEAD_S,
         1789263422.5568805),
        (sc.CATCH, 0, 'P1', 1789263423.4137611, 0.8568805868963759, sc.HANDOFF_LEAD_S,
         1789263423.713761),
        (sc.CATCH, 0, 'P1', 1789263424.5706418, 0.8568805868963759, sc.HANDOFF_LEAD_S,
         1789263424.8706417),
        (sc.CATCH, 0, 'P1', 1789263425.7275224, 0.8568805868963759, sc.HANDOFF_LEAD_S,
         1789263426.0275223),
        (sc.CATCH, 0, 'P1', 1789263426.884403, 0.8568805868963759, sc.HANDOFF_LEAD_S,
         1789263427.184403),
        (sc.CATCH, 0, 'P1', 1789263428.0412836, 0.8568805868963759, sc.HANDOFF_LEAD_S,
         None),
        # The closing REST: two tails after the last touch-down (the captured
        # pre-R4 value, 1789263428.6412835) plus REST_FRESH_MARGIN_S (2 knots,
        # added 2026-09-23 so the REST is a fresh origin — see
        # test_the_closing_rest_is_a_fresh_origin_past_the_last_catchs_tail);
        # every other row is bit-identical to the retired compiler.
        (sc.REST, 0, 'P1', 1789263428.6412835 + sc.REST_FRESH_MARGIN_S, 0.3,
         sc.LEAD_S, None),
    ]
    assert len(schedule.skills) == len(expected)
    for s, (kind, ball_id, site_name, t_abs_s, window_s, lead_s, rel) in zip(
            schedule.skills, expected):
        assert s.kind == kind
        assert s.ball_id == ball_id
        assert s.site.name == site_name
        assert s.t_abs_s == t_abs_s
        assert s.window_s == window_s
        assert s.lead_s == lead_s
        if rel is None:
            assert s.then_throw is None
        else:
            assert s.then_throw is not None
            assert s.then_throw.t_release_abs_s == rel


# ---------------------------------------------------------------------------
# compile_one_ball — the R4 alternating hop, two sites (owner decision D1,
# 2026-09-23)
# ---------------------------------------------------------------------------

def test_compile_one_ball_rejects_more_than_two_sites(cols):
    """No third site exists in this plan (R4) -- see ``OneBallPattern``'s own
    validation."""
    p1, p2 = cols
    p3 = st.Site('P3', np.array([0.0, 0.0, st.CATCH_CUP_Z_MM]))
    with pytest.raises(ValueError, match='1 or 2 sites'):
        sc.OneBallPattern(sites=(p1, p2, p3), apex_m=APEX_M, dwell_s=DWELL_S,
                          n_throws=1)


def test_compile_one_ball_hop_orders_events_correctly_for_three_throws(cols):
    """The alternating hop: THROW from rest at P1 targeting P2, two carried
    catch-with-throws crossing sites each dwell, a standalone CATCH at P2,
    then REST at P2 -- the same skill SHAPE as the one-site self-toss (only
    the site sequence differs, since ``_fold_catch_throw_pairs`` folds on
    ball_id + site + timing, not on how many sites the pattern cycles --
    plan owner decision D1, 2026-09-23)."""
    p1, p2 = cols
    schedule = sc.compile_one_ball(_hop_pattern((p1, p2), n_throws=3),
                                   t0_abs_s=10.0)
    assert [(s.kind, s.ball_id, s.then_throw is not None)
            for s in schedule.skills] == [
        (sc.REST, 0, False),
        (sc.THROW, 0, False),
        (sc.CATCH, 0, True),
        (sc.CATCH, 0, True),
        (sc.CATCH, 0, False),
        (sc.REST, 0, False),
    ]
    assert [s.site.name for s in schedule.skills] == [
        'P1', 'P1', 'P2', 'P1', 'P2', 'P2']
    assert schedule.pattern == 'hop'


def test_compile_one_ball_hop_every_throws_target_is_the_other_site(cols):
    p1, p2 = cols
    schedule = sc.compile_one_ball(_hop_pattern((p1, p2), n_throws=4),
                                   t0_abs_s=0.0)
    for s in schedule.skills:
        if s.kind == sc.THROW:
            assert s.target is not None
            assert s.target is not s.site
            assert s.target.name != s.site.name
            assert s.site in (p1, p2) and s.target in (p1, p2)
        if s.then_throw is not None:
            # A carried release is a throw too -- the SAME rule applies to
            # the site it is carried FROM (the catch's own site).
            assert s.then_throw.target is not s.site
            assert s.then_throw.target.name != s.site.name


def test_compile_one_ball_hop_catches_alternate_sites(cols):
    p1, p2 = cols
    schedule = sc.compile_one_ball(_hop_pattern((p1, p2), n_throws=5),
                                   t0_abs_s=0.0)
    names = [s.site.name for s in schedule.skills if s.kind == sc.CATCH]
    assert names == ['P2', 'P1', 'P2', 'P1', 'P2']
    assert all(a != b for a, b in zip(names, names[1:]))


@pytest.mark.parametrize('n', [1, 2, 3, 6])
def test_compile_one_ball_hop_skill_count_is_n_throws_plus_three(n, cols):
    """Same count as the one-site self-toss (``_fold_catch_throw_pairs`` is
    agnostic to how many sites the ball cycles): opening REST, launch THROW,
    ``n_throws - 1`` folded catch-with-throws, the standalone last CATCH, the
    closing REST."""
    p1, p2 = cols
    schedule = sc.compile_one_ball(_hop_pattern((p1, p2), n_throws=n),
                                   t0_abs_s=0.0)
    assert len(schedule.skills) == n + 3


def test_compile_one_ball_hop_dispatch_is_monotone_non_decreasing(cols):
    p1, p2 = cols
    schedule = sc.compile_one_ball(_hop_pattern((p1, p2), n_throws=5),
                                   t0_abs_s=3.0)
    dispatches = [s.dispatch_s() for s in schedule.skills]
    assert dispatches == sorted(dispatches)


@pytest.mark.parametrize('t0', _T0S)
def test_compile_one_ball_hop_is_the_same_at_any_wall_clock_magnitude(t0, cols):
    """Mirrors the one-site ROS-epoch test above -- the fold/lead/
    monotonicity checks inside ``compile_one_ball`` compare instants to
    1e-9 s regardless of how many sites the pattern cycles."""
    p1, p2 = cols
    ref = sc.compile_one_ball(_hop_pattern((p1, p2), n_throws=6), t0_abs_s=0.0)
    got = sc.compile_one_ball(_hop_pattern((p1, p2), n_throws=6), t0_abs_s=t0)
    assert len(got.skills) == len(ref.skills) == 9
    tol = max(1e-9, 4.0 * abs(t0) * 2.220446049250313e-16)
    for r, g in zip(ref.skills, got.skills):
        assert (g.kind, g.ball_id, g.site.name) == (r.kind, r.ball_id, r.site.name)
        assert g.lead_s == r.lead_s
        assert g.window_s == r.window_s
        assert abs(g.t_abs_s - (r.t_abs_s + t0)) <= tol
        assert (g.then_throw is None) == (r.then_throw is None)
        if r.then_throw is not None:
            assert abs(g.then_throw.t_release_abs_s
                       - (r.then_throw.t_release_abs_s + t0)) <= tol
    assert got.t0_abs_s == t0


# ---------------------------------------------------------------------------
# The opening REST's period RETURNS THE HAND TO REST (2026-09-18; the
# 2.5 rev/s park-rate velocity cap retired 2026-10-31)
# ---------------------------------------------------------------------------

def test_floor_lift_s_is_the_floor_when_the_hand_is_already_home():
    """The common case: the previous schedule's REST left the hand at
    ``sites.REST_HAND_REV``, so nothing changes."""
    assert sc.floor_lift_s(st.REST_HAND_REV) == pytest.approx(sc.FLOOR_LIFT_S)
    # ... and so does anything inside the band the columns path refuses on.
    assert sc.floor_lift_s(st.REST_HAND_REV + sc.REST_BAND_REV) == (
        pytest.approx(sc.FLOOR_LIFT_S))


def test_floor_lift_s_returns_an_8_56_rev_hand_in_3_20_s_not_6_42():
    """The 2026-10-31 goal 13 hand: a ``LANE_REFUSED`` end left it at
    +8.6174 rev, Δ = 8.556 rev from the 0.0614 rev rest. The retired 2.5 rev/s
    park-rate cap would size that return at 1.875·8.556/2.5 = 6.42 s (the REST
    over 6.5 s whose re-splice solve ran 323 ms against a 158 ms budget and
    ended the attempt ``SPLICE_TOO_LATE``). With the velocity cap at an
    ordinary 15 rev/s, the ACCELERATION bound — the one the firmware's resume
    rule actually imposes — sizes it: √(6·8.556/5) = 3.20 s."""
    delta = 8.556
    period = sc.floor_lift_s(st.REST_HAND_REV + delta)
    assert period == pytest.approx(3.2042, abs=1e-3)
    assert period < 0.51 * (1.875 * delta / 2.5)   # under half the old 6.42 s
    peak_v, peak_a = sc.rest_return_bounds(st.REST_HAND_REV + delta, period)
    assert peak_a == pytest.approx(sc.REST_RETURN_HAND_ACC_LIMIT_RPS2,
                                   rel=1e-6)
    assert peak_v < sc.REST_RETURN_HAND_VEL_LIMIT_RPS


def test_floor_lift_s_acceleration_branch_binds_just_past_the_floor():
    """From Δ = 1.875 rev (where the acceleration branch passes the 1.5 s
    floor) the ACCELERATION bound is what sizes the window."""
    period = sc.floor_lift_s(st.REST_HAND_REV + 2.0)
    assert period > sc.FLOOR_LIFT_S
    peak_v, peak_a = sc.rest_return_bounds(st.REST_HAND_REV + 2.0, period)
    assert peak_a == pytest.approx(sc.REST_RETURN_HAND_ACC_LIMIT_RPS2,
                                   rel=1e-6)
    assert peak_v < sc.REST_RETURN_HAND_VEL_LIMIT_RPS


def test_the_return_to_rest_is_acceleration_bound_across_the_whole_stroke():
    """Velocity takes over from acceleration only at Δ = 1.2·(15/1.875)² =
    76.8 rev, seven strokes long, so over every displacement the firmware's
    stroke clip allows (10.501 rev) the 15 rev/s cap is a ceiling for a
    future raise of the acceleration bound, never the binding one — and the
    planned displacement at the firmware's worst-case handover instant stays
    inside the resume budget (half of ``SCHED_RESUME_TOL_POS_HAND_REV``)."""
    for delta in np.linspace(0.0, 10.501, 43):
        rev = st.REST_HAND_REV + float(delta)
        period = sc.floor_lift_s(rev)
        peak_v, peak_a = sc.rest_return_bounds(rev, period)
        assert peak_v < sc.REST_RETURN_HAND_VEL_LIMIT_RPS
        assert peak_a <= sc.REST_RETURN_HAND_ACC_LIMIT_RPS2 * (1 + 1e-9)
        assert sc.rest_return_onset_rev(rev, period) <= (
            sc.REST_RETURN_ONSET_BUDGET_REV)
    assert sc.REST_RETURN_ONSET_BUDGET_REV == pytest.approx(0.5 * 0.05)


def test_floor_lift_s_is_symmetric_about_home():
    """A hand BELOW home (the ACTIVATE park at 0.0 rev is one) is the same
    distance to travel as one above it."""
    for delta in (0.5, 2.0, 5.0):
        assert sc.floor_lift_s(st.REST_HAND_REV - delta) == pytest.approx(
            sc.floor_lift_s(st.REST_HAND_REV + delta))


def test_the_sized_opening_rest_carries_the_whole_schedule_with_it(site):
    """Every later dispatch follows from the opening REST's period, because the
    REST is skill 0 and every instant after it is relative — so sizing it is
    the only change a displaced hand makes to the schedule."""
    lift = sc.floor_lift_s(9.6227)
    sized = sc.compile_one_ball(
        _self_pattern(site, n_throws=2, floor_lift_s=lift), t0_abs_s=10.0)
    default = sc.compile_one_ball(_self_pattern(site, n_throws=2),
                                   t0_abs_s=10.0)
    rest0 = sized.skills[0]
    assert rest0.window_s == pytest.approx(lift)
    assert rest0.t_abs_s == pytest.approx(10.0 + lift)
    shift = lift - sc.FLOOR_LIFT_S
    for a, b in zip(default.skills, sized.skills):
        assert a.kind == b.kind
        assert b.t_abs_s == pytest.approx(a.t_abs_s + shift)
    # ... including THROW 0's fresh-origin test, which must still hold.
    throw0 = [s for s in sized.skills if s.kind == sc.THROW][0]
    assert throw0.dispatch_s() + throw0.lead_s >= rest0.t_abs_s - 1e-9


def test_a_pattern_cannot_ask_for_less_than_the_measured_floor_lift(site):
    """The opening REST both lifts the cup onto the site and returns the hand
    to rest:
    ``FLOOR_LIFT_S`` is the measured minimum for the lift ALONE (1.0 s and
    1.2 s refuse LIMIT_JERK — see its docstring), so a shorter one is refused
    rather than quietly accepted."""
    with pytest.raises(ValueError, match='floor_lift_s'):
        _self_pattern(site, floor_lift_s=sc.FLOOR_LIFT_S - 0.1)


# ---------------------------------------------------------------------------
# compile_reload (R4 U3 — plan § 0, owner decision D4 2026-09-23)
# ---------------------------------------------------------------------------

#: A 25 deg / 4.8 m/s arrival — the same BB throw U2's probe (handoff_U2.md)
#: used to validate the held-axis chain PRE-TILT REST -> CATCH -> DECAY REST
#: -> THROW; every 12 deg+ BB arrival clamps to the same 12 deg receive tilt
#: (U2's "Open items"), so this one arrival exercises the clamp exactly as
#: any other would.
def _bb_arrival_vel_mm_s(speed_m_s=4.8, angle_deg=25.0):
    speed = float(speed_m_s) * 1000.0
    theta = np.radians(float(angle_deg))
    return np.array([speed * np.sin(theta), 0.0, -speed * np.cos(theta)])


def _reload_args(site, t0=1000.0, throw_delay_s=3.0, n_throws=3):
    landing_mm = site.catch_site_mm()
    landing_vel = _bb_arrival_vel_mm_s()
    t_land_abs = t0 + throw_delay_s
    pattern = sc.OneBallPattern(sites=(site,), apex_m=APEX_M, dwell_s=DWELL_S,
                                n_throws=n_throws)
    return landing_mm, landing_vel, t_land_abs, pattern, t0


def test_compile_reload_orders_the_choreography_then_the_pattern(site):
    """PRE-TILT REST -> held CATCH -> DECAY REST -> THROW 0 -> ... -> the
    closing REST (plan D4)."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    kinds = [s.kind for s in schedule.skills]
    assert kinds[:3] == [sc.REST, sc.CATCH, sc.REST]
    assert kinds[3] == sc.THROW
    assert kinds[-1] == sc.REST
    assert all(s.ball_id == 0 for s in schedule.skills)


def test_compile_reload_never_sets_receive_tilt(site):
    """``compile_reload``'s catch holds a line (``hold_tilt``); it never sets
    ``receive_tilt``, which is mutually exclusive with it."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    assert all(s.receive_tilt is None for s in schedule.skills)


def test_compile_reload_pretilt_rest_holds_no_ball_and_ends_at_the_receive_tilt(site):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    pretilt = schedule.skills[0]
    tilt = sg.receive_hold_tilt(landing_vel)
    assert pretilt.kind == sc.REST
    assert pretilt.holds_ball is False
    assert pretilt.rest_tilt == pytest.approx(tilt)
    assert pretilt.window_s == pytest.approx(max(pattern.floor_lift_s, sc.PRETILT_S))
    expect_site = sg.hold_axis_site(landing_mm, tilt, st.REST_CUP_Z_MM)
    assert np.allclose(pretilt.rest_site_mm, expect_site)
    # The FSM's held-axis contract (U2): the pre-tilt rest is NOT under the
    # site's own xy at the 12 deg ceiling.
    assert abs(float(pretilt.rest_site_mm[0]) - float(site.cup_mm[0])) > 1.0


def test_compile_reload_catch_carries_hold_tilt_and_the_landing_prior(site):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    catch = schedule.skills[1]
    tilt = sg.receive_hold_tilt(landing_vel)
    assert catch.kind == sc.CATCH
    assert catch.hold_tilt == pytest.approx(tilt)
    assert catch.then_throw is None
    assert catch.t_abs_s == pytest.approx(t_land_abs)
    assert np.allclose(catch.rest_site_mm, schedule.skills[0].rest_site_mm)
    prior = catch.landing_prior
    assert prior is not None
    assert np.allclose(prior.pos_mm, landing_mm)
    assert np.allclose(prior.vel_mm_s, landing_vel)
    assert prior.t_land_abs_s == pytest.approx(t_land_abs)


def test_compile_reload_catch_is_a_fresh_origin_from_the_pretilt_rest(site):
    """Mirrors ``test_compile_one_ball_opening_rest_makes_throw_0_a_fresh_
    origin``: the reload CATCH's splice base must land EXACTLY on the
    pre-tilt REST's own event instant (its ``record.end_s``, a REST plans no
    extra tail), so ``install_segment``'s fresh test reads true by
    construction — U2's "no splice budget" contract."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    pretilt, catch = schedule.skills[0], schedule.skills[1]
    assert catch.dispatch_s() + catch.lead_s >= pretilt.t_abs_s - 1e-9
    assert catch.window_s >= sc.RELOAD_CATCH_WINDOW_S - 1e-9


#: The 2026-09-16 sitting's own measured BB arrival at P2 (project memory
#: `project_two_ball_skill_stack.md`; also carried into R5's owner-decision
#: probe table, brief_S.md). Natural (unclamped) receive tilt magnitude for
#: this vector is ~11.89 deg (just under the 12 deg ceiling) — probed
#: 2026-09-30, `tg.tilt_to_receive(_R4_LOG_ARRIVAL_MM_S)` — so a 4 deg cap is
#: a REAL clamp, not a no-op at this arrival.
_R4_LOG_ARRIVAL_MM_S = np.array([1073.0, 436.0, -5507.0])


def test_compile_reload_hold_tilt_is_capped_by_max_tilt_deg(site):
    """The owner's 4 deg hold-cap experiment (R5, 2026-09-30): both the
    PRE-TILT REST's ``rest_tilt`` and the CATCH's ``hold_tilt`` come from the
    SAME clamped derivation, so a tight cap moves both together.

    Probed 2026-09-30 (deterministic, `tg.tilt_to_receive` is a pure
    trig clamp): at ``max_tilt_deg=4.0`` against the R4-log arrival above,
    both magnitudes are exactly ``4.000`` deg (the natural ~11.89 deg is
    well past the cap, so this exercises the clamp branch, not the
    pass-through one)."""
    landing_mm, _, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, _R4_LOG_ARRIVAL_MM_S, t_land_abs,
                                 pattern, t0, max_tilt_deg=4.0)
    pretilt, catch = schedule.skills[0], schedule.skills[1]
    pretilt_deg = float(np.degrees(np.hypot(*pretilt.rest_tilt)))
    catch_deg = float(np.degrees(np.hypot(*catch.hold_tilt)))
    assert pretilt_deg == pytest.approx(4.0, abs=1e-3)
    assert catch_deg == pytest.approx(4.0, abs=1e-3)
    assert pretilt.rest_tilt == pytest.approx(catch.hold_tilt)


def test_compile_reload_max_tilt_deg_defaults_to_the_planner_ceiling(site):
    """No cap named -> the pre-R5 behaviour, unchanged: the natural
    (unclamped-by-this-knob) receive tilt at the planner's own 12 deg
    ceiling, same as ``segments.receive_hold_tilt`` would give."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    tilt = sg.receive_hold_tilt(landing_vel)
    assert schedule.skills[0].rest_tilt == pytest.approx(tilt)


@pytest.mark.parametrize('bad', [0.0, -1.0, 12.0001, 30.0])
def test_compile_reload_refuses_a_max_tilt_deg_outside_the_ceiling(site, bad):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    with pytest.raises(ValueError, match='max_tilt_deg'):
        sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0,
                          max_tilt_deg=bad)


def test_compile_reload_catch_dispatches_only_once_the_pretilt_rest_has_ended(site):
    """R4 sitting 3 (2026-09-28 23:55): both reload CATCHes were refused
    ``CATCH_AXIS`` (seed 5.681 / 1.065 mm off the held-axis line, bound 0.1 mm)
    and the hand sat parked at the bottom of its stroke for BB's ball.

    The CATCH used to dispatch at ``pretilt_end - LEAD_S``: ``install_segment``'s
    fresh test (``t_now + lead >= record.end_s``) already reads true there, but
    the PRE-TILT REST still has LEAD_S (225 ms) of its tilt-and-translate slew to
    run, and ``trajectory_node`` seeds a fresh install from the ACTIVE PLAN's
    commanded state at ``t_now`` -- mid-slew, so off the line by construction
    (reproduced through the real install chain, 2026-09-29, scratchpad
    ``probe_t03.py``: 1.2 mm at ``record.end_s - LEAD_S``, on the line and
    accepted at ``record.end_s``). The CATCH must dispatch no earlier than the
    REST's own end, when the commanded state IS the on-line terminal."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    pretilt, catch = schedule.skills[0], schedule.skills[1]
    assert catch.dispatch_s() >= pretilt.t_abs_s - 1e-9
    # ... and not later than it either: the catch keeps its full window.
    assert catch.dispatch_s() == pytest.approx(pretilt.t_abs_s)
    assert catch.window_s == pytest.approx(sc.RELOAD_CATCH_WINDOW_S)


def test_compile_reload_decay_rest_ends_level_at_the_plain_site(site):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    decay = schedule.skills[2]
    assert decay.kind == sc.REST
    assert decay.rest_tilt == (0.0, 0.0)
    assert decay.rest_site_mm is None    # site.rest_site_mm() by default
    assert decay.holds_ball is True       # the ball just caught is still in
    # The decay is a FRESH ORIGIN from the tilted rest the catch's runway ends
    # at: its base clears the catch segment's end (touch-down + rest_tail) by
    # REST_FRESH_MARGIN_S (2026-09-23: based AT the touch-down it spliced into
    # the runway and refused CUP_CONTACT_ACC on every sim seed).
    assert decay.t_abs_s == pytest.approx(
        t_land_abs + pattern.rest_tail_s + sc.REST_FRESH_MARGIN_S + sc.DECAY_S)
    assert decay.dispatch_s() + decay.lead_s >= (
        t_land_abs + pattern.rest_tail_s + 0.5 * float(hw.JB_TRAJ_KNOT_DT_S))
    assert decay.window_s == pytest.approx(sc.DECAY_S)


def test_compile_reload_throw_0_is_the_ordinary_launch_from_the_decay_rest(site):
    """Mirrors ``compile_one_ball``'s own "why THROW 0 lands at floor_lift_s +
    launch_s": THROW 0 here is a fresh origin from the DECAY REST exactly the
    same way, at ``decay.t_abs_s + launch_s``."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    decay = schedule.skills[2]
    throw0 = [s for s in schedule.skills if s.kind == sc.THROW][0]
    assert throw0.hold_tilt is None
    assert throw0.t_abs_s == pytest.approx(decay.t_abs_s + pattern.launch_s)
    assert throw0.window_s == pytest.approx(pattern.launch_s)
    assert throw0.dispatch_s() + throw0.lead_s >= decay.t_abs_s - 1e-9


def test_compile_reload_skill_count_matches_compile_one_ball_plus_two(site):
    """Reload's DECAY REST plays the structural role ``compile_one_ball``'s
    OWN opening REST plays (the fresh-origin rest THROW 0 dispatches from),
    so reload adds exactly 2 skills ahead of it: the PRE-TILT REST and the
    held CATCH."""
    for n in (1, 2, 5):
        landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(
            site, n_throws=n)
        reload_sched = sc.compile_reload(landing_mm, landing_vel, t_land_abs,
                                         pattern, t0)
        plain = sc.compile_one_ball(pattern, t0_abs_s=0.0)
        assert len(reload_sched.skills) == len(plain.skills) + 2


def test_compile_reload_dispatch_is_monotone_non_decreasing(site):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(
        site, n_throws=5)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    dispatches = [s.dispatch_s() for s in schedule.skills]
    assert dispatches == sorted(dispatches)


def test_compile_reload_pattern_label_reuses_the_swept_self_toss_hop_box(site):
    """``Schedule.pattern`` must stay ``'self_toss'``/``'hop'`` — NOT a third
    label — because every THROW a reload schedules is kinematically an
    ordinary self-toss/hop throw and that label is the one planned
    (until 2026-11-06 the box actually swept; no 'reload' box was ever swept)."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    assert schedule.pattern == 'self_toss'
    p1, p2, _ = st.columns_sites(100.0)[0], st.columns_sites(100.0)[1], None
    hop_pattern = sc.OneBallPattern(sites=(p1, p2), apex_m=APEX_M,
                                    dwell_s=DWELL_S, n_throws=3)
    hop_schedule = sc.compile_reload(p1.catch_site_mm(), landing_vel,
                                     t0 + 3.0, hop_pattern, t0)
    assert hop_schedule.pattern == 'hop'


@pytest.mark.parametrize('t0', _T0S)
def test_compile_reload_is_the_same_at_any_wall_clock_magnitude(t0, site):
    """The same ROS-epoch hazard the other two compilers are pinned against
    (2026-09-13): every fold/lead/monotonicity check inside compares instants
    to 1e-9 s."""
    landing_mm, landing_vel, _, pattern, _ = _reload_args(site)
    ref = sc.compile_reload(landing_mm, landing_vel, 3.0, pattern, 0.0)
    got = sc.compile_reload(landing_mm, landing_vel, t0 + 3.0, pattern, t0)
    assert len(got.skills) == len(ref.skills)
    tol = max(1e-9, 4.0 * abs(t0) * 2.220446049250313e-16)
    for r, g in zip(ref.skills, got.skills):
        assert (g.kind, g.ball_id, g.site.name) == (r.kind, r.ball_id, r.site.name)
        assert g.lead_s == r.lead_s
        assert g.window_s == r.window_s
        assert abs(g.t_abs_s - (r.t_abs_s + t0)) <= tol
    assert got.t0_abs_s == t0


def test_compile_reload_refuses_an_announcement_with_no_room_to_plan_against(site):
    """A BB throw_delay_s too short for the opening REST + the reload CATCH
    window + the dispatch lead to fit ahead of the announced landing is a
    physical infeasibility, not a silently-accepted schedule."""
    landing_mm, landing_vel, _, pattern, t0 = _reload_args(site)
    with pytest.raises(ValueError, match='throw_delay_s'):
        sc.compile_reload(landing_mm, landing_vel, t0 + 0.5, pattern, t0)


def test_compile_reload_rejects_a_negative_n_throws(site):
    """Zero is the RELOAD-ONLY form since 2026-10-13 (its own tests below);
    a negative count is still nonsense."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(
        site, n_throws=1)
    pattern = dataclasses.replace(pattern, n_throws=-1)
    with pytest.raises(ValueError, match='n_throws'):
        sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)


# ---------------------------------------------------------------------------
# compile_reload_columns (B2 — `columns_1ball`'s reload start, 2026-10-04)
# ---------------------------------------------------------------------------

def _reload_columns_args(cols, t0=1000.0, throw_delay_s=3.0, n_throws=5):
    a_site = cols[0]
    landing_mm = a_site.catch_site_mm()
    landing_vel = _bb_arrival_vel_mm_s()
    t_land_abs = t0 + throw_delay_s
    columns_pattern = _pattern(cols, n_throws=n_throws, phantom_balls=(1,))
    return landing_mm, landing_vel, t_land_abs, columns_pattern, t0


def test_compile_reload_columns_rejects_a_pattern_with_no_phantom_ball(cols):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_columns_args(cols)
    plain = dataclasses.replace(pattern, phantom_balls=())
    with pytest.raises(ValueError, match='phantom_balls'):
        sc.compile_reload_columns(landing_mm, landing_vel, t_land_abs,
                                  sc.FLOOR_LIFT_S, plain, t0)


def test_compile_reload_columns_lead_in_matches_compile_reload(cols):
    """The PRE-TILT REST / CATCH / DECAY REST prefix is byte-identical to
    what `compile_reload` itself would build for ball A alone at the same
    site — the whole reason this function reuses it rather than restating
    the derivation."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_columns_args(cols)
    got = sc.compile_reload_columns(landing_mm, landing_vel, t_land_abs,
                                    sc.FLOOR_LIFT_S, pattern, t0)
    ref_one_ball = sc.OneBallPattern(sites=(pattern.sites[0],),
                                     apex_m=pattern.apex_m,
                                     dwell_s=pattern.dwell_s, n_throws=1,
                                     floor_lift_s=sc.FLOOR_LIFT_S)
    ref = sc.compile_reload(landing_mm, landing_vel, t_land_abs,
                            ref_one_ball, t0)
    assert [(s.kind, s.ball_id, s.t_abs_s, s.window_s, s.hold_tilt,
            s.rest_tilt) for s in got.skills[:3]] == [
        (s.kind, s.ball_id, s.t_abs_s, s.window_s, s.hold_tilt, s.rest_tilt)
        for s in ref.skills[:3]]


def test_compile_reload_columns_hands_off_into_columns_at_the_decay_rest(cols):
    """What follows the lead-in is `compile_columns`'s own schedule, anchored
    at the DECAY REST's end instant -- ball A's THROW 0 fires exactly there,
    same as an ordinary launch from a level rest."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_columns_args(cols)
    got = sc.compile_reload_columns(landing_mm, landing_vel, t_land_abs,
                                    sc.FLOOR_LIFT_S, pattern, t0)
    decay_rest = got.skills[2]
    assert decay_rest.kind == sc.REST
    throw0 = got.skills[3]
    assert throw0.kind == sc.THROW
    assert throw0.ball_id == 0
    # One launch window AFTER the decay end (2026-10-04): anchored AT the
    # decay end, THROW 0's `launch_s` window fell inside the decay slew and
    # the sim refused LIMIT_JERK on every seed (`compile_reload_columns`).
    assert throw0.t_abs_s == pytest.approx(decay_rest.t_abs_s + throw0.window_s)
    assert got.pattern == 'columns'
    assert got.phantom_balls == (1,)


def test_compile_reload_columns_dispatch_is_monotone_non_decreasing(cols):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_columns_args(
        cols, n_throws=6)
    got = sc.compile_reload_columns(landing_mm, landing_vel, t_land_abs,
                                    sc.FLOOR_LIFT_S, pattern, t0)
    disp = [s.dispatch_s() for s in got.skills]
    assert all(disp[i] >= disp[i - 1] - 1e-9 for i in range(1, len(disp)))


def test_compile_reload_columns_skill_count_is_lead_in_plus_columns_tail(cols):
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_columns_args(
        cols, n_throws=5)
    got = sc.compile_reload_columns(landing_mm, landing_vel, t_land_abs,
                                    sc.FLOOR_LIFT_S, pattern, t0)
    tail = sc.compile_columns(pattern, t0_abs_s=got.skills[2].t_abs_s)
    assert len(got.skills) == 3 + len(tail.skills)


# ── `compile_rest_columns`: the no-reload `columns_1ball` opens on a REST ──
# (R5 sitting 6, 2026-10-05: 9 attempts, 0 throws -- THROW 0 was planned from
# the ACTIVATE park and from a tilted pose because nothing scheduled the REST)

def _rest_columns(cols, lift_s=None, t0=1000.0, n_throws=5):
    pattern = _pattern(cols, n_throws=n_throws, phantom_balls=(1,))
    lift = sc.FLOOR_LIFT_S if lift_s is None else lift_s
    return pattern, sc.compile_rest_columns(pattern, cols[1], lift, t0), lift, t0


def test_compile_rest_columns_opens_on_a_rest_holding_ball_a_at_its_site(cols):
    """The contract this compiler exists for: skill 0 is a REST, at ball A's
    site, holding ball A, over the sized hand-homing period, starting at
    ``t0_abs_s`` -- the bridge ``compile_reload_wait(..., holds_ball=True)``
    builds, reused rather than restated."""
    pattern, got, lift, t0 = _rest_columns(cols)
    rest = got.skills[0]
    bridge = sc.compile_reload_wait(cols[0], lift, t0, holds_ball=True).skills[0]
    assert rest == bridge
    assert rest.kind == sg.REST and rest.holds_ball is True
    assert rest.site.name == cols[0].name
    assert rest.window_s == pytest.approx(lift)
    assert rest.t_abs_s == pytest.approx(t0 + lift)
    assert got.pattern == 'columns' and got.phantom_balls == (1,)
    assert got.t0_abs_s == pytest.approx(t0)


def test_compile_rest_columns_releases_ball_a_one_launch_window_after_the_rest(cols):
    """THROW 0's launch window starts exactly where the REST leaves the machine
    (level, homed, at the site): the anchor ``compile_reload_columns`` uses
    after its DECAY REST. A window that started earlier would splice THROW 0
    into the REST's slew (that compiler's own measured LIMIT_JERK)."""
    pattern, got, lift, t0 = _rest_columns(cols)
    rest = got.skills[0]
    throw0 = next(s for s in got.skills if s.kind == sg.THROW)
    assert throw0.ball_id == 0
    assert throw0.t_abs_s == pytest.approx(rest.t_abs_s + pattern.launch_s)
    assert throw0.t_abs_s - throw0.window_s == pytest.approx(rest.t_abs_s)


def test_compile_rest_columns_tail_is_the_no_reload_columns_compile_unchanged(cols):
    """Everything after the REST is the schedule the no-reload start has always
    compiled -- ``compile_columns(pattern, feed=phantom_feed_prior(...))``, the
    fed start's aim point and level pin -- anchored at the new release
    instant. Only the opening REST is new."""
    pattern, got, lift, t0 = _rest_columns(cols)
    release = t0 + lift + pattern.launch_s
    tail = sc.compile_columns(
        pattern, feed=sc.phantom_feed_prior(pattern, cols[1], release))
    assert len(got.skills) == 1 + len(tail.skills)
    for mine, theirs in zip(got.skills[1:], tail.skills):
        assert mine.kind == theirs.kind and mine.ball_id == theirs.ball_id
        assert mine.t_abs_s == pytest.approx(theirs.t_abs_s)
        assert mine.window_s == pytest.approx(theirs.window_s)
        assert mine.lead_s == pytest.approx(theirs.lead_s)
    first_catch = next(s for s in got.skills
                       if s.kind == sg.CATCH and s.ball_id == 1)
    assert first_catch.receive_tilt == (0.0, 0.0)


def test_compile_rest_columns_dispatch_is_monotone_at_a_ros_epoch(cols):
    """Dispatch order holds across the REST/columns seam, at a ROS-epoch t0
    (the magnitude that broke ``compile_columns``'s own 1e-9 s comparisons
    before 2026-09-13) and with a hand-homing period longer than the floor."""
    for lift in (sc.FLOOR_LIFT_S, 3.2):
        _pattern_, got, _lift, _t0 = _rest_columns(cols, lift_s=lift,
                                                   t0=1789263419.5)
        disp = [s.dispatch_s() for s in got.skills]
        assert all(b >= a - 1e-9 for a, b in zip(disp, disp[1:]))
        assert got.skills[0].kind == sg.REST


def test_compile_rest_columns_rejects_a_pattern_with_no_phantom_ball(cols):
    with pytest.raises(ValueError, match='phantom_balls'):
        sc.compile_rest_columns(_pattern(cols), cols[1], sc.FLOOR_LIFT_S, 0.0)


# ── `phantom_feed_prior`: the one-ball start mirrors the fed start (2026-10-04) ──

def test_phantom_feed_prior_is_a_vertical_arrival_at_the_aim_site_one_transit_after_t0(cols):
    """MEASURED 2026-10-04 (`sim/skills_gate.py --one-ball`, apex 0.95 / dwell
    0.25 / sep 125): the phantom's first catch at the NOMINAL site refused
    LIMIT_JERK on every seed while the fed start's aim-walked, level-pinned
    first catch passed 5/5 -- so the one-ball start takes the fed start's
    prior. A vertical arrival has no lateral velocity for the cup to match,
    which is the easiest ball that catch can meet."""
    p = _pattern(cols, phantom_balls=(1,))
    aim = st.Site(cols[1].name, np.array([cols[1].cup_mm[0] + 10.0,
                                          cols[1].cup_mm[1], cols[1].cup_mm[2]]))
    t0 = 100.0
    prior = sc.phantom_feed_prior(p, aim, t0)
    assert prior.pos_mm == pytest.approx(aim.catch_site_mm())
    assert prior.vel_mm_s[0] == pytest.approx(0.0, abs=1e-9)
    assert prior.vel_mm_s[1] == pytest.approx(0.0, abs=1e-9)
    assert prior.vel_mm_s[2] < -4000.0  # falling, at the pattern's flight speed
    assert prior.t_land_abs_s == pytest.approx(
        t0 + sc.transit_s(sc.flight_s(APEX_M), DWELL_S))
    sched = sc.compile_columns(p, feed=prior)
    first_catch = next(s for s in sched.skills if s.kind == sg.CATCH and s.ball_id == 1)
    assert first_catch.landing_prior is prior
    assert first_catch.receive_tilt == (0.0, 0.0)
    assert first_catch.site.name == cols[1].name  # the SITE stays nominal


def test_phantom_feed_prior_refuses_a_pattern_without_the_phantom(cols):
    with pytest.raises(ValueError, match='phantom_balls'):
        sc.phantom_feed_prior(_pattern(cols), cols[1], 0.0)


# ── compile_reload with n_throws == 0: the RELOAD-ONLY attempt (2026-10-13) ──

def test_compile_reload_zero_throws_ends_at_the_decay_rest_holding_the_ball(site):
    """The GUI's plain "Reload" button: Ball Butler feeds, the catch lands,
    the DECAY REST levels the platform with the ball seated — and that is the
    whole schedule. Same three leading skills as every reload, nothing after."""
    landing_mm, landing_vel, t_land_abs, pattern, t0 = _reload_args(site, n_throws=0)
    schedule = sc.compile_reload(landing_mm, landing_vel, t_land_abs, pattern, t0)
    kinds = [s.kind for s in schedule.skills]
    assert kinds == [sc.REST, sc.CATCH, sc.REST]
    full = sc.compile_reload(*_reload_args(site, n_throws=3))
    for mine, theirs in zip(schedule.skills, full.skills[:3]):
        assert (mine.kind, mine.t_abs_s, mine.window_s, mine.holds_ball,
                mine.lead_s, mine.rest_tilt, mine.hold_tilt) == (
            theirs.kind, theirs.t_abs_s, theirs.window_s, theirs.holds_ball,
            theirs.lead_s, theirs.rest_tilt, theirs.hold_tilt)
    decay = schedule.skills[-1]
    assert decay.rest_tilt == (0.0, 0.0) and decay.holds_ball is True
    assert schedule.flight_s == 0.0 and schedule.beat_s == 0.0
    assert schedule.pattern == 'self_toss'


def test_compile_one_ball_still_refuses_zero_throws(site):
    _, _, _, pattern, _ = _reload_args(site, n_throws=0)
    with pytest.raises(ValueError, match='n_throws must be >= 1'):
        sc.compile_one_ball(pattern, t0_abs_s=0.0)


# ── The one-ball PARITY RULE (owner decision 2026-10-23): with a phantom ball
# the cross-site Stop throw is always the PHANTOM's, so the last real ball is
# caught by an ordinary transit CATCH and held by the closing REST. ──

def _stop_skills(schedule):
    out = []
    for s in schedule.skills:
        if s.shadow_landing or (s.then_throw is not None
                                and s.then_throw.shadow_landing):
            out.append(s)
    return out


def _real_throw_catch_balance(schedule):
    """(real releases, real CATCH skills) -- every real release but the first
    has a landing catch; the Stop of a phantom schedule is not a real one."""
    rel = [s for s in schedule.skills
           if (s.kind == sc.THROW or (s.kind == sc.CATCH and s.then_throw))
           and not schedule.is_phantom(s.ball_id)]
    cat = [s for s in schedule.skills
           if s.kind == sc.CATCH and not schedule.is_phantom(s.ball_id)]
    return rel, cat


@pytest.mark.parametrize('phantom', [(0,), (1,)])
@pytest.mark.parametrize('n', [2, 3, 4, 5, 6, 7, 8, 9])
def test_one_ball_stop_is_always_the_phantoms_and_the_real_ball_is_caught(
        cols, phantom, n):
    pat = _pattern(cols, n_throws=n, phantom_balls=phantom)
    sched = sc.compile_columns(pat, t0_abs_s=10.0)
    stops = _stop_skills(sched)
    assert len(stops) == 1
    assert sched.is_phantom(stops[0].ball_id)
    # schedule_has_shadow_landing must not claim "last ball rests on the platform"
    assert sc.schedule_has_shadow_landing(sched) is False
    # every real release has its catch (real catches == real releases + the
    # pre-existing/initial catch when ball 1 is real)
    rel, cat = _real_throw_catch_balance(sched)
    real = 1 - phantom[0]
    first_catch_extra = 1 if real == 1 else 0     # ball B's pre-existing flight
    assert len(cat) == len(rel) + first_catch_extra
    # closing: [... CATCH(real, no throw), REST] and the REST holds that ball
    assert sched.skills[-1].kind == sc.REST
    last = sched.skills[-2]
    assert last.kind == sc.CATCH and last.then_throw is None
    assert last.ball_id == real
    assert sched.skills[-1].site == last.site


def test_parity_rule_fed_n4_compiles_as_n5_and_n5_is_unchanged_in_shape(cols):
    a = sc.compile_columns(_pattern(cols, n_throws=4, phantom_balls=(0,)),
                           t0_abs_s=10.0)
    b = sc.compile_columns(_pattern(cols, n_throws=5, phantom_balls=(0,)),
                           t0_abs_s=10.0)
    fp = lambda sch: [_skill_motion_fingerprint(s) for s in sch.skills]
    assert fp(a) == fp(b)
    kinds = [(s.kind, s.ball_id, s.then_throw is not None) for s in a.skills]
    # phantom Stop (catch+throw, ball 0) -> real transit catch -> REST
    assert kinds[-3:] == [(sc.CATCH, 0, True), (sc.CATCH, 1, False),
                          (sc.REST, 1, False)]
    assert a.skills[-3].then_throw.shadow_landing is True


def test_parity_rule_leaves_two_ball_columns_skill_for_skill(cols):
    for n in (2, 3, 4, 5, 6):
        plain = sc.compile_columns(_pattern(cols, n_throws=n), t0_abs_s=10.0)
        stops = _stop_skills(plain)
        assert len(stops) == 1 and not plain.is_phantom(stops[0].ball_id)
        assert sc.schedule_has_shadow_landing(plain) is True
        throws = [s for s in plain.skills
                  if s.kind == sc.THROW or (s.kind == sc.CATCH and s.then_throw)]
        assert len(throws) == n       # exactly the n asked, no lengthening


def test_parity_rule_phantom_n1_unchanged(cols):
    sched = sc.compile_columns(_pattern(cols, n_throws=1, phantom_balls=(1,)),
                               t0_abs_s=10.0)
    assert _stop_skills(sched) == []


# ── High-low Columns (JP-9, map IDEA-10): per-ball Apex ─────────────────────

def _hl_pattern(apex_a, apex_b, dwell=0.27, n=8, **kw):
    p1, p2 = st.columns_sites(125.0)
    return sc.Pattern(sites=(p2, p1), apex_m=apex_a, apex_m_ball_b=apex_b,
                      dwell_s=dwell, n_throws=n, **kw)


def _identical(a, b):
    """Exact (bit) equality through dataclasses, tuples and numpy arrays."""
    if dataclasses.is_dataclass(a) and not isinstance(a, type):
        return type(a) is type(b) and all(
            _identical(getattr(a, f.name), getattr(b, f.name))
            for f in dataclasses.fields(a))
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        return np.array_equal(np.asarray(a), np.asarray(b))
    if isinstance(a, (tuple, list)):
        return (type(a) is type(b) and len(a) == len(b)
                and all(_identical(x, y) for x, y in zip(a, b)))
    return a == b and type(a) is type(b)


@pytest.mark.parametrize('n', [1, 2, 5, 8])
@pytest.mark.parametrize('feed', [False, True])
def test_equal_apexes_compile_todays_schedule_bit_for_bit(n, feed):
    """apex_m_ball_b None, or equal to apex_m, is today's schedule exactly:
    every Skill (times, windows, y_d, folds, leads), the scalars and the
    'columns' label (so the same admissible cells are selected)."""
    kw = {}
    if feed:
        kw = dict(feed=sc.LandingPrior(pos_mm=np.array([62.5, 0.0, 830.0]),
                                       vel_mm_s=np.array([0.0, 0.0, -4000.0]),
                                       t_land_abs_s=12.3), holding_start=True)
    else:
        kw = dict(t0_abs_s=10.0)
    base = sc.compile_columns(_hl_pattern(0.95, None, n=n), **kw)
    same = sc.compile_columns(_hl_pattern(0.95, 0.95, n=n), **kw)
    assert _identical(same, base)
    assert base.pattern == 'columns'
    assert base.dwell_by_ball == () and base.flight_by_ball == ()
    assert base.dwell_for(0) == base.dwell_for(1) == 0.27
    assert base.flight_for(1) == base.flight_s
    for a, b in zip(base.skills, same.skills):
        assert a.t_abs_s == b.t_abs_s and a.window_s == b.window_s
        assert a.lead_s == b.lead_s


def test_columns_ball_timing_is_the_owner_framing():
    t = sc.columns_ball_timing(1.05, 0.95, 0.27)
    t_hi, t_lo = sc.flight_s(1.05), sc.flight_s(0.95)
    assert t.flights == (t_hi, t_lo) and t.high_flight == t_hi
    assert t.beat == sc.beat_s(t_hi, 0.27)
    assert t.dwells[0] == 0.27
    assert t.dwells[1] == pytest.approx(0.27 + (t_hi - t_lo), abs=1e-12)
    assert t.transits[0] == sc.transit_s(t_hi, 0.27)
    assert t.transits[1] == pytest.approx(t.transits[0] - (t_hi - t_lo),
                                          abs=1e-12)
    # about 45 ms shorter at 1.05 / 0.95
    assert 0.040 < t.transits[0] - t.transits[1] < 0.050
    # one Beat: each ball's flight + its Dwell is two Beats
    for b in (0, 1):
        assert t.flights[b] + t.dwells[b] == pytest.approx(2 * t.beat,
                                                           abs=1e-12)
    eq = sc.columns_ball_timing(0.9, 0.9, 0.27)
    assert eq.equal and eq.dwells == (0.27, 0.27)
    assert eq.transits == (sc.transit_s(sc.flight_s(0.9), 0.27),) * 2


@pytest.mark.parametrize('apexes', [(1.05, 0.95), (0.95, 1.05), (1.00, 0.90)])
def test_high_low_compiles_per_ball_flights_dwells_and_one_beat(apexes):
    a, b = apexes
    s = sc.compile_columns(_hl_pattern(a, b), t0_abs_s=10.0)
    timing = sc.columns_ball_timing(a, b, 0.27)
    assert s.pattern == sc.COLUMNS_HIGHLOW
    assert s.beat_s == timing.beat
    assert s.flight_s == max(timing.flights)       # the HIGH ball's
    assert s.dwell_s == 0.27                         # the commanded Dwell
    assert s.dwell_by_ball == timing.dwells
    assert s.flight_by_ball == timing.flights
    apex = (a, b)
    releases = {0: [], 1: []}
    for sk in s.skills:
        if sk.kind == sc.THROW:
            assert sk.y_d[1] == apex[sk.ball_id]
            releases[sk.ball_id].append(sk.t_abs_s)
        if sk.kind == sc.CATCH and sk.landing_prior is None:
            assert sk.window_s == pytest.approx(timing.transits[sk.ball_id],
                                                abs=1e-9)
        if sk.then_throw is not None:
            tt = sk.then_throw
            assert tt.y_d[1] == apex[sk.ball_id]
            releases[sk.ball_id].append(tt.t_release_abs_s)
            # the carried throw leaves one of THIS ball's Dwells after its catch
            assert tt.t_release_abs_s - sk.t_abs_s == pytest.approx(
                timing.dwells[sk.ball_id], abs=1e-9)
    # every catch still splices on the previous release (the handoff lead)
    assert sum(1 for sk in s.skills if sk.lead_s == sc.HANDOFF_LEAD_S) >= 6
    # every throw is one Beat after the previous one, whichever ball
    ts = sorted(releases[0] + releases[1])
    assert np.allclose(np.diff(ts), timing.beat, atol=1e-9)
    # nothing left unfolded: launch THROW + catches + REST, as plain Columns
    assert len(s.skills) == 8 + 2


def test_high_low_refuses_a_low_ball_with_no_transit_by_name():
    with pytest.raises(ValueError, match='high-low Columns: Ball 2'):
        sc.compile_columns(_hl_pattern(1.05, 0.35), t0_abs_s=10.0)


def test_pattern_refuses_a_non_positive_ball_b_apex():
    with pytest.raises(ValueError, match='apex_m_ball_b'):
        _hl_pattern(0.95, 0.0)


# ── P3b: the shared splice predicate and the nominal-Segment iterator ───────

def test_splices_at_release_is_base_at_or_before_the_release():
    """``splices_at_release``: the ONE rule ``_assign_leads`` (handoff lead)
    and ``nominal_segments`` (seed from a release) share.  Base =
    ``t_abs_s - window_s``; at or before the release (1e-9 s) splices, after
    it does not, and nothing released yet never splices."""
    site = st.columns_sites(100.0)[0]
    sk = sc.Skill(kind=sc.CATCH, ball_id=0, site=site, t_abs_s=10.0,
                  window_s=0.4)
    assert not sc.splices_at_release(sk, None)
    assert sc.splices_at_release(sk, 9.6)
    assert sc.splices_at_release(sk, 9.6 - 0.5e-9)
    assert sc.splices_at_release(sk, 9.7)
    assert not sc.splices_at_release(sk, 9.6 - 1e-6)


def _p3b_schedules():
    cols = st.columns_sites(125.0)
    pat = sc.Pattern(sites=cols, apex_m=0.95, dwell_s=0.27, n_throws=5)
    hl = sc.Pattern(sites=cols, apex_m=1.0, dwell_s=0.27, n_throws=5,
                    apex_m_ball_b=0.9)
    one = st.columns_sites(150.0)
    return {
        'columns': sc.compile_columns(pat, t0_abs_s=10.0),
        'columns_holding_start': sc.compile_columns(pat, feed=_feed_for(cols, pat),
                                                holding_start=True),
        'columns_highlow': sc.compile_columns(hl, t0_abs_s=10.0),
        'columns_1ball': sc.compile_columns(dataclasses.replace(
            pat, phantom_balls=(1,)), t0_abs_s=10.0),
        'hop': sc.compile_one_ball(sc.OneBallPattern(
            sites=cols, apex_m=0.9, dwell_s=0.27, n_throws=5), 10.0),
        'oval': sc.compile_one_ball(sc.OneBallPattern(
            sites=one, apex_m=0.95, dwell_s=0.65, n_throws=3, roles='fixed'), 10.0),
        'self_toss': sc.compile_one_ball(sc.OneBallPattern(
            sites=(cols[0],), apex_m=0.9, dwell_s=0.27, n_throws=3), 10.0),
    }


@pytest.mark.parametrize('name', sorted(_p3b_schedules()))
def test_nominal_segments_seed_from_exactly_where_the_handoff_lead_goes(name):
    """Every Skill once, in order; ``seed_from`` set iff the compiled Skill
    carries ``HANDOFF_LEAD_S`` (one predicate, so a drift between the walker's
    seed and the dispatch lead is impossible -- this pins that they are the
    same rule), and ``seed_from`` names an EARLIER Skill that releases at or
    after this Segment's base."""
    schedule = _p3b_schedules()[name]
    walk = sc.nominal_segments(schedule)
    assert [ns.idx for ns in walk] == list(range(len(schedule.skills)))
    assert [ns.skill for ns in walk] == list(schedule.skills)
    assert [ns.kind for ns in walk] == [s.kind for s in schedule.skills]
    assert any(ns.seed_from is not None for ns in walk)
    for ns in walk:
        handoff = abs(ns.skill.lead_s - sc.HANDOFF_LEAD_S) < 1e-12
        assert (ns.seed_from is not None) == handoff, (name, ns.idx)
        if ns.seed_from is not None:
            assert ns.seed_from < ns.idx
            (t_rel,) = sc._release_instants(schedule.skills[ns.seed_from])
            base = ns.skill.t_abs_s - ns.skill.window_s
            assert base <= t_rel + 1e-9


def test_columns_nominal_segments_chain_each_catch_to_the_previous_release(cols):
    """Columns: THROW 0 from rest, every CATCH seeded from the Skill just
    before it (the release it splices at), the REST from rest."""
    schedule = sc.compile_columns(_pattern(cols, n_throws=5), t0_abs_s=10.0)
    walk = sc.nominal_segments(schedule)
    assert walk[0].kind == sc.THROW and walk[0].seed_from is None
    assert walk[-1].kind == sc.REST and walk[-1].seed_from is None
    for ns in walk[1:-1]:
        assert ns.kind == sc.CATCH and ns.seed_from == ns.idx - 1


def test_assign_leads_reads_the_shared_predicate(monkeypatch, cols):
    """``_assign_leads`` has no private copy of the rule: patching
    ``splices_at_release`` moves every lead (fail-before for a re-inlined
    copy)."""
    pattern = _pattern(cols, n_throws=3)
    monkeypatch.setattr(sc, 'splices_at_release', lambda sk, t: False)
    schedule = sc.compile_columns(pattern, t0_abs_s=10.0)
    assert all(s.lead_s != sc.HANDOFF_LEAD_S for s in schedule.skills)
    assert all(ns.seed_from is None for ns in sc.nominal_segments(schedule))


# ---------------------------------------------------------------------------
# FEAT-74 P3: the held Tilt on human_catch's opening / RETURN REST.

def test_compile_reload_wait_rest_tilt_none_or_level_is_bit_for_bit(cols):
    base = sc.compile_reload_wait(cols[0], 1.5, 3.0)
    for level in (None, (0.0, 0.0)):
        got = sc.compile_reload_wait(cols[0], 1.5, 3.0, rest_tilt=level)
        assert pickle.dumps(got.skills) == pickle.dumps(base.skills)
        assert got.skills[0].rest_tilt is None


def test_compile_reload_wait_rest_tilt_ends_the_rest_at_the_tilt(cols):
    tilt = (0.05, -0.03)
    got = sc.compile_reload_wait(cols[0], 1.5, 3.0, rest_tilt=tilt)
    assert got.skills[0].rest_tilt == tilt
    assert got.skills[0].kind == sc.REST


def test_compile_human_catch_fixed_tilt_none_is_the_level_catch():
    args = ((-50.0, 0.0, 830.0), (0.0, 0.0, -4580.0), 10.6, 10.0, 0.05)
    a = sc.compile_human_catch(*args)
    b = sc.compile_human_catch(*args, fixed_tilt=None)
    c = sc.compile_human_catch(*args, fixed_tilt=(0.0, 0.0))
    assert (pickle.dumps(a.skills) == pickle.dumps(b.skills)
            == pickle.dumps(c.skills))
