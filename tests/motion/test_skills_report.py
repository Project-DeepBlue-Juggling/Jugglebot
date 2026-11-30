"""The operator's attempt lines (jugglebot.motion.skills.report): the
throw line's fields, the refusal shortener, the start/end lines and their
severities, and the Juggle result counts taken from reports."""

from __future__ import annotations

import pytest

from jugglebot.motion.skills import report as rp
from jugglebot.motion.skills import schedule as sch


def _r(**over):
    fields = dict(throw_no=3, n_throws=5, ball_id=0, caught=True, row=True,
                  no_row_reason='', apex_m=0.9175, landing_err_mm=(-4.5, 9.4),
                  release_err_s=0.015, arrival_err_s=-0.008, seat_s=0.078,
                  reaims=1, reaim_refused='')
    fields.update(over)
    return rp.ThrowReport(**fields)


def test_the_throw_line_carries_every_observed_field():
    assert rp.throw_line(_r()) == (
        'INFO', 'throw 3/5 CAUGHT  apex 0.917 m  landed -4, +9 mm  '
                'release +15 ms  arrival -8 ms  seat +0.08 s (vs crossing)  '
                'contact --  settle --  re-aimed 1x')


def test_a_miss_is_a_warning_and_unobserved_fields_print_dashes_or_are_left_out():
    severity, text = rp.throw_line(_r(
        caught=False, apex_m=None, landing_err_mm=None, release_err_s=None,
        arrival_err_s=None, seat_s=None, reaims=0, row=False,
        no_row_reason='no landing estimate was ever observed'))
    assert severity == 'WARN'
    assert text == ('throw 3/5 MISSED  seat --  contact --  settle --  '
                    'no learner row: no landing estimate was ever observed')


def test_a_refused_re_aim_is_named():
    _sev, text = rp.throw_line(_r(reaims=1, reaim_refused='LIMIT_JERK'))
    assert text.endswith('re-aimed 1x, then refused (LIMIT_JERK)')
    _sev, text = rp.throw_line(_r(reaims=0, reaim_refused='INFEASIBLE'))
    assert text.endswith('re-aimed 0x, then refused (INFEASIBLE)')


def test_no_observer_reads_released_not_a_verdict():
    assert rp.throw_line(_r(caught=None))[1].startswith('throw 3/5 released ')


def test_a_throw_released_on_time_reads_zero_release_error():
    """The flight the planner COMMANDS for a 0.9 m skill: release at the
    860 mm throw height, land on the 830 mm catch plane flight_s later. Its
    launch speed is the 4.166 m/s skill_node announced on the robot
    (2026-09-29 19:11) — so this is the physical flight, and an on-time
    release of it must read 0, a 15 ms late one +15 ms.

    ``z_land`` is FROZEN at the pre-catch-high plane (830). This happens to
    equal the live ``sites.CATCH_CUP_Z_MM`` again as of 2026-10-06 (CATCH
    HIGH moved it to 930 on 2026-10-05; the owner returned it to 830 the next
    day) — coincidence, not a dependency: this characterises a dated robot
    announcement, not the live geometry, and ``release_error_s`` takes
    ``z_land`` as a plain parameter — nothing here reads the constant."""
    g, z_rel, z_land = 9806.0, 860.0, 830.0
    t_flight = sch.flight_s(0.9)
    v0 = (z_land - z_rel + 0.5 * g * t_flight ** 2) / t_flight
    assert v0 == pytest.approx(4166.0, abs=1.0)
    v_land = v0 - g * t_flight
    t_rel = 100.0
    assert rp.release_error_s(t_rel + t_flight, z_land, v_land, z_rel,
                              t_rel) == pytest.approx(0.0, abs=1e-9)
    assert rp.release_error_s(t_rel + t_flight + 0.015, z_land, v_land, z_rel,
                              t_rel) == pytest.approx(0.015, abs=1e-9)
    assert rp.release_error_s(t_rel, z_land, +100.0, z_rel, t_rel) is None


@pytest.mark.parametrize('message, short', [
    ("REJECTED_CYCLE_INFEASIBLE(LIMIT_JERK: times below are on the re-gated "
     "range's own clock, which starts at knot 185 = 4.6250 s of the plan (the "
     "head before it was gated when it was built and is carried bit for "
     "bit); peak leg jerk 209271 mm/s³ > 150000)",
     'LIMIT_JERK: leg jerk 209k > 150k mm/s³'),
    ('REJECTED_CYCLE_INFEASIBLE(HAND_LIMIT_ACC: peak hand acceleration 3509.7 '
     'rev/s^2 > 3500.0 rev/s^2 [trajectory_op.hand_acc_limit_rps2])',
     'HAND_LIMIT_ACC: hand acceleration 3509.7 > 3500 rev/s^2'),
    ('REJECTED_CYCLE_INFEASIBLE(INFEASIBLE: QP infeasible: unbounded dual step '
     'admitting inequality 174 (working set size 14))',
     'INFEASIBLE: QP infeasible: unbounded dual step admitting inequality 174 '
     '(working set size 14)'),
    ('the firmware refused a streamed lane (legs or hand) and is holding it',
     'the firmware refused a streamed lane (legs or hand) and is holding it'),
])
def test_short_refusal(message, short):
    assert rp.short_refusal(message) == short


def test_short_refusal_renders_the_leg_and_time():
    msg = ("REJECTED_CYCLE_INFEASIBLE(LIMIT_JERK: peak leg jerk 237862 mm/s³ > "
           "200000 (leg 4 at t=0.200 s on the gated plan's clock))")
    assert rp.short_refusal(msg) == (
        'LIMIT_JERK: leg jerk 238k > 200k mm/s³ (leg 4 @ +0.200 s)')


def test_a_long_unstructured_refusal_is_cut():
    assert len(rp.short_refusal('x' * 400)) == 90


def test_start_line():
    assert rp.start_line('self_toss', 5, 0.9, memory_rows=4,
                         frame_offset_mm=1.54) == (
        'self_toss started: 5 throws at apex 0.90 m · memory 4 rows · '
        'mocap frame offset 1.5 mm')
    assert rp.start_line('hop', 1, 0.9, extra='P1 -> P2') == (
        'hop started: 1 throw at apex 0.90 m P1 -> P2')


def test_end_lines_by_how_the_attempt_ended():
    reports = [_r(throw_no=1, apex_m=0.896, landing_err_mm=(-4.0, 2.3),
                  release_err_s=-0.012),
               _r(throw_no=2, apex_m=0.929, landing_err_mm=(30.9, -3.4),
                  release_err_s=0.030, caught=False)]
    tally = ('1/2 caught · apex 0.90–0.93 m · worst landing 31 mm · landing median 18 mm over 2 · release '
             '-12 ms..+30 ms')
    assert rp.end_line('self_toss', '', '', reports) == (
        'INFO', 'self_toss done: ' + tally)
    assert rp.end_line('self_toss', 'STOPPED', '', reports) == (
        'INFO', 'self_toss stopped by the operator: ' + tally)
    assert rp.end_line(
        'self_toss', 'LIMIT_JERK',
        'REJECTED_CYCLE_INFEASIBLE(LIMIT_JERK: peak leg jerk 152393 mm/s³ > '
        '150000)', reports, end_kind='REST') == (
        'ERROR', 'self_toss ENDED (LIMIT_JERK) at the REST: leg jerk 152k > '
                 '150k mm/s³ · ' + tally)


def test_a_fed_goals_end_lines_lead_with_the_bare_pattern_and_say_the_feed_last():
    # BUG-77: the pattern's own name must be searchable on every end line.
    reports = [_r(throw_no=1, apex_m=0.9, caught=False)]
    sfx = ' · entered by a Feed'
    for code, msg, kind, head in (
            ('', '', '', 'columns_turned done: '),
            ('STOPPED', '', '', 'columns_turned stopped by the operator: '),
            ('MISSED_CATCH', '', 'CATCH', 'columns_turned ENDED (MISSED_CATCH)'),
            ('LIMIT_JERK', 'REJECTED_CYCLE_INFEASIBLE(LIMIT_JERK: peak leg '
             'jerk 152393 mm/s³ > 150000)', 'REST',
             'columns_turned ENDED (LIMIT_JERK)')):
        _sev, plain = rp.end_line('columns_turned', code, msg, reports,
                                  end_kind=kind)
        _sev, fed = rp.end_line('columns_turned', code, msg, reports,
                                end_kind=kind, fed=True)
        assert fed.startswith(head), fed
        assert fed.endswith(sfx) and fed[:-len(sfx)] == plain
        assert not plain.endswith(sfx)
    _sev, shadow = rp.end_line('columns_turned', '', '', reports,
                               shadow_landing_stop=True, fed=True)
    assert shadow.startswith('columns_turned done ') and shadow.endswith(sfx)


def test_an_attempt_with_no_throws_still_ends_with_a_count():
    assert rp.end_line('reload', 'ABORTED_BB_NOT_READY', 'Ball Butler never '
                       'became ready', []) == (
        'ERROR', 'reload ENDED (ABORTED_BB_NOT_READY): Ball Butler never '
                 'became ready · 0/0 caught')


def test_the_juggle_result_counts_come_from_reports():
    assert rp.summarise([_r(), _r(caught=False), _r(caught=None)]) == (3, 1)


def test_an_end_with_no_reason_beyond_its_code_says_the_code_once():
    assert rp.end_line('hop', 'NO_LANDING', '', []) == (
        'ERROR', 'hop ENDED (NO_LANDING) · 0/0 caught')


def test_a_value_that_rounds_to_zero_prints_plus_zero():
    _sev, text = rp.throw_line(_r(landing_err_mm=(-0.3, 0.2),
                                  release_err_s=-0.0004, arrival_err_s=-0.0002,
                                  seat_s=-0.001))
    assert 'landed +0, +0 mm' in text and 'release +0 ms' in text
    assert 'arrival +0 ms' in text and 'seat +0.00 s' in text
    assert '-0' not in text


# ── The two-ball columns Stop is NOT a catch attempt (owner, 2026-10-23) ──

def test_the_stop_throw_is_excluded_from_the_tally_but_the_end_code_stays():
    reports = [_r(throw_no=1), _r(throw_no=2, caught=False),
               _r(throw_no=3, caught=False, stop=True)]
    assert rp.summarise(reports) == (2, 1)
    # clean finish: N/N over real attempts, no miss claimed for the Stop
    clean = [_r(throw_no=1), _r(throw_no=2),
             _r(throw_no=3, caught=False, stop=True)]
    sev, text = rp.end_line('columns', '', '', clean, shadow_landing_stop=True)
    assert sev == 'INFO' and '2/2 caught' in text
    # a run that ENDED on a genuine miss still says so beside the count
    sev, text = rp.end_line('columns', 'MISSED_CATCH', '', clean[:2])
    assert sev == 'ERROR' and 'MISSED_CATCH' in text and '2/2 caught' in text
    sev, text = rp.end_line('columns', 'MISSED_CATCH', '', reports)
    assert 'ENDED (MISSED_CATCH)' in text and '1/2 caught' in text


def test_the_stop_throws_landing_and_release_stay_out_of_the_end_tally_ranges():
    # The Stop lands on the held ball by design: a 60 mm "landing error" and a
    # late "release" on it must not set the worst figures of a 2/2 run.
    clean = [_r(throw_no=1, landing_err_mm=(3.0, -4.0), release_err_s=0.010),
             _r(throw_no=2, landing_err_mm=(5.0, 2.0), release_err_s=-0.005),
             _r(throw_no=3, caught=False, stop=True,
                landing_err_mm=(60.0, 10.0), release_err_s=0.080)]
    _, text = rp.end_line('columns', '', '', clean, shadow_landing_stop=True)
    assert '2/2 caught' in text
    assert 'worst landing 5 mm' in text
    assert '60' not in text and '80' not in text


def test_the_stop_throw_line_says_stop_not_missed_and_is_info():
    sev, text = rp.throw_line(_r(caught=False, stop=True))
    assert sev == 'INFO'
    assert 'STOP (landed on the held ball, by design; not counted)' in text
    assert 'MISSED' not in text


# ── BUG-67: a goal that ends on a Stop books its final Catch unverifiable ──

def test_an_unverifiable_final_catch_is_neither_caught_nor_missed_nor_counted():
    reports = [_r(throw_no=1), _r(throw_no=2),
               _r(throw_no=3, caught=None, unverified=True),
               _r(throw_no=4, caught=False, stop=True)]
    assert rp.summarise(reports) == (2, 2)          # 2/2, not 3/3 and not 2/3
    sev, text = rp.end_line('columns', '', '', reports,
                            shadow_landing_stop=True)
    assert sev == 'INFO' and '2/2 caught' in text
    assert 'ended on a Stop, final Catch unverifiable' in text
    assert 'ENDED' not in text and 'MISSED' not in text


def test_record_counts_adds_every_unverified_row_to_both_sides():
    reports = [_r(throw_no=1), _r(throw_no=2, caught=False),
               _r(throw_no=3, caught=None, unverified=True),
               _r(throw_no=4, caught=False, stop=True)]
    assert rp.summarise(reports) == (2, 1)           # operator tally: unchanged
    assert rp.record_counts(reports) == (3, 2)       # ledger: unverified counts
    assert rp.record_counts(reports[:2]) == rp.summarise(reports[:2])
    assert rp.record_counts([]) == (0, 0)


def test_record_counts_adds_only_a_completed_goals_row_with_a_landing():
    base = [_r(throw_no=1), _r(throw_no=2)]
    ok = _r(throw_no=3, caught=None, unverified=True)
    assert rp.record_counts(base + [ok], 'COMPLETED') == (3, 3)
    # An aborted goal (fault, Stop, mode change before the row finalised).
    for code in ('', 'STOPPED', 'LANE_REFUSED', 'MISSED_CATCH'):
        assert rp.record_counts(base + [ok], code) == (2, 2), code
    # No landing estimate, no Memory row (Apex outside the band, BUG-76's
    # refusal): the plain count even on a COMPLETED goal.
    for bad in (_r(throw_no=3, caught=None, unverified=True,
                   landing_err_mm=None, row=False,
                   no_row_reason='no landing estimate was ever observed'),
                _r(throw_no=3, caught=None, unverified=True, row=False,
                   no_row_reason='apex outside the band'),
                _r(throw_no=3, caught=None, unverified=True,
                   landing_err_mm=None)):
        assert rp.record_counts(base + [bad], 'COMPLETED') == (2, 2)


def test_the_unverifiable_flag_alone_says_so_even_with_no_row_for_it():
    sev, text = rp.end_line('columns', '', '', [_r(throw_no=1)],
                            shadow_landing_stop=True,
                            final_catch_unverifiable=True)
    assert sev == 'INFO' and '1/1 caught' in text
    assert 'final Catch unverifiable' in text
    _, plain = rp.end_line('columns', '', '', [_r(throw_no=1)],
                           shadow_landing_stop=True)
    assert 'unverifiable' not in plain


def test_the_unverifiable_throw_line_is_info_and_does_not_read_caught_or_missed():
    sev, text = rp.throw_line(_r(caught=None, unverified=True))
    assert sev == 'INFO'
    assert 'FINAL CATCH UNVERIFIABLE (the goal ended on a Stop; not counted)' \
        in text
    assert 'CAUGHT' not in text and 'MISSED' not in text


# ── drop_count (FEAT-47) ──────────────────────────────────────────────────

def test_drop_count_counts_misses_and_balls_still_in_the_air():
    reports = [_r(caught=True), _r(caught=False), _r(caught=None)]
    assert rp.drop_count(reports) == 2      # False = missed, None = in the air at the end


def test_drop_count_never_counts_a_catch_the_stop_or_an_unverified_final_catch():
    assert rp.drop_count([_r(caught=True)]) == 0
    assert rp.drop_count([_r(caught=None, stop=True)]) == 0
    assert rp.drop_count([_r(caught=False, stop=True)]) == 0
    assert rp.drop_count([_r(caught=None, unverified=True)]) == 0
    assert rp.drop_count([]) == 0


def test_drop_count_adds_missed_feeds_and_ignores_a_negative():
    assert rp.drop_count([_r(caught=False)], feed_missed=2) == 3
    assert rp.drop_count([], feed_missed=1) == 1
    assert rp.drop_count([], feed_missed=-4) == 0


def test_drop_count_adds_lost_throws_and_ignores_a_negative():
    """FEAT-47: Throws lost to an EMPTY Cup have no ThrowReport; the executor's
    count adds, a negative is ignored, and it sums with the Feed misses."""
    assert rp.drop_count([_r(caught=False)], missed_catches=2) == 3
    assert rp.drop_count([], missed_catches=1, feed_missed=1) == 2
    assert rp.drop_count([], missed_catches=-3) == 0


def test_caught_count_counts_only_verified_catches_of_real_throws():
    """The owner's percentage (2026-11-11): the Catches that share drop_count's base."""
    assert rp.caught_count([_r(caught=True), _r(caught=True), _r(caught=False),
                            _r(caught=None)]) == 2
    assert rp.caught_count([_r(caught=True, stop=True)]) == 0          # the Stop
    assert rp.caught_count([_r(caught=True, unverified=True)]) == 0    # unverified final Catch
    assert rp.caught_count([]) == 0


def test_caught_count_adds_seated_feeds_and_ignores_a_negative():
    assert rp.caught_count([_r(caught=True)], feeds_caught=2) == 3
    assert rp.caught_count([], feeds_caught=1) == 1
    assert rp.caught_count([], feeds_caught=-4) == 0


def test_caught_and_drops_partition_the_balls_thrown_to_be_caught():
    reports = [_r(caught=True), _r(caught=True), _r(caught=False), _r(caught=None),
               _r(caught=None, stop=True), _r(caught=True, unverified=True)]
    assert rp.caught_count(reports, feeds_caught=1) + rp.drop_count(
        reports, feed_missed=1, missed_catches=1) == 2 + 1 + 2 + 1 + 1


def test_drop_count_leaves_the_operators_tally_alone():
    reports = [_r(caught=None), _r(caught=True)]
    assert rp.summarise(reports) == (2, 1)


# ── FEAT-48: a Throw lost to an EMPTY Cup is counted in M (Throws) ─────────

def test_summarise_adds_lost_throws_to_throws_only_and_ignores_a_negative():
    reports = [_r(throw_no=i) for i in range(1, 10)]          # 9 caught
    assert rp.summarise(reports) == (9, 9)                    # today, unchanged
    assert rp.summarise(reports, missed_catches=1) == (10, 9)  # 9/10, not 9/9
    assert rp.summarise(reports, missed_catches=3) == (12, 9)
    assert rp.summarise(reports, missed_catches=-2) == (9, 9)
    assert rp.summarise([], missed_catches=1) == (1, 0)


def test_end_line_says_9_of_10_and_why_only_when_a_throw_was_lost():
    reports = [_r(throw_no=i, apex_m=0.9, landing_err_mm=None,
                  release_err_s=None) for i in range(1, 10)]
    _s, before = rp.end_line('columns', 'MISSED_CATCH', '', reports)
    _s, after = rp.end_line('columns', 'MISSED_CATCH', '', reports,
                            missed_catches=1)
    assert 'ENDED (MISSED_CATCH) · 9/9 caught · apex' in before
    assert 'ENDED (MISSED_CATCH) · 9/10 caught (1 lost to an empty Cup) · apex' \
        in after
    _s, two = rp.end_line('columns', '', '', reports, missed_catches=2)
    assert 'done: 9/11 caught (2 lost to an empty Cup)' in two
    # zero and negative leave today's text byte-identical
    for k in (0, -1):
        assert rp.end_line('columns', 'MISSED_CATCH', '', reports,
                           missed_catches=k) == (
            'ERROR', before)


def test_record_counts_adds_lost_throws_to_throws_and_leaves_catches():
    reports = [_r(throw_no=i) for i in range(1, 10)]
    assert rp.record_counts(reports, 'MISSED_CATCH') == (9, 9)
    assert rp.record_counts(reports, 'MISSED_CATCH',
                            missed_catches=1) == (10, 9)
    assert rp.record_counts(reports, 'MISSED_CATCH',
                            missed_catches=-5) == (9, 9)
    unv = reports + [_r(throw_no=10, caught=None, unverified=True)]
    assert rp.record_counts(unv, 'COMPLETED', missed_catches=1) == (11, 10)


def test_lost_throws_do_not_change_the_drop_count():
    reports = [_r(throw_no=i) for i in range(1, 10)]
    assert rp.drop_count(reports, missed_catches=1) == 1
    assert rp.summarise(reports, missed_catches=1)[0] == 10


# -- the landing score (IDEA-21, owner's decision in TKT-63) ----------------

def test_a_landing_score_is_the_distance_from_the_target_and_none_without_a_fit():
    assert rp.landing_score_mm((3.0, -4.0)) == pytest.approx(5.0)
    assert rp.landing_score_mm((0.0, 0.0)) == 0.0
    assert rp.landing_score_mm(None) is None


def test_landing_scores_are_in_throw_order_and_count_the_throws_without_a_fit():
    reports = [_r(throw_no=1, landing_err_mm=(3.0, 4.0)),
               _r(throw_no=2, landing_err_mm=None, caught=False),
               _r(throw_no=3, landing_err_mm=(0.0, 12.0)),
               _r(throw_no=4, landing_err_mm=(100.0, 0.0), stop=True),
               _r(throw_no=5, landing_err_mm=None, caught=None,
                  unverified=True)]
    scores, no_fit = rp.landing_scores(reports)
    assert scores == pytest.approx([5.0, 12.0]) and no_fit == 1
    assert rp.landing_scores([]) == ([], 0)


def test_the_median_is_the_middle_value_or_the_mean_of_the_middle_two():
    assert rp.median_mm([30.0, 10.0, 20.0]) == 20.0
    assert rp.median_mm([10.0, 40.0, 20.0, 30.0]) == 25.0
    with pytest.raises(ValueError):
        rp.median_mm([])


def test_the_end_line_adds_the_landing_median_and_the_count_without_a_fit():
    reports = [_r(throw_no=1, landing_err_mm=(3.0, 4.0)),
               _r(throw_no=2, landing_err_mm=(0.0, 24.0)),
               _r(throw_no=3, landing_err_mm=(30.0, 0.0)),
               _r(throw_no=4, landing_err_mm=None, caught=False)]
    _sev, text = rp.end_line('columns', '', '', reports)
    assert ('worst landing 30 mm · landing median 24 mm over 3 '
            '(1 without a Fit)') in text
    clean = [_r(landing_err_mm=(3.0, 4.0))]
    text = rp.end_line('columns', '', '', clean)[1]
    assert 'landing median 5 mm over 1' in text
    assert 'without a Fit' not in text
    # no Fit anywhere: no median to print
    assert 'landing median' not in rp.end_line(
        'columns', '', '', [_r(landing_err_mm=None)])[1]


def test_the_end_line_counts_a_throw_lost_to_an_empty_cup_as_without_a_fit():
    """TKT-66 (b): scored + without-a-Fit equals the Throws figure."""
    reports = [_r(throw_no=1, landing_err_mm=(3.0, 4.0)),
               _r(throw_no=2, landing_err_mm=(0.0, 25.0))]
    text = rp.end_line('columns', 'MISSED_CATCH', '', reports,
                       missed_catches=2)[1]
    assert '2/4 caught' in text
    assert 'landing median 15 mm over 2 (2 without a Fit)' in text


def test_the_ledger_scores_and_no_fit_add_up_to_the_ledger_throws():
    """TKT-66 (b): `record_landing_scores` is on `record_counts`' base: a
    Throw lost to an EMPTY Cup is without a Fit, and the unverified final
    Catch the ledger counts on a COMPLETED goal is scored (it has a landing);
    the columns Stop is in neither."""
    reports = [_r(throw_no=1, landing_err_mm=(3.0, 4.0)),
               _r(throw_no=2, landing_err_mm=None, row=False),
               _r(throw_no=3, landing_err_mm=(0.0, 9.0), stop=True),
               _r(throw_no=4, landing_err_mm=(6.0, 8.0), unverified=True,
                  caught=None)]
    for end_code, lost in (('COMPLETED', 2), ('MISSED_CATCH', 0)):
        throws, _ = rp.record_counts(reports, end_code, missed_catches=lost)
        scores, no_fit = rp.record_landing_scores(reports, end_code,
                                                  missed_catches=lost)
        assert len(scores) + no_fit == throws
    scores, no_fit = rp.record_landing_scores(reports, 'COMPLETED',
                                              missed_catches=2)
    assert (scores, no_fit) == ([5.0, 10.0], 1 + 2)


def test_end_line_human_tally_replaces_the_feed_zero_bug_169():
    # a human_catch goal has no ThrowReport: the done line carries the goal's
    # own human tally in the same `N/M caught` shape the parsers read
    _s, done = rp.end_line('human_catch', '', '', [], human_tally=(15, 5))
    assert done == 'human_catch done: 5/15 caught'
    _s, none = rp.end_line('human_catch', '', '', [])
    assert none == 'human_catch done: 0/0 caught'      # default unchanged
    # missed_catches never mixes into a human tally
    _s, mixed = rp.end_line('human_catch', '', '', [], missed_catches=2,
                            human_tally=(15, 7))
    assert mixed == 'human_catch done: 7/15 caught'
