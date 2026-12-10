"""The ``human_catch`` Attempt lifecycle in skill_node (PWAY-11 P2, U5a).

The policy's rules are ``tests/motion/test_skills_human_catch_policy.py``;
the per-Throw compile is ``tests/motion/test_skills_human_catch.py``. What
this file pins is the NODE: accept, the opening REST to the wait Site,
events -> one level CATCH, the caught / missed / refused per-Throw ends, the
hold and the return, Stop from every phase (the leak test), and that Ball
Butler is never asked and no Memory row is written.

The per-Throw executor's own catch evidence is pinned in the executor's
tests (``tests/motion/test_skills_executor_human_catch.py``); most tests here
FORCE a per-Throw end (``_retire``) with the code the executor would end
with, so the node's reaction to each code is what is under test. The
real-verdict tests and the pending-Catch rows of the leak test do not force
anything: the CATCH stays live to its own verdict, read from the cup-sensor
history (``_fill_cup``), as on the robot.
"""
from __future__ import annotations

import math
import pickle
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest

from geometry_msgs.msg import Point, Vector3
from jugglebot_interfaces.msg import (BallButlerHeartbeat, HumanThrowEvent,
                                      ThrowAnnouncement)
from jugglebot_interfaces.srv import InstallSegment
from std_msgs.msg import String

from jugglebot import ball_possession
from jugglebot import skill_node as sn
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills.schedule import HUMAN_CATCH
from tests.ros.test_skill_node import (_freshen, _goal, _node_with_client,
                                       _prelevel_ready, _reload_ready,
                                       _response)

_T0 = 1000.0
_EMPTY = ball_possession.EVIDENCE_EMPTY
_SEATED = ball_possession.EVIDENCE_SEATED


def _hc_node(*, response=None, seated=False, in_traj=True, levelled=True):
    node, client = _node_with_client(response=response or _response())
    node._params['plant_id'] = 'test_hc_%d' % id(node)
    _freshen(node, seated=seated, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV, in_traj=in_traj, levelled=levelled)
    _prelevel_ready(node)
    clock = SimpleNamespace(t=_T0)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=int(round(clock.t * 1e9))))
    cup = [_EMPTY]
    node._cup_state = lambda: (cup[0], 0.0, '')
    return node, client, clock, cup


def _catches(client):
    return [c for c in client.calls
            if int(c.kind) == InstallSegment.Request.KIND_CATCH]


def _ctx(node):
    return node._reload_ctx


def _phase(node):
    return _ctx(node).policy.phase


def _tick(node, clock, t):
    clock.t = t
    node._on_tick()


def _rest_to_rest(node, clock):
    """Dispatch the live REST and let it come to rest: WAITING after."""
    rest = node._executor.schedule.skills[0]
    assert rest.kind == 'REST'
    _tick(node, clock, rest.dispatch_s())
    assert node._executor is None
    _tick(node, clock, rest.t_abs_s + 1e-3)


def _start(node, clock, n=0):
    resp = node._start_pattern(_goal('human_catch', num_cycles=n))
    assert resp.success is True, resp.message
    _rest_to_rest(node, clock)
    assert _phase(node) == hcp.WAITING
    return resp


def _event(node, clock, *, lead, x=-50.0, y=0.0, track=7, seq=0, rev=0,
           fit_age=0.0, vel=(0.0, 0.0, -4580.0)):
    m = HumanThrowEvent()
    m.track_id, m.flight_seq, m.revision = track, seq, rev
    m.landing_position = Point(x=float(x), y=float(y), z=830.0)
    m.landing_velocity = Vector3(x=float(vel[0]), y=float(vel[1]),
                                 z=float(vel[2]))
    t = clock.t + lead
    m.landing_time.sec = int(math.floor(t))
    m.landing_time.nanosec = int(round((t - math.floor(t)) * 1e9))
    m.fit_age_s = float(fit_age)
    node._on_human_throw(m)


def _retire(node, clock, code):
    """Force the live per-Throw executor to end with ``code`` ('' = caught)
    and let the tick retire it."""
    e = node._executor
    e.end_code = code
    e.attempt_ended = bool(code)
    e._pending_catches = []
    e._pending_outcomes = []
    e._fault_settle_until_s = None
    _tick(node, clock, clock.t + 0.025)
    assert node._executor is not e


def _fill_cup(node, t0, t1, seated_from=None):
    """Replace the cup-sensor history with LIVE 100 Hz samples over
    ``[t0, t1]`` (raw bit SEATED from ``seated_from`` on, else EMPTY): the
    real input of the executor's catch verdict (`SkillNode._seat_window`)."""
    node._hand_telemetry_hist.clear()
    n = int(round((t1 - t0) * 100.0))
    for k in range(n + 1):
        t = t0 + k * 0.01
        seated = seated_from is not None and t >= seated_from
        node._hand_telemetry_hist.append((t, True, seated, seated, 0.0, 0.0))


def _catch_land(node):
    return float(node._executor.schedule.skills[0].landing_prior.t_land_abs_s)


def _tick_until(node, clock, t_end, dt=0.025):
    while clock.t < t_end:
        _tick(node, clock, min(t_end, clock.t + dt))


def _plan_one(node, clock, client, lead=0.60, **kw):
    n0 = len(_catches(client))
    _event(node, clock, lead=lead, **kw)
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    assert len(_catches(client)) == n0 + 1


def _lines(node):
    log = MagicMock()
    node.get_logger = lambda: log
    return log


def _texts(log):
    return [str(c.args[0]) for m in (log.info, log.warning, log.error)
            for c in m.call_args_list]


# -- accept ------------------------------------------------------------------

def test_accepts_with_an_empty_cup_in_trajectory_and_opens_on_a_rest_only():
    node, client, clock, _cup = _hc_node()
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is True, resp.message
    assert 'human_catch' in resp.message and 'waiting at' in resp.message
    assert node._executor.schedule.skills[0].kind == 'REST'
    assert len(node._executor.schedule.skills) == 1
    assert node._attempt_fed is False
    _rest_to_rest(node, clock)
    for k in range(80):                      # 2 s, no event
        _tick(node, clock, clock.t + 0.025)
    assert len(client.calls) == 1            # the opening REST only
    assert _phase(node) == hcp.WAITING and node._executor is None
    assert not node._goal_done_event.is_set()


def test_refused_outside_trajectory():
    node, client, _clock, _cup = _hc_node(in_traj=False)
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is False
    assert ex.REJECTED_NOT_TRAJECTORY in resp.message
    assert client.calls == [] and node._executor is None
    assert node._reload_ctx is None


def test_refused_when_not_levelled():
    node, client, _clock, _cup = _hc_node(levelled=False)
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is False
    assert ex.REJECTED_NOT_LEVELLED in resp.message
    assert client.calls == [] and node._reload_ctx is None


def test_refused_with_a_ball_in_the_cup():
    node, client, _clock, _cup = _hc_node(seated=True)
    node._cup_state = sn.SkillNode._cup_state.__get__(node)
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is False
    assert ex.REJECTED_BALL_IN_HAND in resp.message
    assert client.calls == []


def test_parameters_default_from_the_policy_and_a_bad_one_refuses():
    node, _client, _clock, _cup = _hc_node()
    pol = node._hc_policy(0)
    ref = hcp.HumanCatchPolicy()
    for name in ('first_lead_s', 'plan_lead_s', 'max_fit_age_s',
                 'assoc_radius_mm', 'reaim_authority_mm', 'resend_max',
                 'mean_n', 'wait_radius_mm', 'wait_deadband_mm', 'clear_s',
                 'return_s', 'nominal_apex_m', 'edge_aim_mm',
                 'landing_drag_k', 'reaim_min_lead_s',
                 'max_reaims_per_throw'):
        assert getattr(pol, name) == getattr(ref, name), name
        assert ('human_catch_' + name) in node._params
    assert tuple(pol.home_xy_mm) == tuple(ref.home_xy_mm)
    node._params['human_catch_plan_lead_s'] = 0.50     # < first_lead_s
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is False and 'plan_lead_s' in resp.message
    assert node._executor is None and node._reload_ctx is None


# -- events -> one CATCH ---------------------------------------------------

def test_an_in_window_event_installs_one_level_catch():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client, lead=0.60, x=-20.0, y=30.0)
    sched = node._executor.schedule
    assert sched.pattern == HUMAN_CATCH and len(sched.skills) == 1
    assert sched.skills[0].kind == 'CATCH'
    assert tuple(sched.skills[0].site.cup_mm[:2]) == pytest.approx((-20.0, 30.0))
    assert node._executor.learner is None
    assert node._executor.on_experience is None


def test_an_early_event_plans_once_from_its_latest_revision_at_the_window():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_land = clock.t + 0.80
    _event(node, clock, lead=0.80, x=-50.0)
    _tick(node, clock, clock.t + 0.025)
    assert _phase(node) == hcp.WAITING and _catches(client) == []
    clock.t += 0.05
    _event(node, clock, lead=t_land - clock.t, x=-20.0, rev=1)
    _tick(node, clock, t_land - 0.65)            # still above plan_lead_s
    assert _catches(client) == []
    _tick(node, clock, t_land - 0.615)           # inside the window
    assert len(_catches(client)) == 1
    assert node._executor.schedule.skills[0].site.cup_mm[0] == pytest.approx(-20.0)
    for _ in range(4):
        _tick(node, clock, clock.t + 0.025)
    assert len(_catches(client)) == 1


def test_a_refused_catch_moves_nothing_logs_once_and_keeps_waiting():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    client._response = _response(accepted=False, code='SETTLE_SITE',
                                 message='settle site outside')
    log = _lines(node)
    _event(node, clock, lead=0.60, x=100.0)
    _tick(node, clock, clock.t + 0.005)
    assert len(_catches(client)) == 1
    _tick(node, clock, clock.t + 0.025)          # the refused executor retires
    assert node._executor is None
    assert _ctx(node) is not None and _phase(node) == hcp.WAITING
    assert node._goal_end_code == ''
    refused = [t for t in _texts(log) if 'HUMAN-CATCH-REFUSED' in t]
    assert len(refused) == 1 and 'SETTLE_SITE' in refused[0]
    assert not node._goal_done_event.is_set()
    for _ in range(20):
        _tick(node, clock, clock.t + 0.025)
    assert len(client.calls) == 2                # REST + the one refused CATCH
    assert sum('HUMAN-CATCH-REFUSED' in t for t in _texts(log)) == 1


def test_a_too_short_window_moves_nothing_and_keeps_waiting():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    _event(node, clock, lead=0.56)
    _tick(node, clock, clock.t + 0.30)            # the tick came far too late
    assert _catches(client) == []
    assert _phase(node) == hcp.WAITING and _ctx(node) is not None


def test_a_refinement_re_aims_and_a_late_one_adds_nothing():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_land = clock.t + 0.60
    _plan_one(node, clock, client, lead=0.60, x=-50.0)
    clock.t += 0.03
    _event(node, clock, lead=t_land - clock.t, x=-25.0, rev=1)
    _tick(node, clock, clock.t + 0.03)
    assert len(_catches(client)) == 2             # the re-aim
    log = _lines(node)
    _tick(node, clock, t_land - 0.10)
    _event(node, clock, lead=t_land - clock.t, x=-10.0, rev=2)
    _event(node, clock, lead=t_land - clock.t - 0.01, x=-10.0, rev=3)
    _tick(node, clock, clock.t + 0.02)
    assert len(_catches(client)) == 2             # frozen: no late re-aim
    assert sum('a later revision of the claimed Throw' in t
               for t in _texts(log)) <= 1


# -- the re-aim rule and the lob summary line (IDEA-16, 2026-12-01) ---------

def test_a_reaim_asked_under_the_min_lead_is_declined_before_the_solve():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_land = clock.t + 0.60
    _plan_one(node, clock, client, lead=0.60, x=-50.0)
    log = _lines(node)
    clock.t += 0.20                                    # lead 0.40 s < 0.43
    _event(node, clock, lead=t_land - clock.t, x=-25.0, rev=1)
    _tick(node, clock, clock.t + 0.03)
    assert len(_catches(client)) == 1                  # no solve, no install
    assert _ctx(node).latest.revision == 0             # the committed aim stands
    assert node._human_tracker(0).pos_mm[0] == pytest.approx(-50.0)
    dec = [t for t in _texts(log) if 'HUMAN-CATCH-REAIM-DECLINED' in t]
    assert len(dec) == 1 and 'DECLINED LEAD id 7 seq 0 rev 1' in dec[0]


def test_the_rule_off_the_same_early_reaim_is_installed_as_before():
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_reaim_min_lead_s'] = 0.0
    node._params['human_catch_max_reaims_per_throw'] = 100
    _start(node, clock)
    t_land = clock.t + 0.60
    _plan_one(node, clock, client, lead=0.60, x=-50.0)
    log = _lines(node)
    clock.t += 0.15
    _event(node, clock, lead=t_land - clock.t, x=-25.0, rev=1)
    _tick(node, clock, clock.t + 0.03)
    assert len(_catches(client)) == 2
    assert not any('REAIM-DECLINED' in t for t in _texts(log))


def test_a_second_reaim_is_declined_by_count():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_land = clock.t + 0.60
    _plan_one(node, clock, client, lead=0.60, x=-50.0)
    clock.t += 0.03
    _event(node, clock, lead=t_land - clock.t, x=-25.0, rev=1)
    _tick(node, clock, clock.t + 0.03)
    assert len(_catches(client)) == 2                  # the one re-aim
    log = _lines(node)
    _event(node, clock, lead=t_land - clock.t, x=10.0, rev=2)
    _tick(node, clock, clock.t + 0.03)
    assert len(_catches(client)) == 2
    dec = [t for t in _texts(log) if 'HUMAN-CATCH-REAIM-DECLINED' in t]
    assert len(dec) == 1 and 'DECLINED COUNT' in dec[0]
    assert 'installed 1 of 1' in dec[0]


def _lob_lines(log):
    return [t for t in _texts(log) if t.startswith('HUMAN-CATCH-LOB')]


def test_one_lob_line_per_throw_with_the_values_the_node_has():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_land = clock.t + 0.60
    _plan_one(node, clock, client, lead=0.60, x=-50.0, y=10.0)
    clock.t += 0.03
    _event(node, clock, lead=t_land - clock.t, x=-25.0, y=10.0, rev=1)
    _tick(node, clock, clock.t + 0.03)
    log = _lines(node)
    _retire(node, clock, ex.MISSED_CATCH)
    (line,) = _lob_lines(log)
    assert line.startswith('HUMAN-CATCH-LOB id=7 seq=0 outcome=MISSED ')
    assert 'lead_first_s=0.600' in line and 'lead_plan_s=0.5' in line
    assert 'fit_err_plan_mm=25 ' in line and 'aim=(-25,10)' in line
    assert 'reaims=1/1' in line and 'arrival_deg=0.0' in line
    assert 'landing=(-25,10)' in line


def test_the_lob_line_says_not_confirmed_without_cup_history_and_refused_codes():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client, lead=0.60, x=-50.0)
    log = _lines(node)
    _retire(node, clock, '')
    (line,) = _lob_lines(log)
    assert 'outcome=NOT_CONFIRMED' in line and 'reaims=0/0' in line
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    client._response = _response(accepted=False, code='SETTLE_SITE',
                                 message='settle site outside')
    log = _lines(node)
    _event(node, clock, lead=0.60, x=100.0)
    _tick(node, clock, clock.t + 0.005)
    _tick(node, clock, clock.t + 0.025)
    (line,) = _lob_lines(log)
    assert 'outcome=REFUSED_' in line


# -- the edge aim (owner, 2026-11-27, plan P3) -------------------------------

def test_a_fit_just_outside_the_box_catches_at_the_edge_and_says_so():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    log = _lines(node)
    _plan_one(node, clock, client, lead=0.60, x=170.0, y=-20.0)
    sk = node._executor.schedule.skills[0]
    assert tuple(sk.site.cup_mm[:2]) == pytest.approx((150.0, -20.0), abs=1e-9)
    assert tuple(sk.landing_prior.pos_mm[:2]) == pytest.approx((150.0, -20.0), abs=1e-9)
    edge = [t for t in _texts(log) if t.startswith('HUMAN-CATCH-EDGE-AIM')]
    assert len(edge) == 1
    assert 'Fit Landing (170, -20) mm' in edge[0]
    assert 'aims at the box edge (150, -20) mm' in edge[0]


def test_a_fit_farther_out_is_handed_on_unchanged_for_the_gate_to_refuse():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    log = _lines(node)
    _plan_one(node, clock, client, lead=0.60, x=190.0, y=0.0)   # 40 mm out
    sk = node._executor.schedule.skills[0]
    assert tuple(sk.site.cup_mm[:2]) == pytest.approx((190.0, 0.0), abs=1e-9)
    assert not any('EDGE' in t for t in _texts(log))


def test_a_reaim_revision_just_outside_is_clipped_like_the_first_plan():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_land = clock.t + 0.60
    _plan_one(node, clock, client, lead=0.60, x=120.0, y=0.0)
    log = _lines(node)
    for rev, x in ((1, 175.0), (2, 178.0)):
        clock.t += 0.01
        _event(node, clock, lead=t_land - clock.t, x=x, y=0.0, rev=rev)
    latest = _ctx(node).latest
    assert latest.revision == 2
    assert tuple(latest.landing_mm[:2]) == pytest.approx((150.0, 0.0), abs=1e-9)
    tracked = node._human_tracker(0)
    assert tuple(tracked.pos_mm[:2]) == pytest.approx((150.0, 0.0), abs=1e-9)
    edge = [t for t in _texts(log) if t.startswith('HUMAN-CATCH-EDGE-REAIM')]
    assert len(edge) == 1 and 'Fit Landing (175, 0) mm' in edge[0]


# -- per-Throw ends ----------------------------------------------------------

def test_caught_holds_until_empty_returns_and_serves_a_second_throw():
    node, client, clock, cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client, lead=0.60, x=-20.0)
    cup[0] = _SEATED
    _retire(node, clock, '')                      # caught
    assert _phase(node) == hcp.HOLDING and node._goal_end_code == ''
    for _ in range(40):                           # 1 s seated: holds
        _tick(node, clock, clock.t + 0.025)
    assert _phase(node) == hcp.HOLDING and node._executor is None
    cup[0] = _EMPTY
    _tick(node, clock, clock.t + 0.025)
    _tick(node, clock, clock.t + 0.25)
    assert _phase(node) == hcp.HOLDING            # EMPTY not yet 0.5 s
    _tick(node, clock, clock.t + 0.30)
    assert _phase(node) == hcp.RETURNING
    assert node._executor.schedule.skills[0].kind == 'REST'
    _rest_to_rest(node, clock)
    assert _phase(node) == hcp.WAITING
    _plan_one(node, clock, client, lead=0.60, x=-40.0, track=8)
    assert not node._goal_done_event.is_set()


def test_a_dead_cup_sensor_keeps_holding():
    node, client, clock, cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client)
    _retire(node, clock, '')
    cup[0] = ball_possession.EVIDENCE_UNKNOWN
    for _ in range(80):
        _tick(node, clock, clock.t + 0.025)
    assert _phase(node) == hcp.HOLDING and node._executor is None


def test_a_phantom_missed_catch_returns_then_waits():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client)
    _retire(node, clock, ex.MISSED_CATCH)
    assert node._goal_end_code == ''
    assert _phase(node) == hcp.RETURNING
    assert node._executor.schedule.skills[0].kind == 'REST'
    _rest_to_rest(node, clock)
    assert _phase(node) == hcp.WAITING and _ctx(node) is not None


def test_the_catch_stays_live_to_its_real_verdict_then_holds():
    """No forced end: the per-Throw executor arms a pending Catch (the
    CATCH's own window, ``Skill.catch_open_abs_s``), stays live through
    touch-down, and the cup history's SEATED samples are the verdict."""
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_plan = clock.t
    _plan_one(node, clock, client)
    e = node._executor
    L = _catch_land(node)
    assert len(e._pending_catches) == 1
    assert e._pending_catches[0].t_open_s == pytest.approx(t_plan + 0.005)
    _fill_cup(node, t_plan - 0.05, L + 1.5, seated_from=L + 0.02)
    _tick_until(node, clock, L + 0.05)
    assert node._executor is e and _phase(node) == hcp.CATCHING
    _tick_until(node, clock, L + ex.MISSED_CATCH_CLOSE_AFTER_LANDING_S
                + ex.MISSED_CATCH_DECIDE_LAG_S + 0.03)
    assert node._executor is None
    assert _phase(node) == hcp.HOLDING and node._goal_end_code == ''
    assert not node._goal_done_event.is_set()


def test_a_real_miss_verdict_returns_to_the_wait_site():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    t_plan = clock.t
    _plan_one(node, clock, client)
    L = _catch_land(node)
    _fill_cup(node, t_plan - 0.05, L + 2.0)             # never SEATED
    t_decide = (L + ex.MISSED_CATCH_CLOSE_AFTER_LANDING_S
                + ex.MISSED_CATCH_DECIDE_LAG_S)
    _tick_until(node, clock, t_decide + 0.03)
    assert node._executor is not None and node._executor.end_code == \
        ex.MISSED_CATCH                                  # BUG-68 settle
    _tick_until(node, clock, t_decide + ex.MISSED_CATCH_FAULT_SETTLE_S + 0.06)
    assert _phase(node) == hcp.RETURNING
    # the return REST was installed (its executor retires at its dispatch)
    assert int(client.calls[-1].kind) == InstallSegment.Request.KIND_REST
    assert node._goal_end_code == '' and not node._goal_done_event.is_set()


def test_a_lane_refusal_while_a_catch_is_pending_ends_once(tmp_path):
    node, client, clock, cup = _hc_node()
    _start(node, clock)
    t_plan = clock.t
    _plan_one(node, clock, client)
    L = _catch_land(node)
    assert node._executor._pending_catches
    _fill_cup(node, t_plan - 0.05, L + 2.0, seated_from=L + 0.02)
    with patch.object(sn.rp, 'end_line', wraps=sn.rp.end_line) as end_line:
        node._sched_refused_at_start = 3
        node._sched_refused = 4
        node._sched_refused_mono = sn.time.perf_counter()
        _tick_until(node, clock, L + 1.2)
    assert end_line.call_count == 1
    assert end_line.call_args.args[1] == ex.LANE_REFUSED
    assert node._goal_end_code == ex.LANE_REFUSED
    assert node._reload_ctx is None and node._executor is None
    assert node._goal_done_event.is_set()
    _assert_a_new_goal_is_accepted(node, cup, tmp_path)


def test_an_ending_code_ends_the_attempt_with_one_line():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client)
    with patch.object(sn.rp, 'end_line', wraps=sn.rp.end_line) as end_line:
        _retire(node, clock, ex.LANE_REFUSED)
        _tick(node, clock, clock.t + 0.025)
    assert end_line.call_count == 1
    assert end_line.call_args.args[1] == ex.LANE_REFUSED
    assert node._reload_ctx is None and node._goal_done_event.is_set()
    assert node._goal_end_code == ex.LANE_REFUSED


def test_n_throws_ends_the_attempt_between_throws():
    node, client, clock, _cup = _hc_node()
    _start(node, clock, n=1)
    _plan_one(node, clock, client)
    with patch.object(sn.rp, 'end_line', wraps=sn.rp.end_line) as end_line:
        _retire(node, clock, ex.MISSED_CATCH)
        assert not node._goal_done_event.is_set()
        _rest_to_rest(node, clock)
    assert end_line.call_count == 1
    assert node._reload_ctx is None and node._goal_done_event.is_set()
    assert node._goal_end_code == ''


# -- Stop from every phase: the leak test -------------------------------------

def _assert_a_new_goal_is_accepted(node, cup, tmp_path):
    assert node._refuse_if_running(SimpleNamespace(success=None,
                                                   message=None)) is None
    # a NEW goal of another Pattern is accepted
    cup[0] = _EMPTY
    node._cup_state = sn.SkillNode._cup_state.__get__(node)
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)
    _reload_ready(node)
    with patch.object(sn, '_REPO_ROOT', str(tmp_path)):
        resp = node._start_pattern(_goal('reload'))
    assert resp.success is True, resp.message


def _to_phase(node, clock, client, cup, phase):
    _start(node, clock)
    if phase == 'waiting':
        return
    t_plan = clock.t
    _plan_one(node, clock, client)
    if phase.startswith('catch_pending'):
        # Stop lands while the Catch is pending; its verdict arrives AFTER
        # the Stop (caught or missed), read from the real cup history.
        L = _catch_land(node)
        assert node._executor._pending_catches
        _fill_cup(node, t_plan - 0.05, L + 2.0,
                  seated_from=(L + 0.02 if phase.endswith('caught') else None))
        _tick_until(node, clock, L - 0.2)
        assert node._executor._pending_catches
        return
    cup[0] = _SEATED
    _retire(node, clock, '')
    if phase == 'holding':
        return
    cup[0] = _EMPTY
    _tick(node, clock, clock.t + 0.025)
    _tick(node, clock, clock.t + 0.6)
    assert _phase(node) == hcp.RETURNING and node._executor is not None


@pytest.mark.parametrize('phase', ['waiting', 'catch_pending_caught',
                                   'catch_pending_missed', 'holding',
                                   'returning'])
def test_stop_from_every_phase_ends_once_and_frees_the_node(tmp_path, phase):
    node, client, clock, cup = _hc_node()
    _to_phase(node, clock, client, cup, phase)
    with patch.object(sn.rp, 'end_line', wraps=sn.rp.end_line) as end_line:
        node._stop_attempt()
        if phase.startswith('catch_pending'):
            # the stopped executor waits for its verdict, then retires
            assert node._executor is not None
            assert not node._goal_done_event.is_set()
        # real time through the verdict and the BUG-68 settle; nothing forced
        _tick_until(node, clock, clock.t + 1.5)
    assert end_line.call_count == 1
    assert end_line.call_args.args[1] == 'STOPPED'
    assert node._goal_end_code == 'STOPPED'
    assert node._reload_ctx is None and node._executor is None
    assert node._goal_done_event.is_set()
    _assert_a_new_goal_is_accepted(node, cup, tmp_path)


# -- Ball Butler and Memory --------------------------------------------------

def test_ball_butler_is_never_asked_and_its_announcement_is_ignored_once():
    node, client, clock, _cup = _hc_node()
    reload_client, throw_client = _reload_ready(node)
    _start(node, clock)
    log = _lines(node)
    node._on_bb_heartbeat(BallButlerHeartbeat(
        state=0, ball_in_hand=True, connected=True))
    for _ in range(10):
        _tick(node, clock, clock.t + 0.025)
    for _ in range(3):
        node._on_announcement(ThrowAnnouncement(
            thrower_name='ball_butler', target_id=node._robot_name))
    node._on_bb_throw_outcome(String(data='THROW_REJECTED_BAD_STATE'))
    _tick(node, clock, clock.t + 0.025)
    assert reload_client.calls == [] and throw_client.calls == []
    assert _ctx(node) is not None and _phase(node) == hcp.WAITING
    assert node._goal_end_code == ''
    ignored = [t for t in _texts(log) if 'Ball Butler announcement' in t]
    assert len(ignored) == 1
    assert len(client.calls) == 1


def test_no_learner_and_no_memory_row_across_an_attempt():
    node, client, clock, cup = _hc_node()
    with patch.object(sn.SkillNode, '_make_learner') as make_learner, \
            patch.object(sn.SkillNode, '_open_memory') as open_memory:
        _start(node, clock)
        _plan_one(node, clock, client)
        assert node._executor.learner is None
        _retire(node, clock, '')
        cup[0] = _EMPTY
        _tick(node, clock, clock.t + 0.025)
        _tick(node, clock, clock.t + 0.6)
        _rest_to_rest(node, clock)
        node._stop_attempt()
        _tick(node, clock, clock.t + 0.025)
    make_learner.assert_not_called()
    open_memory.assert_not_called()


# -- FEAT-74 P3: the held Tilt stays off the node ------------------------------

def test_the_tilt_parameter_defaults_to_level_and_runs_level():
    """FEAT-74 P6 declares ``human_catch_tilt_deg`` (default 0.0) and
    ``human_catch_tilt_az_deg`` (36.0): at the defaults the policy is level
    and its REST is level, as before the parameters existed."""
    node, _client, _clock, _cup = _hc_node()
    assert sorted(k for k in node._params
                  if 'tilt' in k and 'human_catch' in k) == [
        'human_catch_adaptive_tilt', 'human_catch_tilt_az_deg',
        'human_catch_tilt_deg']
    # IDEA-34 (2026-12-10): the adaptive held Tilt is off by default
    assert node._params['human_catch_adaptive_tilt'] is False
    assert node._params['human_catch_tilt_deg'] == 0.0
    pol = node._hc_policy(1)
    assert pol.tilt_deg == 0.0 and pol.tilted is False
    sched = sn.SkillNode._hc_rest_schedule((-50.0, 0.0), 1.0, _T0)
    assert sched.skills[0].rest_tilt is None
    assert sched.skills[0].window_s == pytest.approx(1.0)


def test_a_live_goal_opens_on_a_level_rest():
    node, _client, clock, _cup = _hc_node()
    resp = node._start_pattern(_goal('human_catch', num_cycles=0))
    assert resp.success is True, resp.message
    assert node._executor.schedule.skills[0].rest_tilt is None
    assert _ctx(node).policy.tilted is False


def test_hc_rest_schedule_with_a_tilt_ends_at_it_over_at_least_pretilt():
    tilt = hcp.held_tilt_rad(4.0, 36.0)
    sched = sn.SkillNode._hc_rest_schedule((-50.0, 0.0), 0.5, _T0,
                                           rest_tilt=tilt)
    sk = sched.skills[0]
    assert sk.rest_tilt == tilt
    assert sk.window_s >= sn.PRETILT_S
    # a level rest_tilt is today's REST, bit for bit
    base = sn.SkillNode._hc_rest_schedule((-50.0, 0.0), 0.5, _T0)
    lvl = sn.SkillNode._hc_rest_schedule((-50.0, 0.0), 0.5, _T0,
                                         rest_tilt=(0.0, 0.0))
    assert pickle.dumps(lvl.skills) == pickle.dumps(base.skills)


def test_hc_plan_passes_the_policys_tilt_to_the_catch_and_onto_the_wire():
    """With a tilted policy the CATCH is compiled at ``fixed_tilt`` and, since
    FEAT-74 P6, put on the wire with it (``fixed_tilt_set``)."""
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    pol = _ctx(node).policy
    pol.tilt_deg, pol.tilt_az_deg = 4.0, 36.0
    seen = []
    real = node._build_hc_executor
    node._build_hc_executor = lambda sched, policy: (seen.append(sched),
                                                     real(sched, policy))[1]
    _event(node, clock, lead=0.6)
    _tick(node, clock, clock.t + 0.01)
    assert seen and seen[-1].skills[0].fixed_tilt == pol.held_tilt_rad()
    cat = _catches(client)
    assert cat and cat[-1].fixed_tilt_set is True
    assert tuple(cat[-1].fixed_tilt_rad) == pol.held_tilt_rad()


# -- the learned Landing correction (I-LEARN-3, 2026-12-06) -------------------

def _learn_rows(path, n=5):
    from jugglebot.motion.skills import human_catch_learner as hcl
    rows = []
    for k in range(n):
        for i, lg in enumerate((0.3, 0.5, 0.7)):
            rows.append(hcl.HumanCatchRow(
                t_abs_s=10.0 * k, track_id=k, flight_seq=0, revision=i,
                lg_s=lg, span_s=0.3, head_x=1.0, head_y=0.0,
                err_along_mm=-20.0, err_across_mm=-30.0,
                truth_extrap_ms=8.0, source='bag'))
    hcl.HumanCatchMemory(str(path)).append(rows)


def test_learned_landing_is_on_by_default_with_the_owner_limits():
    from jugglebot.motion.skills import human_catch_learner as hcl
    node, _client, _clock, _cup = _hc_node()
    assert node._params['human_catch_learned_landing'] is True
    for name in ('cap_mm', 'min_throws', 'ridge', 'heading_bw_deg',
                 'truth_max_extrap_ms', 'row_gate_mm'):
        assert node._params['human_catch_learn_' + name] == \
            getattr(hcl.LawConfig(), name)
    assert node._hc_policy(0).landing_law is None


def test_learned_landing_off_plans_the_fit_bit_for_bit(tmp_path, monkeypatch):
    """With the parameter off a file full of rows changes nothing."""
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_learned_landing'] = False   # the OFF path (default True since 2026-12-10)
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _learn_rows(tmp_path / 'temp' / 'learn' / node._params['plant_id']
                / 'human_catch_v1.csv')
    _start(node, clock)
    _plan_one(node, clock, client, lead=0.60, x=-20.0, y=30.0)
    sched = node._executor.schedule
    assert tuple(sched.skills[0].site.cup_mm[:2]) == (-20.0, 30.0)
    assert _ctx(node).policy.landing_law is None


def test_learned_landing_on_loads_the_law_and_carries_the_fit_timing(
        tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _learn_rows(tmp_path / 'temp' / 'learn' / node._params['plant_id']
                / 'human_catch_v1.csv')
    node._params['human_catch_learned_landing'] = True
    node._params['human_catch_learn_heading_bw_deg'] = 0.0
    log = _lines(node)
    _start(node, clock)
    law = _ctx(node).policy.landing_law
    assert law is not None and law.n_throws == 5
    assert any('HUMAN-CATCH-LAW rows=15 throws=5' in str(c)
               for c in log.info.call_args_list)
    seen = []
    pol = _ctx(node).policy
    real = pol.landing_corrected

    def spy(evt):
        seen.append(evt)
        return real(evt)
    pol.landing_corrected = spy
    m = HumanThrowEvent()
    m.track_id, m.flight_seq, m.revision = 7, 0, 0
    m.landing_position = Point(x=-20.0, y=30.0, z=830.0)
    m.landing_velocity = Vector3(x=700.0, y=0.0, z=-4580.0)
    t = clock.t + 0.60
    m.landing_time.sec = int(math.floor(t))
    m.landing_time.nanosec = int(round((t - math.floor(t)) * 1e9))
    m.header.stamp.sec = int(math.floor(clock.t))
    m.header.stamp.nanosec = int(round((clock.t - math.floor(clock.t)) * 1e9))
    m.fit_age_s = 0.01
    m.span_s = 0.25
    node._on_human_throw(m)
    _tick(node, clock, clock.t + 0.005)
    assert seen and seen[0].span_s == pytest.approx(0.25)
    assert seen[0].t_last_s == pytest.approx(clock.t - 0.005 - 0.01, abs=1e-6)
    cup = node._executor.schedule.skills[0].site.cup_mm
    dx, dy, _s = law.correction(0.61, 0.25, (700.0, 0.0))
    assert math.hypot(dx, dy) > 1.0
    assert tuple(cup[:2]) == pytest.approx((-20.0 + dx, 30.0 + dy), abs=1e-3)


def test_learned_landing_a_bad_file_refuses_the_goal(tmp_path, monkeypatch):
    node, client, _clock, _cup = _hc_node()
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    p = tmp_path / 'temp' / 'learn' / node._params['plant_id']
    p.mkdir(parents=True)
    (p / 'human_catch_v1.csv').write_text('not,the,header\n')
    node._params['human_catch_learned_landing'] = True
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is False and 'header' in resp.message
    assert client.calls == []


# -- the learned Landing correction learns during a Sitting (Unit 2) ----------

def _stamp(msg_time, t):
    msg_time.sec = int(math.floor(t))
    msg_time.nanosec = int(round((t - math.floor(t)) * 1e9))


def _rev(node, clock, *, lead, x=-20.0, y=30.0, track=7, seq=0, rev=0,
         vx=700.0, span=0.25, fit_age=0.01):
    """A revision with the Fit timing fields the live rows read."""
    m = HumanThrowEvent()
    m.track_id, m.flight_seq, m.revision = track, seq, rev
    m.landing_position = Point(x=float(x), y=float(y), z=830.0)
    m.landing_velocity = Vector3(x=float(vx), y=0.0, z=-4580.0)
    _stamp(m.landing_time, clock.t + lead)
    _stamp(m.header.stamp, clock.t)
    m.fit_age_s = float(fit_age)
    m.span_s = float(span)
    node._on_human_throw(m)


def _truth(node, clock, *, x, y, track=7, seq=0, extrap=0.006, reason=''):
    from jugglebot_interfaces.msg import HumanThrowTruth
    m = HumanThrowTruth()
    m.track_id, m.flight_seq = track, seq
    m.crossing = Point(x=float(x), y=float(y), z=830.0)
    _stamp(m.crossing_time, clock.t + 0.3)
    m.extrap_s = float(extrap)
    m.n_window, m.n_samples, m.reason = 40, 200, reason
    node._on_human_truth(m)


def _sync_learning(node):
    """The worker thread runs inline (the real one is pinned below)."""
    node._hc_learn_submit = lambda fn, *a: fn(*a)


def _runtime_rows(node):
    from jugglebot import runtime_paths as rtp
    from jugglebot.motion.skills import human_catch_learner as hcl
    return hcl.HumanCatchMemory(rtp.runtime_human_catch_path(
        sn._REPO_ROOT, node._params['plant_id']))


def test_record_only_moves_nothing(tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_learned_landing'] = False   # the OFF path (default True since 2026-12-10)
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    assert node._params['human_catch_learn_record'] is True
    assert node._params['human_catch_learn_record'] is True
    _sync_learning(node)
    log = _lines(node)
    _start(node, clock)
    assert any(t.startswith('HUMAN-CATCH-LAW record-only rows=0 ')
               and 'correction=off' in t for t in _texts(log))
    _rev(node, clock, lead=0.60)
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    n_catch = len(_catches(client))
    cup = node._executor.schedule.skills[0].site.cup_mm
    assert tuple(cup[:2]) == (-20.0, 30.0)          # the Fit, bit for bit
    _rev(node, clock, lead=0.40, x=-24.0, y=31.0, rev=1)
    _truth(node, clock, x=-30.0, y=10.0)
    rows = _runtime_rows(node).rows
    assert [r.revision for r in rows] == [0, 1]
    assert rows[0].err_along_mm == pytest.approx(10.0)
    assert rows[0].err_across_mm == pytest.approx(20.0)
    assert rows[0].outcome == 'CATCHING' and rows[0].source == 'live'
    assert _ctx(node).policy.landing_law is None
    assert len(_catches(client)) == n_catch          # nothing new was sent
    truth = [t for t in _texts(log) if t.startswith('HUMAN-CATCH-TRUTH')]
    assert truth == ['HUMAN-CATCH-TRUTH id 7 seq 0 crossing=(-30,10) '
                     'extrap_ms=6 aim=(-20,30) err_aim=(+10,+20) |e|=22 '
                     'rows=+2/2 record-only']


def test_learning_refits_between_throws_never_during_a_flight(
        tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _learn_rows(tmp_path / 'temp' / 'learn' / node._params['plant_id']
                / 'human_catch_v1.csv')
    node._params['human_catch_learned_landing'] = True
    node._params['human_catch_learn_heading_bw_deg'] = 0.0
    _sync_learning(node)
    log = _lines(node)
    _start(node, clock)
    assert any('HUMAN-CATCH-LAW rows=15 throws=5' in t
               and 'correction=active record=on' in t for t in _texts(log))
    pol = _ctx(node).policy
    law_a = pol.landing_law
    _rev(node, clock, lead=0.60)
    _tick(node, clock, clock.t + 0.005)
    assert pol.law_for((7, 0)) is law_a
    # this Throw's truth (errors unlike the seeded rows) refits the law...
    _rev(node, clock, lead=0.40, x=-24.0, y=31.0, rev=1)
    _rev(node, clock, lead=0.30, x=-25.0, y=31.0, rev=2)
    _truth(node, clock, x=-90.0, y=60.0)
    law_b = pol.landing_law
    assert law_b is not law_a and law_b.n_throws == 6
    assert len(_runtime_rows(node)) == 15 + 3
    # ...but a re-aim of the claimed Throw keeps the law it started with
    _rev(node, clock, lead=0.55, x=-22.0, y=30.0, rev=3)
    lg = 0.55 + 0.01
    da = law_a.correction(lg, 0.25, (700.0, 0.0))
    db = law_b.correction(lg, 0.25, (700.0, 0.0))
    assert math.hypot(da[0] - db[0], da[1] - db[1]) > 1.0
    assert tuple(_ctx(node).latest.landing_mm[:2]) == pytest.approx(
        (-22.0 + da[0], 30.0 + da[1]), abs=1e-6)
    assert any(t.startswith('HUMAN-CATCH-TRUTH id 7 seq 0 ')
               and 'rows=+3/18 law_throws=6 active=yes learning' in t
               for t in _texts(log))
    # the next Throw takes the refitted law
    _retire(node, clock, ex.MISSED_CATCH)
    _rest_to_rest(node, clock)
    _rev(node, clock, lead=0.60, track=8)
    _tick(node, clock, clock.t + 0.005)
    assert pol.law_for((8, 0)) is law_b


def test_a_rows_write_failure_is_logged_and_the_sitting_carries_on(
        tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_learned_landing'] = False   # the OFF path (default True since 2026-12-10)
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _sync_learning(node)
    log = _lines(node)
    _start(node, clock)
    learn = _ctx(node).learn

    def broken(rows):
        raise OSError('disk full')
    learn.memory.append = broken
    _rev(node, clock, lead=0.60)
    _tick(node, clock, clock.t + 0.005)
    _truth(node, clock, x=-30.0, y=10.0)
    warns = [str(c.args[0]) for c in log.warning.call_args_list]
    assert any(w.startswith('HUMAN-CATCH-ROWS-NOT-WRITTEN id 7 seq 0: 1 rows')
               and 'disk full' in w for w in warns)
    assert any('record-only write-failed' in t for t in _texts(log))
    assert _phase(node) == hcp.CATCHING
    _retire(node, clock, ex.MISSED_CATCH)
    assert _phase(node) == hcp.RETURNING


def test_a_gated_truth_gives_one_line_and_no_rows(tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_learned_landing'] = False   # the OFF path (default True since 2026-12-10)
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _sync_learning(node)
    log = _lines(node)
    _start(node, clock)
    _rev(node, clock, lead=0.60)
    _truth(node, clock, x=float('nan'), y=float('nan'), reason='SAMPLES')
    assert len(_runtime_rows(node)) == 0
    assert ('HUMAN-CATCH-TRUTH id 7 seq 0 none reason=SAMPLES (no rows) '
            'record-only') in _texts(log)
    # a truth for a flight this Attempt never saw is ignored
    _truth(node, clock, x=0.0, y=0.0, track=99)
    assert not any('id 99' in t for t in _texts(log))


def test_the_goal_start_line_says_the_correction_is_inactive_under_min_throws(
        tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _learn_rows(tmp_path / 'temp' / 'learn' / node._params['plant_id']
                / 'human_catch_v1.csv', n=2)
    node._params['human_catch_learned_landing'] = True
    log = _lines(node)
    _start(node, clock)
    assert any('HUMAN-CATCH-LAW rows=6 throws=2' in t
               and 'correction=inactive (2 of min 3 Throws)' in t
               for t in _texts(log))


def test_recording_off_and_learning_off_reads_no_truth(tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_learned_landing'] = False   # the OFF path (default True since 2026-12-10)
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    node._params['human_catch_learn_record'] = False
    _sync_learning(node)
    log = _lines(node)
    _start(node, clock)
    assert _ctx(node).learn is None
    _rev(node, clock, lead=0.60)
    _truth(node, clock, x=-30.0, y=10.0)
    assert not any('HUMAN-CATCH-LAW' in t or 'HUMAN-CATCH-TRUTH' in t
                   for t in _texts(log))
    assert len(_runtime_rows(node)) == 0


def test_a_record_only_file_problem_never_refuses_the_goal(tmp_path, monkeypatch):
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_learned_landing'] = False   # the OFF path (default True since 2026-12-10)
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    p = tmp_path / 'temp' / 'learn' / node._params['plant_id']
    p.mkdir(parents=True)
    (p / 'human_catch_v1.csv').write_text('not,the,header\n')
    log = _lines(node)
    _start(node, clock)
    assert _ctx(node).learn is None
    assert any('not recording this Attempt' in str(c.args[0])
               for c in log.warning.call_args_list)


def test_the_rows_are_written_on_the_worker_thread(tmp_path, monkeypatch):
    import threading
    node, client, clock, _cup = _hc_node()
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _start(node, clock)
    learn = _ctx(node).learn
    seen = []
    real = learn.memory.append

    def spy(rows):
        seen.append(threading.current_thread().name)
        return real(rows)
    learn.memory.append = spy
    _rev(node, clock, lead=0.60)
    _truth(node, clock, x=-30.0, y=10.0)
    node._hc_learn_pool.shutdown(wait=True)
    assert seen and seen[0].startswith('hc_learn')
    assert seen[0] != threading.current_thread().name
    assert len(_runtime_rows(node)) == 1


# -- audit 2026-12-07: hostile rows, the fit inside the named refusal ---------

def test_learned_landing_any_fit_exception_refuses_the_goal_by_name(
        tmp_path, monkeypatch):
    """An exception the fit raises (an OverflowError from a hostile row, or
    any other) refuses the goal BY NAME when learning is on: nothing moves
    and the action server's generic handler never sees it."""
    from jugglebot.motion.skills import human_catch_learner as hcl
    node, client, _clock, _cup = _hc_node()
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    node._params['human_catch_learned_landing'] = True

    def boom(rows, cfg):
        raise OverflowError(34, 'Numerical result out of range')
    monkeypatch.setattr(hcl.HumanCatchLaw, 'fit', staticmethod(boom))
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is False
    assert ('human_catch refused: human_catch learned Landing file: '
            'OverflowError' in resp.message), resp.message
    assert client.calls == []


def test_a_record_only_open_exception_is_one_warn_and_no_recording(
        tmp_path, monkeypatch):
    """Record only: ANY exception opening the rows file is one WARN and the
    Attempt runs unrecorded (recording never stops a Sitting)."""
    from jugglebot.motion.skills import human_catch_learner as hcl
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_learned_landing'] = False   # the OFF path (default True since 2026-12-10)
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))

    def boom(path):
        raise RuntimeError('disk on fire')
    monkeypatch.setattr(hcl, 'HumanCatchMemory', boom)
    log = _lines(node)
    _start(node, clock)
    assert _ctx(node).learn is None
    warns = [str(c.args[0]) for c in log.warning.call_args_list
             if 'not recording this Attempt' in str(c.args[0])]
    assert len(warns) == 1 and 'RuntimeError: disk on fire' in warns[0]


def test_drag_k_with_the_learned_law_warns_once_at_goal_start(
        tmp_path, monkeypatch):
    """Audit 2026-12-07 finding 4: learning on and ``landing_drag_k`` set
    gives ONE WARN at goal start naming that the active law replaces the
    drag term; drag 0 (the default) gives none."""
    node, client, clock, _cup = _hc_node()
    monkeypatch.setattr(sn, '_REPO_ROOT', str(tmp_path))
    _learn_rows(tmp_path / 'temp' / 'learn' / node._params['plant_id']
                / 'human_catch_v1.csv')
    node._params['human_catch_learned_landing'] = True
    log = _lines(node)
    _start(node, clock)
    assert not any('landing_drag_k' in str(c.args[0])
                   for c in log.warning.call_args_list)
    node2, _c2, clock2, _cup2 = _hc_node()
    node2._params['plant_id'] = node._params['plant_id']
    node2._params['human_catch_learned_landing'] = True
    node2._params['human_catch_landing_drag_k'] = 0.05
    log2 = _lines(node2)
    _start(node2, clock2)
    assert _ctx(node2).policy.landing_law.active
    warns = [str(c.args[0]) for c in log2.warning.call_args_list
             if 'landing_drag_k' in str(c.args[0])]
    assert len(warns) == 1
    assert 'REPLACES the drag term' in warns[0] and '(now active)' in warns[0]


# ═════════════════════════════════════════════════════════════════════════════
# BUG-197: a goal WAITING between executors ends on a Fault, before any plan
# ═════════════════════════════════════════════════════════════════════════════

def _waiting_goal():
    node, client, clock, _cup = _hc_node()
    _start(node, clock)
    assert node._executor is None and _phase(node) == hcp.WAITING
    return node, client, clock


def _assert_ended_and_inert(node, client, clock, code, words):
    assert node._reload_ctx is None
    assert node._goal_end_code == code
    assert any(code in t and words in t for t in _texts(node.get_logger()))
    # nothing is planned or installed after the end: a lob in reach now
    # installs no Catch, and later ticks install nothing either
    n0 = len(client.calls)
    _event(node, clock, lead=0.60)
    _tick_until(node, clock, clock.t + 0.5)
    assert len(client.calls) == n0 and node._executor is None


def test_a_waiting_goal_ends_aborted_fault_on_a_machine_fault():
    node, client, clock = _waiting_goal()
    _lines(node)
    from tests.ros.test_skill_node import _status
    node._on_traj_status(_status(gravity_correction_loaded=True, mode='ERROR'))
    _tick(node, clock, clock.t + 0.025)
    _assert_ended_and_inert(node, client, clock, ex.ABORTED_FAULT,
                            'control mode ERROR')


def test_a_waiting_goal_ends_aborted_fault_on_a_guard_latch_in_its_words():
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
    node, client, clock = _waiting_goal()
    _lines(node)
    node._on_link_status(DiagnosticStatus(
        values=[KeyValue(key='fault_state', value='ODRIVE_FATAL')]))
    _tick(node, clock, clock.t + 0.025)
    _assert_ended_and_inert(node, client, clock, ex.ABORTED_FAULT,
                            'the Teensy guard latched')


def test_a_waiting_goal_names_a_host_recovery_never_a_guard_latch():
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
    node, client, clock = _waiting_goal()
    _lines(node)
    node._on_link_status(DiagnosticStatus(
        values=[KeyValue(key='fault_state', value='RECOVERING')]))
    _tick(node, clock, clock.t + 0.025)
    _assert_ended_and_inert(node, client, clock, ex.ABORTED_FAULT,
                            'a host recovery is in progress')
    assert not any('Teensy guard latched' in t
                   for t in _texts(node.get_logger()))


def test_a_waiting_goal_ends_when_the_machine_leaves_trajectory_mode():
    node, client, clock = _waiting_goal()
    _lines(node)
    from tests.ros.test_skill_node import _status
    node._on_traj_status(_status(gravity_correction_loaded=True,
                                 mode='STANDBY'))
    _tick(node, clock, clock.t + 0.025)
    _assert_ended_and_inert(node, client, clock, ex.ABORTED_MODE_CHANGED,
                            'left the streaming mode')


def test_a_healthy_waiting_goal_keeps_waiting():
    node, client, clock = _waiting_goal()
    _tick_until(node, clock, clock.t + 0.5)
    assert node._reload_ctx is not None and _phase(node) == hcp.WAITING
    assert node._goal_end_code == ''


# ═════════════════════════════════════════════════════════════════════════════
# BUG-201: an unsettled Robot frame between executors must not deadlock the
# tick. `_observations` reads `_attempt_running()` (which takes the
# non-reentrant `_reload_lock`) whenever the frame is unsettled; built inside
# `_hc_service`'s `_reload_lock` it hung skill_node twice at the Sitting of
# 2026-12-09 (HOLDING after a Catch, then RETURNING after the REST retired).
# The tick runs in a daemon thread so a regression fails instead of hanging
# the worker.
# ═════════════════════════════════════════════════════════════════════════════

def _unsettle(node):
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
    from jugglebot import mocap_status as mocap_st
    node._on_mocap_status(DiagnosticStatus(values=[
        KeyValue(key=mocap_st.KEY_ROBOT_FRAME_SETTLED, value='0')]))
    assert node._robot_frame_settled is False


def _tick_returns(node, clock, t):
    import threading
    th = threading.Thread(target=_tick, args=(node, clock, t), daemon=True)
    th.start()
    th.join(2.0)
    assert not th.is_alive(), 'the tick deadlocked'
    assert not node._reload_lock.locked() and not node._tick_lock.locked()


def test_an_unsettled_robot_frame_while_waiting_does_not_deadlock_the_tick():
    node, client, clock = _waiting_goal()
    _unsettle(node)
    _tick_returns(node, clock, clock.t + 0.025)
    # an unsettled frame never ends a running Attempt (accept-time only)
    assert node._reload_ctx is not None and _phase(node) == hcp.WAITING
    assert node._goal_end_code == ''


def test_an_unsettled_robot_frame_while_holding_does_not_deadlock_the_tick():
    node, client, clock, cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client, lead=0.60, x=-20.0)
    cup[0] = _SEATED
    _retire(node, clock, '')                      # caught: HOLDING
    assert _phase(node) == hcp.HOLDING and node._executor is None
    _unsettle(node)
    _tick_returns(node, clock, clock.t + 0.025)
    assert _phase(node) == hcp.HOLDING and node._goal_end_code == ''


def test_an_unsettled_robot_frame_while_returning_does_not_deadlock_the_tick():
    node, client, clock, cup = _hc_node()
    _start(node, clock)
    _plan_one(node, clock, client, lead=0.60, x=-20.0)
    cup[0] = _SEATED
    _retire(node, clock, '')
    cup[0] = _EMPTY
    _tick(node, clock, clock.t + 0.025)
    _tick(node, clock, clock.t + 0.60)
    assert _phase(node) == hcp.RETURNING
    rest = node._executor.schedule.skills[0]
    _tick(node, clock, rest.dispatch_s())         # the REST retires
    assert node._executor is None and _phase(node) == hcp.RETURNING
    _unsettle(node)
    _tick_returns(node, clock, clock.t + 0.025)
    assert node._goal_end_code == ''
