"""IDEA-34 in the node: the adaptive held Tilt (``human_catch_adaptive_tilt``,
I-LEVEL-5).  The seam identity: the attitude the RETURN REST is commanded to
end at is, bit for bit on the wire, the ``fixed_tilt`` of the next CATCH;
the change is logged once per RETURN; the goal still ends Level (I-PLAN-19).
Logbook ``2026-12-10-human-catch-adaptive-held-tilt``.
"""
from __future__ import annotations

import pytest

from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from jugglebot_interfaces.srv import InstallSegment
from tests.ros.test_skill_node_human_catch import (_catches, _ctx, _event,
                                                   _goal, _hc_node, _lines,
                                                   _phase, _retire,
                                                   _rest_to_rest, _texts,
                                                   _tick)
from tests.ros.test_skill_node_human_catch_tilt import (
    _assert_levels_or_names, _run_exit)
from tests.ros.test_skill_node import _response
from jugglebot import skill_node as sn

_REST = InstallSegment.Request.KIND_REST


def _adaptive(node, deg=8.0):
    node._params['human_catch_tilt_deg'] = float(deg)
    node._params['human_catch_adaptive_tilt'] = True


def test_the_parameters_default_off():
    node, _client, _clock, _cup = _hc_node()
    assert node._params['human_catch_adaptive_tilt'] is False
    assert node._params['human_catch_adaptive_prior_n'] == 4.0
    assert node._params['human_catch_adaptive_max_step_deg'] == 2.0
    assert node._params['human_catch_adaptive_deadband_deg'] == 0.5
    assert node._hc_policy(1).adaptive_tilt is False


def test_the_catch_after_a_return_holds_the_attitude_the_rest_commanded():
    node, client, clock, _cup = _hc_node()
    _adaptive(node)
    log = _lines(node)
    resp = node._start_pattern(_goal('human_catch', num_cycles=0))
    assert resp.success is True, resp.message
    _rest_to_rest(node, clock)
    pol = _ctx(node).policy
    prior = hcp.held_tilt_rad(8.0, 36.0)
    assert pol.adaptive_tilt and pol.held_tilt_rad() == prior
    _event(node, clock, lead=0.6)                 # a vertical arrival
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    assert tuple(_catches(client)[-1].fixed_tilt_rad) == prior
    _retire(node, clock, ex.MISSED_CATCH)
    assert _phase(node) == hcp.RETURNING and pol.arrivals_seen == 1
    rest = node._executor.schedule.skills[0]
    assert rest.kind == 'REST'
    new = pol.held_tilt_rad()
    assert rest.rest_tilt == new and new != prior
    # one 8 deg prior weighted 4 and one vertical Throw: 6.4 deg, 1.6 deg step
    assert hcp.tilt_deg_of(new) == pytest.approx(6.4, abs=0.1)
    att = [t for t in _texts(log) if t.startswith('HUMAN-CATCH-ATTITUDE')]
    assert len(att) == 1 and 'throws=1 ' in att[0]
    assert '8.0 deg toward az 36 -> 6.4 deg toward az 36' in att[0]
    _rest_to_rest(node, clock)
    wire_rest = [c for c in client.calls if int(c.kind) == _REST][-1]
    assert wire_rest.rest_tilt_set is True
    assert tuple(wire_rest.rest_tilt_rad) == new
    _event(node, clock, lead=0.6, track=8)
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    cat = _catches(client)[-1]
    # THE seam identity (I-LEVEL-3 / I-LEVEL-5): bit for bit, not approx
    assert cat.fixed_tilt_set is True
    assert tuple(cat.fixed_tilt_rad) == tuple(wire_rest.rest_tilt_rad)


def test_a_reseat_keeps_the_attitude():
    node, _client, clock, _cup = _hc_node()
    _adaptive(node)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    pol = _ctx(node).policy
    for _ in range(3):
        pol.observe_arrival((0.0, 0.0, -5000.0))
    before = pol.held_tilt_rad()
    xy = pol.begin_reseat()
    assert pol.held_tilt_rad() == before and xy is not None


@pytest.mark.parametrize('name', ('cancel_waiting', 'count'))
def test_an_adaptive_goal_ends_level(name):
    """HC-LEVEL-ON-END (I-PLAN-19) holds whatever attitude the goal reached."""
    out = _run_exit(name, 8.0, via_param=True,
                    hook=lambda n: n._params.__setitem__(
                        'human_catch_adaptive_tilt', True))
    _assert_levels_or_names(name, *out)


def _drive_out(node, clock, n=40):
    """Tick until the closing level REST (if any) has been dispatched."""
    for _ in range(n):
        ex_now = node._executor
        if ex_now is not None and ex_now.schedule.skills[0].kind == 'REST':
            _tick(node, clock, ex_now.schedule.skills[0].dispatch_s())
        _tick(node, clock, clock.t + 0.1)


def _to_return(node, clock, client, *, deg=8.0, adaptive=True, **params):
    """Start a goal, miss one vertical Throw: RETURNING with the RETURN REST
    compiled (a retilt from the 8 deg prior unless the parameters stop it)."""
    if adaptive:
        _adaptive(node, deg)
    else:
        node._params['human_catch_tilt_deg'] = float(deg)
    node._params.update(params)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    _event(node, clock, lead=0.6)
    _tick(node, clock, clock.t + 0.005)
    _retire(node, clock, ex.MISSED_CATCH)
    assert _phase(node) == hcp.RETURNING


@pytest.mark.parametrize('case', ('adaptive_no_retilt', 'fixed',
                                  'retilt_service_timeout'))
def test_a_refused_return_rest_that_cannot_roll_back_ends_the_attempt(case):
    """F1, amended by the Rollback (owner, 2026-12-10): a RETURN REST refused
    with nothing to roll back -- it did not retilt (adaptive inside the
    deadband; a fixed-Tilt goal, bit for bit as before IDEA-34), or its code
    says it may be streaming (SERVICE_TIMEOUT) -- ENDS the Attempt
    (`_hc_on_retire`'s ``elif code:`` -> `_hc_close`, HC-LEVEL-ON-END from
    the previous terminal).  No CATCH, no rollback line: nothing but the
    closing level REST follows."""
    node, client, clock, _cup = _hc_node()
    log = _lines(node)
    if case == 'adaptive_no_retilt':
        _to_return(node, clock, client,
                   human_catch_adaptive_deadband_deg=50.0)
    elif case == 'fixed':
        _to_return(node, clock, client, adaptive=False)
    else:
        _to_return(node, clock, client)
    pol = _ctx(node).policy
    att = pol.held_tilt_rad()
    if case == 'retilt_service_timeout':
        assert att != hcp.held_tilt_rad(8.0, 36.0)
    else:
        assert att == hcp.held_tilt_rad(8.0, 36.0)
    n_calls = len(client.calls)
    n_catches = len(_catches(client))
    _retire(node, clock, 'SERVICE_TIMEOUT' if case == 'retilt_service_timeout'
            else 'LIMIT_JERK')
    assert _ctx(node) is None or _phase(node) != hcp.WAITING
    assert pol.held_tilt_rad() == att               # nothing rolled back
    _drive_out(node, clock)
    after = client.calls[n_calls:]
    assert len(_catches(client)) == n_catches       # no CATCH after the refusal
    # exactly one install: HC-LEVEL-ON-END's level REST (Tilt 0, 0)
    assert len(after) == 1 and int(after[0].kind) == _REST
    assert after[0].rest_tilt_set is True
    assert tuple(after[0].rest_tilt_rad) == (0.0, 0.0)
    assert node._reload_ctx is None                 # the Attempt ended
    assert not [t for t in _texts(log) if 'ATTITUDE-ROLLBACK' in t]


def _rollback_lines(log):
    return [t for t in _texts(log)
            if t.startswith('HUMAN-CATCH-ATTITUDE-ROLLBACK')]


def _catch_holds(node, clock, client, att, track=8):
    """The next Throw's CATCH holds ``att`` bit for bit (I-LEVEL-5)."""
    _event(node, clock, lead=0.6, track=track)
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    cat = _catches(client)[-1]
    assert cat.fixed_tilt_set is True and tuple(cat.fixed_tilt_rad) == att


def test_an_install_refused_retilted_return_rolls_back_and_the_next_catch_holds_the_old_attitude():
    """The executor site: the planner refuses the retilted RETURN REST (an
    unaccepted install, nothing streamed).  The attitude goes back to the
    prior bit for bit, the REST is re-issued once at it (same xy), the next
    CATCH's fixed tilt equals the installed REST's tilt exactly, and the next
    RETURN may retilt again."""
    node, client, clock, _cup = _hc_node()
    log = _lines(node)
    _to_return(node, clock, client)
    pol = _ctx(node).policy
    prior = hcp.held_tilt_rad(8.0, 36.0)
    stepped = pol.held_tilt_rad()
    first = node._executor.schedule.skills[0]
    assert first.rest_tilt == stepped != prior
    n_catches = len(_catches(client))
    client._response = _response(accepted=False, code='LIMIT_JERK',
                                 message='refused by the test')
    _tick(node, clock, first.dispatch_s())          # refused at install
    assert node._reload_ctx is not None and _phase(node) == hcp.RETURNING
    assert pol.held_tilt_rad() == prior             # bit for bit
    retry = node._executor.schedule.skills[0]
    assert retry.kind == 'REST' and retry is not first
    assert retry.rest_tilt == prior
    assert tuple(retry.site.cup_mm[:2]) == tuple(first.site.cup_mm[:2])
    rb = _rollback_lines(log)
    assert len(rb) == 1 and 'LIMIT_JERK at install' in rb[0]
    client._response = _response()
    _rest_to_rest(node, clock)
    wire_rest = [c for c in client.calls if int(c.kind) == _REST][-1]
    assert wire_rest.rest_tilt_set is True
    assert tuple(wire_rest.rest_tilt_rad) == prior
    assert len(_catches(client)) == n_catches       # nothing between
    _catch_holds(node, clock, client, tuple(wire_rest.rest_tilt_rad))
    # the estimator kept its Throws: the next RETURN retilts again
    _retire(node, clock, ex.MISSED_CATCH)
    assert _phase(node) == hcp.RETURNING
    assert pol.held_tilt_rad() != prior
    assert node._executor.schedule.skills[0].rest_tilt == pol.held_tilt_rad()


def test_a_second_refusal_after_a_rollback_ends_the_attempt():
    node, client, clock, _cup = _hc_node()
    log = _lines(node)
    _to_return(node, clock, client)
    n_catches = len(_catches(client))
    client._response = _response(accepted=False, code='LIMIT_JERK',
                                 message='refused by the test')
    _tick(node, clock, node._executor.schedule.skills[0].dispatch_s())
    retry = node._executor.schedule.skills[0]
    _tick(node, clock, retry.dispatch_s())          # refused again: ends
    assert _ctx(node) is None or _phase(node) != hcp.WAITING
    client._response = _response()
    n_calls = len(client.calls)
    _drive_out(node, clock)
    after = client.calls[n_calls:]
    assert len(_catches(client)) == n_catches
    assert len(after) == 1 and tuple(after[0].rest_tilt_rad) == (0.0, 0.0)
    assert node._reload_ctx is None
    assert len(_rollback_lines(log)) == 1           # one retry only


def test_a_compile_refused_retilted_return_rolls_back_and_reissues():
    """The compile site (`_hc_rest_schedule` raises, nothing sent): the same
    tick restores the prior and compiles the REST at it; the next CATCH holds
    it bit for bit."""
    node, client, clock, _cup = _hc_node()
    log = _lines(node)
    prior = hcp.held_tilt_rad(8.0, 36.0)
    real = node._hc_rest_schedule
    refusals = []

    def rest_schedule(xy, period_s, now, rest_tilt=None, **kw):
        if rest_tilt is not None and rest_tilt != prior and not refusals:
            refusals.append(rest_tilt)
            raise ValueError('refused by the test')
        return real(xy, period_s, now, rest_tilt=rest_tilt, **kw)

    node._hc_rest_schedule = rest_schedule
    _to_return(node, clock, client)
    pol = _ctx(node).policy
    assert refusals and refusals[0] != prior
    assert pol.held_tilt_rad() == prior
    rest = node._executor.schedule.skills[0]
    assert rest.kind == 'REST' and rest.rest_tilt == prior
    rb = _rollback_lines(log)
    assert len(rb) == 1 and ('%s at compile' % sn.HC_RETURN_UNSCHEDULABLE
                             in rb[0])
    _rest_to_rest(node, clock)
    wire_rest = [c for c in client.calls if int(c.kind) == _REST][-1]
    assert tuple(wire_rest.rest_tilt_rad) == prior
    _catch_holds(node, clock, client, prior)


def test_a_compile_refusal_twice_ends_the_attempt():
    node, client, clock, _cup = _hc_node()
    log = _lines(node)
    real = node._hc_rest_schedule
    prior = hcp.held_tilt_rad(8.0, 36.0)
    armed = []

    def rest_schedule(xy, period_s, now, rest_tilt=None, **kw):
        if armed:
            raise ValueError('refused by the test')
        return real(xy, period_s, now, rest_tilt=rest_tilt, **kw)

    node._hc_rest_schedule = rest_schedule
    _adaptive(node)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    _event(node, clock, lead=0.6)
    _tick(node, clock, clock.t + 0.005)
    armed.append(True)
    _retire(node, clock, ex.MISSED_CATCH)
    assert _ctx(node) is None or _phase(node) != hcp.RETURNING
    assert len(_rollback_lines(log)) == 1
    assert node._goal_end_code == sn.HC_RETURN_UNSCHEDULABLE
    assert _ctx(node) is None or _ctx(node).policy.held_tilt_rad() == prior


def test_a_level_prior_flips_tilted_after_one_tilted_throw():
    """F2: tilt_deg 0 + adaptive.  One tilted Throw: the RETURN REST carries a
    rest tilt, the next CATCH's fixed tilt equals it exactly, and a cancel
    during the first tilted RETURN levels (HC-LEVEL-ON-END)."""
    node, client, clock, _cup = _hc_node()
    _adaptive(node, deg=0.0)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    pol = _ctx(node).policy
    assert pol.adaptive_tilt and not pol.tilted
    _event(node, clock, lead=0.6, vel=(3000.0, 0.0, -3000.0))
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    assert not _catches(client)[-1].fixed_tilt_set      # Level prior: receive
    _retire(node, clock, ex.MISSED_CATCH)
    assert _phase(node) == hcp.RETURNING and pol.tilted
    rest = node._executor.schedule.skills[0]
    assert rest.kind == 'REST' and rest.rest_tilt is not None
    new = pol.held_tilt_rad()
    assert rest.rest_tilt == new and hcp.tilt_deg_of(new) > 0.0
    _rest_to_rest(node, clock)
    wire_rest = [c for c in client.calls if int(c.kind) == _REST][-1]
    assert wire_rest.rest_tilt_set is True and tuple(wire_rest.rest_tilt_rad) == new
    _event(node, clock, lead=0.6, track=8, vel=(3000.0, 0.0, -3000.0))
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    cat = _catches(client)[-1]
    assert cat.fixed_tilt_set is True
    assert tuple(cat.fixed_tilt_rad) == tuple(wire_rest.rest_tilt_rad)


def test_a_cancel_during_the_first_tilted_return_levels():
    """F2: HC-LEVEL-ON-END when the goal is stopped mid the first tilted
    RETURN of a Level-prior adaptive goal."""
    node, client, clock, _cup = _hc_node()
    _adaptive(node, deg=0.0)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    _event(node, clock, lead=0.6, vel=(3000.0, 0.0, -3000.0))
    _tick(node, clock, clock.t + 0.005)
    _retire(node, clock, ex.MISSED_CATCH)
    assert _phase(node) == hcp.RETURNING and _ctx(node).policy.tilted
    rest = node._executor.schedule.skills[0]
    _tick(node, clock, rest.dispatch_s())            # the tilted RETURN is in flight
    n = len(client.calls)
    node._stop_attempt()
    for _ in range(40):
        _tick(node, clock, clock.t + 0.1)
        ex_now = node._executor
        if ex_now is not None and ex_now.schedule.skills[0].kind == 'REST':
            _tick(node, clock, ex_now.schedule.skills[0].dispatch_s())
    after = [c for c in client.calls[n:] if int(c.kind) == _REST]
    assert after and after[-1].rest_tilt_set is True
    assert tuple(after[-1].rest_tilt_rad) == (0.0, 0.0)
