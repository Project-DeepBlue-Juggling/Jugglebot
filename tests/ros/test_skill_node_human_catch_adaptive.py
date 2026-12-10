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


def test_a_refused_return_rest_ends_the_attempt_and_installs_nothing_after():
    """F1: a RETURN REST the planner refuses ends the Attempt
    (`_hc_on_retire`'s ``elif code:`` -> `_hc_close`, HC-LEVEL-ON-END from the
    previous terminal).  It never reaches WAITING, so no CATCH is planned and
    `TILT_PIN` cannot occur: nothing but the closing level REST follows."""
    node, client, clock, _cup = _hc_node()
    _adaptive(node)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    _event(node, clock, lead=0.6)
    _tick(node, clock, clock.t + 0.005)
    _retire(node, clock, ex.MISSED_CATCH)
    assert _phase(node) == hcp.RETURNING
    n_calls = len(client.calls)
    n_catches = len(_catches(client))
    _retire(node, clock, 'LIMIT_JERK')              # the planner refuses the REST
    assert _ctx(node) is None or _phase(node) != hcp.WAITING
    # drive the closing level REST (if any) to rest, then keep ticking
    for _ in range(40):
        ex_now = node._executor
        if ex_now is not None and ex_now.schedule.skills[0].kind == 'REST':
            _tick(node, clock, ex_now.schedule.skills[0].dispatch_s())
        _tick(node, clock, clock.t + 0.1)
    after = client.calls[n_calls:]
    assert len(_catches(client)) == n_catches       # no CATCH after the refusal
    assert all(int(c.kind) == _REST for c in after)
    # exactly one install: HC-LEVEL-ON-END's level REST (Tilt 0, 0)
    assert len(after) == 1 and after[0].rest_tilt_set is True
    assert tuple(after[0].rest_tilt_rad) == (0.0, 0.0)
    assert node._reload_ctx is None                 # the Attempt ended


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
