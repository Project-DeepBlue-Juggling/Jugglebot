"""The ``human_exchange`` Attempt in skill_node (PWAY-11 P4 U3, I-EXCH-1).

``human_exchange`` is ``human_catch`` plus rule H: after a CAUGHT verdict and
``dwell_s`` of debounced SEATED the Ball is thrown back to the Partner point
with ONE stand-still MAGAZINE Segment, installed through `_installer` with no
executor (the `magazine` Pattern's precedent), then the existing RETURN REST
and WAITING. The policy's rule H is ``tests/motion/
test_skills_human_catch_policy.py``; the pure layer ``tests/motion/
test_skills_nominate_human_exchange.py``. What this file pins is the NODE:
the accept refusals, one full cycle, every refusal path (Ball held or the
Attempt ended, design 3.5), EMPTY / UNKNOWN / not confirmed never throw,
OWN_THROW kept out of the human-landing rows, Stop / Fault / mode change
while THROWING, the miss and the result line, and that the next CATCH after a
Throw back installs fresh. The per-Throw CATCH's end is FORCED (`_retire`,
with the executor's ``human_caught`` set by hand) as in
``test_skill_node_human_catch.py``.
"""
from __future__ import annotations

import math
import os
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from jugglebot_interfaces.srv import InstallSegment

from jugglebot import ball_possession
from jugglebot import skill_node as sn
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills import schedule as sc
from tests.ros.test_skill_node import _freshen, _goal, _response, _status
from tests.ros.test_skill_node_human_catch import (_catches, _event, _hc_node,
                                                   _lines, _phase,
                                                   _rest_to_rest, _texts,
                                                   _tick, _tick_until)

_SEATED = ball_possession.EVIDENCE_SEATED
_EMPTY = ball_possession.EVIDENCE_EMPTY
_UNKNOWN = ball_possession.EVIDENCE_UNKNOWN
_KIND_MAG = InstallSegment.Request.KIND_MAGAZINE
#: a lob landing at W (-50, 0) whose Fit, run back to z 1100, starts about
#: (342, 226) mm: about 450 mm from W at bearing 30 deg, inside every bound
_LOB_VEL = (-450.0, -260.0, -4580.0)


def _origin(vel):
    return xc.lob_origin_xy(xc.LobFit((-50.0, 0.0, 830.0), vel), 1100.0)


def _lob_from(dist_mm, bearing_deg=30.0):
    """The landing velocity of a lob landing at W whose origin at z 1100 is
    ``dist_mm`` from W at ``bearing_deg``."""
    vz = -4580.0
    g = 9810.0
    s = (vz - math.sqrt(vz * vz + 2.0 * g * (830.0 - 1100.0))) / g
    a = math.radians(bearing_deg)
    return (dist_mm * math.cos(a) / s, dist_mm * math.sin(a) / s, vz)
#: the MAGAZINE reply: release 1.138 s after the origin, record 2.0 s long,
#: so the record ends 0.862 s after the release
_MAG_T0, _MAG_EVENT, _MAG_DUR = 100.0, 101.138, 2.0


class _KindClient:
    """`trajectory/install_segment` with one reply per request kind (the
    MAGAZINE's carries a release and a record length); ``mag_reply`` may be
    replaced by a test, ``on_mag`` runs before the MAGAZINE is answered."""

    def __init__(self):
        self.calls = []
        self.default = _response()
        self.mag_reply = _response(t0_mono=_MAG_T0, t_event_mono=_MAG_EVENT,
                                   duration_s=_MAG_DUR)
        self.on_mag = None
        #: the MAGAZINE's future never answers (`_wait_future` -> None, i.e.
        #: SERVICE_TIMEOUT; see `_unanswered`)
        self.mag_timeout = False
        #: `wait_for_service` reports the service missing (SERVICE_UNAVAILABLE)
        self.unavailable = False

    def wait_for_service(self, timeout_sec=None):
        return not self.unavailable

    def call_async(self, request):
        from tests.ros.test_skill_node import MockFuture
        self.calls.append(request)
        resp = self.default
        if int(request.kind) == _KIND_MAG:
            if self.on_mag is not None:
                self.on_mag()
            resp = self.mag_reply
        fut = MockFuture()
        fut.set_result(resp)
        if int(request.kind) == _KIND_MAG and self.mag_timeout:
            fut.hx_timeout = True
        return fut


def _unanswered(node):
    """`_wait_future` returns None (no answer within the wait) for a future
    the client marked, without the 2 s of real waiting."""
    orig = node._wait_future

    def wf(fut, *a, **kw):
        return None if getattr(fut, 'hx_timeout', False) else orig(fut, *a,
                                                                   **kw)
    node._wait_future = wf


def _mags(client):
    return [c for c in client.calls if int(c.kind) == _KIND_MAG]


def _hx_node(tmp_path, **params):
    node, _c, clock, cup = _hc_node()
    client = _KindClient()
    node._install_cli = client
    node._params.update(params)
    root = patch.object(sn, '_REPO_ROOT', str(tmp_path))
    root.start()
    node._hx_root_patch = root
    return node, client, clock, cup


@pytest.fixture(autouse=True)
def _stop_root_patches():
    yield
    patch.stopall()


def _start(node, clock):
    resp = node._start_pattern(_goal('human_exchange'))
    assert resp.success is True, resp.message
    _rest_to_rest(node, clock)
    assert _phase(node) == hcp.WAITING
    return resp


def _catch(node, clock, *, caught=True, vel=_LOB_VEL, track=7, lead=0.60):
    """Claim a lob, plan its CATCH and force its retire with the verdict
    ``caught`` (the executor's ``human_caught``); the Ball is then HOLDING."""
    n0 = node._goal_human_claimed
    _event(node, clock, lead=lead, vel=vel, track=track)
    _tick(node, clock, clock.t + 0.005)
    assert _phase(node) == hcp.CATCHING
    assert node._goal_human_claimed == n0 + 1
    e = node._executor
    land = float(e.schedule.skills[0].landing_prior.t_land_abs_s)
    e.human_caught = 1 if caught else 0
    e.end_code = ''
    e.attempt_ended = False
    e._pending_catches = []
    e._pending_outcomes = []
    e._fault_settle_until_s = None
    _tick(node, clock, clock.t + 0.025)
    assert node._executor is not e
    assert _phase(node) == hcp.HOLDING
    return land


def _seat(node, cup):
    """The Cup reads SEATED (the debounced cup the policy watches) and the
    launch ladder's own read of the Hand telemetry agrees."""
    cup[0] = _SEATED
    _freshen(node, seated=True, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)


def _throw_installed(node, client, clock, cup, land):
    """From HOLDING: SEATED past the Dwell and the CATCH record's end -> the
    MAGAZINE install; returns its request."""
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    mags = _mags(client)
    assert len(mags) == 1, [str(t) for t in _texts(node.get_logger())]
    assert _phase(node) == hcp.THROWING
    return mags[0]


# -- accept --------------------------------------------------------------------

@pytest.mark.parametrize('params,words', [
    ({'human_catch_tilt_deg': 6.0}, 'human_catch_tilt_deg is 6'),
    ({'human_catch_adaptive_tilt': True}, 'human_catch_adaptive_tilt is true'),
    ({'human_exchange_mean_n': 0}, 'human_exchange_* parameter is bad'),
])
def test_accept_refuses_tilt_adaptive_and_a_bad_parameter_before_motion(
        tmp_path, params, words):
    node, client, _clock, _cup = _hx_node(tmp_path, **params)
    resp = node._start_pattern(_goal('human_exchange'))
    assert resp.success is False
    assert 'human_exchange refused' in resp.message and words in resp.message
    assert client.calls == [] and node._reload_ctx is None


def test_accept_opens_on_a_rest_and_prints_the_goal_line(tmp_path):
    node, client, clock, _cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    ctx = node._reload_ctx
    assert ctx.label == 'human_exchange' and ctx.kind == 'human_catch'
    x = ctx.policy.exchange
    assert x == xc.ExchangeConfig()             # the parameter defaults
    goal = [t for t in _texts(log) if t.startswith('HUMAN-EXCHANGE-GOAL')]
    assert len(goal) == 1
    for words in ('(550, 300, 1100) mm', '671 mm from the wait Site',
                  'bearing 27 deg', 'release Tilt 10.5 deg', 'flight 0.831 s',
                  'arrival 3.87 m/s', 'Apex 1.00 m', 'Catch-to-release about',
                  'Level only'):
        assert words in goal[0], (words, goal[0])
    assert len(client.calls) == 1               # the opening REST only


def test_human_catch_goal_has_no_exchange():
    node, _client, clock, _cup = _hc_node()
    resp = node._start_pattern(_goal('human_catch'))
    assert resp.success is True, resp.message
    assert node._reload_ctx.policy.exchange is None
    assert node._reload_ctx.label == 'human_catch'


# -- one full cycle -------------------------------------------------------------

def test_one_full_cycle_catch_dwell_throw_record_end_waiting(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    texts = _texts(log)
    o = _origin(_LOB_VEL)
    assert any(t.startswith('HUMAN-EXCHANGE-ORIGIN') and 'origin (%.0f, %.0f)'
               % (o[0], o[1]) in t for t in texts), texts
    req = _throw_installed(node, client, clock, cup, land)
    ctx = node._reload_ctx
    pt = ctx.hx.throw.point_mm
    assert np.allclose(pt, (o[0], o[1], 1100.0), atol=1e-6)
    assert list(req.target_mm) == pytest.approx(list(pt))
    w = ctx.policy.wait_xy_mm
    assert list(req.site_mm) == pytest.approx([w[0], w[1],
                                               sn.RELEASE_CUP_Z_MM])
    assert list(req.rest_site_mm) == pytest.approx([w[0], w[1],
                                                    sn.REST_CUP_Z_MM])
    # installed from rest: the CATCH record (touch-down + REST_TAIL_S) has
    # ended before the MAGAZINE's origin (install + LEAD_S)
    t_install = ctx.hx.t_rel - xc.SHORTEST_RELEASE_LEAD_S
    assert (t_install + sn.LEAD_S
            >= land + sn.sk_seg.REST_TAIL_S + sn.REST_FRESH_MARGIN_S - 1e-9)
    assert req.t_event_s == pytest.approx(ctx.hx.t_rel)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-THROW to the Partner point')
               for t in texts)
    assert any(t.startswith('HUMAN-EXCHANGE-THROW installed') for t in texts)
    # THROWING: no executor, nothing else installed until the record ends
    n = len(client.calls)
    t_end = ctx.hx.t_end
    assert t_end == pytest.approx(ctx.hx.t_rel + (_MAG_DUR - (_MAG_EVENT
                                                              - _MAG_T0)))
    _tick_until(node, clock, t_end - 0.01)
    assert len(client.calls) == n and _phase(node) == hcp.THROWING
    assert node._executor is None
    cup[0] = _EMPTY
    _tick_until(node, clock, t_end + sn._HX_END_MARGIN_S - 0.01)
    assert _phase(node) == hcp.THROWING
    # owner 2026-12-12: the record ended at rest, Level, at W with the Hand
    # at REST -> WAITING on the tick after the fresh-origin margin, with NO
    # RETURN REST installed (nothing sent, no executor)
    _tick_until(node, clock, t_end + sn._HX_END_MARGIN_S + 0.03)
    assert _phase(node) == hcp.WAITING
    assert node._executor is None and len(client.calls) == n
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-THROWN') and 'no RETURN REST' in t
               for t in texts), texts
    assert not any(t.startswith('HUMAN-CATCH-RETURNING') for t in texts)
    assert node._goal_hx.thrown == 1 and ctx.policy.thrown == 1
    assert node._reload_ctx is ctx


@pytest.mark.parametrize('hand_rev,why', [
    (sn.REST_HAND_REV + 0.2, 'the Hand is at'),
    (None, 'the Hand telemetry is stale'),
])
def test_a_throw_back_not_ending_at_rest_keeps_the_padded_return_rest(
        tmp_path, hand_rev, why):
    """The skip needs the Hand MEASURED at REST (within the firmware's 0.05
    rev lane-resume tolerance): a Hand away from REST, or no fresh
    telemetry, keeps today's RETURN REST, sized by `_opening_rest_period`."""
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    hx = node._reload_ctx.hx
    cup[0] = _EMPTY
    if hand_rev is None:
        node._hand_telemetry_mono = 0.0
        node._opening_rest_period = lambda: (sc.FLOOR_LIFT_S, '')
    else:
        _freshen(node, seated=False, pos_meas=hand_rev, pos_cmd=hand_rev)
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 0.03)
    assert _phase(node) == hcp.RETURNING
    rest = node._executor.schedule.skills[0]
    assert rest.kind == 'REST'
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-THROWN') and 'returning' in t
               and why in t for t in texts), texts
    if hand_rev is not None:      # stale telemetry ends the goal on its own
        _rest_to_rest(node, clock)
        assert _phase(node) == hcp.WAITING


def test_the_last_throw_backs_miss_is_scored_before_the_goal_ends(tmp_path):
    """WAITING now begins before the Ball reaches the Partner point: with the
    goal's count done, the end waits for the miss (`t_score`)."""
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    resp = node._start_pattern(_goal('human_exchange', num_cycles=1))
    assert resp.success is True, resp.message
    _rest_to_rest(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    hx = node._reload_ctx.hx
    cup[0] = _EMPTY
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 0.03)
    assert hx.t_end + sn._HX_END_MARGIN_S + 0.03 < hx.t_score
    assert node._reload_ctx is not None and not hx.scored
    _tick_until(node, clock, hx.t_score + 0.1)
    assert hx.scored
    assert any(t.startswith('HUMAN-EXCHANGE-MISS') for t in _texts(log))
    assert node._goal_hx.misses == [None]


def test_the_next_catch_after_a_throw_back_installs_fresh(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    cup[0] = _EMPTY
    _tick_until(node, clock, node._reload_ctx.hx.t_end
                + sn._HX_END_MARGIN_S + 0.03)
    assert _phase(node) == hcp.WAITING and node._executor is None
    # the partner's next lob comes after the OWN_THROW window (release + the
    # own Ball's flight to the floor + tail): inside it, a new key is the
    # robot's own Ball (`exchange.own_throw_window_end_s`)
    _tick_until(node, clock, node._reload_ctx.policy._own_window[1] + 0.01)
    n_c = len(_catches(client))
    land2 = _catch(node, clock, track=8)
    assert len(_catches(client)) == n_c + 1
    ctx = node._reload_ctx
    assert ctx.hx_try is False                  # the new Ball's own try
    assert ctx.hx_record_end_s == pytest.approx(land2 + sn.sk_seg.REST_TAIL_S)
    _seat(node, cup)
    _tick_until(node, clock, land2 + 0.40)
    assert len(_mags(client)) == 2 and _phase(node) == hcp.THROWING


# -- no Throw: the Ball is held, or it left -------------------------------------

def test_empty_during_the_dwell_returns_and_never_throws(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    _catch(node, clock)
    cup[0] = _EMPTY
    _tick_until(node, clock, clock.t + 0.5)
    assert _mags(client) == []
    assert _phase(node) in (hcp.RETURNING, hcp.WAITING)
    assert node._goal_hx.not_thrown['EMPTY_BEFORE_THE_THROW'] == 1


def test_unknown_never_throws_and_holds(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    _catch(node, clock)
    cup[0] = _UNKNOWN
    _tick_until(node, clock, clock.t + 2.0)
    assert _mags(client) == [] and _phase(node) == hcp.HOLDING


def test_a_not_confirmed_catch_is_never_thrown(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    _catch(node, clock, caught=False)
    _seat(node, cup)
    _tick_until(node, clock, clock.t + 2.0)
    assert _mags(client) == [] and _phase(node) == hcp.HOLDING
    cup[0] = _EMPTY
    _tick_until(node, clock, clock.t + 0.5)
    assert node._goal_hx.not_thrown['NOT_CONFIRMED'] == 1


def test_a_point_beyond_the_reach_limit_is_thrown_at_the_limit_and_counted(
        tmp_path):
    """FEAT-83 (owner 2026-12-13): the owner lobs from 750.5 mm, the mean of
    one origin is beyond 700: the Throw goes to the point at 700 mm on the
    same bearing, one CLAMPED line, no refusal, counted on the result line."""
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock, vel=_lob_from(750.5))
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    assert len(_mags(client)) == 1
    texts = _texts(log)
    assert not [t for t in texts if 'THROW-REFUSED' in t]
    clamp = [t for t in texts if t.startswith('HUMAN-EXCHANGE-POINT-CLAMPED')]
    assert len(clamp) == 1 and 'aiming 700 mm along the same bearing' in clamp[0]
    thr = node._reload_ctx.hx.throw
    w = np.asarray(node._reload_ctx.policy.wait_xy_mm, dtype=float)
    assert math.hypot(thr.point_mm[0] - w[0],
                      thr.point_mm[1] - w[1]) == pytest.approx(700.0, abs=1e-3)
    assert thr.requested_mm is not None
    assert node._goal_hx.clamped == 1 and node._goal_hx.thrown == 1
    assert not node._goal_hx.not_thrown
    assert '1 of them clamped to the reach limit' in node._hx_result_text(1)


def test_the_miss_of_a_clamped_throw_is_scored_against_the_clamped_aim(
        tmp_path):
    """FEAT-83: a flight that crosses the CLAMPED aim point 20 / -10 mm off
    scores (20, -10) (about 50 mm from the unclamped Partner point), and the
    logged miss line names the clamp."""
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock, vel=_lob_from(750.5))
    _throw_installed(node, client, clock, cup, land)
    hx = node._reload_ctx.hx
    thr = hx.throw
    assert thr.requested_mm is not None
    v0 = sn.sk_mag.takeoff_velocity(thr.release_site_mm, thr.point_mm,
                                    thr.flight_s)
    g = np.array([0.0, 0.0, -9810.0])
    off = np.array([20.0, -10.0, 0.0])
    for k in range(1, 100):
        t = hx.t_rel + 0.01 * k
        if t > hx.t_rel + thr.flight_s + 0.2:
            break
        s = t - hx.t_rel
        p = (np.asarray(thr.release_site_mm) + v0 * s + 0.5 * g * s * s
             + off * s / thr.flight_s)
        node._on_magazine_balls(_balls_msg([(5, t, p)]))
    cup[0] = _EMPTY
    _tick_until(node, clock, hx.t_score + 0.05)
    miss = [t for t in _texts(log) if t.startswith('HUMAN-EXCHANGE-MISS')]
    assert len(miss) == 1 and 'clamped aim point' in miss[0], miss
    dx, dy = node._goal_hx.misses[0]
    assert dx == pytest.approx(20.0, abs=1.5)
    assert dy == pytest.approx(-10.0, abs=1.5)


@pytest.mark.parametrize('code', ['MAGAZINE_TILT', 'HAND_LIMIT_C2',
                                  'REJECTED_THROW_ENVELOPE'])
def test_an_install_refused_with_a_hold_code_holds_the_ball(tmp_path, code):
    node, client, clock, cup = _hx_node(tmp_path)
    client.mag_reply = _response(accepted=False, code=code, message='no')
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    assert len(_mags(client)) == 1 and _phase(node) == hcp.HOLDING
    assert node._reload_ctx is not None
    assert any(t.startswith('HUMAN-EXCHANGE-THROW-REFUSED %s' % code)
               for t in _texts(log))
    _tick_until(node, clock, clock.t + 1.0)
    assert len(_mags(client)) == 1              # no retry


def test_an_install_refused_with_any_other_code_ends_the_attempt_ball_held(
        tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    client.mag_reply = _response(accepted=False, code='GUARD_LATCHED',
                                 message='latched')
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    assert node._reload_ctx is None
    assert node._goal_end_code == 'GUARD_LATCHED'
    assert any('HUMAN-EXCHANGE-ENDED GUARD_LATCHED' in t for t in _texts(log))
    n = len(client.calls)
    _tick_until(node, clock, clock.t + 0.5)
    assert len(client.calls) == n


def test_a_ball_launch_ladder_code_holds_a_machine_code_ends(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    land = _catch(node, clock)
    cup[0] = _SEATED                         # the policy's debounced cup
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)       # the ladder's read: NO ball
    _tick_until(node, clock, land + 0.40)
    assert _mags(client) == [] and _phase(node) == hcp.HOLDING
    assert node._goal_hx.not_thrown[ex.REJECTED_NO_BALL] == 1
    # a machine-unfit code ends the Attempt, Ball held, nothing sent
    node2, client2, clock2, cup2 = _hx_node(tmp_path)
    _start(node2, clock2)
    land2 = _catch(node2, clock2)
    with patch.object(sn, 'precondition_refusals',
                      return_value=['REJECTED_MOCAP_STALE']):
        _seat(node2, cup2)
        _tick_until(node2, clock2, land2 + 0.40)
    assert _mags(client2) == [] and node2._reload_ctx is None
    assert node2._goal_end_code == 'REJECTED_MOCAP_STALE'


# -- OWN_THROW and the human-landing rows ----------------------------------------

def _files(root):
    out = {}
    for d, _dirs, names in os.walk(str(root)):
        for n in names:
            p = os.path.join(d, n)
            with open(p, 'rb') as f:
                out[p] = f.read()
    return out


def test_own_throw_is_declined_forgotten_and_writes_nothing(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    ctx = node._reload_ctx
    learn = ctx.learn
    assert learn is not None and learn.recording
    before = _files(tmp_path)
    # the robot's own Ball, first seen after the release, landing near the
    # Partner point; two revisions
    clock.t = ctx.hx.t_rel + 0.15
    _event(node, clock, lead=0.5, x=340.0, y=225.0, track=99, rev=0,
           vel=(500.0, 300.0, -4000.0))
    _event(node, clock, lead=0.45, x=340.0, y=225.0, track=99, rev=1,
           vel=(500.0, 300.0, -4000.0))
    assert ctx.policy.is_own_throw((99, 0))
    assert (99, 0) not in learn.recorder
    assert ctx.plan_due is None and _phase(node) == hcp.THROWING
    assert any('HUMAN-CATCH-DECLINED id 99 seq 0' in t
               and 'rule identity (I-HX-OWN-1)' in t
               and 'at the Cup' in t and 'declined for good' in t
               for t in _texts(log))
    # I-HX-OWN-1: the result line names the rule that declined it
    assert node._goal_hx.own == {hcp.OWN_RULE_IDENTITY: 1}
    assert node._hx_result_text(caught=1).endswith(
        '; own Balls declined: identity 1')
    # its truth: no row, no worker job
    from jugglebot_interfaces.msg import HumanThrowTruth
    m = HumanThrowTruth()
    m.track_id, m.flight_seq = 99, 0
    m.crossing.x, m.crossing.y, m.crossing.z = 340.0, 225.0, 830.0
    node._on_human_truth(m)
    assert node._hc_learn_pool is None
    # finish the cycle: the Memory file and the human-landing rows are as
    # they were (nothing under the runtime root changed)
    cup[0] = _EMPTY
    _tick_until(node, clock, ctx.hx.t_end + sn._HX_END_MARGIN_S + 0.03)
    assert _phase(node) == hcp.WAITING
    assert _files(tmp_path) == before


# -- the miss and the result line ------------------------------------------------

def _balls_msg(samples):
    from jugglebot_interfaces.msg import BallState, BallStateArray
    msg = BallStateArray()
    for bid, t, p in samples:
        b = BallState()
        b.id = bid
        b.header.stamp.sec = int(math.floor(t))
        b.header.stamp.nanosec = int(round((t - math.floor(t)) * 1e9))
        b.position.x, b.position.y, b.position.z = (float(v) for v in p)
        msg.balls.append(b)
    return msg


def test_the_miss_is_measured_at_the_partner_point_and_reported(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    hx = node._reload_ctx.hx
    thr = hx.throw
    v0 = sn.sk_mag.takeoff_velocity(thr.release_site_mm, thr.point_mm,
                                    thr.flight_s)
    g = np.array([0.0, 0.0, -9810.0])
    off = np.array([20.0, -10.0, 0.0])          # a 22 mm miss, on purpose
    for k in range(1, 100):
        t = hx.t_rel + 0.01 * k
        if t > hx.t_rel + thr.flight_s + 0.2:
            break
        s = t - hx.t_rel
        p = (np.asarray(thr.release_site_mm) + v0 * s + 0.5 * g * s * s
             + off * s / thr.flight_s)
        node._on_magazine_balls(_balls_msg([(5, t, p)]))
    cup[0] = _EMPTY
    _tick_until(node, clock, hx.t_score + 0.05)
    miss = [t for t in _texts(log) if t.startswith('HUMAN-EXCHANGE-MISS')]
    assert len(miss) == 1, miss
    dx, dy = node._goal_hx.misses[0]
    assert dx == pytest.approx(20.0, abs=1.5)
    assert dy == pytest.approx(-10.0, abs=1.5)
    text = node._hx_result_text(caught=1)
    assert text.startswith('1 thrown back (miss at the Partner point p50 22 '
                           '/ max 22 mm over 1 seen flight), 0 not thrown')


def test_an_unseen_flight_is_not_measured_and_books_no_drop(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    cup[0] = _EMPTY
    _tick_until(node, clock, node._reload_ctx.hx.t_score + 0.05)
    assert any(t.startswith('HUMAN-EXCHANGE-MISS not measured')
               and 'NO_TRACK' in t for t in _texts(log))
    assert node._goal_hx.misses == [None]
    assert node._goal_reports == [] and node._goal_missed_catches == 0
    node._goal_hx.not_thrown[xc.POINT_TOO_FAR] += 2
    text = node._hx_result_text(caught=3)
    assert text == ('1 thrown back (miss not measured: the Tracker saw no '
                    'flight), 2 not thrown (EXCHANGE_POINT_TOO_FAR 2)')
    node._goal_hx.clamped = 1
    assert node._hx_result_text(caught=3).startswith(
        '1 thrown back (miss not measured: the Tracker saw no flight), '
        '1 of them clamped to the reach limit, 2 not thrown')


# -- Stop, Fault and mode change while THROWING ----------------------------------

def _throwing(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    hold = MagicMock()
    node._maybe_hold_pending_event = hold
    return node, client, clock, cup, hold


def test_a_stop_while_throwing_holds_the_pending_release(tmp_path):
    node, client, clock, cup, hold = _throwing(tmp_path)
    log = _lines(node)
    resp = node._stop_attempt()
    assert 'stopped while THROWING' in resp.message
    hold.assert_called_once_with('STOPPED')
    assert node._reload_ctx is None and node._goal_end_code == 'STOPPED'
    n = len(client.calls)
    _tick_until(node, clock, clock.t + 3.0)
    assert len(client.calls) == n and node._executor is None
    assert any('stopped while THROWING' in t for t in _texts(log))


@pytest.mark.parametrize('mode,code', [('ERROR', ex.ABORTED_FAULT),
                                       ('STANDBY', ex.ABORTED_MODE_CHANGED)])
def test_a_fault_or_mode_change_while_throwing_ends_and_holds(tmp_path, mode,
                                                              code):
    node, client, clock, cup, hold = _throwing(tmp_path)
    node._on_traj_status(_status(gravity_correction_loaded=True, mode=mode))
    _tick(node, clock, clock.t + 0.025)
    assert node._reload_ctx is None and node._goal_end_code == code
    hold.assert_called_once_with(code)
    n = len(client.calls)
    _tick_until(node, clock, clock.t + 3.0)
    assert len(client.calls) == n


def test_a_guard_latch_while_throwing_ends_aborted_fault(tmp_path):
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
    node, client, clock, cup, hold = _throwing(tmp_path)
    node._on_link_status(DiagnosticStatus(
        values=[KeyValue(key='fault_state', value='ODRIVE_FATAL')]))
    _tick(node, clock, clock.t + 0.025)
    assert node._goal_end_code == ex.ABORTED_FAULT
    hold.assert_called_once_with(ex.ABORTED_FAULT)


def test_a_stop_during_the_install_holds_the_accepted_throw(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    land = _catch(node, clock)
    hold = MagicMock()
    node._maybe_hold_pending_event = hold
    stopped = []

    def stop():
        with patch.object(sn, '_STOP_LOCK_WAIT_S', 0.01):
            stopped.append(node._stop_attempt())
    client.on_mag = stop
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    assert len(_mags(client)) == 1 and stopped
    assert node._reload_ctx is None
    assert ('STOPPED',) in [c.args for c in hold.call_args_list]


# -- an install whose outcome the node does not know (audit 2026-12-12) ---------

def _hold_client():
    from std_srvs.srv import Trigger
    from tests.ros.test_skill_node import _RecordingClient
    resp = Trigger.Response()
    resp.success = True
    resp.message = 'holding at current pose'
    return _RecordingClient(response=resp)


def _make_unknown(node, client, outcome):
    if outcome == 'SERVICE_TIMEOUT':
        client.mag_timeout = True
    elif outcome == 'SERVICE_UNAVAILABLE':
        client.unavailable = True
    else:
        def boom():
            raise RuntimeError('the transport raised after sending')
        client.on_mag = boom


@pytest.mark.parametrize('outcome', ['SERVICE_TIMEOUT', 'SERVICE_UNAVAILABLE',
                                     sn.HX_INSTALL_ERROR])
def test_an_unknown_install_outcome_holds_a_release_still_ahead(tmp_path,
                                                                outcome):
    """Audit 2026-12-12 finding 2: an install the node got no answer for may
    still stream; its requested release is armed as the pending event and the
    Attempt's end holds it with ``trajectory/hold`` (no executor is live in
    THROWING, so `_stop_with_rest` declines): the Platform holds its pose
    and no further Hand frame is sent, so the stroke never runs."""
    node, client, clock, cup = _hx_node(tmp_path)
    _unanswered(node)
    hold = _hold_client()
    node._hold_cli = hold
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _make_unknown(node, client, outcome)
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    assert node._reload_ctx is None
    assert node._goal_end_code == outcome
    assert len(hold.calls) == 1                 # trajectory/hold, once
    assert node._pending_event_mono == 0.0      # consumed by the hold
    texts = _texts(log)
    assert any('install outcome unknown (%s)' % outcome in t for t in texts)
    assert any('hold installed' in t for t in texts), texts
    n = len(client.calls)
    _tick_until(node, clock, clock.t + 1.0)
    assert len(client.calls) == n and len(hold.calls) == 1


def test_an_unknown_install_whose_release_is_past_is_not_held(tmp_path):
    """The real SERVICE_TIMEOUT case at the default lead: the 2.0 s wait
    outlasts the 1.25 s lead, so the requested release is already past when
    the end runs (here: the wire clock jumps 2.1 s when the MAGAZINE is
    sent, the real wait).  No hold: a hold after the release would only
    U-turn the Platform out of the Throw's rest tail."""
    import time as _time
    node, client, clock, cup = _hx_node(tmp_path)
    _unanswered(node)
    hold = _hold_client()
    node._hold_cli = hold
    _start(node, clock)
    land = _catch(node, clock)
    client.mag_timeout = True
    real = _time.perf_counter

    def waited():
        patch.object(sn.time, 'perf_counter',
                     lambda: real() + sn._SERVICE_WAIT_S + 0.1).start()
    client.on_mag = waited
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    assert node._goal_end_code == 'SERVICE_TIMEOUT'
    assert hold.calls == []


def test_a_stop_during_an_unanswered_install_holds_its_release(tmp_path):
    node, client, clock, cup = _hx_node(tmp_path)
    _unanswered(node)
    _start(node, clock)
    land = _catch(node, clock)
    hold = MagicMock()
    node._maybe_hold_pending_event = hold
    stopped = []

    def stop():
        with patch.object(sn, '_STOP_LOCK_WAIT_S', 0.01):
            stopped.append(node._stop_attempt())
    client.on_mag = stop
    client.mag_timeout = True
    _seat(node, cup)
    _tick_until(node, clock, land + 0.40)
    assert len(_mags(client)) == 1 and stopped
    assert node._reload_ctx is None
    assert ('STOPPED',) in [c.args for c in hold.call_args_list]
    assert node._pending_event_mono > 0.0       # armed for that hold


# -- the release on the ROS clock (2026-12-12, first flight) ----------------------

def test_the_release_is_mapped_with_both_clocks_read_after_the_install(
        tmp_path):
    """`_hx_install` maps the wire's release (perf_counter) onto ROS time
    with BOTH clocks read after the blocking install returned, as the
    `magazine` Pattern does. Here the install blocks 50 ms (the ROS clock
    moves on meanwhile) and trajectory_node plans the release 1.20 s after
    its own receipt, i.e. 1.25 s after the tick: the release is the tick +
    1.25 s, not + 1.20 s (the old mapping used the tick's pre-install time,
    putting the release, the record end, the miss window and the OWN_THROW
    window ~50 ms early)."""
    import time as _time
    node, client, clock, cup = _hx_node(tmp_path)
    _start(node, clock)
    land = _catch(node, clock)
    seen = {}

    def blocking_install():
        seen['tick'] = clock.t
        clock.t += 0.050
        pc = _time.perf_counter()
        client.mag_reply = _response(t0_mono=pc - 0.2, t_event_mono=pc + 1.20,
                                     duration_s=2.0)
    client.on_mag = blocking_install
    _throw_installed(node, client, clock, cup, land)
    hx = node._reload_ctx.hx
    assert hx.t_rel == pytest.approx(seen['tick'] + 1.25, abs=5e-3)
    assert hx.t_end == pytest.approx(hx.t_rel + 2.0 - 1.4, abs=1e-9)
    win = node._reload_ctx.policy._own_window
    assert win[1] == pytest.approx(xc.own_throw_window_end_s(
        hx.t_rel, sn.RELEASE_CUP_Z_MM, hx.throw.apex_m, 0.3), abs=1e-9)


# -- the miss scores the real flight, not a phantom (2026-12-12) -------------------

def _phantom_and_real(node, hx, own: bool, clock):
    """`/balls` as on 2026-12-12 line 1089: id 4 the seated Ball seen in the
    PRE carry then coasted and frozen (MORE samples than the flight), id 5
    the real flight (a 22 mm miss, first seen 0.12 s after the release at
    the Cup's top). ``own``: id 5 was declined OWN_THROW."""
    thr = hx.throw
    v0 = sn.sk_mag.takeoff_velocity(thr.release_site_mm, thr.point_mm,
                                    thr.flight_s)
    g = np.array([0.0, 0.0, -9810.0])
    off = np.array([20.0, -10.0, 0.0])
    if own:
        clock.t = hx.t_rel + 0.15
        _event(node, clock, lead=0.6, x=340.0, y=225.0, track=5, rev=0,
               vel=(500.0, 300.0, -4000.0))
        assert node._reload_ctx.policy.is_own_throw((5, 0))
    rel = np.asarray(thr.release_site_mm, dtype=float)
    for k in range(-30, 400):
        t = hx.t_rel + 0.004 * k
        if t > hx.t_score - 0.01:
            break
        rows = []
        s = t - hx.t_rel
        if s < 0.0:
            ph = rel + np.array([-15.0, -6.0, -100.0 + 300.0 * (s + 0.12)])
        else:
            ph = rel + np.array([-15.0, -6.0, 0.0])
            ph[2] = max(ph[2] - 1653.0 * s - 4905.0 * s * s, -1.0)
        rows.append((4, t, ph))
        if 0.12 <= s <= thr.flight_s + 0.1 and k % 2 == 0:
            p = rel + v0 * s + 0.5 * g * s * s + off * s / thr.flight_s
            rows.append((5, t, p))
        node._on_magazine_balls(_balls_msg(rows))


@pytest.mark.parametrize('own', [True, False], ids=['own_id', 'plausible'])
def test_the_miss_scores_the_real_flight_not_a_phantom(tmp_path, own):
    node, client, clock, cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    land = _catch(node, clock)
    _throw_installed(node, client, clock, cup, land)
    hx = node._reload_ctx.hx
    _phantom_and_real(node, hx, own, clock)
    assert len(hx.samples[4]) > len(hx.samples[5])
    cup[0] = _EMPTY
    _tick_until(node, clock, hx.t_score + 0.05)
    miss = [t for t in _texts(log) if t.startswith('HUMAN-EXCHANGE-MISS')]
    assert len(miss) == 1, miss
    assert ('OWN_THROW track id 5' if own else 'plausible flight id 5') \
        in miss[0], miss[0]
    dx, dy = node._goal_hx.misses[0]
    assert dx == pytest.approx(20.0, abs=2.0)
    assert dy == pytest.approx(-10.0, abs=2.0)
