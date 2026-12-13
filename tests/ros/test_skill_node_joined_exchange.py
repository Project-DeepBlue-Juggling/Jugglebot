"""The JOINED ``human_exchange`` Throw in skill_node (I-EXCH-2, stage 2).

With ``human_exchange_joined`` on, a claimed lob's Level Catch carries the
Throw back to the Partner point as ONE Segment (the Columns fold, per-request
0.40 s SETTLE tail). What this file pins is the NODE wiring
(`_jx_prepare` -> `_jx_check_and_install` -> the executor -> `_jx_on_retire`
-> `_hc_service`'s JOINED branch): the whole Segment is checked through the
P3a checker (``check_only``) BEFORE anything is swapped in; an admissible
plan installs the joined CATCH, whose install announces the carried release
to the Tracker (BUG-214 by construction, and the announcement agrees with
I-HX-OWN-1's identity rule); every refusal (margin, not evaluated, an install
refused with nothing moved) falls back FOR THAT LOB to the plain Catch with
one ``HUMAN-EXCHANGE-JOINED-REFUSED`` line; a caught Ball is thrown and a
missed one strokes empty, and nothing is planned until the joined record has
ended at rest at W. The parameter-off path is the flown one: the existing
``test_skill_node_human_exchange.py`` runs unchanged against it, and the
first test here pins that no check is ever sent with the parameter off.
"""
from __future__ import annotations

import pytest

from jugglebot import skill_node as sn
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills import segments as sg
from tests.ros.test_skill_node import _freshen, _goal, _response
from tests.ros.test_skill_node_human_catch import (_event, _lines, _phase,
                                                   _texts, _tick, _tick_until)
from tests.ros.test_skill_node_human_exchange import (_LOB_VEL, _KindClient,
                                                      _hx_node, _lob_from,
                                                      _start,
                                                      _stop_root_patches)

assert _stop_root_patches        # the autouse fixture, re-exported here

#: an emitter built with the fields confirms the lever box, then the tail
_TAIL = sg.lever_honoured_suffix() + sg.tail_honoured_suffix(0.40)


class _JoinedClient(_KindClient):
    """`_KindClient` that answers a ``check_only`` request with
    ``check_reply`` and an install of a CATCH carrying a release with
    ``catch_reply`` (``None`` = the default reply)."""

    def __init__(self):
        super().__init__()
        self.check_reply = _response(
            message=ex.CHECK_OK_PREFIX + 'margin 0.300' + _TAIL, margin=0.30)
        self.catch_reply = _response(message='ok' + _TAIL, t0_mono=100.0,
                                     t_event_mono=100.6,
                                     t_release_mono=101.3, duration_s=1.6)

    def call_async(self, request):
        from tests.ros.test_skill_node import MockFuture
        if bool(getattr(request, 'check_only', False)):
            self.calls.append(request)
            fut = MockFuture()
            fut.set_result(self.check_reply)
            return fut
        if (int(request.kind) == int(sn.InstallSegment.Request.KIND_CATCH)
                and float(request.t_release_s) > 0.0
                and self.catch_reply is not None):
            self.calls.append(request)
            fut = MockFuture()
            fut.set_result(self.catch_reply)
            return fut
        return super().call_async(request)


def _jnode(tmp_path, **params):
    node, _c, clock, cup = _hx_node(tmp_path, human_exchange_joined=True,
                                    **params)
    client = _JoinedClient()
    node._install_cli = client
    # `_maybe_announce` publishes through the ROS clock the mock lacks; it is
    # pinned for a CATCH carrying then_throw in test_skill_node.py. Here the
    # CALL is what matters: the joined install reaches it with the carried
    # release (`_release_physics` of the joined terminal).
    node.announced = []

    def _announce(kind, terminal, result, t_release_mono, *, ball_id):
        phys = sn.SkillNode._release_physics(kind, terminal)
        if result.accepted and phys is not None:
            node.announced.append(phys)
    node._maybe_announce = _announce
    return node, client, clock, cup


def _checks(client):
    return [c for c in client.calls if bool(getattr(c, 'check_only', False))]


def _joined_installs(client):
    return [c for c in client.calls
            if not bool(getattr(c, 'check_only', False))
            and int(c.kind) == int(sn.InstallSegment.Request.KIND_CATCH)
            and float(c.t_release_s) > 0.0]


def _claim(node, clock, lead=0.62, vel=_LOB_VEL):
    _event(node, clock, lead=lead, vel=vel, track=7)
    _tick(node, clock, clock.t + 0.005)


def _installed(node, client, clock):
    """Tick until the joined executor has installed its CATCH."""
    for _ in range(20):
        if _joined_installs(client):
            return _joined_installs(client)[-1]
        _tick(node, clock, clock.t + 0.025)
    raise AssertionError([str(t) for t in _texts(node.get_logger())])


def _retire(node, clock, *, code='', caught=True):
    e = node._executor
    e.human_caught = 1 if caught else 0
    e.end_code = code
    e.attempt_ended = False
    e._pending_catches = []
    e._pending_outcomes = []
    e._fault_settle_until_s = None
    _tick(node, clock, clock.t + 0.025)
    assert node._executor is not e


def test_joined_off_sends_no_check_and_plans_the_plain_catch(tmp_path):
    node, client, clock, _cup = _hx_node(tmp_path)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    assert _phase(node) == hcp.CATCHING
    assert not [c for c in client.calls if getattr(c, 'check_only', False)]
    sk = node._executor.schedule.skills[0]
    assert sk.point_throw is None
    assert not any('JOINED' in t for t in _texts(log))


def test_the_goal_line_names_the_dwell_tail_and_the_seed(tmp_path):
    node, _client, clock, _cup = _jnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    lines = [t for t in _texts(log)
             if t.startswith('HUMAN-EXCHANGE-JOINED mode on')]
    assert len(lines) == 1
    for words in ('Dwell (Catch-to-release) 0.70 s', 'SETTLE tail 0.40 s',
                  'Partner point seed (550, 300, 1100) mm',
                  'a missed Catch strokes empty', 'falls back'):
        assert words in lines[0], (words, lines[0])


def test_an_admissible_joined_plan_is_checked_then_installed_and_announced(
        tmp_path):
    node, client, clock, cup = _jnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    checks = _checks(client)
    assert len(checks) == 1                   # ONE check, before the swap
    chk = checks[0]
    assert int(chk.kind) == int(sn.InstallSegment.Request.KIND_CATCH)
    assert chk.t_release_s > 0.0 and chk.rest_tail_s_set
    assert chk.rest_tail_s == pytest.approx(0.40)
    assert _phase(node) == hcp.JOINED
    ctx = node._reload_ctx
    hx = ctx.hx
    sk = node._executor.schedule.skills[0]
    t_land = float(sk.landing_prior.t_land_abs_s)
    assert hx.t_rel == pytest.approx(t_land + 0.70)
    assert hx.t_end == pytest.approx(hx.t_rel + 0.40)
    planned = [t for t in _texts(log)
               if t.startswith('HUMAN-EXCHANGE-JOINED-PLANNED')]
    assert len(planned) == 1
    for words in ('Dwell (Catch-to-release) 0.70 s', 'tail 0.40 s',
                  'margin 0.300', 'release Tilt', 'Partner point ('):
        assert words in planned[0], (words, planned[0])
    req = _installed(node, client, clock)
    # the install carries exactly what was checked
    assert req.t_release_s == pytest.approx(chk.t_release_s)
    assert list(req.target_mm) == pytest.approx(list(chk.target_mm))
    assert list(req.site_mm) == pytest.approx(list(chk.site_mm))
    # BUG-214 by construction: the carried release is announced, to the
    # frozen Partner point
    assert len(node.announced) == 1
    t_ann, site, target, flight = node.announced[0]
    assert t_ann == pytest.approx(hx.t_rel)
    assert list(target) == pytest.approx(list(hx.throw.point_mm))
    assert flight == pytest.approx(hx.throw.flight_s)
    assert site[2] == pytest.approx(sn.RELEASE_CUP_Z_MM)
    assert node._goal_human_claimed == 1


def test_the_announced_throw_is_declined_by_the_identity_rule(tmp_path):
    """The announcement's physics (`_release_physics` of the joined
    terminal: the caught xy at the release height, the frozen Partner point,
    the flight) flown forward give the Fit the Tracker would publish for the
    robot's own Ball; `exchange.flight_origin` on it says CUP: I-HX-OWN-1
    and the announcement agree, so the robot never plans a Catch on its own
    Throw."""
    node, client, clock, _cup = _jnode(tmp_path)
    _start(node, clock)
    _claim(node, clock)
    _installed(node, client, clock)
    t_rel, site, target, flight = node.announced[0]
    v0 = sn.ballistics_bc.launch_velocity(site, target, flight)
    lv = sn.ballistics_bc.arrival_velocity(v0, flight)
    x = node._reload_ctx.policy.exchange
    org = xc.flight_origin(target, lv, t_rel + flight, t_rel + 0.05,
                           x.own_origin_margin_mm, x.own_floor_z_mm,
                           node._reload_ctx.policy.workspace_half_mm)
    assert org.robot and org.kind == xc.ORIGIN_CUP, org


def test_a_caught_ball_is_thrown_and_waiting_follows_the_record_end(tmp_path):
    node, client, clock, cup = _jnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    _installed(node, client, clock)
    hx = node._reload_ctx.hx
    _retire(node, clock, caught=True)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-RESULT')
               and 'CAUGHT and thrown' in t for t in texts), texts
    # nothing is planned or installed until the record has ended at W
    n = len(client.calls)
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S - 0.01)
    assert _phase(node) == hcp.JOINED and len(client.calls) == n
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 0.03)
    assert _phase(node) == hcp.WAITING and len(client.calls) == n
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-DONE') and 'no RETURN '
               'REST' in t for t in _texts(log))
    t = node._goal_hx
    assert (t.joined, t.joined_caught, t.empty_strokes, t.thrown) == (1, 1,
                                                                      0, 1)
    assert 'joined: 1 Segments flown, 1 caught and thrown, 0 empty' in (
        node._hx_result_text(1))


def test_a_missed_catch_strokes_empty_and_the_goal_carries_on(tmp_path):
    node, client, clock, cup = _jnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    _installed(node, client, clock)
    hx = node._reload_ctx.hx
    _retire(node, clock, code='MISSED_CATCH', caught=False)
    assert any('MISSED (MISSED_CATCH): the Hand stroked empty' in t
               for t in _texts(log))
    assert hx.scored                       # no Ball flew: no miss booked
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 0.03)
    assert _phase(node) == hcp.WAITING and node._reload_ctx is not None
    assert node._goal_hx.empty_strokes == 1
    assert node._reload_ctx.policy.empty_strokes == 1


def _rest_installs(client):
    return [c for c in client.calls
            if not bool(getattr(c, 'check_only', False))
            and int(c.kind) == int(sn.InstallSegment.Request.KIND_REST)]


def test_waiting_begins_at_the_tail_end_with_no_return_rest_install(tmp_path):
    """BUG-222 (2026-12-13): the joined Segment's last Knot has the Hand at
    REST (`tests/motion/test_joined_exchange.py` pins it at every cell), so
    with the Hand measured there the goal is WAITING one tick after the
    record end plus the fresh-origin margin -- release + 0.40 s tail +
    0.05 s -- and NO REST is installed between the joined Throw and the
    next lob, caught or stroked empty."""
    for code, caught in (('', True), ('MISSED_CATCH', False)):
        node, client, clock, cup = _jnode(tmp_path)
        _start(node, clock)
        _claim(node, clock)
        _installed(node, client, clock)
        hx = node._reload_ctx.hx
        assert hx.t_end - hx.t_rel == pytest.approx(0.40)
        _retire(node, clock, code=code, caught=caught)
        n_rest = len(_rest_installs(client))
        _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
                 pos_cmd=sn.REST_HAND_REV)
        _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 0.03)
        assert _phase(node) == hcp.WAITING, code
        assert len(_rest_installs(client)) == n_rest, code
        assert clock.t - hx.t_rel <= 0.40 + sn._HX_END_MARGIN_S + 0.03 + 1e-9


def test_a_hand_off_rest_at_the_tail_end_still_runs_the_return_rest(tmp_path):
    """The ready test is unchanged: a Hand measured beyond
    `_HX_READY_HAND_TOL_REV` from REST at the record end (the lane-resume
    bound) sends the goal through the RETURN REST, as before."""
    node, client, clock, cup = _jnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    _installed(node, client, clock)
    hx = node._reload_ctx.hx
    _retire(node, clock, caught=True)
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV + 0.06,
             pos_cmd=sn.REST_HAND_REV + 0.06)
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 0.03)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-DONE') and 'returning'
               in t and 'from REST' in t for t in texts), texts
    assert _phase(node) != hcp.WAITING
    assert any(t.startswith('HUMAN-CATCH-RETURNING') for t in texts), texts


def test_a_stop_during_the_joined_tail_ends_the_goal_and_sends_nothing(
        tmp_path):
    """A Stop while the joined Segment's tail still streams ends the goal
    STOPPED: no WAITING, no RETURN REST, nothing installed after it."""
    node, client, clock, cup = _jnode(tmp_path)
    _start(node, clock)
    _claim(node, clock)
    _installed(node, client, clock)
    hx = node._reload_ctx.hx
    _retire(node, clock, caught=True)
    node._stop_attempt()
    assert node._reload_ctx is None and node._goal_end_code == 'STOPPED'
    n = len(client.calls)
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 1.0)
    assert len(client.calls) == n and node._executor is None


@pytest.mark.parametrize('reply,code,words', [
    (dict(margin=-0.05, message=ex.CHECK_OK_PREFIX + 'x' + _TAIL),
     xc.JOINED_MARGIN, 'margin -0.050'),
    (dict(accepted=False, code='LIMIT_JERK', margin=float('nan'),
          message='jerk'), xc.JOINED_PLAN, 'refused LIMIT_JERK'),
    (dict(accepted=False, code='SOLVER_UNAVAILABLE', margin=float('nan'),
          message='down'), xc.JOINED_UNCHECKED,
     'the check was not evaluated: SOLVER_UNAVAILABLE'),
])
def test_a_refused_check_falls_back_to_the_plain_catch_for_that_lob(
        tmp_path, reply, code, words):
    node, client, clock, _cup = _jnode(tmp_path)
    client.check_reply = _response(**reply)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    lines = [t for t in _texts(log)
             if t.startswith('HUMAN-EXCHANGE-JOINED-REFUSED')]
    assert len(lines) == 1, _texts(log)
    assert code in lines[0] and words in lines[0], lines[0]
    assert 'falling back to the stand-still Throw back' in lines[0]
    # the plain Catch of the SAME lob, swapped in on the same tick
    assert _phase(node) == hcp.CATCHING
    assert node._executor.schedule.skills[0].point_throw is None
    assert any(t.startswith('HUMAN-CATCH-PLANNED') for t in _texts(log))
    assert node._goal_human_claimed == 1
    assert node._goal_hx.joined_fallbacks[code] == 1


def test_a_stand_beyond_reach_is_thrown_toward_and_checked(tmp_path):
    """Owner 2026-12-13 (supersedes the claim-time POINT_TOO_FAR of
    2026-12-11 for the joined Throw): a stand beyond the 700 mm far bound
    is thrown TOWARD, never refused; the aim is capped at 550 mm from the
    release xy and the far bound is checked on the aim, so the claim sends
    the whole-Segment check."""
    node, client, clock, _cup = _jnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    # the claim records THIS lob's origin first: 850 mm out, past 700 mm
    _claim(node, clock, vel=_lob_from(850.0))
    assert _checks(client)
    texts = _texts(log)
    assert not any(xc.POINT_TOO_FAR in t for t in texts
                   if t.startswith('HUMAN-EXCHANGE-JOINED-REFUSED')), texts
    assert any('short of the Partner point' in t for t in texts), texts


def test_an_install_refused_with_nothing_moved_plans_the_plain_catch(
        tmp_path):
    node, client, clock, _cup = _jnode(tmp_path)
    client.catch_reply = _response(accepted=False, code='LIMIT_JERK',
                                   message='jerk')
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    _installed(node, client, clock)       # the joined install, refused
    client.catch_reply = None
    e = node._executor
    if e.schedule.skills[0].point_throw is not None:
        # the executor did not end on the refusal by itself: force its end
        e.end_code = 'LIMIT_JERK'
        e.attempt_ended = True       # as an executor ended by a refusal
        e._pending_catches = []
        e._pending_outcomes = []
        e._fault_settle_until_s = None
        _tick(node, clock, clock.t + 0.025)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-REFUSED')
               and 'LIMIT_JERK' in t for t in texts), texts
    assert _phase(node) == hcp.CATCHING
    assert node._executor.schedule.skills[0].point_throw is None
    assert len(_joined_installs(client)) == 1     # one joined try, refused
    assert node._goal_human_claimed == 1          # never counted twice
    assert node._reload_ctx.policy._own_window is None


def test_a_tail_outside_the_range_is_refused_at_accept(tmp_path):
    node, client, _clock, _cup = _jnode(
        tmp_path, human_exchange_joined_rest_tail_s=0.2)
    resp = node._start_pattern(_goal('human_exchange'))
    assert resp.success is False
    assert 'human_exchange_joined_rest_tail_s is 0.2' in resp.message
    assert client.calls == [] and node._reload_ctx is None


@pytest.mark.parametrize('data,words', [
    ('human_catch,joined=1', 'joined only for human_exchange'),
    ('human_exchange,tail_s=0.4', 'add joined=1'),
])
def test_nominate_refuses_joined_keys_out_of_place(tmp_path, data, words):
    node, _client, _clock, _cup = _jnode(tmp_path)
    node._params['human_exchange_joined'] = False
    req = sn.SimpleNamespace(data=data)
    resp = node._svc_nominate(req, sn.SimpleNamespace(success=None,
                                                      message=''))
    assert resp.success is False and words in resp.message, resp.message


def test_nominate_joined_lists_every_cell_with_tilt_and_margin(tmp_path):
    """``human_exchange,joined=1,dwell_s=0.70``: the 9-cell Catch box walked
    at the live Sitting limits, one line per cell with its Catch-to-release,
    release Tilt and margin; nothing moves."""
    node, client, _clock, _cup = _jnode(tmp_path)
    node._params['human_exchange_joined'] = False
    req = sn.SimpleNamespace(data='human_exchange,joined=1,dwell_s=0.70')
    resp = node._svc_nominate(req, sn.SimpleNamespace(success=None,
                                                      message=''))
    cells = [ln for ln in resp.message.split('\n')
             if ln.startswith(('OK joined', 'REFUSED joined'))]
    assert len(cells) == 9, resp.message
    for ln in cells:
        assert 'Catch-to-release (Dwell) 0.70 s' in ln and 'release Tilt' \
            in ln and 'margin' in ln, ln
    assert client.calls == []


# ── audit fixes (2026-12-13): stale re-aim announcement, stuck JOINED ────

def test_a_re_aimed_joined_catch_re_announces_and_replaces_the_stale_latch():
    """The joined CATCH rebuilds its release Site from the re-aimed Landing
    while the release instant stays frozen: the announcement's dedup key
    carries the Site (1 mm), so a re-aim re-announces, and the unresolved
    latch of the first announcement is replaced (the Tracker mints a track
    per announcement; `match_announced_track` takes the nearest throw_time).
    An identical re-send stays silent; Columns (no joined hx) keeps the
    release-instant key."""
    from types import SimpleNamespace

    from jugglebot.motion.skills.segments import CatchTerminal, ThrowAfterCatch
    from tests.ros.test_skill_node import _node_with_client

    def terminal(x):
        then = ThrowAfterCatch(t_release_s=101.0, site_mm=[x, 0.0, 860.0],
                               target_mm=[10.0, -5.0, 830.0], flight_s=0.6)
        return CatchTerminal(landing_mm=[x, 0.0, 830.0],
                             landing_vel_mm_s=[0.0, 0.0, -2500.0],
                             t_land_s=100.0, rest_site_mm=[0.0, 0.0, 750.0],
                             then_throw=then)

    node, _c = _node_with_client(response=_response(t_release_mono=50.0))
    node._reload_ctx = SimpleNamespace(hx=SimpleNamespace(joined=True))
    pub = node._announce_pub.published
    node._installer('CATCH', terminal(0.0), 99.0, ball_id=0)
    assert len(pub) == 1
    node._installer('CATCH', terminal(0.0), 99.5, ball_id=0)
    assert len(pub) == 1                                  # identical: silent
    node._installer('CATCH', terminal(40.0), 99.6, ball_id=0)   # re-aim
    assert len(pub) == 2
    assert pub[1].initial_position.x == pytest.approx(40.0)
    assert len(node._correlation[0]) == 1                 # stale latch gone
    node._installer('CATCH', terminal(40.0), 99.7, ball_id=0)
    assert len(pub) == 2

    # Columns (no joined hx): the release-instant key alone, as before
    col, _c2 = _node_with_client(response=_response(t_release_mono=50.0))
    col._installer('CATCH', terminal(0.0), 99.0, ball_id=0)
    col._installer('CATCH', terminal(40.0), 99.6, ball_id=0)
    assert len(col._announce_pub.published) == 1


def test_an_error_in_the_joined_plan_falls_back_to_the_plain_catch(
        tmp_path, monkeypatch):
    node, client, clock, _cup = _jnode(tmp_path)

    real = node._build_hc_executor

    def boom(sched, *a, **k):
        # only the joined plan (its CATCH carries a point_throw) fails
        if any(getattr(sk, 'point_throw', None) is not None
               for sk in sched.skills):
            raise RuntimeError('boom-build')
        return real(sched, *a, **k)
    monkeypatch.setattr(node, '_build_hc_executor', boom)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-ERROR')
               and 'RuntimeError: boom-build' in t for t in texts), texts
    assert _phase(node) != hcp.JOINED
    assert not _joined_installs(client)


def test_an_error_after_the_swap_ends_the_goal_not_stuck_in_joined(
        tmp_path, monkeypatch):
    node, client, clock, _cup = _jnode(tmp_path)

    def boom(*_a, **_k):
        raise TypeError('boom-log')
    monkeypatch.setattr(node, '_hx_release_tilt_deg', boom)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-ERROR')
               and 'TypeError: boom-log' in t for t in texts), texts
    # never JOINED without an executor; nothing installed; no second plan
    # (the goal closed: no ctx, no executor)
    ctx = node._reload_ctx
    assert ctx is None or ctx.policy.phase != hcp.JOINED
    assert node._executor is None
    assert not _joined_installs(client)
