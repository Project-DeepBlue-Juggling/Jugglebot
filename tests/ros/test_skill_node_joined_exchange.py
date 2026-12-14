"""The JOINED ``human_exchange`` Throw in skill_node (I-EXCH-2, stage 2).

With ``human_exchange_joined`` on, a claimed lob's Level Catch carries the
Throw back to the Partner point as ONE Segment (the Columns fold, per-request
0.40 s SETTLE tail). What this file pins is the NODE wiring
(I-EXCH-4, 2026-12-13: `_hc_plan` + `_jx_prepare` -> the executor installs
the plain Catch -> `_jx_upgrade_service` -> `_jx_on_retire` -> `_hc_service`'s
JOINED branch): the lob's plain Catch is swapped in and installed exactly as
in stand-still mode, and the joined Segment is then spliced onto it by ONE
install that is its own verdict (``require_margin``; no ``check_only``
solve); the accepted upgrade announces the carried release to the Tracker
(BUG-214 by construction, and the announcement agrees with I-HX-OWN-1's
identity rule); every refusal (margin, a planner limit, the wire) leaves the
streaming plain Catch untouched with one ``HUMAN-EXCHANGE-JOINED-REFUSED``
line, and the lob takes the stand-still Throw back; a caught Ball is thrown and a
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
from jugglebot.motion.skills import nominate as nom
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
                                     t_event_mono=100.6, splice_k=6,
                                     t_release_mono=101.3, duration_s=1.6,
                                     margin=0.30)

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


def _plain_installs(client):
    return [c for c in client.calls
            if not bool(getattr(c, 'check_only', False))
            and int(c.kind) == int(sn.InstallSegment.Request.KIND_CATCH)
            and float(c.t_release_s) == 0.0]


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
    for words in ('Dwell (Catch-to-release) %.2f s'
                  % xc.ExchangeConfig().joined_dwell_s, 'SETTLE tail 0.40 s',
                  'Partner point seed (550, 300, 1100) mm',
                  'a missed Catch strokes empty', 'falls back'):
        assert words in lines[0], (words, lines[0])


def test_the_plain_catch_installs_first_then_the_upgrade_splices_onto_it(
        tmp_path):
    """I-EXCH-4: the claim swaps in the PLAIN Catch exactly as stand-still
    mode (HUMAN-CATCH-PLANNED, same tick, nothing in front of it); once its
    install is accepted, ONE install of the joined CATCH (require_margin, no
    check_only) splices onto it, and that reply is the verdict."""
    node, client, clock, cup = _jnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    assert any(t.startswith('HUMAN-CATCH-PLANNED') for t in _texts(log))
    req = _installed(node, client, clock)
    assert not _checks(client)                    # one solve: no check
    plain = _plain_installs(client)
    assert len(plain) == 1
    assert client.calls.index(plain[0]) < client.calls.index(req)
    assert req.require_margin and req.rest_tail_s_set
    assert req.rest_tail_s == pytest.approx(0.40)
    assert not plain[0].require_margin
    # the plain and the joined CATCH aim the SAME Landing
    assert req.t_event_s == pytest.approx(plain[0].t_event_s)
    assert list(req.site_mm) == pytest.approx(list(plain[0].site_mm))
    assert _phase(node) == hcp.JOINED
    ctx = node._reload_ctx
    hx = ctx.hx
    sk = node._executor.schedule.skills[0]
    assert sk.point_throw is not None
    t_land = float(sk.landing_prior.t_land_abs_s)
    assert hx.t_rel == pytest.approx(t_land + xc.ExchangeConfig().joined_dwell_s)
    assert hx.t_end == pytest.approx(hx.t_rel + 0.40)
    planned = [t for t in _texts(log)
               if t.startswith('HUMAN-EXCHANGE-JOINED-PLANNED')]
    assert len(planned) == 1
    for words in ('Dwell (Catch-to-release) %.2f s'
                  % xc.ExchangeConfig().joined_dwell_s, 'tail 0.40 s',
                  'margin 0.300', 'release Tilt', 'Partner point (',
                  'upgrade of the streaming plain Catch spliced at knot 6',
                  'at the check', 'at the install'):
        assert words in planned[0], (words, planned[0])
    # BUG-214 by construction: the carried release is announced, to the
    # frozen Partner point
    assert len(node.announced) == 1
    t_ann, site, target, flight = node.announced[0]
    assert t_ann == pytest.approx(hx.t_rel)
    assert list(target) == pytest.approx(list(hx.throw.point_mm))
    assert flight == pytest.approx(hx.throw.flight_s)
    assert site[2] == pytest.approx(sn.RELEASE_CUP_Z_MM)
    assert node._goal_human_claimed == 1
    # the upgrade is not a re-aim
    assert sn.SkillNode._hc_reaim_counts(node._executor) == (0, 0)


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
    (dict(accepted=False, code=ex.MARGIN, margin=-0.05,
          message='margin -0.050' + sn.adm.BINDING_TAG
          + 'hand acc 4810.6 > 4500 rev/s^2]'),
     xc.JOINED_MARGIN, 'binding hand acc 4810.6 > 4500 rev/s^2'),
    (dict(accepted=False, code='HAND_LIMIT_ACC', margin=float('nan'),
          message='hand' + sn.adm.BINDING_TAG + 'hand acc 4605.9]'),
     xc.JOINED_PLAN, 'refused HAND_LIMIT_ACC'),
    (dict(accepted=False, code='SPLICE_TOO_LATE', margin=float('nan'),
          message='late'), xc.JOINED_PLAN, 'refused SPLICE_TOO_LATE'),
])
def test_a_refused_upgrade_leaves_the_plain_catch_and_falls_back(
        tmp_path, reply, code, words):
    """I-EXCH-4: a refused upgrade changes nothing that streams: the SAME
    executor keeps the plain skill and its one accepted install, nothing is
    re-planned, the refusal line names the code, the binding quantity and
    the lead at the check and at the install, and on a CAUGHT verdict the
    lob takes the stand-still MAGAZINE Throw back (HOLDING)."""
    node, client, clock, _cup = _jnode(tmp_path)
    client.catch_reply = _response(**reply)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    e = node._executor
    _installed(node, client, clock)               # the one try, refused
    lines = [t for t in _texts(log)
             if t.startswith('HUMAN-EXCHANGE-JOINED-REFUSED')]
    assert len(lines) == 1, _texts(log)
    for w in (code, words, 'falling back to the stand-still Throw back',
              'lead', 'at the check', 'at the install',
              'the plain Catch streams on unchanged'):
        assert w in lines[0], (w, lines[0])
    assert _phase(node) == hcp.CATCHING
    assert node._executor is e
    assert e.schedule.skills[0].point_throw is None
    assert len(e.results) == 1 and e.results[0][2].accepted
    assert not e.upgrade_rows
    assert len(_plain_installs(client)) == 1      # never re-planned
    assert len(_joined_installs(client)) == 1
    for _ in range(4):                            # and never asked again
        _tick(node, clock, clock.t + 0.025)
    assert len(_joined_installs(client)) == 1 and not _checks(client)
    assert node._executor is e
    assert e.schedule.skills[0].point_throw is None
    assert node._goal_human_claimed == 1
    assert node._goal_hx.joined_fallbacks[code] == 1
    assert node._reload_ctx.policy._own_window is None
    _retire(node, clock, caught=True)
    assert _phase(node) == hcp.HOLDING            # the stand-still path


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
    _installed(node, client, clock)
    texts = _texts(log)
    assert not any(xc.POINT_TOO_FAR in t for t in texts
                   if t.startswith('HUMAN-EXCHANGE-JOINED-REFUSED')), texts
    assert any('short of the Partner point' in t for t in texts), texts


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


def test_an_error_in_the_upgrade_leaves_the_plain_catch_streaming(
        tmp_path, monkeypatch):
    node, client, clock, _cup = _jnode(tmp_path)

    def boom(*_a, **_k):
        raise RuntimeError('boom-upgrade')
    log = _lines(node)
    # The goal-accept nomination (`nominate._CACHE`, per PROCESS) walks
    # `upgrade_live_catch` unless an earlier test in this process already
    # cached the config: patched before `_start`, the first test in a worker
    # was refused "nomination failed: RuntimeError: boom-upgrade" and a later
    # one passed. Clear the cache (nothing is cached for this goal) and patch
    # only AFTER the accept, so the outcome never depends on test order.
    nom.clear_cache()
    _start(node, clock)
    monkeypatch.setattr(ex.SkillExecutor, 'upgrade_live_catch', boom)
    _claim(node, clock)
    e = node._executor
    for _ in range(4):
        _tick(node, clock, clock.t + 0.025)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-REFUSED')
               and 'UPGRADE_ERROR' in t for t in texts), texts
    assert _phase(node) == hcp.CATCHING and node._executor is e
    assert len(_plain_installs(client)) == 1
    assert not _joined_installs(client)


def test_an_error_after_the_upgrade_ends_the_attempt_not_stuck_in_joined(
        tmp_path, monkeypatch):
    """An unexpected error in the bookkeeping after an ACCEPTED upgrade (the
    joined Segment streams) fails closed: the executor ends the Attempt on
    HC_PLAN_ERROR (its pending release held by the tick's ended-attempt
    path), and the retire ends the goal rather than leaving it JOINED."""
    node, client, clock, _cup = _jnode(tmp_path)

    def boom(*_a, **_k):
        raise TypeError('boom-log')
    monkeypatch.setattr(node, '_hx_release_tilt_deg', boom)
    log = _lines(node)
    _start(node, clock)
    _claim(node, clock)
    e = node._executor
    _installed(node, client, clock)
    texts = _texts(log)
    assert any(t.startswith('HUMAN-EXCHANGE-JOINED-ERROR')
               and 'TypeError: boom-log' in t for t in texts), texts
    assert e.attempt_ended and e.end_code == sn.HC_PLAN_ERROR
    assert len(_joined_installs(client)) == 1      # nothing planned after it
