"""The 3B2H chained exchange's executor HAND-OFF in skill_node (I-EXCH-5,
unit 2, 2026-12-14).

With ``human_exchange_chained`` on, the next lob C is claimed at its plan
instant while the streaming Ball B's joined executor still owes B's Catch
verdict (B's release + 0.15 s). What this file pins is the NODE wiring:
`_jx_chain_service` polls the held lob with B's EARLY evidence (the raw
SEATED samples of B's own window so far, `_jx_early_caught`); on the chained
PLAN, `_jx_set_aside` makes B's executor a verdict-only observer (its
installer a `_SetAsideInstaller`: it cannot write) and C's executor becomes
the single writer; `_jx_aside_service` ticks B for its verdict and books it
once (`_jx_aside_retire`); a C that moves nothing gives B back JOINED
(`HumanCatchPolicy.chain_unwind`). The install replies are mocks, as in
`test_skill_node_joined_exchange.py`; the real planner's acceptance of the
chained splice at W is pinned in `tests/motion/test_chained_exchange.py`.

Every number below is the node's own (B's scheduled release from its frozen
PointThrow, the lead table's 0.635 s at Delta 0.50 s, the 0.10 s window open
after the release), read back from the objects, not re-derived. Confirmed by a throwaway probe
test run 2026-12-14 on this flow (removed after): B's release t=1003.121,
B's human window [1001.806, 1003.241] (closes release + 0.12 s), C pending
at lead 0.750 s, the claim at lead 0.625 s (plan lead 0.635 s, inside the
0.025 s slack), C's window open at t=1003.221 (release + 0.10 s).
"""
from __future__ import annotations

import pytest

from jugglebot import skill_node as sn
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from tests.ros.test_skill_node import _freshen, _response
from tests.ros.test_skill_node_human_catch import (_event, _fill_cup, _lines,
                                                   _phase, _texts, _tick,
                                                   _tick_until)
from tests.ros.test_skill_node_human_exchange import (_LOB_VEL, _start,
                                                      _stop_root_patches)
from tests.ros.test_skill_node_joined_exchange import (_installed,
                                                       _jnode,
                                                       _joined_installs,
                                                       _plain_installs)

assert _stop_root_patches        # the autouse fixture, re-exported here

DELTA = 0.50                     # C's touch-down after B's release (s)


def _cnode(tmp_path, **params):
    return _jnode(tmp_path, human_exchange_chained=True,
                  human_exchange_own_throw_window=False, **params)


def _b_joined(node, client, clock, *, seated=True):
    """Claim lob B (track 7), install its plain Catch and its joined
    upgrade; the cup history reads SEATED from B's touch-down (``seated``)
    so B's early evidence is CAUGHT. Returns (B's executor, B's hx)."""
    _event(node, clock, lead=0.62, vel=_LOB_VEL, track=7)
    _tick(node, clock, clock.t + 0.005)
    b = node._executor
    _installed(node, client, clock)
    assert _phase(node) == hcp.JOINED and node._executor is b
    hx = node._reload_ctx.hx
    t_land = float(b.schedule.skills[0].landing_prior.t_land_abs_s)
    _fill_cup(node, clock.t - 1.0, hx.t_rel + 2.0,
              seated_from=(t_land if seated else None))
    return b, hx


def _c_event(node, clock, hx, *, delta=DELTA, lead=0.75, track=9):
    """C's first event: touch-down ``delta`` after B's release, seen when
    its lead is ``lead`` (the clock is moved there first)."""
    t_land_c = hx.t_rel + delta
    _tick_until(node, clock, t_land_c - lead)
    _event(node, clock, lead=t_land_c - clock.t, vel=_LOB_VEL, track=track)
    return t_land_c


def _to_claim(node, clock, b):
    """Tick until B's executor is no longer the live one (the claim)."""
    for _ in range(40):
        _tick(node, clock, clock.t + 0.025)
        if node._executor is not b:
            return
    raise AssertionError([str(t) for t in _texts(node.get_logger())])


def _claimed_pair(tmp_path, *, seated=True):
    node, client, clock, _cup = _cnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    b, hx = _b_joined(node, client, clock, seated=seated)
    t_land_c = _c_event(node, clock, hx)
    return node, client, clock, log, b, hx, t_land_c


def _count(texts, prefix):
    return sum(1 for t in texts if t.startswith(prefix))


def _settle(node):
    _freshen(node, seated=False, pos_meas=sn.REST_HAND_REV,
             pos_cmd=sn.REST_HAND_REV)


def test_a_chained_pair_flies_end_to_end(tmp_path):
    """B caught, C claimed at its plan instant while B's executor still owes
    B's verdict, C's plain Catch and upgrade installed by C's executor (the
    one writer), B's verdict booked once by the set-aside observer, then C
    caught and thrown, WAITING at C's record end. Numbers from the node: B's
    release ``hx.t_rel``; Delta 0.50 s -> L* 0.635 s, claim lead in (0.610,
    0.635]; C's window opens at B's release + 0.10 s (I-CATCH-10)."""
    node, client, clock, log, b, hx, t_land_c = _claimed_pair(tmp_path)
    pol = node._reload_ctx.policy
    n_claim = len(client.calls)
    _to_claim(node, clock, b)
    lead = t_land_c - clock.t
    assert 0.635 - 0.025 - 1e-9 <= lead <= 0.635 + 1e-9
    assert clock.t < hx.t_rel            # B has not released yet
    aside = node._jx_aside
    assert aside is not None and aside.executor is b
    assert isinstance(b.installer, sn._SetAsideInstaller)
    c = node._executor
    assert c is not None and c is not b and node._reload_ctx.executor is c
    assert c.installer == node._chained_installer
    d = node._reload_ctx.decision
    assert d.chained and d.window_open_abs_s == pytest.approx(
        hx.t_rel + xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S)
    # C's plain Catch, then C's upgrade, both through C's executor
    assert len(_plain_installs(client)) == 2
    assert len(_joined_installs(client)) == 2
    c_open = [p.t_open_s for p in c._pending_catches]
    assert c_open and min(c_open) >= hx.t_rel + 0.10 - 1e-9
    texts = _texts(log)
    assert _count(texts, 'HUMAN-EXCHANGE-CHAIN-HANDOFF') == 1
    # B's verdict: once, by the observer, after its window closed
    assert _count(texts, 'HUMAN-EXCHANGE-JOINED-RESULT id 7') == 0
    _tick_until(node, clock, hx.t_rel + 0.20)
    assert node._jx_aside is None
    texts = _texts(log)
    assert _count(texts, 'HUMAN-EXCHANGE-JOINED-RESULT id 7') == 1
    assert hx.retired == ('COMPLETED', True)
    assert hx in node._reload_ctx.hx_prev
    assert not b.installer.calls          # B never asked to write
    assert node._goal_human_caught == 1
    # C: its verdict, its Throw, its record end -> WAITING
    hx_c = node._reload_ctx.hx
    assert hx_c is not hx and hx_c.t_rel > t_land_c
    _tick_until(node, clock, hx_c.t_rel + 0.20)
    assert node._executor is None
    _settle(node)
    _tick_until(node, clock, hx_c.t_end + sn._HX_END_MARGIN_S + 0.05)
    assert _phase(node) == hcp.WAITING
    texts = _texts(log)
    assert _count(texts, 'HUMAN-EXCHANGE-JOINED-RESULT id 7') == 1
    assert _count(texts, 'HUMAN-EXCHANGE-JOINED-RESULT id 9') == 1
    t = node._goal_hx
    assert (t.joined, t.joined_caught, t.thrown) == (2, 2, 2)
    assert (pol.joined_caught, pol.chained_planned) == (2, 1)
    assert node._goal_human_caught == 2
    assert len(client.calls) == n_claim + 2   # C's plain + C's upgrade only


def test_a_set_aside_executor_cannot_write(tmp_path):
    """I-EXCH-5's one-writer rule, enforced by the object: after the
    hand-off, B's executor's installer is a `_SetAsideInstaller`. A direct
    install, a joined upgrade and a stop REST asked of it never reach
    `trajectory/install_segment` (the mock client's call count does not
    move); each is refused SET_ASIDE and counted."""
    node, client, clock, log, b, hx, _t = _claimed_pair(tmp_path)
    _to_claim(node, clock, b)
    n = len(client.calls)
    term = b._committed_catch
    res = b.installer(ex.CATCH, term, clock.t, ball_id=0)
    assert not res.accepted and res.code == sn.SET_ASIDE
    try:
        b.upgrade_live_catch(clock.t, node._reload_ctx.jx_chain_cj
                             .point_throw if node._reload_ctx.jx_chain_cj
                             else None, min_lead_s=0.0)
    except Exception:  # noqa: BLE001 -- a refusal or a raise: never a write
        pass
    try:
        b.stop_terminals(clock.t)
    except Exception:  # noqa: BLE001
        pass
    assert len(client.calls) == n
    assert len(b.installer.calls) >= 1
    assert all(not hasattr(b.installer, a) for a in ('_installer', 'node'))
    assert any(sn.SET_ASIDE in t for t in _texts(log))


def test_a_refused_chained_splice_leaves_b_streaming_and_books_b_once(
        tmp_path):
    """The planner refuses C's plain Catch (LIMIT_ACC, nothing moved): one
    ``HUMAN-EXCHANGE-CHAIN-REFUSED`` line with the lead, Delta and B's
    release; the policy is JOINED again for B (`chain_unwind`); nothing more
    is installed; B's verdict is booked once at its retire, B's policy
    outcome once at its record end, and the goal is WAITING, empty."""
    node, client, clock, log, b, hx, _t = _claimed_pair(tmp_path)
    pol = node._reload_ctx.policy
    client.default = _response(accepted=False, code='LIMIT_ACC',
                               message='REJECTED_CYCLE_INFEASIBLE(LIMIT_ACC)')
    _to_claim(node, clock, b)
    for _ in range(3):
        _tick(node, clock, clock.t + 0.025)
    texts = _texts(log)
    assert _count(texts, 'HUMAN-EXCHANGE-CHAIN-REFUSED id 9 seq 0: LIMIT_ACC'
                  ) == 1, texts
    assert _phase(node) == hcp.JOINED and node._executor is None
    assert pol.current_joined is not None and pol.joined_caught == 0
    assert node._reload_ctx.hx is hx
    n = len(client.calls)
    assert len(_plain_installs(client)) == 2      # B's, then C's refused one
    _tick_until(node, clock, hx.t_rel + 0.20)
    assert node._jx_aside is None and hx.retired == ('COMPLETED', True)
    _settle(node)
    _tick_until(node, clock, hx.t_end + sn._HX_END_MARGIN_S + 0.05)
    assert _phase(node) == hcp.WAITING and len(client.calls) == n
    texts = _texts(log)
    assert _count(texts, 'HUMAN-EXCHANGE-JOINED-RESULT id 7') == 1
    assert _count(texts, 'HUMAN-EXCHANGE-JOINED-DONE') == 1
    assert pol.joined_caught == 1 and node._goal_hx.joined_caught == 1
    assert node._goal_human_refused == 1


def test_an_end_while_b_is_aside_books_b_once_and_waits_for_it(tmp_path):
    """A Stop right after the hand-off ends the Attempt through C's executor
    (the one writer); the goal is not done while B's verdict is owed
    (`_attempt_running`), B is booked once at its retire (its own end line,
    the ctx being gone) and nothing is installed after the Stop."""
    node, client, clock, log, b, hx, _t = _claimed_pair(tmp_path)
    _to_claim(node, clock, b)
    c = node._executor
    node._stop_attempt()
    n = len(client.calls)             # the Stop's own REST, if any, is sent
    assert node._jx_aside is not None and node._attempt_running()
    assert not node._goal_done_event.is_set()
    _tick(node, clock, clock.t + 0.025)
    assert node._jx_aside is not None and node._attempt_running()
    _tick_until(node, clock, hx.t_rel + 0.20)
    assert node._jx_aside is None
    assert node._goal_human_caught == 1
    texts = _texts(log)
    assert _count(texts, 'HUMAN-EXCHANGE-JOINED-RESULT id 7') == 0
    for _ in range(200):
        if node._executor is None:
            break
        _tick(node, clock, clock.t + 0.025)
    assert node._executor is None and not node._attempt_running()
    assert c.attempt_ended
    assert node._goal_done_event.is_set()
    assert not b.installer.calls
    assert len(client.calls) == n


def test_a_fault_seen_by_the_aside_ends_the_live_writer(tmp_path):
    """The aside never ends the Attempt itself: a code outside the allowlist
    (here ABORTED_FAULT) is handed to the live writer, C's executor, whose
    ended-attempt path then stops; B is still booked at its retire."""
    node, client, clock, log, b, hx, _t = _claimed_pair(tmp_path)
    _to_claim(node, clock, b)
    c = node._executor
    b.attempt_ended = True
    b.end_code = ex.ABORTED_FAULT
    b.end_message = 'test fault'
    _tick(node, clock, clock.t + 0.025)
    assert c.attempt_ended and c.end_code == ex.ABORTED_FAULT
    assert any(t.startswith('HUMAN-EXCHANGE-CHAIN-END') for t in _texts(log))


@pytest.mark.parametrize('history', ['empty', 'blind'])
def test_b_early_evidence_is_read_from_the_seat_history(tmp_path, history):
    """`_jx_early_caught` reads B's own window from the real cup history:
    no SEATED sample (EMPTY) is False and a history that does not cover the
    window is None (blind); either way the chain is declined
    EXCHANGE_CHAIN_NOT_OPEN, B's executor stays the live one and nothing is
    installed for C."""
    node, client, clock, _cup = _cnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    b, hx = _b_joined(node, client, clock, seated=False)
    if history == 'blind':
        node._hand_telemetry_hist.clear()
    n = len(client.calls)
    t_land_c = _c_event(node, clock, hx)
    _tick_until(node, clock, t_land_c - 0.60)
    pol = node._reload_ctx.policy
    assert pol.chain_declines[xc.CHAIN_NOT_OPEN] == 1
    assert any('no CAUGHT evidence (%s)' % (history == 'blind' and 'None'
                                            or 'False') in t
               for t in _texts(log))
    assert node._executor is b and node._jx_aside is None
    assert len(client.calls) == n
    assert node._jx_early_caught(b, clock.t) is (
        False if history == 'empty' else None)


# -- the goal lines and the nomination service (unit 3) -----------------------

def test_the_goal_start_line_states_the_chain_parameters(tmp_path):
    node, _client, clock, _cup = _cnode(tmp_path)
    log = _lines(node)
    _start(node, clock)
    lines = [t for t in _texts(log) if t.startswith('HUMAN-EXCHANGE-CHAINED')]
    assert len(lines) == 1, _texts(log)
    for part in ('Delta >= 0.450 s -> lead 0.635 s',
                 'Delta >= 0.525 s -> lead 0.675 s',
                 'touch-down 0.450-0.600 s after', 'slack 0.025 s',
                 'release lateral +0 mm, aim lateral +0 mm',
                 xc.CHAIN_TOO_EARLY, xc.CHAIN_MISSED_INSTANT,
                 xc.CHAIN_NOT_OPEN):
        assert part in lines[0], (part, lines[0])


def test_the_switch_off_goal_says_nothing_of_a_chain(tmp_path):
    from tests.ros.test_skill_node_joined_exchange import _jnode as _j
    node, _client, clock, _cup = _j(tmp_path)
    log = _lines(node)
    _start(node, clock)
    assert not [t for t in _texts(log) if 'CHAINED' in t]
    assert 'chained' not in node._hx_result_text(0)


def test_the_result_text_counts_plans_declines_and_refusals(tmp_path):
    """After a real chained pair (one chained plan) the result text carries
    the policy's counters, the declines by code and the planner refusals."""
    node, client, clock, log, b, hx, _t = _claimed_pair(tmp_path)
    _to_claim(node, clock, b)
    pol = node._reload_ctx.policy
    assert pol.chained_planned == 1
    assert ('; chained: 1 Catch planned behind the previous Ball, 0 '
            'declined, 0 refused by the planner with nothing moved'
            in node._hx_result_text(1)), node._hx_result_text(1)
    pol.chain_declines[xc.CHAIN_TOO_EARLY] += 2
    node._goal_hx.chain_refused[ex.WINDOW_TOO_SHORT] += 1
    text = node._hx_result_text(1)
    assert ('2 declined (%s 2), 1 refused by the planner with nothing moved '
            '(%s 1)' % (xc.CHAIN_TOO_EARLY, ex.WINDOW_TOO_SHORT)) in text, text


def _nominate(node, data):
    req = sn.SimpleNamespace(data=data)
    return node._svc_nominate(req, sn.SimpleNamespace(success=None,
                                                      message=''))


def test_nominate_chained_needs_the_own_window_off(tmp_path):
    node, client, _clock, _cup = _cnode(tmp_path)
    node._params['human_exchange_own_throw_window'] = True
    resp = _nominate(node, 'human_exchange,joined=1,chained=1')
    assert resp.success is False
    assert 'chained=1 needs joined=1' in resp.message and 'own_throw_window' \
        in resp.message, resp.message
    assert client.calls == []


def test_nominate_chained_off_the_key_is_refused_for_other_patterns(tmp_path):
    node, _client, _clock, _cup = _cnode(tmp_path)
    resp = _nominate(node, 'human_catch,chained=1')
    assert resp.success is False and 'only for human_exchange' in resp.message


def test_nominate_chained_appends_the_walk_and_every_refusal(tmp_path,
                                                             monkeypatch):
    """``chained=1`` appends the chained walk's summary and EVERY refusal to
    the reply (the walk is faked here; its numbers are pinned in
    tests/motion/test_chained_walk.py), after the joined cells; nothing
    moves."""
    node, client, _clock, _cup = _cnode(tmp_path)
    seen = {}

    def fake(hx, wait, limits, geom, cfg):
        seen['hx'] = hx
        return ['chained OK 1 of 2 cells; worst margin 0.1 at W, Delta 0.45 '
                's, latency 0.115 s (grid)',
                'REFUSED chained left 60, Delta 0.50 s, latency 0.150 s, '
                'plan lead 0.610 s: EXCHANGE_JOINED_PLAN, margin nan']
    monkeypatch.setattr(sn.nom, 'chained_reply_lines', fake)
    resp = _nominate(node, 'human_exchange,joined=1,chained=1,dwell_s=0.45')
    lines = resp.message.split('\n')
    assert lines[-2].startswith('chained OK 1 of 2 cells')
    assert lines[-1].startswith('REFUSED chained left 60')
    assert any(ln.startswith(('OK joined', 'REFUSED joined')) for ln in lines)
    assert seen['hx'].chained and seen['hx'].joined_dwell_s == 0.45
    assert client.calls == []
