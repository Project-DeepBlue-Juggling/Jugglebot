"""I-PLAN-19: a ``human_catch`` Attempt held at a Tilt ends Level (FEAT-74 P4).

``SkillNode._hc_close`` is the one code that releases a ``human_catch`` ctx.
With the policy's Tilt at 0 (the ``human_catch_tilt_deg`` default) every exit
behaves exactly as before P4 (`test_tilt_zero_exits_match_the_pre_p4_trace`,
whose goldens were recorded from the pre-P4 tree on 2026-12-01). With a
Tilt forced into the policy by the test, every exit either installs a level
REST at the last terminal (no earlier than I-PLAN-9's decay instant) and
reports the goal's end only after it, or, on an excluded code, commands
nothing and names the Tilt and the remedy on the end line.

The P4 tests force the Tilt into the policy and put the tilted CATCH on the
fake wire with its ``fixed_tilt`` dropped (`_accept_tilted_catches`), as they
were written before the wire carried it. Since FEAT-74 P6 the Tilt is a real
node parameter and the wire carries ``fixed_tilt``:
`test_every_exit_levels_or_names_the_tilt_set_through_the_parameter` runs the
same six exits through ``human_catch_tilt_deg`` and the real installer, so
I-PLAN-19 guards a reachable path.
"""
from __future__ import annotations

import ast
import dataclasses
import inspect
import math
import textwrap
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from jugglebot import skill_node as sn
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills import segments as sk_seg
from jugglebot.motion.skills.schedule import LEAD_S, REST_FRESH_MARGIN_S
from jugglebot_interfaces.srv import InstallSegment
from tests.ros.test_skill_node_human_catch import (_EMPTY, _catch_land,
                                                   _ctx, _event, _fill_cup,
                                                   _goal, _hc_node as _hc_node_base,
                                                   _phase,
                                                   _retire, _rest_to_rest,
                                                   _texts, _lines, _tick)

_REST = InstallSegment.Request.KIND_REST


def _hc_node(**kw):
    """The shared node with ``human_catch_axis_rest`` pinned OFF: the tests of
    this file that predate the 2026-12-11 default flip pin the Landing-xy
    rest (the off path stays supported); the axis-on path is pinned by
    ``test_axis_rest_levels_on_end_where_the_cup_rests`` and the default by
    ``test_axis_rest_parameter_defaults_on``."""
    out = _hc_node_base(**kw)
    out[0]._params['human_catch_axis_rest'] = False
    return out


def test_axis_rest_parameter_defaults_on():
    """The node's declared ``human_catch_axis_rest`` default is True (owner,
    2026-12-11) and reaches the policy."""
    node, _client, _clock, _cup = _hc_node_base()
    assert sn._HC_DEFAULTS['axis_rest'] is True
    assert node.get_parameter('human_catch_axis_rest').value is True
    assert node._hc_policy(3).axis_rest is True
_CATCH = InstallSegment.Request.KIND_CATCH
_DT = 0.025
_TILT_DEG = 4.0
_EXITS = ('count', 'cancel_waiting', 'cancel_mid_catch',
          'return_unschedulable', 'plan_error', 'lane_refused', 'shutdown')


def _accept_tilted_catches(node):
    """Send a ``fixed_tilt`` CATCH to the fake wire without the field."""
    real = node._installer

    def installer(kind, terminal, t_abs_s, *, ball_id):
        if getattr(terminal, 'fixed_tilt', None) is not None:
            terminal = dataclasses.replace(terminal, fixed_tilt=None)
        return real(kind, terminal, t_abs_s, ball_id=ball_id)
    node._installer = installer


def _tilt_policy(node, tilt_deg):
    # FEAT-74 P6: the parameter too, so the goal's nomination agrees with the
    # forced policy (`_run_human_catch` refuses a mismatch)
    node._params['human_catch_tilt_deg'] = float(tilt_deg)
    real = node._hc_policy

    def policy(n, learn=None):      # `_hc_policy(n, learn)` since I-LEARN-3
        pol = real(n, learn)
        pol.tilt_deg, pol.tilt_az_deg = float(tilt_deg), 36.0
        return pol
    node._hc_policy = policy


def _calls(client):
    return [(int(c.kind), bool(getattr(c, 'rest_tilt_set', False)))
            for c in client.calls]


def _calls3(client):
    """(kind, rest_tilt_set, explicit level target): the closing REST is
    ``_LEVEL_REST``, a REST to the held Tilt ``(_REST, True, False)``."""
    return [(int(c.kind), bool(getattr(c, 'rest_tilt_set', False)),
             bool(getattr(c, 'rest_tilt_set', False))
             and [float(v) for v in c.rest_tilt_rad] == [0.0, 0.0])
            for c in client.calls]


#: I-PLAN-19's closing REST on the wire: an EXPLICIT level target (the flag
#: set, zeros), the smooth slew the nomination plans (FEAT-74 P6 follow-up).
_LEVEL_REST = (InstallSegment.Request.KIND_REST, True, True)


def _run_exit(name, tilt_deg, hook=None, via_param=False):
    """Drive one exit; return the trace the Tilt-0 parity test compares and
    the handles the tilted test inspects. ``via_param`` (FEAT-74 P6): the
    Tilt is set through the real ``human_catch_tilt_deg`` parameter and the
    real installer encodes ``fixed_tilt`` on the wire (no forcing)."""
    node, client, clock, cup = _hc_node()
    if via_param:
        node._params['human_catch_tilt_deg'] = float(tilt_deg)
    else:
        _accept_tilted_catches(node)
        _tilt_policy(node, tilt_deg)
    if hook is not None:
        hook(node)
    log = _lines(node)
    scheds = []
    real_build = node._build_hc_executor
    node._build_hc_executor = lambda sched, pol: (scheds.append(sched),
                                                  real_build(sched, pol))[1]
    ends = []
    real_end_line = sn.rp.end_line

    def end_line(*a, **kw):
        out = real_end_line(*a, **kw)
        ends.append((a[1], out[1], round(clock.t - 1000.0, 3)))
        return out
    p = patch.object(sn.rp, 'end_line', side_effect=end_line)
    p.start()
    info = {'scheds': scheds}
    try:
        resp = node._start_pattern(_goal('human_catch',
                                         num_cycles=1 if name == 'count' else 0))
        assert resp.success is True, resp.message
        _rest_to_rest(node, clock)
        assert _phase(node) == hcp.WAITING
        info['wait_xy'] = tuple(float(v) for v in _ctx(node).policy.wait_xy_mm)
        if name == 'plan_error':
            p2 = patch.object(sn, 'compile_human_catch',
                              side_effect=RuntimeError('boom'))
            p2.start()
            try:
                _event(node, clock, lead=0.6)
                _tick(node, clock, clock.t + 0.005)
            finally:
                p2.stop()
        elif name in ('count', 'cancel_mid_catch', 'return_unschedulable'):
            t_plan = clock.t
            _event(node, clock, lead=0.6, x=-20.0)
            _tick(node, clock, clock.t + 0.005)
            assert _phase(node) == hcp.CATCHING
            info['catch_xy'] = (-20.0, 0.0)
            info['land'] = _catch_land(node)
            if name == 'cancel_mid_catch':
                L = info['land']
                _fill_cup(node, t_plan - 0.05, L + 3.0)          # never SEATED
                while clock.t < L - 0.2:
                    _tick(node, clock, clock.t + _DT)
                info['t_stop'] = clock.t
                node._stop_attempt()
            elif name == 'return_unschedulable':
                real = sn.SkillNode._hc_rest_schedule
                n = [0]

                def rest_schedule(*a, **kw):
                    n[0] += 1
                    if n[0] == 1:
                        raise ValueError('forced by the test')
                    return real(*a, **kw)
                node._hc_rest_schedule = rest_schedule
                _retire(node, clock, ex.MISSED_CATCH)
            else:
                _retire(node, clock, ex.MISSED_CATCH)
                _rest_to_rest(node, clock)
        elif name == 'cancel_waiting':
            node._stop_attempt()
        elif name == 'lane_refused':
            node._sched_refused_at_start = 3
            node._sched_refused = 4
            node._sched_refused_mono = sn.time.perf_counter()
        n_before = len(client.calls)
        done_tick = None
        for k in range(160):                      # 4 s of ticks
            if node._goal_done_event.is_set():
                done_tick = k
                break
            _tick(node, clock, clock.t + _DT)
        info['after'] = _calls3(client)[n_before:]
    finally:
        p.stop()
    trace = {
        'calls': _calls(client),
        'ends': list(ends),
        'goal_end_code': node._goal_end_code,
        'done_tick': done_tick,
        'ctx_released': node._reload_ctx is None,
    }
    return trace, node, client, clock, log, ends, info


# Recorded from the pre-P4 tree (2026-12-01, base 6a1aafac + this runner):
# `_run_exit(name, 0.0)[0]` for each exit.
_PRE_P4 = {
    'count': {
        # I-LEVEL-7 (2026-12-11): the Level goal's RETURN REST carries the
        # explicit level target (no Banking, the Cup is empty), so its
        # `rest_tilt_set` is True; the only change from the pre-P4 trace
        # (same period: the end time is unchanged).
        'calls': [(_REST, False), (_CATCH, False), (_REST, True)],
        'ends': [('', 'human_catch done: 0/1 caught', 3.632)],
        'goal_end_code': '', 'done_tick': 0, 'ctx_released': True},
    'cancel_waiting': {
        'calls': [(_REST, False)],
        'ends': [('STOPPED', 'human_catch stopped by the operator: 0/0 caught',
                  1.801)],
        'goal_end_code': 'STOPPED', 'done_tick': 1, 'ctx_released': True},
    'cancel_mid_catch': {
        'calls': [(_REST, False), (_CATCH, False)],
        'ends': [('STOPPED', 'human_catch stopped by the operator: 0/1 caught',
                  2.931)],
        'goal_end_code': 'STOPPED', 'done_tick': 29, 'ctx_released': True},
    'return_unschedulable': {
        'calls': [(_REST, False), (_CATCH, False)],
        'ends': [(sn.HC_RETURN_UNSCHEDULABLE,
                  'human_catch ENDED (REJECTED_HUMAN_CATCH_UNSCHEDULABLE): '
                  'human_catch: the return REST is refused: forced by the '
                  'test -- nothing more is sent; the\u2026 \u00b7 0/1 caught',
                  1.831)],
        'goal_end_code': sn.HC_RETURN_UNSCHEDULABLE, 'done_tick': 0,
        'ctx_released': True},
    'plan_error': {
        'calls': [(_REST, False)],
        'ends': [(sn.HC_PLAN_ERROR,
                  'human_catch ENDED (HUMAN_CATCH_PLAN_ERROR): human_catch: a '
                  'per-Throw plan failed (RuntimeError: boom) -- nothing more '
                  'is sent \u00b7 0/0 caught', 1.806)],
        'goal_end_code': sn.HC_PLAN_ERROR, 'done_tick': 0,
        'ctx_released': True},
    'lane_refused': {
        'calls': [(_REST, False)],
        'ends': [(ex.LANE_REFUSED,
                  'human_catch ENDED (LANE_REFUSED): the firmware refused a '
                  'streamed lane (legs or hand; sched_refused moved) during a '
                  'reload\u2026 \u00b7 0/0 caught', 1.826)],
        'goal_end_code': ex.LANE_REFUSED, 'done_tick': 1,
        'ctx_released': True},
    'shutdown': {
        'calls': [(_REST, False)], 'ends': [], 'goal_end_code': '',
        'done_tick': None, 'ctx_released': False},
}


@pytest.mark.parametrize('name', _EXITS)
def test_tilt_zero_exits_match_the_pre_p4_trace(name):
    trace = _run_exit(name, 0.0)[0]
    assert trace == _PRE_P4[name]


# -- I-PLAN-19 at a Tilt -------------------------------------------------------

_LEVELLED = {'count': '', 'cancel_waiting': 'STOPPED',
             'cancel_mid_catch': 'STOPPED',
             'return_unschedulable': sn.HC_RETURN_UNSCHEDULABLE,
             'plan_error': sn.HC_PLAN_ERROR}


@pytest.mark.parametrize('name', _EXITS)
def test_every_exit_levels_or_names_the_tilt(name):
    """The six exits (exit 2 twice: between executors and mid-CATCH) with a
    4 deg Tilt forced into the policy. Levelled exits: exactly one more
    install, a level REST at the last terminal's xy, dispatched no earlier
    than I-PLAN-9's decay instant, and ONE end line with the exit's own code,
    printed only after it. Excluded (lane refusal): nothing commanded, the
    end line names the Tilt and the remedy. Shutdown: nothing from the node."""
    _assert_levels_or_names(name, *_run_exit(name, _TILT_DEG))


@pytest.mark.parametrize('name', _EXITS)
def test_every_exit_levels_or_names_the_tilt_set_through_the_parameter(name):
    """FEAT-74 P6: the same six exits with ``human_catch_tilt_deg`` = 4 set
    through the real parameter, nothing forced: the opening REST ends at the
    policy's Tilt, every CATCH on the wire carries ``fixed_tilt`` (the
    policy's (rx, ry), Banking inert), and I-PLAN-19 holds as above."""
    out = _run_exit(name, _TILT_DEG, via_param=True)
    node, client = out[1], out[2]
    rx, ry = hcp.held_tilt_rad(_TILT_DEG, 36.0)
    rests = [c for c in client.calls if int(c.kind) == _REST]
    assert rests[0].rest_tilt_set is True
    assert tuple(rests[0].rest_tilt_rad) == pytest.approx((rx, ry), abs=1e-12)
    for c in client.calls:
        if int(c.kind) == _CATCH:
            assert c.fixed_tilt_set is True
            assert tuple(c.fixed_tilt_rad) == pytest.approx((rx, ry),
                                                            abs=1e-12)
            assert c.receive_tilt_set is False and c.hold_tilt_set is False
            assert c.banking_scale_set is False
    if name in ('count', 'cancel_mid_catch', 'return_unschedulable'):
        assert any(int(c.kind) == _CATCH for c in client.calls)
    texts = _texts(out[4])
    att = [t for t in texts if t.startswith('HC-ATTITUDE')]
    assert len(att) == 1
    assert 'Tilt 4.0 deg toward az 36 deg' in att[0] and 'Banking off' in att[0]
    _assert_levels_or_names(name, *out)


def _assert_levels_or_names(name, trace, node, client, clock, log, ends, info):
    texts = _texts(log)
    if name == 'shutdown':
        # Exit 6: the node has no shutdown hook that could command (the
        # bridge's DISARM + profiled DEACTIVATE own the shutdown).
        assert 'destroy_node' not in vars(sn.SkillNode)
        assert info['after'] == [] and ends == []
        assert node._reload_ctx is not None
        return
    if name == 'lane_refused':
        assert info['after'] == []
        assert [c for c, _x, _t in ends] == [ex.LANE_REFUSED]
        line = [t for t in texts if 'ENDED (LANE_REFUSED)' in t]
        assert len(line) == 1
        assert 'Tilt (4.0 deg' in line[0] and '/recover, then go_home' in line[0]
        assert node._goal_end_code == ex.LANE_REFUSED
        assert node._reload_ctx is None and node._goal_done_event.is_set()
        return
    code = _LEVELLED[name]
    assert info['after'] and info['after'][-1] == _LEVEL_REST
    assert _LEVEL_REST not in info['after'][:-1]
    level = info['scheds'][-1].skills[0]
    assert level.kind == 'REST' and level.rest_tilt == (0.0, 0.0)
    xy = (info['catch_xy'] if name in ('cancel_mid_catch',
                                        'return_unschedulable')
          else info['wait_xy'])
    assert tuple(level.site.cup_mm[:2]) == pytest.approx(xy, abs=1e-9)
    assert level.window_s >= sn.PRETILT_S
    if name == 'cancel_mid_catch':
        floor = (info['land'] + sk_seg.REST_TAIL_S + REST_FRESH_MARGIN_S
                 - LEAD_S)
        assert level.dispatch_s() >= floor
        # later only by the stopped CATCH's own verdict and BUG-68 settle:
        # its executor retires after them, and the level REST is swapped in
        # on that tick
        assert level.dispatch_s() - floor <= 1.0
    assert [c for c, _x, _t in ends] == [code]
    t_end = ends[0][2] + 1000.0
    assert t_end + 1e-9 >= level.dispatch_s() - sn._DISPATCH_LOOKAHEAD_S
    assert node._goal_end_code == code
    assert node._reload_ctx is None and node._goal_done_event.is_set()
    assert len([t for t in texts if t.startswith('HC-LEVEL-ON-END:')]) == 1
    assert not [t for t in texts if 'HC-LEVEL-ON-END refused' in t]


def test_a_refused_level_rest_is_logged_once_and_names_the_tilt():
    """Exit 3 with the level REST refused too: the RETURN REST is refused
    because the hand's read is stale, and the level REST (which falls back to
    ``PRETILT_S`` on that, owner decision 8) is refused by its compile:
    logged ONCE, nothing more installed, the end line carries the exit's code,
    the Tilt and the remedy."""
    node, client, clock, _cup = _hc_node()
    _accept_tilted_catches(node)
    _tilt_policy(node, _TILT_DEG)
    log = _lines(node)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    _event(node, clock, lead=0.6, x=-20.0)
    _tick(node, clock, clock.t + 0.005)
    n0 = len(client.calls)
    node._opening_rest_period = lambda: (None, 'the hand read is stale')
    real = sn.SkillNode._hc_rest_schedule

    def rest_schedule(xy, period_s, now, rest_tilt=None, level_target=False):
        if level_target:
            raise ValueError('forced by the test')
        return real(xy, period_s, now, rest_tilt=rest_tilt)
    node._hc_rest_schedule = rest_schedule
    _retire(node, clock, ex.MISSED_CATCH)
    for _ in range(4):
        _tick(node, clock, clock.t + _DT)
    texts = _texts(log)
    assert len(client.calls) == n0
    assert len([t for t in texts if 'fallback PRETILT_S' in t]) == 1
    refused = [t for t in texts if 'HC-LEVEL-ON-END refused' in t]
    assert len(refused) == 1 and 'go_home' in refused[0]
    line = [t for t in texts if 'ENDED (%s)' % sn.HC_RETURN_UNSCHEDULABLE in t]
    assert len(line) == 1
    assert 'Tilt (4.0 deg at (-20, 0) mm)' in line[0]
    assert 'the level REST was refused' in line[0] and 'go_home' in line[0]
    assert node._goal_end_code == sn.HC_RETURN_UNSCHEDULABLE
    assert node._reload_ctx is None and node._goal_done_event.is_set()


def test_a_stop_during_the_level_rest_keeps_it():
    """Like I-PLAN-9's decay: a Stop (the goal's cancel) while the level
    REST waits for its dispatch does not end it."""
    node, client, clock, _cup = _hc_node()
    _tilt_policy(node, _TILT_DEG)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    node._stop_attempt()                          # WAITING: closing marked
    _tick(node, clock, clock.t + 0.001)           # swapped in, not yet due
    level_exec = node._executor
    assert level_exec is not None
    assert level_exec.schedule.skills[0].rest_tilt == (0.0, 0.0)
    resp = node._stop_attempt()
    assert 'keeps that level REST' in resp.message
    assert level_exec.attempt_ended is False
    for _ in range(4):
        _tick(node, clock, clock.t + _DT)
    assert _calls3(client)[-1] == _LEVEL_REST
    assert node._goal_end_code == 'STOPPED' and node._goal_done_event.is_set()


def test_only_hc_close_releases_a_human_catch_ctx():
    """Structural (I-PLAN-19's enforcement point): every write
    ``self._reload_ctx = None`` in SkillNode sits in a known function. The
    human_catch paths (`_hc_*`, the shared end paths `_end_attempt` /
    `_stop_attempt`, the tick) hold none: they release through `_hc_close`
    (the shared paths via `_release_reload_ctx`, which hands a human_catch
    ctx to `_hc_close`). The rest are Feed / reload / chain writers that
    only ever act on a ctx of their own kind or claim (a human_catch ctx is
    announced at creation, never a chain, its deadline infinite). A new
    release site fails this test until it is routed or added here with its
    reason."""
    src = textwrap.dedent(inspect.getsource(sn.SkillNode))
    tree = ast.parse(src)
    cls = tree.body[0]
    writers = {}
    for fn in cls.body:
        if not isinstance(fn, ast.FunctionDef):
            continue
        for node in ast.walk(fn):
            if not isinstance(node, ast.Assign):
                continue
            for tg in node.targets:
                if (isinstance(tg, ast.Attribute) and tg.attr == '_reload_ctx'
                        and isinstance(node.value, ast.Constant)
                        and node.value.value is None):
                    writers.setdefault(fn.name, 0)
                    writers[fn.name] += 1
    assert writers == {
        '__init__': 1,
        '_hc_close': 1,                   # THE human_catch release
        '_release_reload_ctx': 1,         # any other kind (guarded)
        '_check_reload_timeout': 1,       # not announced / chain gate only
        '_resolve_chain_on_retire': 1,    # columns_chain ctx only
        '_release_declined_claim': 1,     # an announcement-claimed ctx
        '_install_announced_reload': 2,   # its own claimed reload ctx
        '_install_columns_schedule': 1,   # its own chain ctx
    }
    rel = inspect.getsource(sn.SkillNode._release_reload_ctx)
    assert "== 'human_catch'" in rel and 'self._hc_close(' in rel
    # A human_catch ctx is never one those reload writers can see.
    node, _client, clock, _cup = _hc_node()
    node._start_pattern(_goal('human_catch', num_cycles=0))
    ctx = _ctx(node)
    assert ctx.announced is True and math.isinf(ctx.deadline_mono)
    assert ctx.phase == 'human_catch' and ctx.kind == 'human_catch'


def test_tilt_zero_never_installs_a_level_rest_and_never_keeps_the_ctx():
    for name in _EXITS:
        trace, node, _c, _clk, log, _e, info = _run_exit(name, 0.0)
        assert not [t for t in _texts(log) if 'HC-LEVEL-ON-END' in t]
        # the opening REST banks as before; every later REST is a RETURN,
        # level-targeted with no Banking (I-LEVEL-7), levelled at its Site
        rests = [sk for sk in info['scheds'] if sk.skills[0].kind == 'REST']
        opening, returns = rests[0], rests[1:]
        assert opening.skills[0].rest_tilt is None
        assert all(sk.skills[0].rest_tilt == (0.0, 0.0)
                   and sk.skills[0].rest_frame_at_site for sk in returns)
        if name == 'count':
            assert len(returns) == 1


def test_a_rule_e_end_right_after_the_catch_waits_for_the_decay_instant():
    """Exit 4 with the CATCH accepted (it moved): an ending code outside the
    allowlist retires the CATCH long before touch-down; the level REST is
    swapped in at once but dispatched only at the I-PLAN-9 instant, never
    under the falling Ball, and the goal's end line follows it."""
    node, client, clock, _cup = _hc_node()
    _accept_tilted_catches(node)
    _tilt_policy(node, _TILT_DEG)
    log = _lines(node)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)
    _event(node, clock, lead=0.6, x=-20.0, y=15.0)
    _tick(node, clock, clock.t + 0.005)
    land = _catch_land(node)
    assert _calls(client)[-1] == (_CATCH, False)
    n0 = len(client.calls)
    _retire(node, clock, 'TEST_DEFECT')               # rule E: not allowlisted
    level_exec = node._executor
    level = level_exec.schedule.skills[0]
    floor = land + sk_seg.REST_TAIL_S + REST_FRESH_MARGIN_S - LEAD_S
    assert level.rest_tilt == (0.0, 0.0)
    assert tuple(level.site.cup_mm[:2]) == pytest.approx((-20.0, 15.0))
    # `_hc_rest_schedule`'s idiom: dispatch one tick + the look-ahead after
    # the floor, so the install tick is at or after the floor itself
    assert clock.t < land < floor < level.dispatch_s() <= (
        floor + 1.0 / sn._TICK_HZ + sn._DISPATCH_LOOKAHEAD_S + 1e-9)
    while clock.t < floor - _DT:
        _tick(node, clock, clock.t + _DT)
        assert len(client.calls) == n0                # nothing before it
        assert not node._goal_done_event.is_set()
    for _ in range(4):
        _tick(node, clock, clock.t + _DT)
    assert _calls3(client)[n0:] == [_LEVEL_REST]
    assert node._goal_end_code == 'TEST_DEFECT'
    assert node._goal_done_event.is_set()
    ends = [t for t in _texts(log) if 'ENDED (TEST_DEFECT)' in t]
    assert len(ends) == 1 and 'Tilt' not in ends[0]



# -- review follow-up (2026-12-01) ---------------------------------------------

class _NoResults:
    """An executor whose ``results`` raises on access."""
    @property
    def results(self):
        raise AssertionError('Tilt 0 must not read the executor')


def test_tilt_zero_records_no_terminal_and_reads_no_executor():
    node, client, clock, _cup = _hc_node()
    node._start_pattern(_goal('human_catch', num_cycles=0))
    _rest_to_rest(node, clock)                    # the opening REST retired
    ctx = _ctx(node)
    assert ctx.policy.tilted is False and ctx.terminal is None
    node._hc_note_terminal(ctx, _NoResults())     # reads nothing, no raise
    assert ctx.terminal is None
    _event(node, clock, lead=0.6, x=-20.0)
    _tick(node, clock, clock.t + 0.005)
    _retire(node, clock, ex.MISSED_CATCH)         # a CATCH retired
    assert _ctx(node) is ctx and ctx.terminal is None and ctx.closing is None


def _fault_the_level_rest(code):
    """Hook: the level REST is accepted, then its executor ends ``code`` on
    the same tick (a fault seen on the install tick)."""
    def hook(node):
        real = node._installer

        def installer(kind, terminal, t_abs_s, *, ball_id):
            res = real(kind, terminal, t_abs_s, ball_id=ball_id)
            ctx = node._reload_ctx
            cl = getattr(ctx, 'closing', None)
            if cl is not None and cl.executor is node._executor:
                node._executor.attempt_ended = True
                node._executor.end_code = code
            return res
        node._installer = installer
    return hook


@pytest.mark.parametrize('code', [ex.ABORTED_FAULT, ex.LANE_REFUSED])
def test_a_level_rest_that_ends_with_its_own_code_is_not_a_clean_end(code):
    trace, node, _client, _clock, log, ends, info = _run_exit(
        'count', _TILT_DEG, hook=_fault_the_level_rest(code))
    assert info['after'][-1] == _LEVEL_REST    # it WAS installed
    texts = _texts(log)
    errs = [t for t in texts if t.startswith('HC-LEVEL-ON-END ended')]
    assert len(errs) == 1 and code in errs[0]
    assert '/recover, then go_home' in errs[0]
    assert len(ends) == 1
    assert not [t for t in texts if t.startswith('human_catch done')]
    line = [t for t in texts if 'ENDED (%s)' % code in t]
    assert len(line) == 1
    assert 'Tilt (4.0 deg' in line[0] and 'ended %s' % code in line[0]
    assert node._goal_end_code == code            # not a clean end
    assert node._reload_ctx is None and node._goal_done_event.is_set()


@pytest.mark.parametrize('name', ['count', 'cancel_waiting',
                                  'cancel_mid_catch', 'return_unschedulable',
                                  'plan_error'])
def test_no_hold_or_stop_rest_precedes_the_level_rest(name):
    """`_end_attempt` / `_stop_attempt` / the tick call
    `_maybe_hold_pending_event` on an END. It acts only on a pending release
    (`_pending_event_mono`, which every accepted human_catch install clears:
    a plain CATCH or REST answers ``t_release_mono`` 0.0) or a forced hold
    (`_force_hold`, armed only by `LANE_REFUSED`, an excluded code). So at
    every levelled exit nothing is installed between the exit and the level
    REST: no `trajectory/hold`, no stop REST, and a stale pending event from
    an earlier goal is cleared by the opening REST."""
    held = []

    def hook(node):
        node._pending_event_mono = sn.time.perf_counter() + 100.0  # stale
        node._hold_cli = SimpleNamespace(
            wait_for_service=lambda timeout_sec=None: True,
            call_async=lambda req: held.append(req))
        node._stop_with_rest = lambda code, executor: held.append(code)
    trace, node, _c, _clk, _log, _e, info = _run_exit(name, _TILT_DEG,
                                                      hook=hook)
    assert held == []
    assert node._pending_event_mono == 0.0 and node._force_hold is False
    assert info['after'][-1] == _LEVEL_REST


def test_a_stale_hand_read_at_the_end_levels_over_the_pretilt_fallback():
    """Owner decision 8 (2026-12-01): at the end of a tilted Attempt a stale
    Hand reading does NOT refuse the level REST: it is sized to
    ``PRETILT_S`` (the period the nomination plans the closing level REST
    at) with ONE warning naming the fallback, and the goal ends Level."""
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_tilt_deg'] = _TILT_DEG
    log = _lines(node)
    scheds = []
    real_build = node._build_hc_executor
    node._build_hc_executor = lambda sched, pol: (scheds.append(sched),
                                                  real_build(sched, pol))[1]
    assert node._start_pattern(_goal('human_catch', num_cycles=0)).success
    _rest_to_rest(node, clock)
    node._opening_rest_period = lambda: (0.0, 'the hand read is stale')
    n0 = len(client.calls)
    node._stop_attempt()
    for _ in range(160):
        if node._goal_done_event.is_set():
            break
        _tick(node, clock, clock.t + _DT)
    texts = _texts(log)
    warn = [t for t in texts if 'fallback PRETILT_S' in t]
    assert len(warn) == 1 and 'the hand read is stale' in warn[0]
    assert _calls3(client)[n0:] == [_LEVEL_REST]
    level = scheds[-1].skills[0]
    assert level.rest_tilt == (0.0, 0.0)
    assert level.window_s == pytest.approx(sn.PRETILT_S, abs=1e-9)
    assert not [t for t in texts if 'HC-LEVEL-ON-END refused' in t]
    assert node._goal_end_code == 'STOPPED'
    assert node._reload_ctx is None and node._goal_done_event.is_set()


@pytest.mark.parametrize('deg', [4.0, 8.0, 12.0])
def test_the_closing_rest_on_the_wire_is_the_nominated_closing_rest(deg):
    """I-ADMIT-2 for I-PLAN-19: the closing level REST the node puts on the
    wire carries the same terminal the nomination's step 3 plans
    (`nominate.walk_held_tilt_chain`: Tilt to an explicit level (0, 0) over
    PRETILT_S at the wait Site), decoded field for field by trajectory_node,
    and the period rule (at least PRETILT_S) is the same."""
    import numpy as np
    from jugglebot import trajectory_node as tn
    from jugglebot.motion.skills import nominate as nm
    from tests.ros.test_install_segment import _perf_node
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_tilt_deg'] = deg
    scheds = []
    real_build = node._build_hc_executor
    node._build_hc_executor = lambda sched, pol: (scheds.append(sched),
                                                  real_build(sched, pol))[1]
    assert node._start_pattern(_goal('human_catch', num_cycles=0)).success
    _rest_to_rest(node, clock)
    n0 = len(client.calls)
    node._stop_attempt()
    for _ in range(160):
        if node._goal_done_event.is_set():
            break
        _tick(node, clock, clock.t + _DT)
    sent = client.calls[n0:]
    assert len(sent) == 1 and int(sent[0].kind) == _REST
    req = sent[0]
    assert req.rest_tilt_set is True and list(req.rest_tilt_rad) == [0.0, 0.0]
    # what the nomination's step 3 plans for the same Tilt at the wait Site
    cfg = nm.NominationConfig('human_catch', 0.9, 100.0, 0.27, hc_tilt_deg=deg)
    pat = nm.build_pattern(cfg, 1)
    wait = np.asarray(pat.sites[0].rest_site_mm(), dtype=float)
    got = _perf_node()._segment_terminal_from_request('REST', req,
                                                      float(req.t_event_s))
    assert got.tilt == (0.0, 0.0)              # explicit: the slew path
    assert np.array_equal(got.rest_site_mm, wait)
    level = scheds[-1].skills[0]
    # the period rule: max(PRETILT_S, the Hand-return floor) live; the
    # nomination plans the PRETILT_S floor itself, the shortest (hardest)
    # slew the live rule can produce (a longer smoothstep to the same
    # terminal from the same seed has lower peaks)
    lift_s, _why = node._opening_rest_period()
    assert level.window_s == pytest.approx(max(sn.PRETILT_S, lift_s), abs=1e-9)
    assert level.window_s >= sn.PRETILT_S
    # the trajectory side takes rest_slew for it (an explicit target), and a
    # flag-false request decodes as "no target", which it does not
    assert tn._wire_tilt(req.rest_tilt_rad, req.rest_tilt_set) == (0.0, 0.0)
    assert tn._wire_tilt([0.0, 0.0], False) is None



@pytest.mark.parametrize('how', ['lane_refused', 'fault_mid_catch'])
def test_the_stale_hand_fallback_never_runs_after_an_excluded_end(how):
    """Decision 8's PRETILT_S fallback is reachable only through a level REST
    `_hc_close` decides to install; on an excluded code (a lane refusal, a
    fault that may leave the Hand mid-stroke) it commands nothing, so a
    stale Hand reading there is never sized or sent."""
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_tilt_deg'] = _TILT_DEG
    log = _lines(node)
    assert node._start_pattern(_goal('human_catch', num_cycles=0)).success
    _rest_to_rest(node, clock)
    asked = []
    node._opening_rest_period = lambda: (asked.append(1),
                                         (0.0, 'the hand read is stale'))[1]
    if how == 'fault_mid_catch':
        _event(node, clock, lead=0.6, x=-20.0)
        _tick(node, clock, clock.t + 0.005)
        n0 = len(client.calls)
        _retire(node, clock, ex.ABORTED_FAULT)
    else:
        n0 = len(client.calls)
        node._sched_refused_at_start = 3
        node._sched_refused = 4
        node._sched_refused_mono = sn.time.perf_counter()
    for _ in range(40):
        if node._goal_done_event.is_set():
            break
        _tick(node, clock, clock.t + _DT)
    texts = _texts(log)
    assert node._goal_done_event.is_set()
    assert client.calls[n0:] == []
    assert asked == []
    assert not [t for t in texts if 'fallback PRETILT_S' in t]
    assert [t for t in texts if 'Tilt (4.0 deg' in t]


# -- BUG-207 / I-LEVEL-6: the axis-line rest (2026-12-10) ---------------------

@pytest.mark.parametrize('axis_rest', [False, True])
def test_axis_rest_levels_on_end_where_the_cup_rests(axis_rest):
    """``human_catch_axis_rest`` on: the tilted CATCH goes on the wire with
    its rest on the Cup axis line through the Landing (I-LEVEL-6), the
    goal-start line says "axis rest on", and the goal-end level REST
    (HC-LEVEL-ON-END) levels in place at THAT rest, not at the Landing. Off:
    the rest and the level REST are at the Landing xy, as before."""
    node, client, clock, _cup = _hc_node()
    node._params['human_catch_axis_rest'] = axis_rest
    _accept_tilted_catches(node)
    _tilt_policy(node, _TILT_DEG)
    log = _lines(node)
    node._start_pattern(_goal('human_catch', num_cycles=0))
    att = [t for t in _texts(log) if 'HC-ATTITUDE' in t]
    assert len(att) == 1 and (('axis rest on' in att[0]) == axis_rest)
    _rest_to_rest(node, clock)
    _event(node, clock, lead=0.6, x=-20.0, y=15.0)
    _tick(node, clock, clock.t + 0.005)
    catch = node._executor.schedule.skills[0]
    req = client.calls[-1]
    assert int(req.kind) == _CATCH
    landing = [float(v) for v in req.site_mm]
    rest = [float(v) for v in req.rest_site_mm]
    if axis_rest:
        want = sk_seg.hold_axis_site(landing, catch.fixed_tilt,
                                     sk_seg.uc.SETTLE_CUP_Z_MM)
        assert rest == pytest.approx(list(want), abs=1e-9)
        assert math.hypot(rest[0] - landing[0], rest[1] - landing[1]) > 5.0
    else:
        assert catch.rest_site_mm is None
        assert rest[:2] == landing[:2] == [-20.0, 15.0]
    _retire(node, clock, 'TEST_DEFECT')               # rule E: level in place
    level = node._executor.schedule.skills[0]
    assert level.rest_tilt == (0.0, 0.0)
    assert tuple(level.site.cup_mm[:2]) == pytest.approx(tuple(rest[:2]),
                                                         abs=1e-9)


def test_a_level_goals_return_rest_is_level_targeted_on_the_wire():
    """I-LEVEL-7 (owner, 2026-12-11): a Level goal's RETURN REST carries no
    Banking. On the wire it is the explicit level target (``rest_tilt_set``
    True with zeros, the closing level REST's smooth slew), still levelled at
    the wait Site (I-LEVEL-4), over the SAME period as before (the Hand's
    return ``lift_s``, at least ``return_s``); the opening REST and the CATCH
    are unchanged (no target, Banking on the CATCH). The goal-start line
    says so. A tilted goal's RETURN REST still ends at its held Tilt."""
    trace, node, client, _clk, log, _e, info = _run_exit('count', 0.0)
    rests = [c for c in client.calls if int(c.kind) == _REST]
    catches = [c for c in client.calls if int(c.kind) == _CATCH]
    assert len(rests) == 2 and len(catches) == 1
    opening, ret = rests
    assert opening.rest_tilt_set is False
    assert ret.rest_tilt_set is True
    assert [float(v) for v in ret.rest_tilt_rad] == [0.0, 0.0]
    assert ret.rest_frame_at_site is True
    assert catches[0].fixed_tilt_set is False
    assert catches[0].banking_scale_set is False
    lift_s = node._opening_rest_period()[0]
    pol = node._hc_policy(1)
    rest_scheds = [sk for sk in info['scheds'] if sk.skills[0].kind == 'REST']
    assert len(rest_scheds) == 2
    assert rest_scheds[1].skills[0].window_s == pytest.approx(
        max(float(pol.return_s), float(lift_s)), abs=1e-12)
    att = [t for t in _texts(log) if t.startswith('HC-ATTITUDE')]
    assert len(att) == 1 and 'RETURN REST level, no Banking' in att[0]
    # a tilted goal: unchanged, the RETURN REST ends at the held Tilt
    out = _run_exit('count', _TILT_DEG, via_param=True)
    rx, ry = hcp.held_tilt_rad(_TILT_DEG, 36.0)
    t_rests = [c for c in out[2].calls if int(c.kind) == _REST]
    assert len(t_rests) >= 2           # opening, RETURN (then the level REST)
    assert tuple(t_rests[1].rest_tilt_rad) == pytest.approx((rx, ry),
                                                            abs=1e-12)
    assert not [t for t in _texts(out[4]) if t.startswith('HC-ATTITUDE')
                and 'RETURN REST level' in t]
