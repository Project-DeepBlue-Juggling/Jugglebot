"""P3a: skill_node `_checker` (the check_only client) and the shared
`_segment_request` builder `_installer` now goes through.

Mocked ROS (tests/ros/conftest.py): a canned `InstallSegment.Response` stands
in for trajectory_node; the trajectory side is pinned in test_install_segment.
"""

from __future__ import annotations

import math

import pytest

from jugglebot.motion.skills import admissible as adm
from jugglebot.motion.skills.segments import (CatchTerminal, RestTerminal,
                                              ThrowAfterCatch, ThrowTerminal)
import jugglebot.skill_node as sn
from jugglebot_interfaces.srv import InstallSegment
from tests.ros.test_skill_node import _node_with_client, _response

_K = InstallSegment.Request


def _throw():
    return 'THROW', ThrowTerminal(site_mm=[1.0, 2.0, 860.0],
                                  target_mm=[10.0, -5.0, 830.0], flight_s=0.6,
                                  t_release_s=100.0)


def _catch():
    return 'CATCH', CatchTerminal(
        landing_mm=[3.0, 4.0, 830.0], landing_vel_mm_s=[5.0, 6.0, -2500.0],
        t_land_s=100.0, rest_site_mm=[0.0, 0.0, 750.0])


def _catch_throw():
    kind, t = _catch()
    t = CatchTerminal(
        landing_mm=t.landing_mm, landing_vel_mm_s=t.landing_vel_mm_s,
        t_land_s=t.t_land_s, rest_site_mm=t.rest_site_mm,
        then_throw=ThrowAfterCatch(t_release_s=101.0, site_mm=[0.0, 0.0, 860.0],
                                   target_mm=[10.0, -5.0, 860.0], flight_s=0.5))
    return kind, t


def _rest():
    return 'REST', RestTerminal(rest_site_mm=[0.0, 0.0, 750.0], t_rest_s=102.0)


def _verdict(node, **resp_kw):
    if resp_kw.get('accepted') and 'message' not in resp_kw:
        resp_kw = dict(resp_kw, message='checked CATCH from a fresh origin: '
                                        'margin 0.250')
    node._install_cli._response = _response(**resp_kw)
    kind, term = _catch_throw()
    return node._checker(kind, term, 100.0, ball_id=1)


# ── _checker mapping table ────────────────────────────────────────────────

@pytest.mark.parametrize('resp_kw, ok, code, evaluated', [
    (dict(accepted=True, code='OK', margin=0.25), True, 'OK', True),
    (dict(accepted=True, code='OK', margin=0.0), True, 'OK', True),
    (dict(accepted=True, code='OK', margin=-0.01), False, 'MARGIN', True),
    (dict(accepted=True, code='OK', margin=math.nan), False, 'MARGIN', True),
    (dict(accepted=False, code='LIMIT_JERK', margin=-0.3), False,
     'LIMIT_JERK', True),
    (dict(accepted=False, code='HAND_STROKE', margin=math.nan), False,
     'HAND_STROKE', True),
    (dict(accepted=False, code='SOLVER_UNAVAILABLE'), False,
     'SOLVER_UNAVAILABLE', False),
    (dict(accepted=False, code='SKIPPED_LATE'), False, 'SKIPPED_LATE', False),
    (dict(accepted=False, code='GUARD_LATCHED'), False, 'GUARD_LATCHED', False),
    (dict(accepted=False, code='WRONG_MODE'), False, 'WRONG_MODE', False),
    (dict(accepted=False, code='STALE_STATE'), False, 'STALE_STATE', False),
    (dict(accepted=False, code='PLANNER_MODE'), False, 'PLANNER_MODE', False),
    (dict(accepted=False, code='WINDOW_TOO_SHORT'), False, 'WINDOW_TOO_SHORT',
     False),
    (dict(accepted=False, code='MAGAZINE_NEEDS_REST'), False,
     'MAGAZINE_NEEDS_REST', False),
    (dict(accepted=False, code='MAGAZINE_NOT_CHECKABLE'), False,
     'MAGAZINE_NOT_CHECKABLE', False),
    # version skew: an accepted reply that is not a CHECK reply (an older
    # trajectory_node ignored check_only and may have installed)
    (dict(accepted=True, code='OK', margin=0.25, message='installed'), False,
     'CHECK_NOT_HONOURED', False),
])
def test_checker_maps_the_reply_to_a_verdict(resp_kw, ok, code, evaluated):
    node, client = _node_with_client(response=_response())
    v = _verdict(node, **resp_kw)
    assert isinstance(v, adm.CommandVerdict)
    assert (v.ok, v.code, v.evaluated) == (ok, code, evaluated)
    assert client.calls[-1].check_only is True


def test_checker_service_unavailable_is_not_evaluated():
    node, _ = _node_with_client(response=_response(), ready=False)
    kind, term = _throw()
    v = node._checker(kind, term, 100.0, ball_id=0)
    assert (v.ok, v.code, v.evaluated) == (False, 'SERVICE_UNAVAILABLE', False)
    assert math.isnan(v.margin)


def test_checker_timeout_is_not_evaluated():
    node, _ = _node_with_client(response=_response())
    node._wait_future = lambda future, *a, **k: None
    kind, term = _throw()
    v = node._checker(kind, term, 100.0, ball_id=0)
    assert (v.ok, v.code, v.evaluated) == (False, 'SERVICE_TIMEOUT', False)
    assert math.isnan(v.margin)


def test_the_debug_forced_catch_refusal_does_not_apply_to_a_check():
    node, client = _node_with_client(response=_response(
        margin=0.5,
        message='checked CATCH from a fresh origin: margin 0.500'))
    node._consume_debug_force_catch_refusal = lambda: True
    kind, term = _catch()
    assert node._installer(kind, term, 100.0, ball_id=0).code == 'CATCH_AXIS'
    assert client.calls == []
    v = node._checker(kind, term, 100.0, ball_id=0)
    assert v.evaluated is True and v.ok is True
    assert len(client.calls) == 1


# ── _installer builds the same request it always did ──────────────────────

def _nan_tag(x):
    # NaN != NaN; `_wire_tilt_out` writes NaN beside a false *_set flag.
    return 'nan' if isinstance(x, float) and math.isnan(x) else x


def _fields(req):
    return {k: ([_nan_tag(e) for e in v] if isinstance(v, (list, tuple))
                else _nan_tag(v))
            for k, v in vars(req).items()}


def _expected(**over):
    base = dict(
        kind=0, ball_id=7, t_event_s=0.0, site_mm=[0.0, 0.0, 0.0],
        target_mm=[0.0, 0.0, 0.0], flight_s=0.0,
        landing_vel_mm_s=[0.0, 0.0, 0.0], rest_site_mm=[0.0, 0.0, 0.0],
        t_release_s=0.0, release_site_mm=[0.0, 0.0, 0.0],
        hold_tilt_set=False, hold_tilt_rad=[0.0, 0.0],
        receive_tilt_set=False, receive_tilt_rad=[0.0, 0.0],
        rest_tilt_set=False, rest_tilt_rad=[0.0, 0.0],
        bump_delta_xy_mm=[0.0, 0.0], t_dispatch_s=0.0,
        planner_mode=None, carry_zvd=None, check_only=False,
        # FEAT-74 P6: the four new fields stay at their rosidl defaults for
        # every terminal without a Tilt or a partial Banking, so the request
        # is field for field what main sent before they existed.
        fixed_tilt_set=False, fixed_tilt_rad=[0.0, 0.0],
        banking_scale_set=False, banking_scale=0.0,
        # FEAT-77 (2026-12-05): the ONE field a default request gained: every
        # request asserts the release shape the Attempt was nominated with
        # (the step by default), so a mid-Attempt switch is refused by name.
        release_acc_step='true',
        # I-LEVEL-4 (2026-12-06): written only for a human_catch REST, so
        # every other request leaves it at its rosidl default.
        rest_frame_at_site=False,
        # FEAT-82 (2026-12-13, joined human_exchange Throw): written only for
        # a CATCH whose CatchTerminal carries a rest_tail_s (the joined
        # Throw's per-request SETTLE tail), so every other request leaves the
        # pair at its rosidl defaults, which trajectory_node decodes as "not
        # given" (`_wire_rest_tail_s` -> None -> SegmentConfig.rest_tail_s).
        rest_tail_s_set=False, rest_tail_s=0.0,
        # I-EXCH-3 (2026-12-13): only the joined terminal sets it
        lateral_lever_box=False,
        # I-EXCH-4 (2026-12-13): only the joined upgrade terminal sets it
        require_margin=False)
    base.update(over)
    return base


@pytest.mark.parametrize('make, over', [
    (_throw, dict(kind=_K.KIND_THROW, t_event_s=100.0,
                  site_mm=[1.0, 2.0, 860.0], target_mm=[10.0, -5.0, 830.0],
                  flight_s=0.6)),
    (_catch, dict(kind=_K.KIND_CATCH, t_event_s=100.0,
                  site_mm=[3.0, 4.0, 830.0],
                  landing_vel_mm_s=[5.0, 6.0, -2500.0],
                  rest_site_mm=[0.0, 0.0, 750.0])),
    (_catch_throw, dict(kind=_K.KIND_CATCH, t_event_s=100.0,
                        site_mm=[3.0, 4.0, 830.0],
                        landing_vel_mm_s=[5.0, 6.0, -2500.0],
                        rest_site_mm=[0.0, 0.0, 750.0], t_release_s=101.0,
                        release_site_mm=[0.0, 0.0, 860.0],
                        target_mm=[10.0, -5.0, 860.0], flight_s=0.5)),
    (_rest, dict(kind=_K.KIND_REST, t_event_s=102.0,
                 rest_site_mm=[0.0, 0.0, 750.0])),
])
def test_installer_request_is_field_for_field_what_it_was(make, over):
    node, client = _node_with_client(response=_response())
    kind, term = make()
    node._installer(kind, term, 100.0, ball_id=7)
    exp = _expected(planner_mode=node._planner_mode(),
                    carry_zvd=node._carry_zvd(), **over)
    nan2 = ['nan', 'nan']
    if make in (_catch, _catch_throw):
        exp.update(hold_tilt_rad=nan2, receive_tilt_rad=nan2)
    elif make is _rest:
        exp.update(rest_tilt_rad=nan2)
    got = _fields(client.calls[-1])
    assert got == exp
    # the check request is the same request with only the flag raised
    node._checker(kind, term, 100.0, ball_id=7)
    chk = _fields(client.calls[-1])
    assert chk.pop('check_only') is True
    exp.pop('check_only')
    assert chk == exp


@pytest.mark.parametrize('scale', [0.5, 0.0])
def test_a_partial_banking_catch_rides_the_wire(scale):
    """FEAT-74 P6 (owner decision 4): ``CatchTerminal.banking_scale`` is on
    the wire, flag-gated; 1.0 leaves both fields at their rosidl defaults."""
    import dataclasses
    node, client = _node_with_client(response=_response())
    kind, term = _catch()
    node._installer(kind, dataclasses.replace(term, banking_scale=scale),
                    100.0, ball_id=0)
    req = client.calls[-1]
    assert (req.banking_scale_set, req.banking_scale) == (True, scale)
    assert req.fixed_tilt_set is False
    node._installer(kind, term, 100.0, ball_id=0)      # 1.0: today's request
    assert (client.calls[-1].banking_scale_set,
            client.calls[-1].banking_scale) == (False, 0.0)


def test_a_fixed_tilt_catch_rides_the_wire():
    import dataclasses
    node, client = _node_with_client(response=_response())
    kind, term = _catch()
    node._installer(kind, dataclasses.replace(
        term, fixed_tilt=(0.04, -0.05)), 100.0, ball_id=0)
    req = client.calls[-1]
    assert req.fixed_tilt_set is True
    assert list(req.fixed_tilt_rad) == [0.04, -0.05]
    assert req.receive_tilt_set is False and req.banking_scale_set is False


class _OldRequest(InstallSegment.Request):
    """A Request built from a pre-P6 interface: no slot for the new fields."""

    def __init__(self):
        super().__init__()
        for name in ('fixed_tilt_set', 'fixed_tilt_rad',
                     'banking_scale_set', 'banking_scale'):
            self.__dict__.pop(name)


@pytest.mark.parametrize('field, code', [
    ('fixed_tilt', 'FIXED_TILT_NOT_ON_WIRE'),
    ('banking_scale', 'BANKING_SCALE_NOT_ON_WIRE')])
def test_a_stale_interface_type_refuses_the_field_before_the_wire(
        field, code, monkeypatch):
    """The jugglebot package rebuilt against a jugglebot_interfaces that was
    not: the built Request has no slot for the field. Refused, nothing sent
    (install and check alike); a default terminal is unaffected."""
    import dataclasses
    monkeypatch.setattr(sn.InstallSegment, 'Request', _OldRequest)
    node, client = _node_with_client(response=_response())
    kind, term = _catch()
    over = ({'fixed_tilt': (0.04, -0.05)} if field == 'fixed_tilt'
            else {'banking_scale': 0.0})
    bad = dataclasses.replace(term, **over)
    res = node._installer(kind, bad, 100.0, ball_id=0)
    assert (res.accepted, res.code) == (False, code)
    v = node._checker(kind, bad, 100.0, ball_id=0)
    assert (v.ok, v.code, v.evaluated) == (False, code, False)
    assert client.calls == []
    node._installer(kind, term, 100.0, ball_id=0)
    assert len(client.calls) == 1


# ── FEAT-74 P6 follow-up: the version-skew guard and the cached type probe ──

@pytest.mark.parametrize('over', [{'fixed_tilt': (0.04, -0.05)},
                                  {'banking_scale': 0.0}])
def test_an_unconfirmed_tilt_or_scale_is_tilt_not_honoured(over):
    """An emitter older than the interface accepts the CATCH without naming
    the decoded fields: the install result and the check are refused
    ``TILT_NOT_HONOURED`` (the ``CHECK_NOT_HONOURED`` shape)."""
    import dataclasses
    node, client = _node_with_client(response=_response(
        message='checked CATCH from a fresh origin: margin 0.250', margin=0.25))
    client.honour_p6 = False
    kind, term = _catch()
    bad = dataclasses.replace(term, **over)
    res = node._installer(kind, bad, 100.0, ball_id=0)
    assert (res.accepted, res.code) == (False, sn.TILT_NOT_HONOURED)
    v = node._checker(kind, bad, 100.0, ball_id=0)
    assert (v.ok, v.code, v.evaluated) == (False, sn.TILT_NOT_HONOURED, False)
    client.honour_p6 = True                       # a current emitter
    assert node._installer(kind, bad, 100.0, ball_id=0).accepted is True
    v = node._checker(kind, bad, 100.0, ball_id=0)
    assert v.ok is True and v.code == 'OK'


def test_a_default_catch_needs_no_confirmation():
    node, client = _node_with_client(response=_response(message='installed'))
    client.honour_p6 = False
    kind, term = _catch()
    res = node._installer(kind, term, 100.0, ball_id=0)
    assert res.accepted is True and res.message == 'installed'


def test_the_request_type_is_probed_once_per_class(monkeypatch):
    """Pins the ``_request_fields`` cache: the field probe of a Request class
    runs ONCE (one miss), every later request hits the cache. FEAT-77's
    ``release_acc_step`` stale-build guard asks on every install, and a CATCH
    carrying a Tilt or a partial Banking asks the same cached entry. It does
    not pin that the default path skips the probe: it no longer does."""
    import dataclasses
    sn._request_fields.cache_clear()
    node, client = _node_with_client(response=_response())
    for make in (_throw, _catch, _catch_throw, _rest):
        kind, term = make()
        node._installer(kind, term, 100.0, ball_id=0)
    info = sn._request_fields.cache_info()
    assert (info.misses, info.hits) == (1, 3)     # one probe, four requests
    kind, term = _catch()
    for _ in range(3):
        node._installer(kind, dataclasses.replace(term, banking_scale=0.5),
                        100.0, ball_id=0)
    info = sn._request_fields.cache_info()
    assert (info.misses, info.hits) == (1, 3 + 3 * 2)
