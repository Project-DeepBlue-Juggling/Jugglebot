"""mocap_node and the plumb line (FEAT-27): the per-launch state machine.

The node feeds every Mocap marker (labelled and unlabelled) of a frame to the
plumb-line finder at ~30 Hz, decides the 12 s window against the last accepted
record, and publishes the horizontal gravity on the latched
`plumb_line/gravity_world_xy`. Policy under test (owner's decision 2026-11-29):

* ADOPT (first time this launch, quality gates pass, within the 1 mrad band of
  the last accepted record): recorded (`how='auto'`), persisted, published, one
  INFO line; then MONITOR: the published vector never changes by itself again;
* a bigger change (PENDING) or a later drift is WARNed once per distinct reason
  set, never applied; only the `plumb_line/accept` service applies it
  (`how='owner'`);
* REFUSED / not seen: one line per distinct reason set, reference stays;
* a missing template turns off the feature only; a malformed state file falls
  back to the config vector; a state-write failure does not stop the vector;
* `mocap/status` carries the plumb_line_* keys and they change neither its level
  nor anything `mocap_status.evaluate` reads.

Synthetic frames come from tests/ros/test_plumb_line.py's `Scene`.
"""
from __future__ import annotations

import dataclasses
import json
import types
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from diagnostic_msgs.msg import DiagnosticStatus
from jugglebot import mocap_status as ms
from jugglebot import plumb_line as pl
from jugglebot import plumb_line_monitor as plm
from jugglebot.tracking.ballistics import GRAVITY_MMPS2 as G
from std_srvs.srv import Trigger
from tests.ros.conftest import MockLogger
from tests.ros.test_plumb_line import S0, TRUE_DOWN, Scene, _good, expected_g, unit

# 8 mrad off TRUE_DOWN in x: outside the 1 mrad band, inside the 20 mrad sanity cap.
MOVED_DOWN = unit([TRUE_DOWN[0] + 0.008, TRUE_DOWN[1], TRUE_DOWN[2]])
CONFIG_XY = (43.0, 83.0)
PLUMB_KEYS = (ms.KEY_PLUMB_LINE_STATE, ms.KEY_PLUMB_LINE_GX, ms.KEY_PLUMB_LINE_GY,
              ms.KEY_PLUMB_LINE_MEASURED_GX, ms.KEY_PLUMB_LINE_MEASURED_GY,
              ms.KEY_PLUMB_LINE_TILT_MRAD, ms.KEY_PLUMB_LINE_DELTA_MRAD,
              ms.KEY_PLUMB_LINE_LENGTH_MM, ms.KEY_PLUMB_LINE_SWING_MM,
              ms.KEY_PLUMB_LINE_REASON, ms.KEY_PLUMB_LINE_AGE_S,
              ms.KEY_PLUMB_LINE_SUSPENSION_MM, ms.KEY_PLUMB_LINE_TIP_MM)


@pytest.fixture
def logs(monkeypatch):
    rec = []
    for lvl in ('info', 'warn', 'warning', 'error', 'debug'):
        def make(lvl=lvl):
            def f(self, msg, **kw):
                rec.append((lvl, msg))
            return f
        monkeypatch.setattr(MockLogger, lvl, make())
    return rec


def good(**kw):
    kw.setdefault('noise_mm', 0.3)
    kw.setdefault('swing_mm', 0.8)
    return Scene(down=kw.pop('down', TRUE_DOWN), **kw)


class Rig:
    """Drive a node with synthetic frames on one continuous clock."""

    def __init__(self, node, hz=60.0):
        self.node, self.t, self.hz = node, 0.0, hz

    def run(self, scene, seconds):
        for _ in range(int(round(seconds * self.hz))):
            P = scene.frame(self.t)
            frame = types.SimpleNamespace(
                stamp_ns=int(1e9 + self.t * 1e9), labelled=[],
                unlabelled=[(float(x), float(y), float(z), 0.0) for x, y, z in P],
                bodies=[], bb_markers=[], aligned=True, receive_ns=None)
            self.node._publish_frame(frame)
            self.t += 1.0 / self.hz


def make_node(monkeypatch, tmp_path, *, state=None, template=None, state_path=None):
    import jugglebot.mocap_node as mn
    path = state_path or str(tmp_path / 'plumb_line_last_accepted.json')
    monkeypatch.setattr(mn, 'DEFAULT_PLUMB_LINE_STATE_FILE', path)
    if template is not None:
        monkeypatch.setattr(mn, 'DEFAULT_PLUMB_LINE_FILE', template)
    if state is not None:
        with open(path, 'w') as f:
            f.write(state if isinstance(state, str) else json.dumps(state))
    iface = MagicMock()
    iface.is_receiving.return_value = True
    iface.is_aligned = False
    iface.get_qtm_sync_status.return_value = {'synced': True}
    iface.get_ball_butler_markers_base_frame.return_value = np.zeros((5, 4))
    with patch.object(mn, 'MocapInterface', return_value=iface):
        node = mn.MocapNode(solve_inline=True)
    node._base_monitor = None              # the BB base-frame feed is not under test here
    node.state_path = path
    return node


def lines(logs, level, needle):
    return [t for lvl, t in logs if lvl == level and needle in t]


def plumb_lines(logs):
    return [(lvl, t) for lvl, t in logs if 'lumb line' in t and lvl != 'debug']


def record(node):
    with open(node.state_path) as f:
        return json.load(f)


def published(node):
    return node.pub_plumb_gravity.published


def accept(node):
    resp = Trigger.Response()
    node._on_plumb_accept(Trigger.Request(), resp)
    return resp


def status_kv(node):
    node._publish_mocap_status()
    msg = node.pub_mocap_status.published[-1]
    return msg, {k.key: k.value for k in msg.values}


# ---------------------------------------------------------------------------
#  Start-up
# ---------------------------------------------------------------------------

def test_startup_with_no_record_says_config_and_publishes_nothing(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    up = lines(logs, 'info', 'Plumb line: gravity_world_xy=')
    assert len(up) == 1 and '(43.0, 83.0)' in up[0] and 'from config' in up[0]
    assert published(node) == []
    assert node.pub_plumb_gravity.topic_name == 'plumb_line/gravity_world_xy'
    assert node.pub_plumb_gravity.qos.durability == node.pub_robot_frame.qos.durability   # latched
    assert node._services['plumb_line/accept'].srv_type is Trigger


def test_startup_from_a_plumb_record_publishes_it_latched_at_once(monkeypatch, tmp_path, logs):
    rec = pl.PlumbReference(40.0, 80.0, (500.0, -300.0, 2300.0), 1750.0,
                            '2026-11-20T10:00:00Z', 'plumb', 'owner')
    p = tmp_path / 'plumb_line_last_accepted.json'
    pl.dump_reference(str(p), rec)
    node = make_node(monkeypatch, tmp_path)
    up = lines(logs, 'info', 'Plumb line: gravity_world_xy=')
    assert len(up) == 1 and '(40.0, 80.0)' in up[0] and '2026-11-20' in up[0] and 'owner' in up[0]
    assert len(published(node)) == 1
    v = published(node)[0]
    assert (v.vector.x, v.vector.y, v.vector.z) == (40.0, 80.0, -G)
    assert v.header.frame_id == 'world'


def test_a_malformed_state_file_falls_back_to_config(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path, state='{ not json')
    up = lines(logs, 'info', 'Plumb line: gravity_world_xy=')
    assert len(up) == 1 and 'from config' in up[0] and 'STATE_MALFORMED' in up[0]
    assert published(node) == []
    assert node._plumb.vector_in_force == CONFIG_XY
    assert not lines(logs, 'error', '')


def test_a_missing_template_turns_off_only_the_feature(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path, template='no_such_plumb_line.json')
    assert len(lines(logs, 'error', 'Plumb line template not found')) == 1
    assert node._plumb.state == plm.S_DISABLED
    assert node._robot_tracker is not None and node._marker_template is not None
    Rig(node).run(good(), 3.0)                        # frames still flow, nothing plumb happens
    assert published(node) == []
    assert all('template' in t for _, t in plumb_lines(logs))      # only the one start-up ERROR
    assert not node._plumb.feed_due(1e9)
    msg, kv = status_kv(node)
    assert kv[ms.KEY_PLUMB_LINE_STATE] == 'DISABLED'
    assert msg.level == DiagnosticStatus.OK


def test_a_malformed_template_turns_off_only_the_feature(monkeypatch, tmp_path, logs):
    bad = tmp_path / 'bad_plumb.json'
    bad.write_text('{"schema": 1}')
    node = make_node(monkeypatch, tmp_path, template=str(bad))
    assert len(lines(logs, 'error', 'Plumb line template unreadable')) == 1
    assert node._plumb.state == plm.S_DISABLED
    assert node._robot_tracker is not None


# ---------------------------------------------------------------------------
#  not seen -> adopt -> monitor
# ---------------------------------------------------------------------------

def test_not_seen_then_adopt_then_monitor(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    rig = Rig(node)
    rig.run(good(tip_present=False), 15.0)
    assert node._plumb.state == plm.S_NOT_SEEN
    seen = lines(logs, 'info', 'Plumb line not seen yet')
    assert len(seen) == 1 and 'keeping config' in seen[0]       # evaluated 3 times, logged once
    assert published(node) == []

    rig.run(good(), 20.0)
    assert node._plumb.state == plm.S_ADOPTED
    ok = lines(logs, 'info', 'Plumb line OK')
    assert len(ok) == 1 and 'adopted' in ok[0]
    assert len(published(node)) == 1
    gx, gy = expected_g(TRUE_DOWN)
    v = published(node)[0].vector
    assert (v.x, v.y) == pytest.approx((gx, gy), abs=1.0) and v.z == -G
    r = record(node)
    assert r['how'] == 'auto' and r['source'] == 'plumb' and r['when'].endswith('Z')
    assert (r['gx_mmps2'], r['gy_mmps2']) == (v.x, v.y)

    # MONITOR: ten more seconds change nothing and log nothing.
    n_logs, n_pub = len(plumb_lines(logs)), len(published(node))
    rig.run(good(), 10.0)
    assert len(published(node)) == n_pub and len(plumb_lines(logs)) == n_logs
    assert node._plumb.vector_in_force == (v.x, v.y)


def test_a_swinging_line_is_refused_once_then_adopted_when_damped(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    rig = Rig(node)
    rig.run(good(swing_mm=8.0), 15.0)            # evaluations at ~10, 12, 14 s
    refused = lines(logs, 'warn', 'REFUSED')
    assert len(refused) == 1 and 'SWING_TOO_LARGE' in refused[0]
    assert node._plumb.state == plm.S_REFUSED
    assert node._plumb.vector_in_force == CONFIG_XY and published(node) == []
    assert not lines(logs, 'info', 'Plumb line not seen yet')       # it WAS seen: WARN, not INFO

    rig.run(good(swing_mm=0.8), 20.0)
    assert node._plumb.state == plm.S_ADOPTED
    assert len(lines(logs, 'info', 'Plumb line OK')) == 1
    assert len(published(node)) == 1 and record(node)['how'] == 'auto'


# ---------------------------------------------------------------------------
#  pending -> accept
# ---------------------------------------------------------------------------

def test_a_big_change_is_pending_warns_once_and_only_accept_applies_it(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    rig = Rig(node)
    rig.run(good(down=MOVED_DOWN), 25.0)
    assert node._plumb.state == plm.S_PENDING
    pend = lines(logs, 'warn', 'PENDING owner acceptance')
    assert len(pend) == 1                                     # many evaluations, one line
    assert 'ros2 service call /plumb_line/accept std_srvs/srv/Trigger' in pend[0]
    assert 'DIRECTION_MOVED' in pend[0]
    assert published(node) == [] and node._plumb.vector_in_force == CONFIG_XY
    import os
    assert not os.path.exists(node.state_path)

    resp = accept(node)
    assert resp.success and 'accepted by the owner' in resp.message
    assert 'changed mid-launch' in resp.message               # the Fit's vector moves under a running launch
    gx, gy = expected_g(MOVED_DOWN)
    assert len(published(node)) == 1
    assert (published(node)[0].vector.x, published(node)[0].vector.y) == pytest.approx((gx, gy), abs=1.0)
    assert record(node)['how'] == 'owner'
    assert node._plumb.state == plm.S_ADOPTED
    assert len(lines(logs, 'info', 'accepted by the owner')) == 1

    again = accept(node)                                      # nothing left to accept
    assert not again.success and 'nothing to accept' in again.message
    assert len(published(node)) == 1


def test_accept_with_nothing_pending_says_why(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    r = accept(node)                                          # no evaluation yet
    assert not r.success and 'NOT_SEEN' in r.message and 'no evaluation yet' in r.message
    Rig(node).run(good(), 16.0)                               # adopted: within band
    r = accept(node)
    assert not r.success and 'ADOPTED' in r.message and 'nothing to accept' in r.message
    assert len(published(node)) == 1


def test_accept_is_refused_on_a_stale_decision(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    clock = [100.0]
    node._plumb._clock = lambda: clock[0]
    Rig(node).run(good(down=MOVED_DOWN), 14.0)
    assert node._plumb.state == plm.S_PENDING
    clock[0] += plm.ACCEPT_MAX_AGE_S + 1.0
    r = accept(node)
    assert not r.success and 'old' in r.message and published(node) == []
    clock[0] = node._plumb._latest_mono + 1.0
    assert accept(node).success


def test_accept_with_a_refused_latest_measurement_says_why(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    Rig(node).run(good(swing_mm=8.0), 14.0)
    r = accept(node)
    assert not r.success and 'REFUSED' in r.message and 'SWING_TOO_LARGE' in r.message


# ---------------------------------------------------------------------------
#  drift after adoption
# ---------------------------------------------------------------------------

def test_drift_after_adoption_warns_once_and_does_not_republish(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    rig = Rig(node)
    rig.run(good(), 16.0)
    assert node._plumb.state == plm.S_ADOPTED and len(published(node)) == 1
    adopted = node._plumb.vector_in_force

    rig.run(good(down=MOVED_DOWN), 30.0)
    assert node._plumb.state == plm.S_DRIFTED
    drift = lines(logs, 'warn', 'moved or drifted since adoption')
    assert len(drift) == 1 and 'NOT applied' in drift[0] and '/plumb_line/accept' in drift[0]
    assert len(published(node)) == 1 and node._plumb.vector_in_force == adopted
    assert record(node)['how'] == 'auto'
    assert not lines(logs, 'warn', 'PENDING owner acceptance')
    msg, kv = status_kv(node)
    assert kv[ms.KEY_PLUMB_LINE_STATE] == 'DRIFTED'
    assert (float(kv[ms.KEY_PLUMB_LINE_GX]), float(kv[ms.KEY_PLUMB_LINE_GY])) == pytest.approx(adopted, abs=0.01)
    assert float(kv[ms.KEY_PLUMB_LINE_DELTA_MRAD]) > pl.ADOPT_BAND_MRAD

    assert accept(node).success                               # the owner may still take it
    assert len(published(node)) == 2 and record(node)['how'] == 'owner'
    assert node._plumb.state == plm.S_ADOPTED


def test_a_start_from_the_last_record_adopts_within_the_band(monkeypatch, tmp_path, logs):
    gx, gy = expected_g(TRUE_DOWN)
    pl.dump_reference(str(tmp_path / 'plumb_line_last_accepted.json'),
                      pl.PlumbReference(gx + 3.0, gy - 3.0, tuple(S0), 1750.0,
                                        '2026-11-20T10:00:00Z', 'plumb', 'owner'))
    node = make_node(monkeypatch, tmp_path)
    assert len(published(node)) == 1                          # the old record, at start-up
    Rig(node).run(good(), 16.0)
    assert node._plumb.state == plm.S_ADOPTED
    assert len(published(node)) == 2 and record(node)['how'] == 'auto'
    assert record(node)['when'] != '2026-11-20T10:00:00Z'


# ---------------------------------------------------------------------------
#  failure containment
# ---------------------------------------------------------------------------

def test_a_state_write_failure_does_not_stop_the_vector(monkeypatch, tmp_path, logs):
    blocker = tmp_path / 'a_file'
    blocker.write_text('x')
    node = make_node(monkeypatch, tmp_path, state_path=str(blocker / 'plumb.json'))
    Rig(node).run(good(), 16.0)
    err = lines(logs, 'error', 'Could not persist the plumb line record')
    assert len(err) == 1
    assert node._plumb.state == plm.S_ADOPTED and len(published(node)) == 1
    assert len(lines(logs, 'info', 'Plumb line OK')) == 1


def test_an_exception_in_the_plumb_feed_does_not_break_the_frame_path(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    node._plumb.feed = MagicMock(side_effect=RuntimeError('boom'))
    Rig(node).run(good(), 0.5)
    assert lines(logs, 'error', 'Error finding the plumb line')
    assert len(node.pub_mocap.published) > 0                  # markers still went out


# ---------------------------------------------------------------------------
#  status
# ---------------------------------------------------------------------------

def test_status_keys_are_present_and_change_nothing_the_gates_read(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    rig = Rig(node)
    seen_states = []
    for scene, secs in ((good(tip_present=False), 11.0), (good(down=MOVED_DOWN), 25.0)):
        rig.run(scene, secs)
        msg, kv = status_kv(node)
        seen_states.append(kv[ms.KEY_PLUMB_LINE_STATE])
        assert all(k in kv for k in PLUMB_KEYS)
        assert msg.level == DiagnosticStatus.OK and msg.message == 'QTM streaming'
        stripped = {k: v for k, v in kv.items() if k not in PLUMB_KEYS}
        assert ms.evaluate(kv, 0.1) == ms.evaluate(stripped, 0.1)
    accept(node)
    rig.run(good(down=MOVED_DOWN), 3.0)
    msg, kv = status_kv(node)
    seen_states.append(kv[ms.KEY_PLUMB_LINE_STATE])
    assert msg.level == DiagnosticStatus.OK
    assert seen_states == ['NOT_SEEN', 'PENDING', 'ADOPTED']
    assert float(kv[ms.KEY_PLUMB_LINE_LENGTH_MM]) == pytest.approx(1750.0, abs=3.0)
    assert float(kv[ms.KEY_PLUMB_LINE_SWING_MM]) < 3.0
    assert float(kv[ms.KEY_PLUMB_LINE_TILT_MRAD]) > 5.0
    assert float(kv[ms.KEY_PLUMB_LINE_MEASURED_GX]) == pytest.approx(float(kv[ms.KEY_PLUMB_LINE_GX]), abs=1.0)
    assert float(kv[ms.KEY_PLUMB_LINE_AGE_S]) >= 0.0
    # Where the line is, for the GUI: the tip hangs line-length below the suspension point,
    # displaced along the measured lean (MOVED_DOWN leans 8 mrad further in x).
    susp = np.array([float(c) for c in kv[ms.KEY_PLUMB_LINE_SUSPENSION_MM].split(',')])
    tip = np.array([float(c) for c in kv[ms.KEY_PLUMB_LINE_TIP_MM].split(',')])
    assert np.linalg.norm(tip - susp) == pytest.approx(float(kv[ms.KEY_PLUMB_LINE_LENGTH_MM]), abs=0.2)
    assert tip[2] < susp[2] - 1700.0
    assert (tip - susp)[:2] / np.linalg.norm(tip - susp) == pytest.approx(MOVED_DOWN[:2], abs=5e-4)


def test_status_before_anything_is_evaluated(monkeypatch, tmp_path, logs):
    node = make_node(monkeypatch, tmp_path)
    msg, kv = status_kv(node)
    assert kv[ms.KEY_PLUMB_LINE_STATE] == 'NOT_SEEN'
    assert (kv[ms.KEY_PLUMB_LINE_GX], kv[ms.KEY_PLUMB_LINE_GY]) == ('43.00', '83.00')
    for k in (ms.KEY_PLUMB_LINE_MEASURED_GX, ms.KEY_PLUMB_LINE_MEASURED_GY, ms.KEY_PLUMB_LINE_TILT_MRAD,
              ms.KEY_PLUMB_LINE_DELTA_MRAD, ms.KEY_PLUMB_LINE_LENGTH_MM, ms.KEY_PLUMB_LINE_SWING_MM,
              ms.KEY_PLUMB_LINE_AGE_S, ms.KEY_PLUMB_LINE_REASON,
              ms.KEY_PLUMB_LINE_SUSPENSION_MM, ms.KEY_PLUMB_LINE_TIP_MM):
        assert kv[k] == ''


# ---------------------------------------------------------------------------
#  cadence (pure monitor)
# ---------------------------------------------------------------------------

def test_the_finder_runs_at_about_30_hz_not_per_frame():
    mon = plm.PlumbLineMonitor(pl.load_plumb_template(), pl.config_reference(CONFIG_XY), '/nonexistent/x.json')
    fed = 0
    for k in range(300):                                     # 1 s of 300 Hz frames
        t = 5.0 + k / 300.0
        if mon.feed_due(t):
            fed += 1
            mon.feed(t, np.zeros((0, 3)))
    assert 28 <= fed <= 32


def test_every_marker_labelled_or_not_reaches_the_finder():
    pts = plm.points_from_frame([('Base - 1', 1.0, 2.0, 3.0, 0.1)], [(4.0, 5.0, 6.0, 0.2)])
    assert pts.tolist() == [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]
    assert plm.points_from_frame([], []).shape == (0, 3)


def test_the_unhinted_find_runs_about_once_a_second():
    tpl = pl.load_plumb_template()
    mon = plm.PlumbLineMonitor(tpl, pl.config_reference(CONFIG_XY), '/nonexistent/x.json')
    scene = good()
    calls = []
    real = pl.find_plumb_line

    def spy(points, template, hint=None, **kw):
        calls.append(hint is None)
        return real(points, template, hint, **kw)

    with patch.object(pl, 'find_plumb_line', spy):
        for k in range(30 * 5):                              # 5 s at 30 Hz
            t = k / 30.0
            mon.feed(t, scene.frame(t))
    assert 4 <= sum(calls) <= 7 and len(calls) == 150        # 1 unhinted + hinted in between


def test_a_backwards_frame_clock_restarts_the_window():
    tpl = pl.load_plumb_template()
    mon = plm.PlumbLineMonitor(tpl, pl.config_reference(CONFIG_XY), '/nonexistent/x.json')
    scene = good()
    for k in range(30 * 5):
        mon.feed(100.0 + k / 30.0, scene.frame(k / 30.0))
    assert len(mon._est) > 100
    mon.feed(2.0, scene.frame(0.0))                          # QTM restarted
    assert len(mon._est) == 1


# ---------------------------------------------------------------------------
#  monitor policy with scripted measurements (no frames): settling, hysteresis, anchor
# ---------------------------------------------------------------------------

class Scripted:
    """A PlumbLineMonitor whose estimator returns the scripted measurement:
    ``step(mrad)`` is a quality-passing window ``mrad`` (toward +x) from ``base``."""

    def __init__(self, tmp_path, base, reference, now='2026-11-29T10:00:00Z', name='state.json'):
        self.base = base
        self.cur = base
        self.mon = plm.PlumbLineMonitor(pl.load_plumb_template(), reference, str(tmp_path / name),
                                        now_iso=lambda: now)
        self.mon._est = types.SimpleNamespace(measure=lambda: self.cur)
        self.path = str(tmp_path / name)

    def step(self, mrad):
        self.cur = dataclasses.replace(self.base, gx_mmps2=self.base.gx_mmps2 + mrad * G / 1000.0)
        return self.mon._evaluate()

    def refuse(self):
        self.cur = dataclasses.replace(self.base, reasons=[pl.Reason(pl.R_SWING_TOO_LARGE, 'x')])
        return self.mon._evaluate()


def _owner_ref(base, when='2026-11-01T00:00:00Z'):
    return pl.accepted_record(base, when, 'owner')


def _kinds(events, kind):
    return [e for e in events if e.kind == kind]


def record_of(tmp_path):
    with open(str(tmp_path / 'state.json')) as f:
        return json.load(f)


def test_a_settling_line_is_not_adopted_until_three_windows_agree(tmp_path):
    base = _good()
    sc = Scripted(tmp_path, base, _owner_ref(base))
    ev = []
    for mrad in (0.0, 0.4, 0.8, 0.85):                  # each within the 1 mrad band, but walking
        ev += sc.step(mrad)
    assert not sc.mon._adopted and not _kinds(ev, 'publish')
    assert 'ADOPT_PENDING_CONFIRM' in sc.mon.status_values()['reason']
    ev = sc.step(0.9)                                   # 0.8, 0.85, 0.9 agree within 0.3 mrad
    assert sc.mon._adopted and len(_kinds(ev, 'publish')) == 1
    gx = sc.mon.vector_in_force[0]
    assert gx == pytest.approx(base.gx_mmps2 + 0.9 * G / 1000.0)      # the LATEST vector


def test_a_non_adopt_evaluation_resets_the_agreeing_run(tmp_path):
    base = _good()
    sc = Scripted(tmp_path, base, _owner_ref(base))
    for mrad in (0.0, 0.0, 5.0, 0.0, 0.0):              # 5 mrad: PENDING, breaks the run
        sc.step(mrad)
    assert not sc.mon._adopted
    sc.refuse()
    sc.step(0.0)
    sc.step(0.0)
    assert not sc.mon._adopted                          # a refusal resets it too
    assert _kinds(sc.step(0.0), 'publish') and sc.mon._adopted


def test_drift_warn_does_not_flap_at_the_band_edge(tmp_path):
    base = _good()
    sc = Scripted(tmp_path, base, _owner_ref(base))
    for _ in range(3):
        sc.step(0.0)
    assert sc.mon._adopted
    warns = []
    for mrad in (1.05, 0.95, 1.05, 0.95, 1.05, 0.95):   # alternating across the 1 mrad band edge
        warns += _kinds(sc.step(mrad), 'warn')
    assert len(warns) == 1 and 'moved or drifted' in warns[0].text
    sc.step(0.5)                                         # clearly back inside (< 0.8 band): re-armed
    assert len(_kinds(sc.step(1.05), 'warn')) == 1


def test_startup_line_states_the_record_age_and_that_it_supersedes_the_launch_value(tmp_path):
    base = _good()
    rec = _owner_ref(base, '2026-11-20T10:00:00Z')
    sc = Scripted(tmp_path, base, rec, now='2026-11-29T10:00:00Z')
    line = sc.mon.startup_line()
    assert '2026-11-20' in line and 'owner' in line and '9 days old' in line
    assert "supersedes the Tracker launch value until a fresh measurement is adopted" in line
    junk = dataclasses.replace(rec, when_iso='')
    assert 'age unknown' in Scripted(tmp_path, base, junk).mon.startup_line()


def _launch(tmp_path, base, offset_mrad, when):
    """One launch: load the persisted record (or config), adopt a window at ``offset_mrad``."""
    ref, _ = pl.load_reference(str(tmp_path / 'state.json'), CONFIG_XY)
    sc = Scripted(tmp_path, base, ref, now=when)
    ev = []
    for _ in range(pl.ADOPT_CONSECUTIVE):
        ev += sc.step(offset_mrad)
    assert sc.mon._adopted
    return sc, ev


def test_slow_ratchet_across_launches_warns_once_and_the_anchor_survives(tmp_path):
    base = _good()
    # launch 1: no record at all -> the first record ever written is the anchor
    sc, ev = _launch(tmp_path, base, 0.0, '2026-11-01T10:00:00Z')      # base is ~0.1 mrad from the config vector
    assert record_of(tmp_path)['anchor']['when'] == '2026-11-01T10:00:00Z'
    origin = sc.base                                    # the vector launch 1 adopted
    for off, when in ((0.9, '2026-11-02T10:00:00Z'), (1.8, '2026-11-03T10:00:00Z')):
        sc2, ev = _launch(tmp_path, origin, off, when)  # 0.9 and 1.8 mrad from the anchor: no warning
        assert not _kinds(ev, 'warn')
        assert record_of(tmp_path)['anchor']['when'] == '2026-11-01T10:00:00Z'      # auto keeps the anchor
    sc3, ev = _launch(tmp_path, origin, 2.7, '2026-11-04T10:00:00Z')    # 0.9 from the last record, 2.7 from the anchor
    warn = _kinds(ev, 'warn')
    assert len(warn) == 1
    assert 'walked 2.7 mrad since the anchor (2026-11-01, auto)' in warn[0].text
    assert 'accept service' in warn[0].text and plm.ACCEPT_COMMAND in warn[0].text
    assert record_of(tmp_path)['anchor']['when'] == '2026-11-01T10:00:00Z'
    # the accept service re-anchors it (it would otherwise say "nothing to accept")
    ok, msg, ev = sc3.mon.accept()
    assert ok and 're-anchored' in msg and 'changed mid-launch' in msg
    rec = record_of(tmp_path)
    assert rec['how'] == 'owner' and rec['anchor']['how'] == 'owner' and rec['anchor']['when'] == rec['when']


def test_an_old_state_file_without_an_anchor_uses_its_record_as_the_anchor(tmp_path):
    base = _good()
    old = pl.reference_to_dict(_owner_ref(base, '2026-10-01T00:00:00Z'))
    del old['anchor']
    (tmp_path / 'state.json').write_text(json.dumps(old))
    sc, _ = _launch(tmp_path, base, 0.5, '2026-11-29T10:00:00Z')
    r = record_of(tmp_path)
    assert r['how'] == 'auto' and r['anchor']['when'] == '2026-10-01T00:00:00Z' and r['anchor']['how'] == 'owner'
