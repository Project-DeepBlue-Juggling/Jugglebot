"""Tests for the offline plumb-line tool (``tools/plumb_line_gravity.py``).

The tool runs ``jugglebot.plumb_line`` over a recorded ``/mocap_data`` stream. Its core
takes an iterable of ``(t_s, points Nx3)``, so these tests feed synthetic frame streams
(a bracket from the committed template, a pendulum tip with a swing envelope, decoys) and
need no bag or ``mcap``. Pinned: the known vector comes back; a recording that starts
swinging hard picks a late window; a never-damped one yields no result and lists
SWING_TOO_LARGE; no bracket in view; the pendulum-period check; outputs only under
``--out``; ``--write-state`` refuses on a failed run and writes on a good one.

Seeded numpy only, files under ``tmp_path`` only: safe under xdist.
"""
from __future__ import annotations

import json
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _p in (os.path.join(_REPO_ROOT, 'tools'), os.path.join(_REPO_ROOT, 'ros_ws', 'src', 'jugglebot')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import plumb_line_gravity as tool  # noqa: E402
from jugglebot import plumb_line as pl  # noqa: E402
from jugglebot.tracking.ballistics import GRAVITY_MMPS2 as G  # noqa: E402

TPL = pl.load_plumb_template()
S0 = np.array([500.0, -300.0, 2300.0])
TRUE_DOWN = np.array([0.0044, 0.0084, -1.0])
TRUE_DOWN = TRUE_DOWN / np.linalg.norm(TRUE_DOWN)
L_MM = 1750.0
PERIOD = 2.0 * math.pi * math.sqrt(L_MM / G)        # 2.654 s
HZ = 30.0


def _rot_between(a, b):
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(a @ b)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1.0 + c)


class Stream:
    """Frames of bracket + decoys + a tip swinging with amplitude ``amp(t)`` (mm)."""

    def __init__(self, amp, period=PERIOD, bracket=True, noise=0.15, seed=3, n_decoys=30):
        self.rng = np.random.default_rng(seed)
        self.amp, self.period, self.noise = amp, period, noise
        R = _rot_between(TPL.design_down, TRUE_DOWN)
        t = S0 - R @ TPL.suspension_mm
        self.bracket = TPL.markers_mm @ R.T + t if bracket else np.empty((0, 3))
        self.susp = S0
        helper = np.array([1.0, 0.0, 0.0])
        self.e1 = np.cross(TRUE_DOWN, helper)
        self.e1 /= np.linalg.norm(self.e1)
        self.e2 = np.cross(TRUE_DOWN, self.e1)
        decoys = []
        while len(decoys) < n_decoys:
            p = np.array([self.rng.uniform(-3000, 3000), self.rng.uniform(-3000, 3000),
                          self.rng.uniform(0, 2800)])
            if np.hypot(*(p[:2] - S0[:2])) > 400.0:
                decoys.append(p)
        self.decoys = np.array(decoys)

    def tip(self, t):
        w = 2 * math.pi / self.period
        a = self.amp(t)
        return (self.susp + TRUE_DOWN * L_MM + self.e1 * a * math.cos(w * t)
                + self.e2 * 0.6 * a * math.sin(w * t))

    def frames(self, seconds, hz=HZ):
        for i in range(int(seconds * hz) + 1):
            t = i / hz
            P = np.vstack([self.bracket, self.decoys, self.tip(t)[None]])
            P = P + self.rng.normal(0.0, self.noise, P.shape)
            yield 1000.0 + t, P[self.rng.permutation(len(P))]


def damped(tau=6.0, a0=2.0, floor=0.0):
    return lambda t: a0 * math.exp(-t / tau) + floor


def args(tmp_path, **kw):
    d = dict(start=None, end=None, window=12.0, step=2.0, state_file=None, write_state=None,
             accept_pending=False, out=str(tmp_path / 'out'))
    d.update(kw)
    return SimpleNamespace(**d)


def expected_xy(down=TRUE_DOWN):
    return G * down[0] / -down[2], G * down[1] / -down[2]


def analyse(stream, seconds, reference=None, **kw):
    ref = reference or pl.config_reference((43.0, 83.0))
    return tool.analyse_frames(stream.frames(seconds), TPL, ref, **kw)


# ---------------------------------------------------------------------------

def test_damped_recording_recovers_the_known_vector_and_adopts():
    gx, gy = expected_xy()
    a = analyse(Stream(damped(tau=4.0, a0=2.0)), 40.0, reference=pl.config_reference((gx + 1.0, gy - 1.0)))
    assert a.context['passed'] and a.best.ok
    m = a.best.meas
    assert math.hypot(m.gx_mmps2 - gx, m.gy_mmps2 - gy) / G * 1000.0 < 0.3
    assert a.decision.outcome == pl.ADOPT
    assert a.counts['ambiguous'] == 0 and a.counts['no_bracket'] == 0
    assert a.counts['one_bracket'] == a.n_frames


def test_far_reference_is_pending_not_refused():
    gx, gy = expected_xy()
    ref = pl.config_reference((gx + 40.0, gy))                 # ~4 mrad away
    a = analyse(Stream(damped(tau=4.0)), 40.0, reference=ref)
    assert a.best.ok
    assert a.decision.outcome == pl.PENDING
    assert pl.R_DIRECTION_MOVED in [r.code for r in a.decision.reasons]


def test_hard_swing_then_damping_picks_a_late_window():
    a = analyse(Stream(damped(tau=8.0, a0=20.0)), 60.0)
    assert a.context['passed']
    early = [w for w in a.windows if w.t_start < 6.0]
    assert early and all(pl.R_SWING_TOO_LARGE in w.codes for w in early)
    assert a.best.t_start >= 20.0
    assert a.best.meas.swing_halfrange_mm <= pl.MAX_SWING_MM
    sw = a.context['swing_over_time']
    assert sw[0]['swing_halfrange_mm'] > 3 * sw[-1]['swing_halfrange_mm']


def test_never_damped_has_no_result_and_lists_swing_too_large():
    a = analyse(Stream(lambda t: 12.0), 30.0)
    assert not a.context['passed']
    assert all(not w.ok for w in a.windows)
    assert a.reason_windows[pl.R_SWING_TOO_LARGE] == len(a.windows)
    assert a.decision.outcome == pl.REFUSED


def test_no_bracket_in_view():
    a = analyse(Stream(damped(), bracket=False), 20.0)
    assert a.counts['no_bracket'] == a.n_frames and a.counts['one_bracket'] == 0
    assert not a.context['passed']
    assert a.reason_windows.get(pl.R_NO_VALID_FRAMES) == len(a.windows)
    assert a.decision.outcome == pl.REFUSED


def test_period_matches_pendulum():
    a = analyse(Stream(damped(tau=30.0, a0=4.0)), 40.0)
    p = a.context['pendulum']
    assert p['period_ok'] is True
    assert abs(p['period_s'] - PERIOD) < 0.1
    assert abs(p['expected_period_s'] - PERIOD) < 0.05


def test_period_mismatch_is_flagged_when_tip_is_not_the_plumb_bob():
    a = analyse(Stream(damped(tau=30.0, a0=4.0), period=1.0), 40.0)
    p = a.context['pendulum']
    assert p['period_ok'] is False
    assert abs(p['period_s'] - 1.0) < 0.1


def test_period_not_measurable_when_tip_is_still():
    a = analyse(Stream(lambda t: 0.0), 30.0)
    assert a.context['pendulum']['period_s'] is None
    assert a.context['pendulum']['period_ok'] is None


def test_feat27_check_bands():
    ok = tool.feat27_check(4.4 + 1.0, 8.5 - 1.0)
    assert [c['pass'] for c in ok] == [True, True]
    bad = tool.feat27_check(4.4, 8.5 + 2.0)
    assert [c['pass'] for c in bad] == [True, False]


def test_slice_frames_is_relative_to_the_first_frame():
    frames = [(100.0 + i, np.zeros((4, 3))) for i in range(20)]
    got = [t for t, _ in tool.slice_frames(frames, 5.0, 10.0)]
    assert got == [105.0 + i for i in range(6)]


# ---- CLI-level: outputs and --write-state -----------------------------------

def test_outputs_land_only_under_out_and_never_write_config(tmp_path):
    cfg = os.path.join(_REPO_ROOT, 'config', 'hardware_config.yaml')
    before = os.path.getmtime(cfg)
    ns = args(tmp_path)
    rc = tool.run(Stream(damped(tau=4.0)).frames(40.0), ns, 'synthetic')
    assert rc == 0
    out = tmp_path / 'out'
    assert sorted(p.name for p in out.iterdir()) == ['report.md', 'result.json']
    res = json.loads((out / 'result.json').read_text())
    assert res['bag'] == 'synthetic' and res['passed_quality'] is True
    assert res['decision']['outcome'] in (pl.ADOPT, pl.PENDING)
    assert [c['axis'] for c in res['feat27']] == ['x', 'y']
    assert res['template_source'].endswith('plumb_line.json')
    assert 'FEAT-27' in (out / 'report.md').read_text()
    assert os.path.getmtime(cfg) == before
    assert not (tmp_path / 'state.json').exists()


def test_write_state_refuses_on_a_failed_quality_run(tmp_path, capsys):
    state = tmp_path / 'state.json'
    ns = args(tmp_path, write_state=str(state))
    rc = tool.run(Stream(lambda t: 12.0).frames(30.0), ns, 'swinging')
    assert rc == 2
    assert not state.exists()
    assert 'REFUSED --write-state' in capsys.readouterr().err
    res = json.loads((tmp_path / 'out' / 'result.json').read_text())
    assert res['passed_quality'] is False
    assert pl.R_SWING_TOO_LARGE in res['window_reason_counts']


def test_write_state_writes_an_offline_record_on_a_good_run(tmp_path):
    state = tmp_path / 'state.json'
    ns = args(tmp_path, write_state=str(state))
    rc = tool.run(Stream(damped(tau=4.0)).frames(40.0), ns, 'good')
    assert rc == 0
    ref, why = pl.load_reference(str(state), (0.0, 0.0))
    assert why == [] and ref.source == 'plumb' and ref.how == 'offline' and ref.has_geometry
    gx, gy = expected_xy()
    assert math.hypot(ref.gx_mmps2 - gx, ref.gy_mmps2 - gy) / G * 1000.0 < 0.3


def test_state_file_is_the_reference_when_given(tmp_path):
    gx, gy = expected_xy()
    good = tmp_path / 'ref.json'
    pl.dump_reference(str(good), pl.PlumbReference(gx, gy, None, None, '2026-11-01T00:00:00', 'plumb', 'owner'))
    ns = args(tmp_path, state_file=str(good))
    tool.run(Stream(damped(tau=4.0)).frames(40.0), ns, 'withref')
    res = json.loads((tmp_path / 'out' / 'result.json').read_text())
    assert res['decision']['outcome'] == pl.ADOPT
    assert res['decision']['reference']['how'] == 'owner'
    assert abs(res['decision']['delta_mrad']) < 0.3


def test_missing_state_file_falls_back_to_config_and_says_so(tmp_path):
    ns = args(tmp_path, state_file=str(tmp_path / 'nope.json'))
    tool.run(Stream(damped(tau=4.0)).frames(40.0), ns, 'noref')
    res = json.loads((tmp_path / 'out' / 'result.json').read_text())
    assert res['decision']['reference']['source'] == 'config'
    assert any(pl.R_STATE_MISSING in r for r in res['reference_reasons'])


def _far_state(tmp_path):
    gx, gy = expected_xy()
    far = tmp_path / 'far.json'
    pl.dump_reference(str(far), pl.PlumbReference(gx + 40.0, gy, None, None, '2026-11-01T00:00:00Z',
                                                  'plumb', 'owner'))
    return str(far)


def test_write_state_does_not_write_a_pending_decision_without_accept_pending(tmp_path, capsys):
    state = tmp_path / 'state.json'
    ns = args(tmp_path, write_state=str(state), state_file=_far_state(tmp_path))     # ~4 mrad from the reference
    rc = tool.run(Stream(damped(tau=4.0)).frames(40.0), ns, 'pending')
    assert rc == 2 and not state.exists()
    err = capsys.readouterr().err
    assert 'NOT WRITTEN' in err and 'PENDING' in err and '--accept-pending' in err


def test_write_state_with_accept_pending_records_an_owner_acceptance(tmp_path, capsys):
    state = tmp_path / 'state.json'
    ns = args(tmp_path, write_state=str(state), state_file=_far_state(tmp_path), accept_pending=True)
    tool.run(Stream(damped(tau=4.0)).frames(40.0), ns, 'pending_accepted')
    ref, why = pl.load_reference(str(state), (0.0, 0.0))
    assert why == [] and ref.how == 'offline-owner' and ref.anchor is not None and ref.anchor.how == 'offline-owner'
    assert 'how=offline-owner' in capsys.readouterr().out


def test_write_state_never_writes_a_refused_decision_even_with_accept_pending(tmp_path, capsys):
    state = tmp_path / 'state.json'
    ns = args(tmp_path, write_state=str(state), accept_pending=True)
    rc = tool.run(Stream(lambda t: 12.0).frames(30.0), ns, 'swinging_accept')
    assert rc == 2 and not state.exists()
    assert 'REFUSED --write-state' in capsys.readouterr().err


def test_the_adopt_case_still_writes_how_offline(tmp_path):
    state = tmp_path / 'state.json'
    ns = args(tmp_path, write_state=str(state), accept_pending=True)      # the flag changes nothing for ADOPT
    tool.run(Stream(damped(tau=4.0)).frames(40.0), ns, 'adopt')
    ref, _ = pl.load_reference(str(state), (0.0, 0.0))
    assert ref.how == 'offline' and ref.anchor is not None


def test_the_report_prints_sigma_against_its_gate(tmp_path, capsys):
    tool.run(Stream(damped(tau=4.0)).frames(40.0), args(tmp_path), 'sigma')
    out = capsys.readouterr().out
    assert f'gate {pl.MAX_SIGMA_MRAD:g} mrad' in out and 'PASS' in out
