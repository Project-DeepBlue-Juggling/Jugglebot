"""P3a: the executor's ONLINE admissibility path (``SkillExecutor(checker=)``,
``plans/archived/learner-generalisation.md`` P3a, `motion/skills/INVARIANTS.md` I-ADMIT-1).

Recipe table (driver, working point, expected code):

=====================================  ===========================  ==========================================
driver                                 working point                expected
=====================================  ===========================  ==========================================
REAL planner: ``check_segment`` of     OLD 350 / 5000 / 200000 /     candidate (0, +10) mm passes (1 check);
the stand-in, fresh origin at t=0      4500, pose, Apex 0.95,       candidate (+30, 0) mm refused (LIMIT_VEL),
from the probe ``Cell``'s seed (the    Dwell 0.27, site (62.5, 0)   resolved off it (2-3 checks); y_d
partner launch THROW's release),       (``online_check_replay``)    (+30, 0) mm with no Learner refused ->
mapped to a verdict as that file's PIN does                              NO_ADMISSIBLE_COMMAND, nothing installed
scripted checker (records calls,       n/a                          plumbing: call counts, the stand-in's
answers a fixed verdict)                                            geometry, unevaluated -> refused
spy on ``throw_envelope.evaluate``     n/a (closed form)            called on the carried Throw, the launch
(optionally refusing one flight)                                    THROW and the hop; refusal -> step /
                                                                    model / NO_ADMISSIBLE_COMMAND
=====================================  ===========================  ==========================================

The executor's own installer is a recording fake throughout: what is under
test is which COMMAND reaches the installer, and whether one does at all.
The REAL-planner checker ignores the dispatch instant and plans the stand-in
from the probe cell's seed at ``t_now_s = 0`` (the schedule below is built on
the cell's own clock: catch at ``tau``, release at ``tau + DWELL``), exactly
the PIN against the probe in ``tests/motion/test_skills_admissible_online.py``.
"""

from __future__ import annotations

import dataclasses
import importlib.util
import math
import os

import numpy as np
import pytest

from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.skills import admissible as adm
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as st
from jugglebot.motion.skills.schedule import Schedule, Skill
from jugglebot.motion.trajectory import ballistics_bc as bal

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
_PROBE = os.path.join(_ROOT, 'tools', 'probes', 'admissible_obviation',
                      'online_check_replay.py')
_OLD_LIMITS = (350.0, 5000.0, 200000.0, 4500.0)
_APEX = 0.95
_SITE_MM = (62.5, 0.0)


@pytest.fixture(scope='module')
def probe():
    spec = importlib.util.spec_from_file_location('online_check_replay', _PROBE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def cell(probe):
    limits = probe.asw.sitting_limits(*_OLD_LIMITS)
    c = probe.Cell(_SITE_MM, _APEX, limits, StewartGeometry(),
                   sg.SegmentConfig(planner_mode='pose'))
    assert c.ok, c.code
    return c


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

class _Installer:
    def __init__(self):
        self.calls = []

    def __call__(self, kind, terminal, t_now_s, ball_id=None):
        self.calls.append((kind, terminal, t_now_s, ball_id))
        return ex.InstallResult(True, 'OK', 'ok', 0.0, splice_k=0)


class _RealChecker:
    """``check_segment`` of the stand-in from the cell's seed at t = 0."""

    def __init__(self, cell):
        self.cell = cell
        self.calls = []

    def __call__(self, kind, terminal, t_abs_s, *, ball_id):
        c = self.cell
        chk = ex.check_segment(None, c.seed, kind, terminal, 0.0, cfg=c.cfg,
                               limits=c.limits, geom=c.geom)
        if not chk.planned:
            v = adm.CommandVerdict(False, chk.margin, chk.code, True)
        else:
            ok = chk.margin >= 0.0
            v = adm.CommandVerdict(ok, chk.margin, 'OK' if ok else 'MARGIN',
                                   True)
        self.calls.append((kind, terminal, t_abs_s, ball_id, v))
        return v


class _ScriptedChecker:
    def __init__(self, verdict=None, raises=None):
        self.verdict = verdict or adm.CommandVerdict(True, 0.5, 'OK', True)
        self.raises = raises
        self.calls = []

    def __call__(self, kind, terminal, t_abs_s, *, ball_id):
        self.calls.append((kind, terminal, t_abs_s, ball_id))
        if self.raises is not None:
            raise self.raises
        return self.verdict


class _Learner:
    """A fixed command; optionally a forward model ``y_hat = u + bias``."""

    def __init__(self, u, bias_xy=None, raise_value_error=False):
        self.u = np.asarray(u, dtype=float)
        self.bias = None if bias_xy is None else np.asarray(bias_xy, float)
        self.raise_value_error = raise_value_error
        self.calls = 0
        if bias_xy is None:
            self.local_model = None

    def command(self, x, y_d):
        self.calls += 1
        if self.raise_value_error:
            raise ValueError('neighbourhood weights underflowed to 0')
        return self.u.copy()

    def local_model(self, x, y_d):   # replaced by None when no bias
        return (self.u.copy(), np.eye(3),
                self.u + np.array([self.bias[0], self.bias[1], 0.0]))


def _site():
    return st.Site('S', np.array([_SITE_MM[0], _SITE_MM[1], st.CATCH_CUP_Z_MM]))


def _catch_schedule(cell, y_d_xy=(0.0, 0.0), shadow=False, release_site=None,
                    extra=()):
    """ONE catch-with-throw at S on the probe cell's clock (catch at ``tau``,
    release ``tau + DWELL``), aimed by the tracker (no previous release)."""
    s = cell.site
    tau = sc.transit_s(cell.T, cell_dwell())
    tt = sc.ThenThrow(t_release_abs_s=tau + cell_dwell(),
                      y_d=(np.asarray(y_d_xy, dtype=float), _APEX), target=s,
                      shadow_landing=shadow, release_site=release_site)
    sk = Skill(kind=sg.CATCH, ball_id=1, site=s, t_abs_s=tau, window_s=0.25,
               then_throw=tt)
    return Schedule(pattern='columns', skills=(sk,) + tuple(extra),
                    flight_s=cell.T, beat_s=cell.T, transit_s=tau,
                    dwell_s=cell_dwell(), t0_abs_s=0.0)


def cell_dwell():
    return 0.27


def _landing(cell, dx_mm=0.0):
    tau = sc.transit_s(cell.T, cell_dwell())
    return ex.Landing(
        pos_mm=cell.site.catch_site_mm() + np.array([dx_mm, 0.0, 0.0]),
        vel_mm_s=bal.arrival_velocity(cell.takeoff, cell.T),
        t_land_abs_s=tau, from_fit=True)


def _run_catch(cell, checker, learner=None, y_d_xy=(0.0, 0.0), **kw):
    sch = _catch_schedule(cell, y_d_xy=y_d_xy,
                          shadow=kw.pop('shadow', False))
    inst = _Installer()
    state = {'landing': _landing(cell)}
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: state['landing'],
                         learner=learner, checker=checker, **kw)
    lines = x.tick(sch.skills[0].dispatch_s())
    return sch, inst, x, lines, state


def _then_throw(inst):
    kinds = [c[0] for c in inst.calls]
    assert kinds == [sg.CATCH], kinds
    return inst.calls[0][1].then_throw


def _commanded_xy_mm(cell, then):
    """The installed carried throw's commanded landing offset (mm) about the
    site's catch point (zero fly-back: the tracker landing sits on the site,
    so the release offset is zero)."""
    return (np.asarray(then.target_mm)[:2]
            - cell.site.catch_site_mm()[:2])


# ---------------------------------------------------------------------------
# (1) REAL planner at the OLD working point
# ---------------------------------------------------------------------------

def test_a_passing_candidate_is_installed_unchanged_after_one_check(cell):
    chk = _RealChecker(cell)
    _s, inst, x, lines, _st = _run_catch(
        cell, chk, learner=_Learner([0.0, 0.010, _APEX]))
    assert not x.attempt_ended, x.end_message
    assert len(chk.calls) == 1 and chk.calls[0][4].ok
    then = _then_throw(inst)
    np.testing.assert_allclose(_commanded_xy_mm(cell, then), [0.0, 10.0],
                               atol=1e-9)
    assert then.flight_s == pytest.approx(sc.flight_s(_APEX), abs=1e-12)
    assert any('ADMISSIBILITY skill 0' in ln and 'passed m=' in ln
               for ln in lines)


def test_an_out_of_margin_learner_command_is_never_installed_as_commanded(cell):
    """(+30, 0) mm at the old point: the stand-in is refused LIMIT_VEL (the
    leg velocity headroom at 350 mm/s), the model command passes, and the
    command installed is the stepped point (or the model) -- never +30 mm."""
    chk = _RealChecker(cell)
    _s, inst, x, lines, _st = _run_catch(
        cell, chk, learner=_Learner([0.030, 0.0, _APEX]))
    assert not x.attempt_ended, x.end_message
    verdicts = [c[4] for c in chk.calls]
    assert verdicts[0].code == 'LIMIT_VEL' and not verdicts[0].ok
    assert verdicts[1].ok                       # the model command
    assert len(verdicts) in (2, 3)
    got = _commanded_xy_mm(cell, _then_throw(inst))
    assert got[0] < 30.0 - 1.0 and abs(got[1]) < 1e-9, got
    if len(verdicts) == 3 and verdicts[2].ok:
        assert got[0] > 0.0                     # stepped toward the candidate
    _x, u_dy, _a = x._u_cache[0]
    np.testing.assert_allclose(u_dy * 1000.0, got, atol=1e-9)
    assert any('refused LIMIT_VEL' in ln and '->' in ln for ln in lines)


def test_a_refused_model_command_ends_the_attempt_before_any_install(cell):
    """No Learner, the schedule's own y_d (+30, 0) mm: candidate == model,
    refused on the real planner -> NO_ADMISSIBLE_COMMAND after ONE check."""
    chk = _RealChecker(cell)
    _s, inst, x, lines, _st = _run_catch(cell, chk, y_d_xy=(0.030, 0.0))
    assert x.attempt_ended and x.end_code == ex.NO_ADMISSIBLE_COMMAND
    assert inst.calls == []
    assert len(chk.calls) == 1
    assert 'LIMIT_VEL' in x.end_message


def _landing_lines(lines):
    return [ln for ln in lines if 'ADMISSIBILITY-LANDING skill 0' in ln]


def test_the_check_logs_the_catch_landing_it_planned_against_once(cell):
    """BUG-87: one ``ADMISSIBILITY-LANDING`` line per checked skill, naming the
    (clamped) landing the online check used, its time, how far ahead it is
    and the aim's source -- on a passing check."""
    chk = _RealChecker(cell)
    sch, _i, x, lines, st = _run_catch(
        cell, chk, learner=_Learner([0.0, 0.010, _APEX]))
    got = _landing_lines(lines)
    assert len(got) == 1, lines
    lnd = st['landing']
    t_now = sch.skills[0].dispatch_s()
    p = lnd.pos_mm
    assert ('catch landing (%.1f, %.1f, %.1f) mm at t=%.3f s (%+.3f s ahead), '
            'source=%s' % (p[0], p[1], p[2], lnd.t_land_abs_s,
                           lnd.t_land_abs_s - t_now, ex.AIM_TRACKER)) in got[0]


def test_the_landing_line_is_logged_when_the_check_refuses(cell):
    """BUG-87: a refused check still logs the landing it planned against,
    and the note rides out ahead of the NO_ADMISSIBLE_COMMAND END line."""
    chk = _RealChecker(cell)
    _s, _i, x, lines, _st = _run_catch(cell, chk, y_d_xy=(0.030, 0.0))
    assert x.attempt_ended and x.end_code == ex.NO_ADMISSIBLE_COMMAND
    got = _landing_lines(lines)
    assert len(got) == 1, lines
    end_at = next(i for i, ln in enumerate(lines) if ' END ' in ln)
    assert lines.index(got[0]) < end_at, lines


# ---------------------------------------------------------------------------
# (2) scripted checker: plumbing
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('checker', [
    _ScriptedChecker(adm.CommandVerdict(False, float('nan'),
                                        'SOLVER_UNAVAILABLE', False)),
    _ScriptedChecker(raises=RuntimeError('service timed out')),
], ids=['unevaluated', 'raises'])
def test_an_unevaluated_check_ends_the_attempt_before_any_install(cell,
                                                                  checker):
    checker.calls = []
    _s, inst, x, _l, _st = _run_catch(cell, checker,
                                      learner=_Learner([0.01, 0.0, _APEX]))
    assert x.attempt_ended and x.end_code == ex.NO_ADMISSIBLE_COMMAND
    assert inst.calls == []
    assert 'check unavailable' in x.end_message
    assert len(checker.calls) == 1


def test_the_command_is_checked_once_and_a_resend_reuses_it(cell):
    chk = _ScriptedChecker()
    sch, inst, x, _l, state = _run_catch(cell, chk,
                                         learner=_Learner([0.004, 0.0, _APEX]))
    assert len(chk.calls) == 1 and len(inst.calls) == 1
    first = _commanded_xy_mm(cell, inst.calls[0][1].then_throw)
    state['landing'] = _landing(cell, dx_mm=12.0)
    x.tick(sch.skills[0].dispatch_s() + 0.05)
    assert len(inst.calls) == 2, 'the re-send did not fire'
    assert len(chk.calls) == 1                  # never re-checked
    _x, u_dy, _a = x._u_cache[0]
    np.testing.assert_allclose(u_dy * 1000.0, first, atol=1e-9)


def test_the_lateral_authority_clamps_the_candidate_before_the_check(cell):
    chk = _ScriptedChecker()
    _s, inst, _x, lines, _st = _run_catch(
        cell, chk, learner=_Learner([0.080, -0.080, _APEX]),
        lateral_authority_m=0.020)
    standin = chk.calls[0][1]
    np.testing.assert_allclose(
        standin.landing_mm[:2] - cell.site.catch_site_mm()[:2],
        [20.0, -20.0], atol=1e-9)
    np.testing.assert_allclose(_commanded_xy_mm(cell, _then_throw(inst)),
                               [20.0, -20.0], atol=1e-9)
    assert any('u=(+20.0, -20.0) mm' in ln for ln in lines)


def test_the_standin_is_planned_at_the_predicted_landing(cell):
    """A biased forward model (y_hat = u + (-15, +5) mm) moves the STAND-IN
    landing (and its same-site release, which rides it), not the command."""
    chk = _ScriptedChecker()
    _s, inst, _x, _l, _st = _run_catch(
        cell, chk, learner=_Learner([0.010, 0.0, _APEX],
                                    bias_xy=(-0.015, 0.005)))
    standin = chk.calls[0][1]
    want = cell.site.catch_site_mm()[:2] + np.array([-5.0, 5.0])
    np.testing.assert_allclose(standin.landing_mm[:2], want, atol=1e-9)
    np.testing.assert_allclose(standin.then_throw.site_mm[:2], want,
                               atol=1e-9)
    real = _landing(cell)
    assert standin.t_land_s == real.t_land_abs_s
    np.testing.assert_allclose(standin.landing_vel_mm_s, real.vel_mm_s)
    np.testing.assert_allclose(_commanded_xy_mm(cell, _then_throw(inst)),
                               [10.0, 0.0], atol=1e-9)


def test_a_carried_fold_standin_releases_at_the_release_site(cell):
    q = st.Site('Q', np.array([-_SITE_MM[0], 0.0, st.CATCH_CUP_Z_MM]))
    s = cell.site
    tau = sc.transit_s(cell.T, cell_dwell())
    tt = sc.ThenThrow(t_release_abs_s=tau + cell_dwell(),
                      y_d=(np.zeros(2), _APEX), target=s, release_site=q)
    sk = Skill(kind=sg.CATCH, ball_id=1, site=s, t_abs_s=tau, window_s=0.25,
               then_throw=tt)
    sch = Schedule(pattern='oval', skills=(sk,), flight_s=cell.T,
                   beat_s=cell.T, transit_s=tau, dwell_s=cell_dwell(),
                   t0_abs_s=0.0)
    chk = _ScriptedChecker()
    x = ex.SkillExecutor(sch, _Installer(), tracker=lambda b: _landing(cell),
                         learner=_Learner([0.010, 0.0, _APEX]), checker=chk)
    x.tick(sk.dispatch_s())
    standin = chk.calls[0][1]
    np.testing.assert_allclose(standin.then_throw.site_mm, q.throw_site_mm())
    np.testing.assert_allclose(standin.landing_mm[:2] - s.catch_site_mm()[:2],
                               [10.0, 0.0], atol=1e-9)


def test_a_learner_value_error_still_refuses_on_the_online_path(cell):
    chk = _ScriptedChecker()
    _s, inst, x, _l, _st = _run_catch(
        cell, chk, learner=_Learner([0.0, 0.0, _APEX], raise_value_error=True))
    assert x.end_code == ex.NO_ADMISSIBLE_COMMAND and inst.calls == []
    assert chk.calls == [] and 'finite' in x.end_message


def test_a_learner_value_error_refuses_with_no_checker_too(cell):
    """The same refusal on the checker-less path (the sim and tests without a
    checker): a Learner that cannot produce a finite command ends the Attempt
    by name before any install. Pinned until 2026-11-06 by the box-era
    `test_a_learner_value_error_ends_the_attempt_like_an_empty_box`."""
    _s, inst, x, _l, _st = _run_catch(
        cell, None, learner=_Learner([0.0, 0.0, _APEX], raise_value_error=True))
    assert x.end_code == ex.NO_ADMISSIBLE_COMMAND and inst.calls == []
    assert 'finite' in x.end_message


def test_a_shadow_landing_carried_throw_bypasses_the_checker(cell):
    chk = _ScriptedChecker()
    learner = _Learner([0.030, 0.0, 1.2])
    _s, inst, _x, _l, _st = _run_catch(cell, chk, learner=learner,
                                       shadow=True)
    assert chk.calls == [] and learner.calls == 0
    then = _then_throw(inst)
    np.testing.assert_allclose(_commanded_xy_mm(cell, then), [0.0, 0.0])
    assert then.flight_s == pytest.approx(sc.flight_s(_APEX))


# ---------------------------------------------------------------------------
# (3) T-U8: the envelope (spy on throw_envelope.evaluate)
# ---------------------------------------------------------------------------

class _EnvSpy:
    """Wraps ``throw_envelope.evaluate``; refuses the flights in ``refuse``
    (``'all'`` = every flight) with bound ``TEST``."""

    def __init__(self, real, refuse=()):
        self.real = real
        self.refuse = refuse
        self.calls = []

    def __call__(self, flight_s, speed_mps):
        self.calls.append((float(flight_s), float(speed_mps)))
        if self.refuse == 'all' or any(abs(flight_s - f) < 1e-9
                                       for f in self.refuse):
            return ex.throw_envelope.ThrowEnvelopeVerdict(False, 'TEST', 'x')
        return self.real(flight_s, speed_mps)


@pytest.fixture
def env_spy(monkeypatch):
    def make(refuse=()):
        spy = _EnvSpy(ex.throw_envelope.evaluate, refuse)
        monkeypatch.setattr(ex.throw_envelope, 'evaluate', spy)
        return spy
    return make


_P1, _P2 = st.columns_sites(100.0)


def _throw_run(checker, learner=None, entry_hop=False, shadow=False):
    sk = Skill(kind=sg.THROW, ball_id=0, site=_P1, t_abs_s=10.4,
               window_s=0.4, y_d=(np.zeros(2), _APEX),
               target=_P2 if (entry_hop or shadow) else _P1,
               entry_hop=entry_hop, shadow_landing=shadow)
    sch = Schedule(pattern='self_toss', skills=(sk,),
                   flight_s=sc.flight_s(_APEX), beat_s=1.0, transit_s=0.6,
                   dwell_s=0.27, t0_abs_s=10.0)
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, learner=learner, checker=checker)
    lines = x.tick(sk.dispatch_s())
    return inst, x, lines


def test_the_envelope_is_evaluated_on_the_carried_throw(cell, env_spy):
    spy = env_spy()
    _s, inst, _x, _l, _st = _run_catch(cell, _ScriptedChecker(),
                                       learner=_Learner([0.01, 0.0, _APEX]))
    then = _then_throw(inst)
    assert len(spy.calls) == 1
    flight, speed = spy.calls[0]
    assert flight == pytest.approx(sc.flight_s(_APEX), abs=1e-12)
    v = bal.launch_velocity(then.site_mm, then.target_mm, then.flight_s)
    assert speed == pytest.approx(float(np.linalg.norm(v)) / 1000.0,
                                  abs=1e-12)


def test_the_envelope_is_evaluated_on_a_launch_throw_and_no_check_is_solved(
        env_spy):
    spy = env_spy()
    chk = _ScriptedChecker()
    inst, x, lines = _throw_run(chk, learner=_Learner([0.004, 0.0, 0.9]))
    assert len(spy.calls) == 1 and chk.calls == []
    term = inst.calls[0][1]
    assert term.flight_s == pytest.approx(sc.flight_s(0.9))
    np.testing.assert_allclose(term.target_mm,
                               _P1.catch_site_mm() + [4.0, 0.0, 0.0])
    assert any('passed the envelope' in ln for ln in lines)


def test_a_holding_start_takes_the_envelope_and_no_apex_clip_and_no_check(env_spy):
    """The hop's apex-only clip to a same-site box is retired (P3c); online
    the learner's 0.93 apex is commanded as is, judged by the envelope
    only."""
    spy = env_spy()
    chk = _ScriptedChecker()
    inst, x, _l = _throw_run(chk, learner=_Learner([0.0, 0.0, 0.93]),
                             entry_hop=True)
    assert len(spy.calls) == 1 and chk.calls == []
    assert inst.calls[0][1].flight_s == pytest.approx(sc.flight_s(0.93))


def test_a_shadow_landing_throw_bypasses_the_envelope_and_the_checker(
        env_spy):
    spy = env_spy(refuse='all')
    chk = _ScriptedChecker()
    inst, x, _l = _throw_run(chk, learner=_Learner([0.03, 0.0, 1.2]),
                             shadow=True)
    assert spy.calls == [] and chk.calls == [] and len(inst.calls) == 1
    assert inst.calls[0][1].flight_s == pytest.approx(sc.flight_s(_APEX))


def test_an_envelope_refused_launch_throw_falls_back_to_the_model(env_spy):
    spy = env_spy(refuse=(sc.flight_s(1.2),))
    inst, x, lines = _throw_run(_ScriptedChecker(),
                                learner=_Learner([0.004, 0.0, 1.2]))
    assert len(spy.calls) == 2
    term = inst.calls[0][1]
    assert term.flight_s == pytest.approx(sc.flight_s(_APEX))
    np.testing.assert_allclose(term.target_mm, _P1.catch_site_mm())
    assert any('refused ENVELOPE:TEST' in ln and 'model command' in ln
               for ln in lines)


@pytest.mark.parametrize('entry_hop', [False, True], ids=['launch', 'hop'])
def test_an_envelope_refused_throw_and_model_end_the_attempt(env_spy,
                                                             entry_hop):
    env_spy(refuse='all')
    inst, x, _l = _throw_run(_ScriptedChecker(),
                             learner=_Learner([0.004, 0.0, 1.2]),
                             entry_hop=entry_hop)
    assert x.attempt_ended and x.end_code == ex.NO_ADMISSIBLE_COMMAND
    assert inst.calls == [] and 'ENVELOPE:TEST' in x.end_message


def test_an_apex_only_envelope_refused_candidate_resolves_to_the_model(
        cell, env_spy):
    """Candidate apex 1.2 refused by the envelope (no solve); the model's
    0.95 passes its check. An apex-only candidate has no xy line, so the
    1 mm back-off consumes it and the MODEL command is installed after ONE
    checker call (``admissible.resolve_command``'s apex-only rule)."""
    env_spy(refuse=(sc.flight_s(1.2),))
    chk = _ScriptedChecker()
    _s, inst, x, lines, _st = _run_catch(cell, chk,
                                         learner=_Learner([0.0, 0.0, 1.2]))
    assert not x.attempt_ended, x.end_message
    assert len(chk.calls) == 1
    then = _then_throw(inst)
    assert then.flight_s == pytest.approx(sc.flight_s(_APEX), abs=1e-12)
    assert any('refused ENVELOPE:TEST' in ln and 'model command' in ln
               for ln in lines)


def test_an_envelope_refused_carried_candidate_with_xy_steps(cell, env_spy):
    env_spy(refuse=(sc.flight_s(1.2),))
    chk = _ScriptedChecker()
    _s, inst, x, lines, _st = _run_catch(cell, chk,
                                         learner=_Learner([0.010, 0.0, 1.2]))
    assert not x.attempt_ended, x.end_message
    assert len(chk.calls) == 2                  # model + stepped
    then = _then_throw(inst)
    s2 = 0.5 - 0.001 / 0.010
    assert then.flight_s == pytest.approx(
        sc.flight_s(_APEX + s2 * (1.2 - _APEX)), abs=1e-9)
    np.testing.assert_allclose(_commanded_xy_mm(cell, then), [10.0 * s2, 0.0],
                               atol=1e-9)
    assert any('stepped to' in ln for ln in lines)


def test_an_envelope_refused_carried_candidate_and_model_end_the_attempt(
        cell, env_spy):
    env_spy(refuse='all')
    chk = _ScriptedChecker()
    _s, inst, x, _l, _st = _run_catch(cell, chk,
                                      learner=_Learner([0.010, 0.0, 1.2]))
    assert x.attempt_ended and x.end_code == ex.NO_ADMISSIBLE_COMMAND
    assert inst.calls == [] and chk.calls == []


# ---------------------------------------------------------------------------
# (4) checker=None: the candidate is commanded as is (the box path is retired)
# ---------------------------------------------------------------------------

def test_no_checker_commands_the_candidate_as_is_and_a_checker_judges_it(
        env_spy):
    """Without a checker the Learner's authority-clipped candidate IS the
    command: no clip, no envelope, no refusal (the box that used to clip it to
    +2 mm is retired, P3c). With a checker the same candidate is judged by
    the online check (a passing one is commanded unchanged here too)."""
    spy = env_spy()
    learner = _Learner([0.010, 0.0, _APEX])
    inst, x, _l = _throw_run(None, learner=learner)
    assert not x.attempt_ended, x.end_message
    np.testing.assert_allclose(inst.calls[0][1].target_mm,
                               _P1.catch_site_mm() + [10.0, 0.0, 0.0])
    assert inst.calls[0][1].flight_s == pytest.approx(sc.flight_s(_APEX))
    assert spy.calls == []                      # no envelope without a checker
    inst, _x, _l = _throw_run(_ScriptedChecker(), learner=learner)
    np.testing.assert_allclose(inst.calls[0][1].target_mm,
                               _P1.catch_site_mm() + [10.0, 0.0, 0.0])


def test_no_checker_applies_the_lateral_authority_to_the_candidate():
    """The one bound that survives without a checker: the per-axis lateral
    authority about ``y_d``."""
    sk = Skill(kind=sg.THROW, ball_id=0, site=_P1, t_abs_s=10.4,
               window_s=0.4, y_d=(np.zeros(2), _APEX), target=_P1)
    sch = Schedule(pattern='self_toss', skills=(sk,),
                   flight_s=sc.flight_s(_APEX), beat_s=1.0, transit_s=0.6,
                   dwell_s=0.27, t0_abs_s=10.0)
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, learner=_Learner([0.080, -0.080, _APEX]),
                         lateral_authority_m=0.020)
    x.tick(sk.dispatch_s())
    np.testing.assert_allclose(inst.calls[0][1].target_mm,
                               _P1.catch_site_mm() + [20.0, -20.0, 0.0])


# ---------------------------------------------------------------------------
# (5) the EARLY command (the P3a logbook entry's Discussion): the eager form of the check
# ---------------------------------------------------------------------------
#
# Driver: a THROW of ball 1 at _P1, then the CATCH-with-throw of that ball
# (window = the flight, so its base is the release: the columns handoff
# shape). The catch's prior is the THROW's y_d landing (no tracker unless a
# test wires one), so the early rule (c) has a side-effect-free landing.
# Every checker here is scripted unless named REAL.

_FLIGHT = sc.flight_s(_APEX)
_T_REL = 10.0


class _SeqLearner:
    """``command`` answers ``us[i]`` on its i-th call (the last one after);
    optional ``predict`` = ``u + predict_bias`` (a learned prior)."""

    def __init__(self, us, predict_bias=None):
        self.us = [np.asarray(u, dtype=float) for u in us]
        self.n = 0
        self.local_model = None
        if predict_bias is not None:
            bias = np.array([predict_bias[0], predict_bias[1], 0.0])
            self.predict = lambda x, u, y_d: np.asarray(u, float) + bias

    def command(self, x, y_d):
        u = self.us[min(self.n, len(self.us) - 1)]
        self.n += 1
        return u.copy()


def _throw_catch_schedule(early_throw_t=None, handoff=True):
    """``handoff`` = the catch carries ``HANDOFF_LEAD_S``, as
    ``schedule._assign_leads`` gives a skill whose base is the release (a
    PINNED splice); ``False`` = the kind's own install lead."""
    s = _P1
    t_land = _T_REL + _FLIGHT
    y_d = (np.zeros(2), _APEX)
    skills = []
    if early_throw_t is not None:      # ball 0, never caught: an outcome row
        skills.append(Skill(kind=sg.THROW, ball_id=0, site=_P2,
                            t_abs_s=early_throw_t, window_s=0.4, y_d=y_d,
                            target=_P2))
    skills.append(Skill(kind=sg.THROW, ball_id=1, site=s, t_abs_s=_T_REL,
                        window_s=0.4, y_d=y_d, target=s))
    tt = sc.ThenThrow(t_release_abs_s=t_land + 0.27, y_d=y_d, target=s)
    skills.append(Skill(kind=sg.CATCH, ball_id=1, site=s, t_abs_s=t_land,
                        window_s=_FLIGHT, then_throw=tt,
                        lead_s=sc.HANDOFF_LEAD_S if handoff else None))
    return Schedule(pattern='self_toss', skills=tuple(skills),
                    flight_s=_FLIGHT, beat_s=1.0, transit_s=0.6, dwell_s=0.27,
                    t0_abs_s=9.0)


def _early_exec(checker, learner, sch=None, **kw):
    sch = _throw_catch_schedule() if sch is None else sch
    inst = _Installer()
    rows = []
    x = ex.SkillExecutor(sch, inst, learner=learner, checker=checker,
                         on_experience=rows.append, **kw)
    return sch, inst, x


def _dispatch_throws(sch, x):
    for sk in sch.skills:
        if sk.kind == sg.THROW:
            x.tick(sk.dispatch_s())
    assert not x.attempt_ended, x.end_message


def test_the_early_path_checks_before_the_dispatch_and_not_at_it(cell):
    """The checker runs ONCE, at a tick before ``dispatch_s``; the dispatch
    makes ZERO checker calls, installs the early-resolved command, and the
    cache / pending row carry the DISPATCH-time ``x`` (a tracker fit +5 mm
    off the prior at dispatch: same-site fold, so x[2] = +0.005 m)."""
    chk = _ScriptedChecker()
    learner = _SeqLearner([[0.0, 0.0, _APEX], [0.004, 0.0, _APEX]])
    state = {'landing': None}
    sch, inst, x = _early_exec(chk, learner,
                               tracker=lambda b: state['landing'])
    _dispatch_throws(sch, x)
    catch = sch.skills[-1]
    t_d = catch.dispatch_s()
    t_early = t_d - 0.2
    x.tick(t_early)
    assert len(chk.calls) == 1 and chk.calls[0][2] == t_early < t_d
    assert x.dispatched == {0}
    state['landing'] = ex.Landing(
        pos_mm=_P1.catch_site_mm() + np.array([5.0, 0.0, 0.0]),
        vel_mm_s=np.array([0.0, 0.0, -4000.0]),
        t_land_abs_s=float(catch.t_abs_s), from_fit=True)
    lines = x.tick(t_d)
    assert len(chk.calls) == 1                  # nothing checked at dispatch
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    _x, u_dy, u_apex = x._u_cache[1]
    np.testing.assert_allclose(u_dy, [0.004, 0.0], atol=1e-12)
    assert u_apex == _APEX
    np.testing.assert_allclose(_x[2:4], [0.005, 0.0], atol=1e-12)
    pend = [p for p in x._pending_outcomes if p.ball_id == 1][-1]
    np.testing.assert_allclose(pend.x[2:4], [0.005, 0.0], atol=1e-12)
    then = inst.calls[1][1].then_throw
    np.testing.assert_allclose(
        then.target_mm[:2] - _P1.catch_site_mm()[:2]
        - x._offset_flyback_mm(1, catch.then_throw.y_d, _APEX)[:2],
        [4.0, 0.0], atol=1e-9)
    assert any('ADMISSIBILITY-EARLY skill 1: checked 200 ms before dispatch'
               in ln and 'early resolution is sent' in ln for ln in lines)
    assert any('ADMISSIBILITY skill 1:' in ln for ln in lines)


def test_no_early_check_outside_the_window_or_at_the_dispatch_tick():
    chk = _ScriptedChecker()
    sch, _inst, x = _early_exec(chk, _SeqLearner([[0.0, 0.0, _APEX]]))
    _dispatch_throws(sch, x)
    t_d = sch.skills[-1].dispatch_s()
    x.tick(t_d - ex.EARLY_COMMAND_MAX_S - 0.01)
    assert chk.calls == []
    x.tick(t_d)                                 # (d) fails: synchronous
    assert len(chk.calls) == 1 and chk.calls[0][2] == t_d


def test_a_pending_outcome_due_before_the_dispatch_holds_the_early_check():
    """Rule (b), driven through the REAL outcome path (no hand-poked rows):
    ball 0's throw is never caught, so its row finalises
    ``CAUGHT_WINDOW_S`` after its scheduled landing -- placed 0.10 s before
    the catch's dispatch, inside the 0.30 s early window. No early check
    may run while that row is pending; the first one runs on the tick after
    it finalised, and still before the dispatch."""
    t_d = _T_REL + _FLIGHT - _FLIGHT - sc.HANDOFF_LEAD_S
    t_fin = t_d - 0.10
    t_rel0 = t_fin - ex.CAUGHT_WINDOW_S - _FLIGHT
    sch = _throw_catch_schedule(early_throw_t=t_rel0)
    assert sch.skills[-1].dispatch_s() == pytest.approx(t_d)
    chk = _ScriptedChecker()
    sch, _inst, x = _early_exec(chk, _SeqLearner([[0.0, 0.0, _APEX]]), sch)
    _dispatch_throws(sch, x)
    ball0 = [p for p in x._pending_outcomes if p.ball_id == 0]
    assert len(ball0) == 1
    assert x._outcome_window(ball0[0])[1] == pytest.approx(t_fin)
    t = t_d - ex.EARLY_COMMAND_MAX_S + 0.001
    first = None
    while t < t_d and first is None:
        pending_before = any(p.ball_id == 0 for p in x._pending_outcomes)
        x.tick(t)
        if chk.calls:
            first = t
            assert not pending_before, 'checked with ball 0 still pending'
        t += 0.025
    assert first is not None and t_fin <= first < t_d
    assert not any(p.ball_id == 0 for p in x._pending_outcomes)


@pytest.mark.parametrize('moved, rechecked', [
    ((0.0005, 0.0, 0.0), False),
    ((0.0, -0.0009, 0.0015), False),
    ((0.002, 0.0, 0.0), True),
    ((0.0, 0.0, 0.003), True),
], ids=['0.5mm', '0.9mm+apex1.5mm', '2mm', 'apex3mm'])
def test_a_candidate_that_moved_past_the_tolerance_is_rechecked(moved,
                                                                rechecked):
    u0 = np.array([0.010, 0.0, _APEX])
    u1 = u0 + np.asarray(moved)
    chk = _ScriptedChecker()
    sch, inst, x = _early_exec(chk, _SeqLearner([[0.0, 0.0, _APEX], u0, u1]))
    _dispatch_throws(sch, x)
    t_d = sch.skills[-1].dispatch_s()
    x.tick(t_d - 0.1)
    assert len(chk.calls) == 1
    lines = x.tick(t_d)
    assert len(chk.calls) == (2 if rechecked else 1)
    if rechecked:
        assert chk.calls[1][2] == t_d
    _x, u_dy, u_apex = x._u_cache[1]
    sent = u1 if rechecked else u0
    np.testing.assert_allclose(u_dy, sent[:2], atol=1e-12)
    assert u_apex == pytest.approx(sent[2], abs=1e-12)
    want = ('candidate moved (%+.1f, %+.1f) mm apex %+.1f mm since the early '
            'check -> re-checked at dispatch'
            % (moved[0] * 1e3, moved[1] * 1e3, moved[2] * 1e3))
    assert any(want in ln for ln in lines) == rechecked
    assert any('early resolution is sent' in ln
               for ln in lines) == (not rechecked)


def test_an_early_refusal_ends_the_attempt_at_the_dispatch():
    refuse = adm.CommandVerdict(False, -0.2, 'LIMIT_VEL', True)
    chk = _ScriptedChecker(refuse)
    sch, inst, x = _early_exec(chk, None)       # no Learner: cand == model
    _dispatch_throws(sch, x)
    t_d = sch.skills[-1].dispatch_s()
    x.tick(t_d - 0.15)
    assert len(chk.calls) == 1 and not x.attempt_ended
    lines = x.tick(t_d)
    assert x.attempt_ended and x.end_code == ex.NO_ADMISSIBLE_COMMAND
    assert len(chk.calls) == 1                  # re-raised, not re-checked
    assert [c[0] for c in inst.calls] == [sg.THROW]
    assert 'LIMIT_VEL' in x.end_message
    assert any(ln.startswith('%.3f END %s at skill 1' % (
        t_d, ex.NO_ADMISSIBLE_COMMAND)) for ln in lines)


def test_an_unexpected_early_error_never_escapes_the_tick():
    """A Learner raising ``KeyError`` on the EARLY call only: the early tick
    raises nothing and stores no entry; the dispatch then computes and checks
    the command synchronously and installs."""
    class _RaisesOnce(_SeqLearner):
        def command(self, x, y_d):
            if self.n == 1:                     # call 0 = the THROW; 1 = early
                self.n += 1
                raise KeyError('early read')
            return super().command(x, y_d)

    chk = _ScriptedChecker()
    sch, inst, x = _early_exec(chk, _RaisesOnce([[0.0, 0.0, _APEX]]))
    _dispatch_throws(sch, x)
    t_d = sch.skills[-1].dispatch_s()
    x.tick(t_d - 0.2)                           # must not raise
    assert x._early_by_idx == {} and chk.calls == []
    assert not x.attempt_ended
    x.tick(t_d)
    assert len(chk.calls) == 1 and chk.calls[0][2] == t_d    # synchronous
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]


def test_early_command_off_checks_only_at_the_dispatch():
    chk = _ScriptedChecker()
    sch, inst, x = _early_exec(chk, _SeqLearner([[0.0, 0.0, _APEX]]),
                               early_command=False)
    _dispatch_throws(sch, x)
    t_d = sch.skills[-1].dispatch_s()
    for dt in (0.29, 0.2, 0.1, 0.01):
        x.tick(t_d - dt)
    assert chk.calls == [] and x._early_by_idx == {}
    lines = x.tick(t_d)
    assert len(chk.calls) == 1 and chk.calls[0][2] == t_d
    assert not any('ADMISSIBILITY-EARLY' in ln for ln in lines)


def test_a_non_handoff_carried_catch_is_checked_only_at_its_dispatch():
    """Rule (e): a CATCH-with-throw on the kind's own lead (not a pinned
    splice: a feed catch, a first catch after a REST) is never checked
    early, with ``early_command=True``, through the whole window."""
    chk = _ScriptedChecker()
    sch = _throw_catch_schedule(handoff=False)
    assert sch.skills[-1].lead_s != pytest.approx(sc.HANDOFF_LEAD_S)
    sch, inst, x = _early_exec(chk, _SeqLearner([[0.0, 0.0, _APEX]]), sch)
    _dispatch_throws(sch, x)
    t_d = sch.skills[-1].dispatch_s()
    for dt in (0.29, 0.2, 0.1, 0.01):
        x.tick(t_d - dt)
    assert chk.calls == [] and x._early_by_idx == {}
    lines = x.tick(t_d)
    assert len(chk.calls) == 1 and chk.calls[0][2] == t_d
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]
    assert not any('ADMISSIBILITY-EARLY' in ln for ln in lines)


def test_no_checker_makes_no_early_resolution():
    sch, inst, x = _early_exec(None, _SeqLearner([[0.0, 0.0, _APEX]]))
    _dispatch_throws(sch, x)
    t_d = sch.skills[-1].dispatch_s()
    x.tick(t_d - 0.1)
    assert x._early_by_idx == {} and 1 not in x._u_cache
    x.tick(t_d)
    assert [c[0] for c in inst.calls] == [sg.THROW, sg.CATCH]


def _side_effect_state(x):
    return dict(
        fit_latch=dict(x._fit_latch_by_idx),
        notes=list(x._pending_notes), identity=set(x._identity_refused),
        resend_notes=set(x._resend_notes), learned=set(x._learned_u),
        cache=sorted(x._u_cache), release=sorted(x._carried_release_mm),
        caught=sorted(x._carried_catch_xy_mm), dispatched=set(x.dispatched),
        live=x._live_catch)


@pytest.mark.parametrize('aim', [ex.AIM_TRACKER, ex.AIM_SCHEDULE])
def test_an_early_command_has_no_side_effects(aim):
    """Two executors ticked identically, early command ON vs OFF: after the
    early tick every piece of state the dispatch's aim / clamp / Learner
    path writes is IDENTICAL -- ``_fit_latch_by_idx``, ``_pending_notes``,
    the identity-refused set, the once-keys, the learned marks, the cache.
    The learned prior is 50 mm off the schedule landing
    with a 20 mm authority, so the clamp BITES (a ``note=True`` clamp would
    queue AIM-LATERAL-CLAMPED), and the tracker serves the WRONG ball's
    estimate (an identity-refused line on any tracker read)."""
    wrong = ex.Landing(pos_mm=_P2.catch_site_mm(),
                       vel_mm_s=np.array([0.0, 0.0, -4000.0]),
                       t_land_abs_s=_T_REL + _FLIGHT, from_fit=True)
    states, early = [], []
    for on in (True, False):
        chk = _ScriptedChecker()
        sch, _inst, x = _early_exec(
            chk, _SeqLearner([[0.0, 0.0, _APEX]], predict_bias=(0.05, 0.0)),
            tracker=lambda b: wrong, catch_aim_source=aim,
            lateral_authority_m=0.020,
            early_command=on)
        _dispatch_throws(sch, x)
        x.tick(sch.skills[-1].dispatch_s() - 0.2)
        states.append(_side_effect_state(x))
        early.append((len(chk.calls), dict(x._early_by_idx)))
    assert early[0][0] == 1 and 1 in early[0][1]
    assert early[1] == (0, {})
    assert states[0] == states[1]


# ---------------------------------------------------------------------------
# (6) the early command end to end, REAL planner: two-ball columns
# ---------------------------------------------------------------------------

_T0_ABS = 100.0
_DT = float(ex.hw.JB_TRAJ_KNOT_DT_S)


def test_a_columns_schedule_runs_with_every_carried_command_checked_early():
    """``compile_columns`` (R5 point: 125 mm, Apex 0.95, Dwell 0.27, 6
    throws) -> ``SkillExecutor(checker=, early_command=True)`` ->
    ``install_segment`` / ``check_segment`` on ONE local record, at the R5
    sitting limits (350 / 5000 / 200000), a perfect analytic tracker.

    Every non-shadow CATCH-with-throw is checked EARLY (inside
    ``[dispatch - EARLY_COMMAND_MAX_S, dispatch)``), never at its dispatch --
    except Ball B's first catch, thrown before ``t0``: no prior, so rule (c)
    holds it to the synchronous check -- and every install is accepted. And the early check is the check the
    dispatch would have run: re-checking the same stand-in at the dispatch
    instant on the record the dispatch installs onto gives the SAME margin
    (a handoff catch's splice snaps to the head's release knot whatever the
    instant, ``_snap_to_release``, so the seed is the same)."""
    from jugglebot.motion.trajectory.limits import TrajectoryLimits
    limits = TrajectoryLimits.from_config(ex.hw).with_sitting_limits(
        leg_vel_mmps=350.0, leg_acc_mmps2=5000.0, leg_jerk_mmps3=200000.0,
        hand_acc_rps2=float(ex.hw.JB_TRAJ_HAND_ACC_LIMIT_RPS2))
    geom = StewartGeometry()
    sites = st.columns_sites(125.0)
    sched = sc.compile_columns(
        sc.Pattern(sites=sites, apex_m=_APEX, dwell_s=0.27, n_throws=6),
        _T0_ABS)
    arrival = np.array([0.0, 0.0, -0.5 * 9806.0 * sched.flight_s])
    landings = {}
    for sk in sched.skills:
        if sk.kind == sg.CATCH:
            landings.setdefault(sk.ball_id, []).append(ex.Landing(
                pos_mm=sk.site.catch_site_mm(), vel_mm_s=arrival.copy(),
                t_land_abs_s=float(sk.t_abs_s), from_fit=True))
    clock = {'t': _T0_ABS - 1.0}

    def tracker(ball_id):
        for land in landings.get(ball_id, ()):
            if land.t_land_abs_s > clock['t'] - 0.05:
                return land
        return None

    state = {'record': None}
    installs, checks = [], []

    def installer(kind, terminal, t_now_s, ball_id=0):
        rec = state['record']
        seed = ex._rest_state_at(sites[0].rest_site_mm()) if rec is None else None
        new_rec, res, _seg = ex.install_segment(
            rec, seed, kind, terminal, t_now_s, limits=limits, geom=geom)
        assert res.accepted, '%s: %s' % (res.code, res.message)
        installs.append((kind, t_now_s, rec))
        state['record'] = new_rec
        return res

    def checker(kind, terminal, t_abs_s, *, ball_id):
        rec = state['record']
        chk = ex.check_segment(rec, None, kind, terminal, t_abs_s,
                               limits=limits, geom=geom)
        checks.append((kind, terminal, t_abs_s, rec, chk))
        ok = chk.planned and chk.margin >= 0.0
        return adm.CommandVerdict(ok, chk.margin,
                                  'OK' if ok else chk.code, True)

    execu = ex.SkillExecutor(sched, installer, tracker=tracker,
                             learner=_Learner([0.0, 0.0, _APEX]),
                             checker=checker, early_command=True)
    t_end = max(sk.t_abs_s for sk in sched.skills) + 0.5
    t = clock['t']
    while t < t_end and not execu.attempt_ended:
        clock['t'] = t
        execu.tick(t)
        t += _DT / 10.0
    assert not execu.attempt_ended, execu.end_message
    carried = [i for i, sk in enumerate(sched.skills)
               if sk.kind == sg.CATCH and sk.then_throw is not None
               and not sk.then_throw.shadow_landing]
    assert len(carried) >= 4
    assert len(checks) == len(carried)          # one check each, all early
    assert sorted(execu._u_cache) == sorted(
        set(carried) | {i for i, sk in enumerate(sched.skills)
                        if sk.kind == sg.THROW
                        or (sk.kind == sg.CATCH and sk.then_throw)})
    disp = {}
    for i, (kind, t_now, rec) in zip(
            [r[0] for r in execu.results], installs):
        disp[i] = (t_now, rec)
    n_sync = n_early = 0
    for (kind, terminal, t_chk, rec, chk), i in zip(checks, carried):
        assert kind == sg.CATCH and chk.planned and chk.margin >= 0.0, chk
        t_disp, rec_disp = disp[i]
        d_s = sched.skills[i].dispatch_s()
        if ex._previous_release(sched, i, sched.skills[i].ball_id) is None:
            # Ball B's first catch: thrown before t0, so no prior exists --
            # rule (c) has no side-effect-free landing; checked at dispatch.
            assert t_chk == t_disp >= d_s
            n_sync += 1
            continue
        assert d_s - ex.EARLY_COMMAND_MAX_S <= t_chk < d_s <= t_disp + 1e-9
        n_early += 1
        assert rec_disp is rec, 'an install landed between check and dispatch'
        again = ex.check_segment(rec, None, kind, terminal, t_disp,
                                 limits=limits, geom=geom)
        assert again.planned
        assert again.margin == pytest.approx(chk.margin, abs=1e-9)
    assert n_sync == 1 and n_early == len(carried) - 1 >= 3


# ---------------------------------------------------------------------------
# (7) the stand-in by where the ball is next caught: hop (reflect), cross-site
#     asymmetric (envelope only). Follow-up to the 2026-11-06 sim hop run,
#     whose model command was refused UNVERIFIED on a stand-in moved 250 mm.
# ---------------------------------------------------------------------------

_HOP_P4_LIMITS = (600.0, 8000.0, 200000.0, 4500.0)


def _hop_catch_schedule(site, target, T, takeoff_site=None, tau=None):
    """ONE same-site fold at ``site`` whose carried Throw goes to ``target``
    (the hop's catch shape), on the probe-cell clock; the tracker's landing
    arrives along the hop from ``target`` (``takeoff_site``). ``tau`` (the
    landing instant) defaults to the Columns transit."""
    tau = sc.transit_s(T, cell_dwell()) if tau is None else float(tau)
    tt = sc.ThenThrow(t_release_abs_s=tau + cell_dwell(),
                      y_d=(np.zeros(2), _APEX), target=target)
    sk = Skill(kind=sg.CATCH, ball_id=1, site=site, t_abs_s=tau,
               window_s=0.25, then_throw=tt)
    sch = Schedule(pattern='hop', skills=(sk,), flight_s=T, beat_s=T,
                   transit_s=tau, dwell_s=cell_dwell(), t0_abs_s=0.0)
    src = target if takeoff_site is None else takeoff_site
    v0 = bal.launch_velocity(src.throw_site_mm(), site.catch_site_mm(), T)
    landing = ex.Landing(pos_mm=site.catch_site_mm(),
                         vel_mm_s=bal.arrival_velocity(v0, T),
                         t_land_abs_s=tau, from_fit=True)
    return sch, landing


def test_a_hop_catch_is_checked_on_its_own_segment_reflected():
    s = st.Site('S', np.array([125.0, 0.0, st.CATCH_CUP_Z_MM]))
    q = st.Site('Q', np.array([-125.0, 0.0, st.CATCH_CUP_Z_MM]))
    sch, landing = _hop_catch_schedule(s, q, sc.flight_s(_APEX))
    chk = _ScriptedChecker()
    inst = _Installer()
    u = np.array([0.010, 0.004, _APEX])
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk,
                         learner=_Learner(u, bias_xy=(0.006, -0.002)))
    x.tick(sch.skills[0].dispatch_s())
    assert len(chk.calls) == 1
    standin = chk.calls[0][1]
    y_hat_mm = np.array([16.0, 2.0])               # u + bias
    want = s.catch_site_mm()[:2] - y_hat_mm         # reflected, at THIS site
    np.testing.assert_allclose(standin.landing_mm[:2], want, atol=1e-9)
    np.testing.assert_allclose(standin.then_throw.site_mm[:2], want,
                               atol=1e-9)           # release rides it
    fly = ex.SkillExecutor._flyback_for_offset_mm(-y_hat_mm, sch.skills[0]
                                                  .then_throw.y_d, _APEX)
    np.testing.assert_allclose(
        standin.then_throw.target_mm,
        q.catch_site_mm() + np.array([-10.0, -4.0, 0.0]) + fly, atol=1e-9)
    assert standin.t_land_s == landing.t_land_abs_s     # this Catch's clock
    np.testing.assert_allclose(standin.landing_vel_mm_s, landing.vel_mm_s)
    # the command sent is u itself, aimed at the real target
    then = inst.calls[0][1].then_throw
    np.testing.assert_allclose(then.target_mm[:2] - q.catch_site_mm()[:2],
                               [10.0, 4.0], atol=1e-9)


def test_an_asymmetric_cross_site_catch_is_admitted_on_the_envelope_alone(
        env_spy):
    s = st.Site('S', np.array([125.0, 0.0, st.CATCH_CUP_Z_MM]))
    q = st.Site('Q', np.array([-100.0, 0.0, st.CATCH_CUP_Z_MM]))
    sch, landing = _hop_catch_schedule(s, q, sc.flight_s(_APEX))
    spy = env_spy()
    chk = _ScriptedChecker()
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk,
                         learner=_Learner([0.010, 0.0, _APEX]))
    lines = x.tick(sch.skills[0].dispatch_s())
    assert chk.calls == [] and len(spy.calls) == 1
    assert not x.attempt_ended and len(inst.calls) == 1
    assert any('ADMISSIBILITY skill 0: no stand-in for a cross-site Throw '
               '(S -> Q): envelope only' in ln for ln in lines)
    then = inst.calls[0][1].then_throw
    np.testing.assert_allclose(then.target_mm[:2] - q.catch_site_mm()[:2],
                               [10.0, 0.0], atol=1e-9)


def test_an_asymmetric_cross_site_envelope_refusal_still_ends_the_attempt(
        env_spy):
    s = st.Site('S', np.array([125.0, 0.0, st.CATCH_CUP_Z_MM]))
    q = st.Site('Q', np.array([-100.0, 0.0, st.CATCH_CUP_Z_MM]))
    sch, landing = _hop_catch_schedule(s, q, sc.flight_s(_APEX))
    env_spy(refuse='all')
    chk = _ScriptedChecker()
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk,
                         learner=_Learner([0.010, 0.0, _APEX]))
    x.tick(sch.skills[0].dispatch_s())
    assert x.end_code == ex.NO_ADMISSIBLE_COMMAND
    assert inst.calls == [] and chk.calls == []


def test_a_hop_catch_model_command_passes_its_real_check(probe):
    """REAL planner, P4 point, Sites +-125 mm: the hop Catch at S (seeded by
    the post-release state of a launch at Q at t = 0, the probe cell's
    seed), the ball that launch threw landing at S one flight later, its
    carried Throw back to Q. The model command
    (y_d, no Learner) passes the reflected stand-in's check; the pre-fix
    stand-in (the landing moved to Q on this clock) was refused."""
    limits = probe.asw.sitting_limits(*_HOP_P4_LIMITS)
    c = probe.Cell((125.0, 0.0), _APEX, limits, StewartGeometry(),
                   sg.SegmentConfig(planner_mode='pose'))
    assert c.ok, c.code
    sch, landing = _hop_catch_schedule(c.site, c.partner, c.T, tau=c.T)
    chk = _RealChecker(c)
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk)
    x.tick(sch.skills[0].dispatch_s())
    assert not x.attempt_ended, x.end_message
    assert len(chk.calls) == 1
    v = chk.calls[0][4]
    assert v.ok and v.margin >= 0.0, v
    np.testing.assert_allclose(chk.calls[0][1].landing_mm,
                               c.site.catch_site_mm(), atol=1e-9)


# ---------------------------------------------------------------------------
# (5) JP-11 rotating Columns: stand-in rule (iv), the next Catch turned back
# (`motion/skills/INVARIANTS.md` I-ADMIT-1;
# logbook/2026-11-27-jp11-rotating-standin-rule.md)
# ---------------------------------------------------------------------------

_ROT_SEP = 125.0


def _rot_sites(step, n):
    p1, p2 = st.columns_sites(_ROT_SEP)
    return st.rotating_sites((p2, p1), step, n)


def _rot(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s], [s, c]])


def _rot_catch(step, k, T, label=sc.COLUMNS_ROTATING, land_off_mm=(0.0, 0.0)):
    """ONE rotating-Columns Catch k at S(k), its Throw to S(k+2), on the
    probe-cell clock; the tracker's ball arrives along the chord from S(k-2)
    (``land_off_mm`` displaces where it lands)."""
    S = _rot_sites(step, k + 4)
    site, tgt, src = S[k], S[k + 2], S[k - 2]
    tau = sc.transit_s(T, cell_dwell())
    tt = sc.ThenThrow(t_release_abs_s=tau + cell_dwell(),
                      y_d=(np.zeros(2), _APEX), target=tgt)
    sk = Skill(kind=sg.CATCH, ball_id=0, site=site, t_abs_s=tau,
               window_s=0.25, then_throw=tt)
    sch = Schedule(pattern=label, skills=(sk,), flight_s=T, beat_s=T,
                   transit_s=tau, dwell_s=cell_dwell(), t0_abs_s=0.0)
    v0 = bal.launch_velocity(src.throw_site_mm(), site.catch_site_mm(), T)
    landing = ex.Landing(
        pos_mm=site.catch_site_mm() + np.array([land_off_mm[0],
                                                land_off_mm[1], 0.0]),
        vel_mm_s=bal.arrival_velocity(v0, T), t_land_abs_s=tau,
        from_fit=True)
    return sch, landing, S


def _rot_seed(probe, step, k, limits):
    """The post-release state of a Throw from rest at S(k-1) aimed at
    S(k+1): the probe cell's seeding convention (a launch at the partner
    Site), turned with the stream."""
    S = _rot_sites(step, k + 4)
    term = sg.ThrowTerminal(site_mm=S[k - 1].throw_site_mm(),
                            target_mm=S[k + 1].throw_site_mm(),
                            flight_s=sc.flight_s(_APEX),
                            t_release_s=probe.asw.SINGLE_SITE_LAUNCH_S)
    seg = sg.plan_segment(sg.THROW,
                          probe.asw.rest_state(S[k - 1].rest_site_mm()),
                          term, sg.SegmentConfig(planner_mode='pose'),
                          limits, StewartGeometry())
    return seg.release_state


class _SeedChecker(_RealChecker):
    """:class:`_RealChecker` from an explicit seed."""

    def __init__(self, seed, limits):
        super().__init__(dataclasses.make_dataclass('C', [
            'seed', 'cfg', 'limits', 'geom'])(
                seed, sg.SegmentConfig(planner_mode='pose'), limits,
                StewartGeometry()))


def test_a_rotating_columns_throw_is_checked_on_the_next_catch_turned_back():
    """10 deg per Beat, Catch 4 at R4@30 throwing to R6@50 (20 deg on): ONE
    check, of THIS Catch's Segment (clock, arrival velocity) with the landing
    at R4 + R(-20 deg) y_hat and the Throw aimed at R6 + R(-20 deg) u; the
    command sent is u itself at the real target, and the log names the
    rule. Before rule (iv) this Throw had no stand-in: no check at all."""
    T = sc.flight_s(_APEX)
    sch, landing, S = _rot_catch(10.0, 4, T)
    assert (S[4].name, S[6].name) == ('R4@30', 'R6@50')
    chk = _ScriptedChecker()
    inst = _Installer()
    u = np.array([0.010, 0.004, _APEX])
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk,
                         learner=_Learner(u, bias_xy=(0.006, -0.002)))
    lines = x.tick(sch.skills[0].dispatch_s())
    assert len(chk.calls) == 1
    standin = chk.calls[0][1]
    back = _rot(-20.0)
    y_hat_mm = np.array([16.0, 2.0])                 # u + bias
    want = S[4].catch_site_mm()[:2] + back @ y_hat_mm
    np.testing.assert_allclose(standin.landing_mm[:2], want, atol=1e-9)
    assert standin.landing_mm[2] == pytest.approx(S[4].catch_site_mm()[2])
    np.testing.assert_allclose(standin.then_throw.site_mm[:2], want,
                               atol=1e-9)            # release rides it
    np.testing.assert_allclose(              # same apex: zero fly-back
        standin.then_throw.target_mm[:2],
        S[6].catch_site_mm()[:2] + back @ np.array([10.0, 4.0]), atol=1e-9)
    assert standin.t_land_s == landing.t_land_abs_s
    np.testing.assert_allclose(standin.landing_vel_mm_s, landing.vel_mm_s)
    then = inst.calls[0][1].then_throw
    np.testing.assert_allclose(then.target_mm[:2] - S[6].catch_site_mm()[:2],
                               [10.0, 4.0], atol=1e-9)
    assert any('ADMISSIBILITY skill 0: rotating stand-in (R4@30 -> R6@50, '
               'next Catch turned back 20.0 deg): u=(+10.0, +4.0) mm apex '
               '0.950 passed m=0.500' in ln for ln in lines), lines


def test_the_rotating_standin_clamps_at_the_target_before_the_turn():
    """With a lateral authority, the predicted landing is clamped as the NEXT
    Catch will clamp it (about R6 + y_d, along R6's outward unit, in the
    Robot frame) and only then turned back: the across-axis clip is a
    per-axis box, so clamping after the turn would be a different clamp."""
    T = sc.flight_s(_APEX)
    sch, landing, S = _rot_catch(20.0, 4, T)
    chk = _ScriptedChecker()
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk,
                         learner=_Learner([0.004, 0.006, _APEX],
                                          bias_xy=(0.014, 0.012)),
                         lateral_authority_m=0.010)
    x.tick(sch.skills[0].dispatch_s())
    assert len(chk.calls) == 1
    sent = (inst.calls[0][1].then_throw.target_mm[:2]
            - S[6].catch_site_mm()[:2])
    y_hat = sent + np.array([14.0, 12.0])
    out_t = x._outward_unit_at(S[6])
    clipped = x._lateral_clip_mm(y_hat, out_t)[0]
    theta = math.degrees(math.atan2(
        S[4].cup_mm[0] * S[6].cup_mm[1] - S[4].cup_mm[1] * S[6].cup_mm[0],
        float(np.dot(S[4].cup_mm[:2], S[6].cup_mm[:2]))))
    assert theta == pytest.approx(40.0, abs=1e-9)
    want = S[4].catch_site_mm()[:2] + _rot(-theta) @ clipped
    np.testing.assert_allclose(chk.calls[0][1].landing_mm[:2], want,
                               atol=1e-9)
    after = x._lateral_clip_mm(_rot(-theta) @ y_hat, _rot(-theta) @ out_t)[0]
    assert np.linalg.norm(_rot(-theta) @ clipped - after) > 0.5  # order bites


def test_an_out_of_margin_rotating_command_is_stepped_back_not_refused_at_install(
        probe):
    """REAL planner, OLD point (350 mm/s legs), 10 deg per Beat, Catch 4:
    the Learner's +30 mm radial command (outward at R6) is refused on the
    rotated stand-in (LIMIT_VEL) and stepped back toward the model command.
    The TRUE next Catch (Catch 6 at R6, seeded the same way, the ball landing
    where the command sends it) is refused at 100 % by the install gate
    for the as-commanded landing and planned for the stepped one: without
    rule (iv) this command was installed as commanded (no check) and its
    ball's next Catch would have ended the Attempt at install."""
    limits = probe.asw.sitting_limits(*_OLD_LIMITS)
    T = sc.flight_s(_APEX)
    sch, landing, S = _rot_catch(10.0, 4, T)
    rad = S[6].cup_mm[:2] / np.linalg.norm(S[6].cup_mm[:2])
    chk = _SeedChecker(_rot_seed(probe, 10.0, 4, limits), limits)
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk,
                         learner=_Learner([0.030 * rad[0], 0.030 * rad[1],
                                           _APEX]))
    lines = x.tick(sch.skills[0].dispatch_s())
    assert not x.attempt_ended, x.end_message
    verdicts = [c[4] for c in chk.calls]
    assert verdicts[0].code == 'LIMIT_VEL' and not verdicts[0].ok
    assert verdicts[1].ok and len(verdicts) in (2, 3)      # never a fourth
    sent = (inst.calls[0][1].then_throw.target_mm[:2]
            - S[6].catch_site_mm()[:2])
    assert float(np.dot(sent, rad)) < 30.0 - 1.0, sent
    assert any('rotating stand-in (R4@30 -> R6@50' in ln
               and 'refused LIMIT_VEL' in ln for ln in lines), lines

    def true_next_catch(off_mm):
        sch6, land6, _S = _rot_catch(10.0, 6, T, land_off_mm=off_mm)
        inst6 = _Installer()
        ex.SkillExecutor(sch6, inst6, tracker=lambda b: land6).tick(
            sch6.skills[0].dispatch_s())
        return ex.check_segment(None, _rot_seed(probe, 10.0, 6, limits),
                                sg.CATCH, inst6.calls[0][1], 0.0,
                                cfg=sg.SegmentConfig(planner_mode='pose'),
                                limits=limits, geom=StewartGeometry())

    as_commanded = true_next_catch(30.0 * rad)
    assert not as_commanded.planned and as_commanded.code == 'LIMIT_VEL'
    assert true_next_catch(sent).planned


@pytest.mark.parametrize('label', ['columns', sc.COLUMNS_HIGHLOW,
                                   sc.CENTRE_ORBIT, sc.POLYGON_WALK, 'hop',
                                   'oval'])
def test_the_same_turned_geometry_under_any_other_label_keeps_rule_iii(
        label, env_spy):
    """Rule (iv) is the ``columns_rotating`` label's alone: the identical
    S(k) -> S(k+2) fold under any other label stays envelope-only, line
    for line, with no checker call (Centre and orbit and polygon included:
    their stand-in is a separate decision)."""
    T = sc.flight_s(_APEX)
    sch, landing, S = _rot_catch(10.0, 4, T, label=label)
    spy = env_spy()
    chk = _ScriptedChecker()
    inst = _Installer()
    x = ex.SkillExecutor(sch, inst, tracker=lambda b: landing, checker=chk,
                         learner=_Learner([0.010, 0.0, _APEX]))
    lines = x.tick(sch.skills[0].dispatch_s())
    assert chk.calls == [] and len(spy.calls) == 1 and len(inst.calls) == 1
    assert ('ADMISSIBILITY skill 0: no stand-in for a cross-site Throw '
            '(R4@30 -> R6@50): envelope only') in lines, lines


def _compiled(step, n):
    p1, p2 = st.columns_sites(_ROT_SEP)
    pat = sc.Pattern(sites=(p2, p1), apex_m=_APEX, dwell_s=cell_dwell(),
                     n_throws=n, step_deg=step)
    tm = sc.columns_ball_timing(pat.apex_for(0), pat.apex_for(1),
                                pat.dwell_s)
    feed = sc.LandingPrior(pos_mm=pat.sites[1].catch_site_mm(),
                           vel_mm_s=np.array([0.0, 0.0, -4000.0]),
                           t_land_abs_s=10.0 + tm.transits[1])
    return sc.compile_columns(pat, feed=feed, holding_start=True)


@pytest.mark.parametrize('step', [None, 5.0, 10.0, 20.0])
def test_every_compiled_rotating_throw_but_the_stop_gets_rule_iv(step):
    """Over a compiled Attempt: every carried Throw of a rotating stream
    (the Feed Catch at P1 included) is rule (iv) except the Stop
    (S(n-1) -> S(n), 180 + step deg), which keeps rule (iii); plain Columns
    (``step`` None) is rule (i) then the Stop's reflection (ii), unchanged."""
    sch = _compiled(step, 8)
    x = ex.SkillExecutor(sch, _Installer())
    rules = [x._standin_rule(sk) for sk in sch.skills
             if sk.kind == sg.CATCH and sk.then_throw is not None]
    if step is None:
        assert rules == ['same'] * 6 + ['reflect']
    else:
        assert rules == ['rotate'] * 6 + ['none']
        assert ex.STANDIN_ROTATE_MAX_DEG == 2.0 * st.ROTATING_STEP_RANGE_DEG[1]


@pytest.mark.parametrize('step,bound_deg', [(5.0, 2.5), (10.0, 5.0),
                                            (20.0, 9.0)])
def test_the_catch_clamp_outward_unit_is_near_radial_on_rotating_streams(
        step, bound_deg):
    """FINDING pin (JP-11 U3): ``_outward_unit_at`` (away from the MEAN of
    every other Site in the Schedule) is not exactly radial on a rotating
    stream, because a partial turn's Sites do not average to the origin.
    Measured 2026-11-27 over n_throws 4 .. a full turn: worst 2.48 / 4.85 /
    8.88 deg at 5 / 10 / 20 deg per Beat, all at the shortest Attempt
    (n = 4); a full turn is within 1.6 deg (0.26 deg at the Rung gate's
    10 deg x 38). The bound is about half the step."""
    full = int(round(360.0 / step)) + 2
    worst_full = 0.0
    for n in (4, 5, 8, full):
        sch = _compiled(step, n)
        x = ex.SkillExecutor(sch, _Installer())
        for sk in sch.skills:
            if sk.kind != sg.CATCH:
                continue
            o = x._outward_unit_at(sk.site)
            r = np.asarray(sk.site.cup_mm[:2], dtype=float)
            ang = math.degrees(math.acos(min(1.0, float(
                np.dot(o, r / np.linalg.norm(r))))))
            assert ang <= bound_deg, (step, n, sk.site.name, ang)
            if n == full:
                worst_full = max(worst_full, ang)
    assert worst_full <= 1.6, worst_full
