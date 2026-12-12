"""P3a: the sim gate's ONLINE admissibility path (the only path since P3c
2026-11-06 retired the `--box` A/B and the Admissible box behind it).

Biased-plant small hop run, an unbiased self-throw (`self_toss`) run and the
small hop learner run, judged by the ONLINE check's own evidence
(`ADMISSIBILITY` lines). Recipe: 5 throws, band entry 5, 15 attempts, seed 0.
"""
from __future__ import annotations

import pytest

pytest.importorskip('mujoco')

from sim import skills_gate as sg                                  # noqa: E402
from sim.skills_gate import SelfTossGateConfig, SkillsGate         # noqa: E402
from jugglebot.motion.skills import executor as ex                 # noqa: E402


def _adm_lines(res):
    return [ln for ln in res['executor_lines'] if 'ADMISSIBILITY' in ln]


def _hop_cfg(**kw):
    return SelfTossGateConfig(pattern='hop', separation_mm=250.0,
                              target_throws=5, band_entry_throws=5,
                              max_attempts=15, **kw)


def _spy_checks_and_installs(monkeypatch):
    """Record, per call, the checker's verdict (keyed by ball) and every
    install; `installs` entries carry the last verdict for the same ball."""
    log = {'verdicts': {}, 'installs': [], 'refused': []}
    real_make_checker = sg._make_checker
    real_make_installer = sg._make_installer

    def make_checker(*a, **k):
        inner = real_make_checker(*a, **k)

        def checker(kind, terminal, t_now_s, *, ball_id):
            v = inner(kind, terminal, t_now_s, ball_id=ball_id)
            log['verdicts'][int(ball_id)] = v
            if not v.ok:
                log['refused'].append(v)
            return v
        return checker

    def make_installer(*a, **k):
        inner = real_make_installer(*a, **k)

        def installer(kind, terminal, t_now_s, *, ball_id):
            carried = (kind == 'CATCH'
                       and getattr(terminal, 'then_throw', None) is not None
                       and not getattr(terminal.then_throw,
                                       'shadow_landing', False))
            log['installs'].append(
                (kind, carried, int(ball_id),
                 log['verdicts'].get(int(ball_id))))
            return inner(kind, terminal, t_now_s, ball_id=ball_id)
        return installer

    monkeypatch.setattr(sg, '_make_checker', make_checker)
    monkeypatch.setattr(sg, '_make_installer', make_installer)
    return log


# ── twin 1: the biased plant ────────────────────────────────────────────────

def test_a_biased_plant_small_hop_run_is_checked_and_installs_nothing_refused(
        monkeypatch):
    """+30 mm x plant bias. The hop Catch is checked on its own Segment
    REFLECTED (executor ``_catch_standin`` rule (ii)), so its checks plan and
    carry real margins (measured 2026-11-06, seed 0: skill 2 passed m=0.355).
    The run collects its throws by cheap reset, and EVERY carried-catch
    install follows an OK verdict for that ball: a refused command is never
    sent.

    Until BUG-146 (2026-12-12) one attempt ended NO_ADMISSIBLE_COMMAND here:
    the learner's (-70, -29) mm candidate AND the model command were both
    refused HAND_LIMIT_C2 (knot-acceleration step over 4.5 rev/s^2, jerk
    margin +0.32; measured 2026-12-12 on main 76af2cbb), the drop-rate kink
    at tilted interior knots that the clamped spline removes. With the fix no
    carried command of this run is refused (probed 2026-12-12 at +30/+40/+45/
    +60/-30/-50 mm x, +40 mm y, 260/265 mm separation and 350-450 mm/s Leg
    velocity: no refusal anywhere), so the test pins that no refusal is that
    artefact and that any refusal still ends its attempt. The refusal-ends-
    the-attempt path on the real planner is pinned by
    ``tests/motion/test_skills_executor_online.py::
    test_a_refused_model_command_ends_the_attempt_before_any_install``."""
    log = _spy_checks_and_installs(monkeypatch)
    res = SkillsGate(_hop_cfg(plant_landing_bias_mm=(30.0, 0.0))
                     ).run_self_toss_seed(0, policy='A')
    assert res['n_throws_collected'] == 5
    assert _adm_lines(res)
    assert set(res['end_codes']) <= {'', 'NO_ADMISSIBLE_COMMAND'}
    # No refusal is the BUG-146 Hand drop-rate artefact, and a refusal, if
    # any, is real: the check said no and the attempt ended ...
    assert not [v for v in log['refused'] if v.code == 'HAND_LIMIT_C2'], \
        [(v.code, v.margin) for v in log['refused']]
    if log['refused']:
        assert 'NO_ADMISSIBLE_COMMAND' in res['end_codes']
    # ... the checks are not vacuous: at least one carried command was
    # planned and passed with a real, positive margin ...
    margins = [float(ln.rsplit('passed m=', 1)[1].split()[0])
               for ln in _adm_lines(res) if 'passed m=' in ln]
    assert margins and max(margins) > 0.05, _adm_lines(res)
    # ... and no carried catch was installed without an OK verdict.
    carried = [i for i in log['installs'] if i[1]]
    assert carried
    for kind, _c, ball, verdict in carried:
        assert verdict is not None and verdict.ok, (kind, ball, verdict)


# ── twin 2: unbiased self-toss ──────────────────────────────────────────────

def test_an_unbiased_self_toss_run_passes_every_check_with_no_stepped_command(
        monkeypatch):
    log = _spy_checks_and_installs(monkeypatch)
    cfg = SelfTossGateConfig(target_throws=5, band_entry_throws=5,
                             max_attempts=15)
    res = SkillsGate(cfg).run_self_toss_seed(0, policy='A')
    assert res['n_throws_collected'] == 5
    assert set(res['end_codes']) == {''}
    lines = _adm_lines(res)
    assert lines
    assert not any(' refused ' in ln or 'stepped to' in ln for ln in lines)
    assert not any('NO_ADMISSIBLE_COMMAND' in ln for ln in res['executor_lines'])
    assert log['verdicts'] and all(v.ok for v in log['verdicts'].values())


# ── twin 3: the small hop learner run ───────────────────────────────────────

def test_a_small_hop_learner_run_commands_apexes_the_envelope_admitted(
        monkeypatch):
    """The online twin of the apex-bound test: every apex the learner
    commanded went through `_envelope_verdict` (or the checker) and was
    admitted. The envelope is the closed-form throw envelope, so this is the
    online path's own bound."""
    admitted = set()
    real = ex.SkillExecutor._envelope_verdict

    def spy(release_mm, target_mm, u_apex):
        v = real(release_mm, target_mm, u_apex)
        if v is None:
            admitted.add(round(float(u_apex), 6))
        return v

    monkeypatch.setattr(ex.SkillExecutor, '_envelope_verdict',
                        staticmethod(spy))
    res = SkillsGate(_hop_cfg()).run_self_toss_seed(0, policy='A')
    assert res['n_throws_collected'] == 5
    assert res['drops'] == 0
    # 5 of 5 since the hop Catch's stand-in is its own Segment reflected
    # (2026-11-06 follow-up): no attempt ends NO_ADMISSIBLE_COMMAND, and the
    # carried commands were really planned (a checked margin, not envelope-
    # only lines alone).
    assert res['makes'] == 5
    assert set(res['end_codes']) == {''}
    assert any('passed m=' in ln for ln in _adm_lines(res))
    commanded = [round(float(t['u'][2]), 6) for t in res['throws']]
    assert commanded and admitted
    assert min(commanded) < 0.9 - 1e-6, commanded     # the correction moved it
    assert all(a in admitted for a in commanded), (commanded, sorted(admitted))


# ── the online kwargs ───────────────────────────────────────────────────────

def test_online_kwargs_carry_the_checker():
    cfg = SelfTossGateConfig()
    assert 'checker' in sg._online_kwargs(cfg, sg._InstallCtx(None), None,
                                          None, None)
