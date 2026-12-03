"""``motion/trajectory/cup_cycle`` — the numpy QP port of the sim cup planner.

WHAT THESE TESTS DEFEND
-----------------------
``cup_cycle.py`` replaces a CasADi/IPOPT nonlinear program with a hand-rolled
dense QP and a hand-rolled Goldfarb–Idnani dual active set. Two things can go
wrong with that, and only one of them is loud:

* **T-U1 (physics)** — the trajectory violates an invariant the whole juggle
  rests on: the cup is not in free-fall at release, the ball gets a sideways
  shove at detach, the cup is not where the ball lands, a box is breached, or
  the catch is planned with no slider stroke left to decelerate into.
* **T-U2 (parity)** — the QP quietly disagrees with the reference formulation.
  Phase 0 measured the naive active-set loop returning trajectories **124 m**
  from the reference *without raising anything*, and a 0.40 s cycle found while
  building T-U1 terminated with every inequality satisfied and an equality
  residual of **121**. A parity gate is the only instrument that sees this class.

The reference is FROZEN, not recomputed: CasADi is not importable in this test
environment (``motion/trajectory/`` is numpy-only Python 3.8 by architectural
rule, and CasADi lives only in the project venv). The fixtures are committed at
``tools/probes/data/cup_cycle_qp_refs.npz``.

REGENERATE THE FIXTURES (venv interpreter only — CasADi 3.7.2 lives there)::

    /home/jetson/Desktop/PDJ_venv/venv/bin/python \
        tools/probes/capture_cup_cycle_refs.py --emit-fixture

Unmarked and parallel-safe: this is production planner code on the unified
7-DoF path, not research characterisation, so it belongs in the per-commit gate.
No timing assertions live here (the Phase 0 logbook entry owns the runtime
numbers) and nothing touches the filesystem outside ``tmp_path``.

Plan: ``plans/archived/unified-7dof-planner.md`` § 4 Phase 1.
Phase 0 record: ``logbook/2026-08-30-unified-7dof-planner-phase0-probes.md``.
"""

from __future__ import annotations

import dataclasses
import json
import os

import numpy as np
import pytest

import jugglebot.hardware_config as hw
from jugglebot.motion.trajectory import cup_cycle as cc

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
FIXTURE_PATH = os.path.join(_REPO_ROOT, 'tools', 'probes', 'data',
                            'cup_cycle_qp_refs.npz')

#: The plan's parity bars (§ 4 Phase 0 probe 1), in mm and mm/s.
PARITY_POS_MM = 1.0
PARITY_VEL_MM_S = 10.0


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture(scope='module')
def reference():
    """``(cases, arrays)`` from the committed CasADi capture.

    Module-scoped and read-only — the npz is loaded once per worker and never
    written, so this stays safe under ``--dist loadfile``.
    """
    if not os.path.exists(FIXTURE_PATH):
        pytest.fail(
            "missing reference fixture %s — regenerate with: "
            "/home/jetson/Desktop/PDJ_venv/venv/bin/python "
            "tools/probes/capture_cup_cycle_refs.py --emit-fixture"
            % FIXTURE_PATH)
    data = np.load(FIXTURE_PATH, allow_pickle=False)
    return json.loads(str(data['params_json'])), data


def _plan_reference_case(case, *, runway=False, warm_start=None):
    """Run the port on one captured case, legacy constraint set by default."""
    cfg = cc.CupCycleConfig(z_min_m=case['z_min_m'], z_max_m=case['z_max_m'],
                            catch_runway_enabled=runway,
                            contact_floor_enabled=False)
    return cc.plan_cup_cycle(
        case['pos0'], case['vel0'], case['acc0'],
        case['throw_pos'], case['throw_target'], case['flight_s'],
        case['catch_time_s'], case['catch_pos'], case['catch_vel'],
        case['period_s'], cfg=cfg, detach_axis=case['detach_axis'],
        warm_start=warm_start)


# ---------------------------------------------------------------------------
# The T-U1 grid
# ---------------------------------------------------------------------------

#: Lateral amplitude (m) per cycle period. It SHRINKS with the period on
#: purpose and the shrink is physics, not tuning: the lateral channel is the
#: band-limited platform at ``max_jerk_xy = 300 m/s³``, and a jerk-limited
#: out-and-back of duration T covers roughly ``j·T³/32``. At 0.4 s that is
#: ~55 mm for the return leg alone, so a 0.15 m swing at 0.4 s is genuinely
#: unreachable — measured: amplitudes ≤ 0.03 m plan at 0.4 s and ≥ 0.05 m do
#: not. ``test_short_cycle_overreach_is_refused`` pins that boundary rather
#: than letting this table quietly hide it.
_GRID_AMPLITUDE_M = {0.4: 0.02, 0.6: 0.05, 0.8: 0.08, 1.0: 0.10, 1.2: 0.10}
_GRID_FLIGHTS_S = (0.6, 0.8, 1.0)
#: One catch fraction per flight, so the catch knot lands at a different phase
#: of the cycle (and a different interpolation offset ``d`` inside its knot) in
#: each column of the grid.
_GRID_CATCH_FRAC = (0.45, 0.55, 0.65)


def _grid_case(period_s, flight_s, tilted):
    """A physically-consistent cycle: throw at +A, catch displaced at −A."""
    amp = _GRID_AMPLITUDE_M[period_s]
    throw_pos = np.array([amp, 0.4 * amp, 0.80])
    throw_target = np.array([-amp, -0.4 * amp, 0.80])
    v_take = cc.takeoff_velocity(throw_pos, throw_target, flight_s)
    frac = _GRID_CATCH_FRAC[_GRID_FLIGHTS_S.index(flight_s)]
    return dict(
        period_s=period_s, flight_s=flight_s,
        throw_pos=throw_pos, throw_target=throw_target,
        # The cycle starts JUST AFTER a throw: the achieved state is the
        # release state, and the detach axis is that release's cup axis.
        pos0=throw_pos, vel0=v_take, acc0=cc.GRAVITY,
        detach_axis=(v_take / np.linalg.norm(v_take)) if tilted else None,
        catch_time_s=period_s * frac,
        catch_pos=np.array([-0.9 * amp, -0.5 * amp, 0.78]),
        catch_vel=np.array([0.10, -0.05, -4.50]))


GRID = [(p, f, t) for p in sorted(_GRID_AMPLITUDE_M)
        for f in _GRID_FLIGHTS_S for t in (False, True)]
GRID_IDS = ['p%03d_f%03d_%s' % (p * 1000, f * 1000, 'tilt' if t else 'level')
            for p, f, t in GRID]


@pytest.mark.parametrize('period_s,flight_s,tilted', GRID, ids=GRID_IDS)
def test_grid_cycle_invariants(period_s, flight_s, tilted):
    """T-U1 — every planned cycle satisfies the physics it is built on.

    Release free-fall, detach collinearity, catch placement, both box families
    and the catch runway, over periods 0.4–1.2 s × flights 0.6–1.0 s × level and
    tilted detach axes, with the catch site displaced from the throw site.

    Every grid point must PLAN. A point that raises here is a real regression,
    not a licence to trim the grid: the whole set was solved when it was pinned
    (2026-08-30), so the constraint set has moved if one stops.
    """
    case = _grid_case(period_s, flight_s, tilted)
    cfg = cc.CupCycleConfig()
    plan = cc.plan_cup_cycle(
        case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
        case['throw_target'], case['flight_s'], case['catch_time_s'],
        case['catch_pos'], case['catch_vel'], case['period_s'],
        cfg=cfg, detach_axis=case['detach_axis'])

    n = int(round(period_s / cfg.dt))
    assert plan.pos.shape == (n + 1, 3)
    assert plan.vel.shape == (n + 1, 3)
    assert plan.acc.shape == (n + 1, 3)
    assert plan.jerk.shape == (n, 3)
    assert plan.t.shape == (n + 1,)

    # Release: the cup is in FREE FALL at the throw, so the ball detaches with
    # no contact force at all. This is Kai's `cacc == g`.
    assert np.linalg.norm(plan.acc[-1] - cc.GRAVITY) < 1e-6

    # Detach: over the first n_detach knots the net applied acceleration is
    # purely AXIAL, so the just-released ball gets no sideways shove. Level and
    # tilted are the SAME invariant with a different axis.
    axis = (np.array([0.0, 0.0, 1.0]) if case['detach_axis'] is None
            else np.asarray(case['detach_axis'], dtype=float))
    for i in range(1, cfg.n_detach + 1):
        cross = np.cross(plan.acc[i] - cc.GRAVITY, axis)
        assert np.linalg.norm(cross) < 1e-6, 'detach knot %d' % i

    # Catch: the cup is where the ball lands, at the INTERPOLATED touch-down
    # time — sampled through the plan's own cubic, which is what the emitter
    # will do.
    catch_err_mm = np.linalg.norm(
        plan.sample(case['catch_time_s'])[0] - case['catch_pos']) * 1e3
    assert catch_err_mm < 0.1

    # Boxes: per-axis jerk and the workspace prism.
    assert np.abs(plan.jerk[:, :2]).max() <= cfg.max_jerk_xy + 1e-6
    assert np.abs(plan.jerk[:, 2]).max() <= cfg.max_jerk_z + 1e-6
    assert np.abs(plan.pos[:, :2]).max() <= cfg.workspace_xy_m + 1e-9
    assert plan.pos[:, 2].min() >= cfg.z_min_m - 1e-9
    assert plan.pos[:, 2].max() <= cfg.z_max_m + 1e-9

    # Catch runway: stroke left below the catch knot for the deceleration the
    # target catch velocity implies.
    floor_m, need_m = cc.catch_runway_requirement(case['catch_vel'], cfg)
    assert plan.pos[plan.catch_k, 2] - floor_m >= need_m - 1e-9

    # catch_k indexes the knot at/just before the touch-down.
    assert (plan.catch_k * cfg.dt <= case['catch_time_s'] + 1e-12
            < (plan.catch_k + 1) * cfg.dt)


def test_short_cycle_overreach_is_refused():
    """A cycle that is genuinely infeasible RAISES — it does not sneak through.

    A 0.4 s period with the 0.8 s grid's 0.10 m lateral amplitude asks the
    band-limited platform for an out-and-back it cannot make at
    ``max_jerk_xy``. The CasADi/IPOPT reference refuses this exact request too
    (checked 2026-08-30 under the venv, ``Solver failed``), so the refusal is
    the correct answer and not our solver being weaker. The point of the test is
    that it refuses rather than returning the kind of constraint-violating
    trajectory Phase 0 caught the naive loop returning.

    The refusal PATH is deliberately not asserted — it can be the unbounded
    dual step or the ``_verify`` gate depending on BLAS
    (see :func:`test_verify_refuses_a_point_that_misses_the_equalities`).
    """
    case = _grid_case(0.8, 0.8, False)          # borrows the 0.10 m amplitude
    with pytest.raises(cc.CupCycleInfeasible):
        cc.plan_cup_cycle(
            case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], 0.4 * 0.55,
            case['catch_pos'], case['catch_vel'], 0.4,
            cfg=cc.CupCycleConfig(), detach_axis=None)


#: The probe recipe behind ``test_catch_inside_the_detach_block_is_refused``.
#: A short throw-to-throw window whose catch is dragged into the opening knots.
def _early_catch_window(t_catch, runway):
    """``(events, state0, cfg, period_s)`` for a catch ``t_catch`` s into the cycle."""
    throw_pos = np.array([0.02, 0.0, 0.86])
    target = np.array([-0.02, 0.0, 0.86])
    v_take = cc.takeoff_velocity(throw_pos, target, 0.6)
    state0 = cc.CupState(pos=throw_pos, vel=v_take, acc=cc.GRAVITY)
    cfg = cc.CupCycleConfig(z_min_m=0.69, z_max_m=0.985,
                            catch_runway_z_floor_m=0.69,
                            catch_runway_enabled=runway)
    events = [
        cc.CatchEvent(0, t_catch, np.array([0.019, 0.0, 0.83]),
                      np.array([0.0, 0.0, -2.5])),
        cc.ThrowEvent(1, 1.4, throw_pos, target, 0.6),
    ]
    return events, state0, cfg, 1.4


@pytest.mark.parametrize('runway', [True, False], ids=['runway_on', 'runway_off'])
@pytest.mark.parametrize('t_catch', [0.010, 0.026])
def test_catch_inside_the_detach_block_is_refused(t_catch, runway):
    """A catch landing in the detach block is RANK-DEFICIENT and must refuse.

    The detach equalities pin the cup's acceleration at knots ``1..n_detach``,
    and their jerk support is the leading variables ``0..n_detach-1``. The
    interpolated catch-position equality reaches only ``0..k_td``. With
    ``k_td <= n_detach`` those rows live on a support too small to carry them:
    the KKT matrix is singular and every number downstream of it is noise. This
    is not the same failure as an over-reaching cycle — the program is
    ill-posed before the solver ever runs — so it refuses in ``_assemble`` with
    its own reason rather than surfacing as a mystery working set 200 iterations
    deep.

    CONFIRMED RECIPE (empirical probe, venv interpreter, 2026-09-01, run twice
    with identical output): throw ``[0.02, 0, 0.86]`` → target
    ``[-0.02, 0, 0.86]`` at flight 0.6 s over a 1.4 s window, catch site
    ``[0.019, 0, 0.83]`` at ``[0, 0, -2.5]`` m/s, ``z_min 0.69 / z_max 0.985``,
    runway floor 0.69. At the default ``dt = 0.025`` and ``n_detach = 2``,
    ``t_catch = 0.010`` gives ``k_td = 0`` and ``0.026`` gives ``k_td = 1``;
    both refuse with ``CATCH_TOO_EARLY``, and so does ``0.024``. Asserted under
    BOTH runway settings because the two take different assembly paths to the
    same gate, and the gate must precede either. The refusal is BLAS-independent
    by construction — it is raised before any linear algebra — unlike the
    ``_verify`` path (see
    :func:`test_verify_refuses_a_point_that_misses_the_equalities`).

    A mid-cycle catch on the same window plans normally (measured
    ``catch_k = 30`` at ``t_catch = 0.77``), which is what proves the refusal is
    the detach gate and not the window being infeasible in general.
    """
    events, state0, cfg, period_s = _early_catch_window(t_catch, runway)
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_window(events, state0, cfg, period_s=period_s)
    assert excinfo.value.reason == 'CATCH_TOO_EARLY'
    assert 'still finishing the throw' in str(excinfo.value)

    # Same window, catch moved clear of the detach block: plans fine.
    ok_events, state0, cfg, period_s = _early_catch_window(0.77, runway)
    plan = cc.plan_window(ok_events, state0, cfg, period_s=period_s)
    assert plan.catch_k > cfg.n_detach


def test_verify_refuses_a_point_that_misses_the_equalities():
    """The ``_verify`` gate, tested directly on a known-good program.

    WHY IT EXISTS, and why it is tested as a unit rather than through a real
    infeasible cycle: a 0.40 s grid point found on 2026-08-30 drove the working
    set to 38 of 48 rows, made ``NᵀH⁻¹N`` numerically singular, and terminated
    with **every inequality satisfied** and an equality residual of **121** — a
    cup trajectory 121 units off the constraint manifold, returned without a
    word. Inequality feasibility alone does not see it; the equality residual is
    the only witness.

    That case is NOT the driver here. It sits on a numerical knife-edge: on the
    same Python 3.8.10 / numpy 1.24.4 it refuses through the unbounded-dual path
    under the venv and through ``_verify`` under the system interpreter,
    differing only by BLAS. Pinning it by refusal path would pin the BLAS. So
    the gate is driven directly: perturb a verified solution off the equality
    manifold and require the refusal.
    """
    case = _grid_case(0.8, 0.8, False)
    state0 = cc.CupState(case['pos0'], case['vel0'], case['acc0'], None)
    throw = cc.ThrowEvent(1, case['period_s'], case['throw_pos'],
                          case['throw_target'], case['flight_s'])
    catch = cc.CatchEvent(0, case['catch_time_s'], case['catch_pos'],
                          case['catch_vel'])
    prog = cc._assemble(state0, throw, catch, case['period_s'],
                        cc.CupCycleConfig())
    good, active, iters = cc._solve_qp(prog, None, 300, 1e-9, 1e-7)
    cc._verify(prog, good, 1e-7, active, iters)          # must not raise

    # Off the equality manifold by ~1 unit, every inequality still slack.
    null_breaking = np.zeros_like(good)
    null_breaking[0] = 1.0
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc._verify(prog, good + null_breaking, 1e-7, active, iters)
    assert excinfo.value.reason == 'UNVERIFIED'
    with pytest.raises(cc.CupCycleInfeasible):
        cc._verify(prog, good * np.nan, 1e-7, active, iters)


def test_solve_is_deterministic():
    """Two solves of the same cycle agree bit for bit.

    Phase 0 pinned determinism (its parity probe ran twice and compared), and it
    is a real property to defend: a planner re-solved every cycle whose answer
    wandered between identical inputs would make every downstream regression
    unreproducible.
    """
    case = _grid_case(1.0, 0.8, True)
    args = (case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'])
    first = cc.plan_cup_cycle(*args, detach_axis=case['detach_axis'])
    second = cc.plan_cup_cycle(*args, detach_axis=case['detach_axis'])
    assert np.array_equal(first.jerk, second.jerk)
    assert np.array_equal(first.pos, second.pos)


# ---------------------------------------------------------------------------
# T-U2 — parity against the frozen CasADi reference
# ---------------------------------------------------------------------------

def test_reference_fixture_is_the_expected_capture(reference):
    """The committed fixture is the six-case capture the parity gate assumes.

    Regenerate with:
      ``/home/jetson/Desktop/PDJ_venv/venv/bin/python
      tools/probes/capture_cup_cycle_refs.py --emit-fixture``
    """
    cases, data = reference
    assert [c['name'] for c in cases] == [
        'fixture_level', 'fixture_tilted', 'grid_p050_lat', 'grid_p075_diag',
        'grid_p100_tall', 'grid_p065_tilted']
    assert any(c['detach_axis'] is not None for c in cases), 'no tilted case'
    for case in cases:
        for field in ('pos', 'vel', 'acc', 'jerk', 't', 'catch_k',
                      'takeoff_vel'):
            assert case['name'] + '/' + field in data.files


def test_qp_matches_casadi_reference(reference, monkeypatch):
    """T-U2 — < 1 mm / < 10 mm/s against IPOPT on every captured cycle.

    The runway constraint is OFF here: the reference program does not have it,
    so this is the exact-legacy-parity assertion. ``test_runway_is_inactive_on
    _the_reference_cycles`` covers the constraint-ON case separately.

    Regenerate the reference with:
      ``/home/jetson/Desktop/PDJ_venv/venv/bin/python
      tools/probes/capture_cup_cycle_refs.py --emit-fixture``
    """
    # The IPOPT reference has no between-knot floor rows (I-PLAN-15,
    # ``cc.Z_BOX_SAMPLES_PER_KNOT``, 2026-11-01) and ``grid_p100_tall`` binds
    # one (2.0 mm apart with them): parity is the KNOT-box program's property.
    monkeypatch.setattr(cc, 'Z_BOX_SAMPLES_PER_KNOT', 1)
    cases, data = reference
    for case in cases:
        plan = _plan_reference_case(case)
        name = case['name']
        d_pos_mm = np.abs(plan.pos - data[name + '/pos']).max() * 1e3
        d_vel_mm_s = np.abs(plan.vel - data[name + '/vel']).max() * 1e3
        assert d_pos_mm < PARITY_POS_MM, '%s: %.4g mm' % (name, d_pos_mm)
        assert d_vel_mm_s < PARITY_VEL_MM_S, '%s: %.4g mm/s' % (name, d_vel_mm_s)
        assert plan.catch_k == int(data[name + '/catch_k'])
        assert np.allclose(plan.takeoff_vel, data[name + '/takeoff_vel'],
                           atol=1e-12)
        assert plan.jerk.shape == data[name + '/jerk'].shape
        assert np.allclose(plan.t, data[name + '/t'], atol=1e-12)


def test_plan_window_matches_plan_cup_cycle_on_one_throw_one_catch(reference, monkeypatch):
    """T-U2's event-timeline twin (owner resolution 3, 2026-08-29).

    v1 callers pass exactly one throw and one catch, and on that timeline
    :func:`plan_window` must be the SAME planner as the ``plan_cup_cycle``
    wrapper — bit-identical, not merely close, because the wrapper is a pure
    re-spelling of the arguments. Parity against the CasADi reference then
    transfers to the event API for free, which is the point of asserting it
    here rather than only on the wrapper.
    """
    # The IPOPT reference has no between-knot floor rows (I-PLAN-15,
    # ``cc.Z_BOX_SAMPLES_PER_KNOT``, 2026-11-01) and ``grid_p100_tall`` binds
    # one (2.0 mm apart with them): parity is the KNOT-box program's property.
    monkeypatch.setattr(cc, 'Z_BOX_SAMPLES_PER_KNOT', 1)
    cases, data = reference
    for case in cases:
        cfg = cc.CupCycleConfig(z_min_m=case['z_min_m'],
                                z_max_m=case['z_max_m'],
                                catch_runway_enabled=False, contact_floor_enabled=False)
        events = [
            cc.CatchEvent(ball_id=7, t_s=case['catch_time_s'],
                          site=np.array(case['catch_pos'], dtype=float),
                          vel=np.array(case['catch_vel'], dtype=float)),
            cc.ThrowEvent(ball_id=8, t_s=case['period_s'],
                          site=np.array(case['throw_pos'], dtype=float),
                          target=np.array(case['throw_target'], dtype=float),
                          flight_s=case['flight_s']),
        ]
        state0 = cc.CupState(
            pos=np.array(case['pos0'], dtype=float),
            vel=np.array(case['vel0'], dtype=float),
            acc=np.array(case['acc0'], dtype=float),
            detach_axis=(None if case['detach_axis'] is None
                         else np.array(case['detach_axis'], dtype=float)))
        via_window = cc.plan_window(events, state0, cfg)
        via_wrapper = _plan_reference_case(case)
        assert np.array_equal(via_window.pos, via_wrapper.pos)
        assert np.array_equal(via_window.vel, via_wrapper.vel)
        assert np.array_equal(via_window.jerk, via_wrapper.jerk)
        assert via_window.catch_k == via_wrapper.catch_k
        # ...and therefore inside the parity bar against IPOPT.
        d_pos_mm = np.abs(via_window.pos - data[case['name'] + '/pos']).max() * 1e3
        assert d_pos_mm < PARITY_POS_MM


def test_runway_is_inactive_on_the_reference_cycles(reference):
    """Turning the runway ON changes nothing on the six captured cycles.

    Worth pinning: it means the added constraint is *slack* on realistic
    cycles, so the parity result above is not an artefact of having disabled
    it, and enabling it by default does not silently reshape known-good plans.
    """
    cases, _ = reference
    for case in cases:
        off = _plan_reference_case(case, runway=False)
        on = _plan_reference_case(case, runway=True)
        assert np.array_equal(off.pos, on.pos), case['name']
        assert np.array_equal(off.jerk, on.jerk), case['name']


# ---------------------------------------------------------------------------
# The catch-runway constraint
# ---------------------------------------------------------------------------

def test_runway_requirement_is_the_stopping_distance():
    """``v²/(2a) + margin`` on the TARGET catch speed, and nothing else."""
    cfg = cc.CupCycleConfig(z_min_m=0.50, catch_runway_margin_m=0.02,
                            catch_slider_vel_ratio=0.7,
                            catch_runway_decel_mps2=110.0)
    floor_m, need_m = cc.catch_runway_requirement([0.0, 0.0, -5.0], cfg)
    assert floor_m == pytest.approx(0.50)          # defaults to z_min_m
    v_target = 0.7 * 5.0
    assert need_m == pytest.approx(v_target ** 2 / (2 * 110.0) + 0.02)
    # An explicit floor overrides z_min_m — the slider bottom is geometry the
    # caller owns, not something this module infers.
    cfg.catch_runway_z_floor_m = 0.66
    assert cc.catch_runway_requirement([0.0, 0.0, -5.0], cfg)[0] == pytest.approx(0.66)


def test_runway_default_decel_is_the_signed_off_hand_limit():
    """4500 rev/s² ÷ the package's slider gain, and the gain's two sources agree.

    4500 rev/s² is the owner-signed hand acceleration limit (3500 from Phase 0
    decision 4, 2026-08-30, raised to the YAML ceiling 3900 on 2026-10-02 when
    the fed columns rehearsal's same-site catch-and-throw peaked at 101 % of
    3500 in both feed layouts — logbook 2026-10-02-skill-stack-r5-sitting-2;
    4500 by owner decision at the 2026-11-01 Sitting debrief, with the hand
    current limit 50 -> 60 A), under the C-HAND-2 decel-FF headroom bound of
    4710.6 at 60 A (3925.5 at 50 A). R1 (2026-09-11): the gain is the
    MEASURED ``hw.HAND_REV_PER_M`` (jugglebot_geometry.hand_mm_per_rev,
    inverted) — ``hand_stroke`` and the retired ``TEENSY_LINEAR_GAIN``
    fudge-factor gain it derived are both deleted.
    """
    assert cc.HAND_REV_PER_M == hw.HAND_REV_PER_M
    assert cc.HAND_ACC_LIMIT_RPS2 == 4500.0
    assert cc.HAND_ACC_LIMIT_RPS2 == hw.JB_TRAJ_HAND_ACC_LIMIT_RPS2
    assert cc.HAND_MAX_DECEL_MPS2 == pytest.approx(4500.0 / hw.HAND_REV_PER_M)
    assert cc.CupCycleConfig().catch_runway_decel_mps2 == cc.HAND_MAX_DECEL_MPS2


def test_catch_with_no_runway_is_refused_and_names_itself():
    """A catch too close to the slider floor is REFUSED before the solve.

    This is the constraint doing the job it was added for (owner resolution 1,
    2026-08-29): deceleration room is *planned*, not obtained by overshoot. The
    same cycle plans with the constraint disabled, which is what proves the
    refusal comes from the runway and not from some unrelated infeasibility.
    """
    case = _grid_case(0.8, 0.8, False)
    # Floor raised to 25 mm below the catch: nowhere near the ~0.08 m the
    # 0.7 × 4.5 m/s target catch speed needs at the default authority.
    kwargs = dict(z_min_m=0.45, catch_runway_z_floor_m=0.755)
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_cup_cycle(
            case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'],
            cfg=cc.CupCycleConfig(catch_runway_enabled=True, **kwargs))
    assert excinfo.value.reason == 'CATCH_RUNWAY'
    assert 'runway' in str(excinfo.value)
    # Same cycle, constraint off: plans fine. The refusal is the runway's.
    plan = cc.plan_cup_cycle(
        case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
        case['throw_target'], case['flight_s'], case['catch_time_s'],
        case['catch_pos'], case['catch_vel'], case['period_s'],
        cfg=cc.CupCycleConfig(catch_runway_enabled=False, contact_floor_enabled=False, **kwargs))
    assert plan.pos.shape[0] == int(round(0.8 / 0.025)) + 1


def test_runway_adds_a_real_row_to_the_program():
    """The knot bound is a constraint in the QP, not a docstring.

    Enabling the runway must add exactly one inequality column. Pinned because
    the QP-row half of the constraint is, on a DESCENDING catch (every real
    one), implied by the analytic touch-down gate — so nothing else in this
    file would notice if it silently vanished.
    """
    case = _grid_case(0.8, 0.8, False)
    state0 = cc.CupState(case['pos0'], case['vel0'], case['acc0'], None)
    throw = cc.ThrowEvent(1, case['period_s'], case['throw_pos'],
                          case['throw_target'], case['flight_s'])
    catch = cc.CatchEvent(0, case['catch_time_s'], case['catch_pos'],
                          case['catch_vel'])
    off = cc._assemble(state0, throw, catch, case['period_s'],
                       cc.CupCycleConfig(catch_runway_enabled=False, contact_floor_enabled=False))
    on = cc._assemble(state0, throw, catch, case['period_s'],
                      cc.CupCycleConfig(catch_runway_enabled=True,
                                        contact_floor_enabled=False))
    assert on.C.shape[1] == off.C.shape[1] + 1


# ---------------------------------------------------------------------------
# C-CUP-2: the dive floor (plans/archived/cup-contact-contract.md)
# ---------------------------------------------------------------------------

def test_contact_floor_binds_and_holds_at_the_slack():
    """A catch+throw cycle that dives past kappa*g WITHOUT the row must sit
    EXACTLY at ``floor + CONTACT_ACC_QP_SLACK_MPS2`` over the same contact
    window WITH it — the slack constant asserted BY NAME (the QP lands on its
    own bound, not a re-typed literal), because a re-typed number silently
    stops pinning anything the day the slack constant changes.
    """
    case = _grid_case(0.8, 0.8, False)
    k0, k1 = cc.contact_window(int(round(case['period_s'] / cc.CupCycleConfig().dt)),
                               cc.CupCycleConfig().dt, has_throw=True,
                               catch_t_s=case['catch_time_s'],
                               holds_ball_at_start=False)
    floor = -cc.CONTACT_ACC_FLOOR_G * abs(float(cc.GRAVITY[2]))

    plan_off = cc.plan_cup_cycle(
        case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
        case['throw_target'], case['flight_s'], case['catch_time_s'],
        case['catch_pos'], case['catch_vel'], case['period_s'],
        cfg=cc.CupCycleConfig(contact_floor_enabled=False),
        detach_axis=case['detach_axis'])
    assert plan_off.acc[k0:k1 + 1, 2].min() < floor - 1e-9, (
        'fixture no longer dives past the floor without the row — pick a '
        'different case')

    plan_on = cc.plan_cup_cycle(
        case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
        case['throw_target'], case['flight_s'], case['catch_time_s'],
        case['catch_pos'], case['catch_vel'], case['period_s'],
        cfg=cc.CupCycleConfig(contact_floor_enabled=True),
        detach_axis=case['detach_axis'])
    assert plan_on.contact_knots == (k0, k1)
    worst_on = plan_on.acc[k0:k1 + 1, 2].min()
    assert worst_on == pytest.approx(floor + cc.CONTACT_ACC_QP_SLACK_MPS2,
                                     abs=1e-6), (
        'the row should land the QP exactly at floor + its own slack '
        'constant, got %.6f (floor=%.6f, slack=%.6f)'
        % (worst_on, floor, cc.CONTACT_ACC_QP_SLACK_MPS2))


def test_contact_floor_off_columns_identical_with_no_contact_window():
    """A window with NO ball (no catch, not ``holds_ball_at_start``) is
    ``C``-column-identical whether the flag is on or off — the docstring's
    promise that an absent window moves not one column index.
    """
    case = _grid_case(0.8, 0.8, False)
    state0 = cc.CupState(case['pos0'], case['vel0'], case['acc0'], None)
    throw = cc.ThrowEvent(1, case['period_s'], case['throw_pos'],
                          case['throw_target'], case['flight_s'])
    off = cc._assemble(state0, throw, None, case['period_s'],
                       cc.CupCycleConfig(contact_floor_enabled=False))
    on = cc._assemble(state0, throw, None, case['period_s'],
                      cc.CupCycleConfig(contact_floor_enabled=True))
    assert on.contact_knots is None
    assert off.contact_knots is None
    assert on.C.shape == off.C.shape


def test_knot_zero_refused_when_seed_already_dives_past_the_floor():
    """A window that opens HOLDING a ball (``holds_ball_at_start=True``) but
    is seeded from a state already diving faster than kappa*g — a
    post-release seed's ``acc == GRAVITY``, free-fall at ~9.8 m/s^2, well past
    the 6.86 m/s^2 floor — is refused ANALYTICALLY at knot 0, before the QP is
    ever assembled (``cup_cycle.py:1114``): the cup cannot hold ball B while
    still falling away from ball A.
    """
    case = _grid_case(0.8, 0.8, False)
    state0 = cc.CupState(case['pos0'], case['vel0'], case['acc0'], None)
    throw = cc.ThrowEvent(1, case['period_s'], case['throw_pos'],
                          case['throw_target'], case['flight_s'])
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc._assemble(state0, throw, None, case['period_s'], cc.CupCycleConfig(),
                     holds_ball_at_start=True)
    assert excinfo.value.reason == 'CUP_CONTACT_ACC'


# ---------------------------------------------------------------------------
# The cup acceleration boxes (WP4)
# ---------------------------------------------------------------------------

def _assembled(case, cfg):
    """``_assemble`` on a grid case, level detach."""
    state0 = cc.CupState(case['pos0'], case['vel0'], case['acc0'], None)
    throw = cc.ThrowEvent(1, case['period_s'], case['throw_pos'],
                          case['throw_target'], case['flight_s'])
    catch = cc.CatchEvent(0, case['catch_time_s'], case['catch_pos'],
                          case['catch_vel'])
    return cc._assemble(state0, throw, catch, case['period_s'], cfg)


def test_acc_box_appends_its_own_column_block_after_every_existing_one():
    """The z box adds ``2n`` columns and MOVES NOTHING already there.

    Column order is the load-bearing property, not just the count. A working
    set is a list of constraint INDICES, so a box inserted mid-array would
    silently re-point every warm start at a different constraint, and the
    T-U1/T-U2 parity fixtures would stop being bit-comparable. Asserting the
    prefix is byte-identical is what pins "appended, not interleaved" — a count
    check alone would pass an implementation that inserted the block at the
    front.
    """
    case = _grid_case(0.8, 0.8, False)
    n = int(round(case['period_s'] / 0.025))
    off = _assembled(case, cc.CupCycleConfig(catch_runway_enabled=False, contact_floor_enabled=False))
    on = _assembled(case, cc.CupCycleConfig(catch_runway_enabled=False, contact_floor_enabled=False,
                                            max_acc_z=200.0))
    assert on.C.shape[1] == off.C.shape[1] + 2 * n
    assert np.array_equal(on.C[:, :off.C.shape[1]], off.C)


def test_acc_box_below_gravity_is_refused_by_name():
    """``max_acc_z < |g|`` is infeasible BY CONSTRUCTION, and says so.

    The release equality pins the cup's acceleration to ``g`` exactly, so any z
    box under 9.806 m/s² contradicts a hard equality. That is a caller error in
    the config, not a hard cycle — it must arrive as ``ACC_BOX`` before the
    solve, not as an unbounded dual step whose message names a constraint index.
    """
    case = _grid_case(0.8, 0.8, False)
    args = (case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'])
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_cup_cycle(*args, cfg=cc.CupCycleConfig(max_acc_z=5.0))
    assert excinfo.value.reason == 'ACC_BOX'
    assert 'max_acc_z' in str(excinfo.value)


def test_binding_acc_box_shapes_the_plan_and_holds():
    """A box that BINDS is honoured, and it really did change the trajectory.

    Both halves matter. "Under the bound" alone is satisfied by any box the
    plan was already inside, which would pass even if the rows were never
    assembled — ``test_runway_adds_a_real_row_to_the_program`` exists for
    exactly that failure mode on the runway. Requiring the plan to DIFFER from
    the unboxed one is what proves the box is shaping rather than decorating.

    CONFIRMED RECIPE (empirical probe, venv interpreter, 2026-09-01, run twice
    bit-identically): the 1.2 s / 0.6 s flight grid case peaks at 19.908 m/s²
    unboxed, so a 17.0 m/s² box binds. The feasible edge is between 15 and 16
    (15.0 refuses, 16.0 and 17.0 plan), so 17.0 carries real margin on both
    sides rather than sitting on a knife-edge; the same box also plans on the
    1.0 s period. Boxes below ~15 refuse because the release still has to reach
    ``acc == g`` from whatever the catch left behind.
    """
    case = _grid_case(1.2, 0.6, False)
    args = (case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'])
    box = 17.0
    base = cc.plan_cup_cycle(*args, cfg=cc.CupCycleConfig())
    assert np.abs(base.acc[:, 2]).max() > box, 'box must BIND to test anything'
    boxed = cc.plan_cup_cycle(*args, cfg=cc.CupCycleConfig(max_acc_z=box))
    assert np.abs(boxed.acc[:, 2]).max() <= box + 1e-6
    assert not np.array_equal(base.pos, boxed.pos)
    # Still a legal trajectory in every other respect.
    assert np.linalg.norm(boxed.acc[-1] - cc.GRAVITY) < 1e-6


def test_acc_boxes_none_is_bit_identical_to_the_default_program():
    """Passing the boxes explicitly OFF is the default program, bit for bit.

    ``None`` is the default, so this looks tautological — it is not. The
    assembly branches on ``acc_z is not None or acc_xy is not None``, and a
    transcription that treated an explicit ``None`` as "box present, limit
    unset" would append a degenerate block, shift every column index, and break
    the parity fixtures. This is the cheapest possible guard on that branch.
    """
    case = _grid_case(0.8, 0.8, False)
    args = (case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'])
    explicit = cc.plan_cup_cycle(
        *args, cfg=cc.CupCycleConfig(max_acc_z=None, max_acc_xy=None))
    default = cc.plan_cup_cycle(*args, cfg=cc.CupCycleConfig())
    assert np.array_equal(explicit.pos, default.pos)
    assert np.array_equal(explicit.jerk, default.jerk)


# ---------------------------------------------------------------------------
# API surface, warm start, duck-typing
# ---------------------------------------------------------------------------

def test_cup_cycle_plan_mirrors_the_sim_dataclass_fields():
    """The plan object duck-types with ``sim.juggle_planner.CupCyclePlan``.

    Pinned as a literal list rather than compared against the sim class,
    because importing ``sim.juggle_planner`` pulls in CasADi, which does not
    exist in this environment — the very constraint that made this port
    necessary. ``warm_start``, ``contact_knots`` and ``platform_dz`` (the
    `pose` planner's planned platform-z excursion, two-ball-oval P3) are this
    port's own additions and are deliberately trailing with defaults, so
    positional construction written against the sim dataclass still works.
    """
    names = [f.name for f in dataclasses.fields(cc.CupCyclePlan)]
    assert names == ['pos', 'vel', 'acc', 'jerk', 't', 'dt', 'catch_k',
                     'takeoff_vel', 'warm_start', 'contact_knots',
                     'platform_dz']
    assert dataclasses.fields(cc.CupCyclePlan)[-1].default is None
    assert callable(cc.CupCyclePlan.sample)


def test_sample_is_the_plans_own_cubic():
    """``sample`` agrees with the knots it interpolates, and clamps outside."""
    case = _grid_case(0.8, 0.8, True)
    plan = cc.plan_cup_cycle(
        case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
        case['throw_target'], case['flight_s'], case['catch_time_s'],
        case['catch_pos'], case['catch_vel'], case['period_s'],
        detach_axis=case['detach_axis'])
    for k in range(plan.jerk.shape[0]):
        p, v, a = plan.sample(k * plan.dt)
        assert np.allclose(p, plan.pos[k], atol=1e-12)
        assert np.allclose(v, plan.vel[k], atol=1e-12)
        assert np.allclose(a, plan.acc[k], atol=1e-12)
    end = plan.jerk.shape[0] * plan.dt
    assert np.allclose(plan.sample(-5.0)[0], plan.pos[0], atol=1e-12)
    assert np.allclose(plan.sample(end + 5.0)[0], plan.sample(end)[0],
                       atol=1e-12)


def test_warm_start_reproduces_the_same_solution(reference):
    """A warm start buys iterations, never a different answer.

    The warm start biases only WHICH violated constraint is admitted next; any
    violated constraint is a legal choice for Goldfarb–Idnani, so the optimum
    and the final working set must be unchanged. That is the contract worth
    pinning — an implementation that let the warm start move the answer would
    be a correctness bug wearing a performance costume.
    """
    cases, _ = reference
    for case in cases:
        cold = _plan_reference_case(case)
        warm = _plan_reference_case(case, warm_start=cold.warm_start)
        assert np.allclose(warm.pos, cold.pos, atol=1e-12), case['name']
        assert np.allclose(warm.jerk, cold.jerk, atol=1e-12), case['name']
        assert set(warm.warm_start.active) == set(cold.warm_start.active)


def test_mismatched_warm_start_is_ignored_not_misapplied(reference):
    """A warm start from a differently-shaped problem is dropped silently.

    Constraint INDICES are the working-set representation, so a warm start
    whose problem had a different knot count means nothing on the new one.
    Ignoring it must not corrupt the answer.
    """
    cases, _ = reference
    short = _plan_reference_case(cases[0])                   # n = 25
    tall = _plan_reference_case(cases[4])                    # n = 40
    assert short.warm_start.key != tall.warm_start.key
    reused = _plan_reference_case(cases[4], warm_start=short.warm_start)
    assert np.allclose(reused.pos, tall.pos, atol=1e-12)


def test_plan_window_rejects_timelines_it_cannot_plan():
    """Refuse what the solver cannot do, rather than approximating it.

    A multi-ball window silently planned as a single-ball one would be a wrong
    trajectory delivered on the ball's clock, so the refusal is the safe
    behaviour and the error type says which limitation was hit.

    ``[throw]`` alone is NOT in this list any more: since the four-kind
    generalisation a throw with no catch is a legal window (the launch/settle
    rows of ``plan_window``'s table), and the tests that exercise it live in
    :func:`test_launch_window_has_no_detach_rows_and_releases_in_free_fall` and
    friends below.
    """
    case = _grid_case(0.8, 0.8, False)
    state0 = cc.CupState(case['pos0'], case['vel0'], case['acc0'], None)
    throw = cc.ThrowEvent(1, case['period_s'], case['throw_pos'],
                          case['throw_target'], case['flight_s'])
    catch = cc.CatchEvent(0, case['catch_time_s'], case['catch_pos'],
                          case['catch_vel'])
    with pytest.raises(NotImplementedError):
        cc.plan_window([catch, catch, throw], state0)
    with pytest.raises(NotImplementedError):        # two balls thrown at once
        cc.plan_window([throw, throw], state0, period_s=case['period_s'])
    with pytest.raises(TypeError):
        cc.plan_window([catch, throw, 'not-an-event'], state0)
    with pytest.raises(ValueError):        # out of time order
        cc.plan_window([throw, catch], state0, period_s=case['period_s'])
    late = cc.CatchEvent(0, case['period_s'] + 0.1, case['catch_pos'],
                         case['catch_vel'])
    with pytest.raises(ValueError):        # catch outside the window
        cc.plan_window([throw, late], state0, period_s=case['period_s'])
    with pytest.raises(ValueError):        # no throw ⇒ no window length
        cc.plan_window([catch], state0)
    with pytest.raises(ValueError):        # no throw ⇒ no terminal site
        cc.plan_window([catch], state0, period_s=case['period_s'])


# ---------------------------------------------------------------------------
# The four window kinds (plan Phase 4, Wave A)
# ---------------------------------------------------------------------------

#: A slider-reachable window at the Phase-1 operating point, in the SI frame the
#: QP works in.  The same numbers ``sim/cycle_gate.py`` runs its gate at.
_W_THROW = np.array([0.0, 0.0, 0.86])
_W_CATCH = np.array([0.02, 0.0, 0.83])
_W_CATCH_VEL = np.array([0.10, -0.05, -2.50])
_W_REST = np.array([0.0, 0.0, 0.75])
_W_FLIGHT_S = 0.6


def _window_cfg():
    return cc.CupCycleConfig(z_min_m=0.690, z_max_m=0.985,
                             catch_runway_z_floor_m=0.690,
                             catch_runway_enabled=True)


def _release_state():
    """Just after a level release at ``_W_THROW`` — the post-release start."""
    v = cc.takeoff_velocity(_W_THROW, _W_THROW, _W_FLIGHT_S)
    return cc.CupState(pos=_W_THROW, vel=v, acc=cc.GRAVITY, detach_axis=None,
                       post_release=True)


def test_a_window_without_a_throw_ends_exactly_at_REST():
    """The rest terminal is an EQUALITY, not a soft pull, on all three channels.

    A landing or settle window is how a session STOPS, and "stops" has to mean
    velocity and acceleration exactly zero at the pinned site — a cup left with a
    residual velocity at the end of a plan hands the terminal-hold cliff
    (``cycle_plan``'s documented ``final_pose`` + zero twist) a discontinuity, and
    the next thing that samples past the end reads a hard stop that the machine
    was not actually at.

    MEASURED (probe, 2026-09-04, run twice with identical output): worst terminal
    residual over the landing and settle kinds is 8.4e-15 m, 1.3e-14 m/s and
    1.4e-14 m/s² (8.4e-12 mm, 1.3e-11 mm/s) — the QP's own equality-residual
    floor, and three orders inside the 1e-12 SI bar asserted below.
    """
    cfg = _window_cfg()
    catch = cc.CatchEvent(0, _W_FLIGHT_S, _W_CATCH, _W_CATCH_VEL)
    for name, events, period in (('landing', [catch], 1.0),
                                 ('settle', [], 0.6)):
        plan = cc.plan_window(events, _release_state(), cfg,
                              period_s=period, settle_site=_W_REST)
        assert np.allclose(plan.pos[-1], _W_REST, atol=1e-12), name
        assert np.allclose(plan.vel[-1], 0.0, atol=1e-12), name
        assert np.allclose(plan.acc[-1], 0.0, atol=1e-12), name
        # ...and NOT the release terminal: free fall would be acc == g.
        assert not np.allclose(plan.acc[-1], cc.GRAVITY, atol=1e-3), name


def test_the_sentinels_a_missing_event_leaves_behind():
    """``catch_k == -1`` without a catch, ``takeoff_vel == 0`` without a throw.

    Both are read downstream without a branch — ``cup_realize.tilt_schedule``
    tests ``0 <= catch_k``, ``feasibility.validate_cycle``'s runway pass tests the
    same, and ``tilt_geometry.tilt_to_throw`` maps a zero velocity to the LEVEL
    tilt, which is the right terminal attitude for a plan that ends at rest.  If
    either sentinel changed, those consumers would silently read a knot or an
    attitude that means nothing.
    """
    cfg = _window_cfg()
    throw = cc.ThrowEvent(1, 0.6, _W_THROW, _W_THROW, _W_FLIGHT_S)
    catch = cc.CatchEvent(0, _W_FLIGHT_S, _W_CATCH, _W_CATCH_VEL)

    launch = cc.plan_window([throw], cc.CupState(_W_REST, np.zeros(3),
                                                 np.zeros(3), None,
                                                 post_release=False),
                            cfg, period_s=0.6)
    assert launch.catch_k == -1
    assert np.linalg.norm(launch.takeoff_vel) > 1.0     # a real release

    landing = cc.plan_window([catch], _release_state(), cfg, period_s=1.0,
                             settle_site=_W_REST)
    assert landing.catch_k >= 0
    assert np.array_equal(landing.takeoff_vel, np.zeros(3))

    settle = cc.plan_window([], _release_state(), cfg, period_s=0.6,
                            settle_site=_W_REST)
    assert settle.catch_k == -1
    assert np.array_equal(settle.takeoff_vel, np.zeros(3))


def test_detach_rows_are_present_only_when_the_window_follows_a_release():
    """``post_release`` is the switch, and the cup's own acceleration is the witness.

    The detach equalities pin ``acc_xy == 0`` at knots ``1..n_detach`` on the level
    branch, so their presence is directly observable in the plan.  Applying them to
    a window that does NOT follow a release is not a conservative default — it
    forbids the cup from accelerating laterally out of rest for the first two
    knots, against a ball that is not there.

    CONFIRMED RECIPE (probe, 2026-09-04, run twice with identical output): a
    0.6 s window from ``(-0.06, 0, 0.80)`` to a release at ``(0, 0, 0.86)`` aimed
    at ``(0.06, 0, 0.86)``.  With ``post_release=True`` the lateral acceleration at
    knots 1–2 is EXACTLY 0.0; with it False the same window uses 0.6957 m/s².
    """
    cfg = _window_cfg()
    events = [cc.ThrowEvent(1, 0.6, _W_THROW, np.array([0.06, 0.0, 0.86]),
                            _W_FLIGHT_S)]
    start = np.array([-0.06, 0.0, 0.80])
    pinned = cc.plan_window(events, cc.CupState(start, np.zeros(3), cc.GRAVITY,
                                                None, post_release=True),
                            cfg, period_s=0.6)
    free = cc.plan_window(events, cc.CupState(start, np.zeros(3), np.zeros(3),
                                              None, post_release=False),
                          cfg, period_s=0.6)
    assert float(np.max(np.abs(pinned.acc[1:3, :2]))) == 0.0
    assert float(np.max(np.abs(free.acc[1:3, :2]))) > 0.1


def test_a_window_with_a_throw_still_releases_in_free_fall():
    """Every kind that ENDS at a release still pins ``acc == g`` and the take-off.

    The launch kind is new; the release boundary condition is not, and it is the
    one the ball's whole flight rests on.  Re-asserted here on the launch shape so
    the generalisation cannot have moved it while nobody was looking.
    """
    cfg = _window_cfg()
    events = [cc.ThrowEvent(1, 0.6, _W_THROW, _W_THROW, _W_FLIGHT_S)]
    plan = cc.plan_window(events, cc.CupState(_W_REST, np.zeros(3), np.zeros(3),
                                              None, post_release=False),
                          cfg, period_s=0.6)
    assert np.allclose(plan.pos[-1], _W_THROW, atol=1e-9)
    assert np.allclose(plan.vel[-1],
                       cc.takeoff_velocity(_W_THROW, _W_THROW, _W_FLIGHT_S),
                       atol=1e-9)
    assert np.allclose(plan.acc[-1], cc.GRAVITY, atol=1e-9)


def test_a_settle_site_outside_the_workspace_box_refuses_with_numbers():
    """A rest site the same window's box forbids is refused BEFORE the solve.

    The terminal position equality and the knot-``n`` box rows are both hard, so
    such a request is infeasible — but infeasible in the worst way available: the
    dual step runs away a hundred iterations deep and the operator gets a bare
    ``INFEASIBLE`` with no clue which of thirty knobs is wrong.  Same reasoning as
    the analytic runway gate.

    The NUMBERS are asserted, not just the reason code.  "Which of thirty knobs"
    is the whole point of this gate, and a reason code alone does not answer it:
    the message has to carry the offending coordinate AND the box it missed, or
    the operator is back to guessing.  A ``SETTLE_SITE`` refusal whose message
    had lost its ``%.4f``s would still pass a code-only assertion.
    """
    cfg = _window_cfg()
    for bad, want in (
            (np.array([0.0, 0.0, 1.05]),          # above z_max
             ('1.0500', '%.4f' % cfg.z_min_m, '%.4f' % cfg.z_max_m)),
            (np.array([0.0, 0.0, 0.50]),          # below z_min
             ('0.5000', '%.4f' % cfg.z_min_m, '%.4f' % cfg.z_max_m)),
            (np.array([0.4, 0.0, 0.75]),          # outside the xy box
             ('0.4000', '%.4f' % cfg.workspace_xy_m))):
        with pytest.raises(cc.CupCycleInfeasible) as excinfo:
            cc.plan_window([], _release_state(), cfg, period_s=0.6,
                           settle_site=bad)
        assert excinfo.value.reason == 'SETTLE_SITE'
        msg = str(excinfo.value)
        assert 'settle site' in msg
        for token in want:
            assert token in msg, (token, msg)


# ---------------------------------------------------------------------------
# The seed-relaxed z box
#
# The box rows bind knots 1..n; knot 0 is the caller's pos0 and is skipped. For a
# seed BELOW the floor that is not "unbounded", it is "be back inside within one
# dt" — and the QP obeys, then coasts to the ceiling because the objective
# penalises acceleration and coasting is free. Measured on the shipped UH-3 carry
# 2026-09-06: 11.2 mm of seed deficit became a 295 mm slider stroke.
# ---------------------------------------------------------------------------

def _parked_seed_state(cfg, deficit_m):
    """At rest, ``deficit_m`` BELOW the cup box floor — the parked-hand start."""
    return cc.CupState(pos=np.array([0.0, 0.0, cfg.z_min_m - deficit_m]),
                       vel=np.zeros(3), acc=np.zeros(3), detach_axis=None,
                       post_release=False)


def _unrelaxed(monkeypatch):
    """Restore the pre-2026-09-06 box: the configured bounds, seed or no seed."""
    monkeypatch.setattr(cc, '_seed_relaxed_z_box',
                        lambda state0, z_min, z_max: (z_min, z_max))


def test_a_window_seeded_below_the_box_floor_carries_flat(monkeypatch):
    """The 11.2 mm parked seed carries at its own height instead of slamming.

    Both halves are asserted against the SAME request, because the number that
    matters is the difference: with the box demanding re-entry at knot 1 this
    settle runs the cup to the ceiling (984.6 mm, +295 mm) and back inside its
    1.4 s window; with the floor widened to contain the seed it rises
    monotonically to the settle and stops there.

    MEASURED 2026-09-06 (``/tmp/probe_below_floor.py``, venv, run twice
    identically), on the shipped geometry rather than this module's: hand
    0.3162 → **9.6482 rev at 78.4 rev/s** before, **0.3162 rev at 0.39 rev/s**
    after. ``validate_cycle`` passed the slam — 0.31 rev of stroke headroom left
    — so no gate downstream was ever going to catch it.
    """
    cfg = _window_cfg()
    deficit = 0.0112
    state = _parked_seed_state(cfg, deficit)
    settle = np.array([0.060, 0.0, cfg.z_min_m])

    plan = cc.plan_window([], state, cfg, period_s=1.4, settle_site=settle)
    z = plan.pos[:, 2]
    # It never climbs past where it is going, and never dips under where it is.
    assert z.max() <= cfg.z_min_m + 0.0005, (z.max() - cfg.z_min_m) * 1e3
    assert z.min() >= float(state.pos[2]) - 1e-9
    # ...and it gets there by rising, not by an excursion: monotone to 1 um.
    assert float(np.diff(z).min()) > -1e-6
    assert z[-1] == pytest.approx(cfg.z_min_m, abs=1e-9)
    # The lateral carry still happens — this is a relaxation, not a refusal.
    assert plan.pos[-1, 0] == pytest.approx(0.060, abs=1e-9)

    # The counterfactual, on the identical request: the box that demands
    # re-entry at knot 1 is what produced the excursion.
    _unrelaxed(monkeypatch)
    slam = cc.plan_window([], state, cfg, period_s=1.4, settle_site=settle)
    assert slam.pos[:, 2].max() > cfg.z_min_m + 0.100


def test_a_seed_far_below_the_box_is_refused_with_the_numbers():
    """Past the allowance it is a boundary condition to fix, not a plan to make.

    The NUMBERS are the point, as with the settle-site gate: a bare
    ``START_BELOW_BOX`` tells an operator nothing about which of the seed, the
    box or the hand's park is wrong. Before this gate the same request reached
    the solver and refused as *"unbounded dual step admitting inequality 112"*.
    """
    cfg = _window_cfg()
    state = _parked_seed_state(cfg, 0.025)
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_window([], state, cfg, period_s=1.4,
                       settle_site=np.array([0.0, 0.0, cfg.z_min_m]))
    assert excinfo.value.reason == 'START_BELOW_BOX'
    msg = str(excinfo.value)
    assert '25.0 mm BELOW' in msg
    assert '20.0 mm' in msg                      # the allowance, named
    assert '%.4f' % cfg.z_min_m in msg           # the floor it missed


def test_a_seed_far_above_the_box_is_refused_with_the_numbers():
    """The ceiling half, same allowance, same shape of message.

    Reachable for real: the operating band's top is the catch prime, which is
    exactly the box's 10 mm inset above the ceiling, so a window planned off a
    primed hand starts outside the box at THAT end.
    """
    cfg = _window_cfg()
    state = cc.CupState(pos=np.array([0.0, 0.0, cfg.z_max_m + 0.025]),
                        vel=np.zeros(3), acc=np.zeros(3), detach_axis=None,
                        post_release=False)
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_window([], state, cfg, period_s=1.4,
                       settle_site=np.array([0.0, 0.0, cfg.z_max_m]))
    assert excinfo.value.reason == 'START_ABOVE_BOX'
    msg = str(excinfo.value)
    assert '25.0 mm ABOVE' in msg and '20.0 mm' in msg


def test_a_seed_INSIDE_the_box_assembles_the_bit_identical_program(monkeypatch):
    """Every steady and chained window is untouched, matrix for matrix.

    ``min(z_min, seed)`` returns the configured float itself when the seed is
    inside, so the relaxation is invisible there — but "invisible" has to mean
    bit-identical, not close: the T-U2 parity fixtures and ``sim/cycle_gate.py``
    compare numbers the solver produced, and a box bound that differed in the
    last ulp would move them. Asserted against the pre-relaxation assembly on
    the same request rather than against a stored constant.
    """
    cfg = _window_cfg()
    state = _release_state()                     # seeded at 0.86 m, inside
    events = [cc.CatchEvent(0, _W_FLIGHT_S, _W_CATCH, _W_CATCH_VEL),
              cc.ThrowEvent(1, 1.0, _W_THROW, _W_THROW, _W_FLIGHT_S)]
    now = cc._assemble(state, events[1], events[0], 1.0, cfg)
    _unrelaxed(monkeypatch)
    before = cc._assemble(state, events[1], events[0], 1.0, cfg)
    for field in ('H', 'f', 'Aeq', 'beq', 'C', 'bc'):
        assert np.array_equal(getattr(now, field), getattr(before, field)), field


def test_a_release_terminal_window_keeps_the_configured_box(monkeypatch):
    """A window that ends at a THROW is out of the relaxation's scope, exactly.

    Deliberate: with the floor at the seed the QP is free to ride it, and a
    release-terminal window wants to (it winds up at the bottom of the stroke
    before the throw). The box binds the KNOTS while ``validate_cycle`` samples
    the CONTINUUM against a floor anchored at the plan's first knot, so two
    knots on the floor with opposite velocities put the cubic between them
    0.22 mm under it and the launch is refused ``HAND_STROKE`` — where today it
    plans. See ``cup_cycle._seed_relaxed_z_box`` for the full note and the way
    out (a per-knot escape floor). Pinned so the scope cannot be widened by
    accident.
    """
    cfg = _window_cfg()
    state = _parked_seed_state(cfg, 0.0112)
    throw = cc.ThrowEvent(1, 0.6, _W_THROW, _W_THROW, _W_FLIGHT_S)
    now = cc._assemble(state, throw, None, 0.6, cfg)
    _unrelaxed(monkeypatch)
    before = cc._assemble(state, throw, None, 0.6, cfg)
    for field in ('H', 'f', 'Aeq', 'beq', 'C', 'bc'):
        assert np.array_equal(getattr(now, field), getattr(before, field)), field


def test_the_seed_allowance_covers_the_whole_retract_band():
    """20 mm is derived from the machine, not chosen: 10 mm inset + 6.51 mm band.

    The box is inset 10 mm above the bottom of the slider's operating band, and
    a retracted hand settles anywhere down to ``-0.20 rev`` — 6.51 mm through the
    package's own (R1, 2026-09-11: measured) gain — below that bottom. So the
    deepest a HEALTHY parked machine can seed is 16.51 mm under the floor, and
    the allowance has to admit it or the fix refuses the very case it exists for.
    """
    band_m = 0.20 / cc.HAND_REV_PER_M
    assert band_m == pytest.approx(0.0065134, abs=1e-6)
    assert cc.SEED_OUTSIDE_BOX_MAX_M >= 0.010 + band_m
    # ...and not so wide that a genuinely wrong seed rides through: the shipped
    # carry's 11.2 mm is comfortably inside, a hand outside its band is not.
    assert cc.SEED_OUTSIDE_BOX_MAX_M < 0.030


def test_a_catch_on_the_first_knot_is_refused_without_detach_rows_too():
    """``k_td == 0`` has no jerk support even when there are no detach rows.

    With ``post_release`` False the rank argument against the detach block is
    empty, but the floor does not drop to zero: at knot 0 the interpolated
    catch-position row is ``(d_t³/6)·e_0`` alone, which vanishes identically when
    the catch lands exactly on the knot and would then be a zero row divided by a
    zero norm in the row scaling.  Refusing keeps that out of the linear algebra.
    """
    cfg = _window_cfg()
    events = [cc.CatchEvent(0, 0.0, _W_CATCH, _W_CATCH_VEL),
              cc.ThrowEvent(1, 0.6, _W_THROW, _W_THROW, _W_FLIGHT_S)]
    state = cc.CupState(_W_REST, np.zeros(3), np.zeros(3), None,
                        post_release=False)
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_window(events, state, cfg, period_s=0.6)
    assert excinfo.value.reason == 'CATCH_TOO_EARLY'


def test_every_window_kind_is_deterministic():
    """Same request, bit-identical jerk — for all four kinds.

    Measured bit-identical over 5 repeats per kind in the probe; two repeats here
    keep the gate fast while still catching any dictionary-ordering or
    uninitialised-memory class of non-determinism.
    """
    cfg = _window_cfg()
    throw = cc.ThrowEvent(1, 0.6, _W_THROW, _W_THROW, _W_FLIGHT_S)
    catch = cc.CatchEvent(0, _W_FLIGHT_S, _W_CATCH, _W_CATCH_VEL)
    rest = cc.CupState(_W_REST, np.zeros(3), np.zeros(3), None,
                       post_release=False)
    cases = (
        ('launch', dict(events=[throw], state0=rest, period_s=0.6)),
        ('steady', dict(events=[cc.CatchEvent(0, 0.77, _W_CATCH, _W_CATCH_VEL),
                                cc.ThrowEvent(1, 1.4, _W_THROW, _W_THROW,
                                              _W_FLIGHT_S)],
                        state0=_release_state(), period_s=1.4)),
        ('landing', dict(events=[catch], state0=_release_state(),
                         period_s=1.0, settle_site=_W_REST)),
        ('settle', dict(events=[], state0=_release_state(), period_s=0.6,
                        settle_site=_W_REST)),
    )
    for name, kw in cases:
        ref = cc.plan_window(kw['events'], kw['state0'], cfg,
                             period_s=kw['period_s'],
                             settle_site=kw.get('settle_site'))
        again = cc.plan_window(kw['events'], kw['state0'], cfg,
                               period_s=kw['period_s'],
                               settle_site=kw.get('settle_site'))
        assert np.array_equal(ref.jerk, again.jerk), name
        assert np.array_equal(ref.pos, again.pos), name


def test_level_axis_takes_the_level_path():
    """``detach_axis = [0,0,1]`` is the flat cup, bit-for-bit with ``None``.

    The sim planner guarantees this ("the tilt = 0 plan is byte-for-byte
    unchanged"), and it matters: the tilted branch writes two general rows
    where the level branch writes ``acc_xy == 0``, so a drifted level test
    would put every zero-tilt cycle on the wrong code path.
    """
    case = _grid_case(0.8, 0.8, False)
    args = (case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'])
    a = cc.plan_cup_cycle(*args, detach_axis=None)
    b = cc.plan_cup_cycle(*args, detach_axis=np.array([0.0, 0.0, 1.0]))
    assert np.array_equal(a.pos, b.pos)
    assert np.array_equal(a.jerk, b.jerk)


def test_config_without_runway_fields_runs_the_legacy_constraint_set():
    """Handed a sim ``PlannerConfig``, the port plans the legacy program.

    The WP4 sim-parity harness drives both planners through one call site with
    one config object, so a config lacking this port's extra fields must be
    accepted — and must read as runway-OFF, since the constraint it describes
    does not exist in the program that config was written for. Modelled here
    with a stand-in carrying exactly the sim dataclass's fields, since
    importing the real one needs CasADi.
    """
    @dataclasses.dataclass
    class LegacyPlannerConfig:
        dt: float = 0.025
        max_jerk_z: float = 6000.0
        max_jerk_xy: float = 300.0
        lateral_accel_weight: float = 3.0
        n_detach: int = 2
        throw_coast_knots: int = 0
        throw_coast_weight: float = 0.0
        catch_vel_ratio: float = 0.7
        catch_vel_weight: float = 200.0
        catch_slider_vel_ratio: float = 0.7
        catch_slider_vel_weight: float = 600.0
        catch_dwell_pre: int = 0
        catch_dwell_post: int = 0
        catch_dwell_weight: float = 0.0
        workspace_xy_m: float = 0.15
        z_min_m: float = 0.45
        z_max_m: float = 1.10
        solver_print: bool = False

    case = _grid_case(0.8, 0.8, False)
    args = (case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'])
    legacy = cc.plan_cup_cycle(*args, cfg=LegacyPlannerConfig())
    ours = cc.plan_cup_cycle(
        *args, cfg=cc.CupCycleConfig(catch_runway_enabled=False, contact_floor_enabled=False))
    assert np.array_equal(legacy.pos, ours.pos)


def test_optional_cost_terms_change_the_plan_without_breaking_it():
    """The dwell and coast knobs are wired, not decorative.

    Both are disabled by default in BOTH planners, so nothing else in this file
    exercises their assembly branches; a transcription error in either would
    otherwise sit unnoticed until the first person turned one on.
    """
    case = _grid_case(1.0, 0.8, False)
    args = (case['pos0'], case['vel0'], case['acc0'], case['throw_pos'],
            case['throw_target'], case['flight_s'], case['catch_time_s'],
            case['catch_pos'], case['catch_vel'], case['period_s'])
    base = cc.plan_cup_cycle(*args, cfg=cc.CupCycleConfig())
    dwell = cc.plan_cup_cycle(*args, cfg=cc.CupCycleConfig(
        catch_dwell_pre=2, catch_dwell_post=2, catch_dwell_weight=1500.0))
    coast = cc.plan_cup_cycle(*args, cfg=cc.CupCycleConfig(
        throw_coast_knots=3, throw_coast_weight=50.0))
    for other in (dwell, coast):
        assert not np.array_equal(base.pos, other.pos)
        # still a legal trajectory
        assert np.linalg.norm(other.acc[-1] - cc.GRAVITY) < 1e-6
        assert np.abs(other.jerk[:, :2]).max() <= 300.0 + 1e-6
    # The dwell does what it says: less lateral travel across the catch window.
    k = base.catch_k
    span = slice(max(0, k - 2), k + 3)
    assert (np.ptp(dwell.pos[span, :2], axis=0).sum()
            < np.ptp(base.pos[span, :2], axis=0).sum())


def test_integrator_maps_are_cached_and_bounded(tmp_path):
    """The coefficient cache is keyed on ``(n_steps, dt)`` and cannot grow forever.

    ``tmp_path`` is requested only to keep this test's footprint explicit; the
    module writes nothing to disk.
    """
    assert not list(tmp_path.iterdir())
    first = cc._integrator_maps(12, 0.025)
    assert cc._integrator_maps(12, 0.025) is first
    assert cc._integrator_maps(13, 0.025) is not first
    for n in range(100, 100 + cc._MAPS_CAP + 5):
        cc._integrator_maps(n, 0.025)
    assert len(cc._MAPS) <= cc._MAPS_CAP


def test_module_stays_inside_the_motion_boundary():
    """No ROS2, no repo-root, no ``controller`` imports — numpy and stdlib only.

    ``motion/trajectory/`` is pure-Python by architectural rule and this module
    is the one most tempted to break it (its source formulation lives in
    ``sim/`` and imports CasADi). Reading the source is the honest check: an
    import-based one would pass simply because the offending package happens to
    be installed in whatever environment the suite runs in.
    """
    path = os.path.join(_REPO_ROOT, 'ros_ws', 'src', 'jugglebot', 'jugglebot',
                        'motion', 'trajectory', 'cup_cycle.py')
    with open(path, encoding='utf-8') as handle:
        source = handle.read()
    for banned in ('import rclpy', 'import casadi', 'from controller',
                   'import controller', 'from sim', 'import sim.',
                   'import scipy'):
        assert banned not in source, banned
    assert 'from __future__ import annotations' in source


# ---------------------------------------------------------------------------
# The HELD RECEIVE AXIS (R4 U2) — the FSM's pre-tilted catch, in the QP
# ---------------------------------------------------------------------------
#
# THE RECIPE, from the probe that established it (scratchpad
# ``probe_r4_bb_catch4.py``, venv, 2026-09-23): a BB arrival 18–40° off vertical
# at 4.5–5.5 m/s, the receive tilt CLAMPED to 12°, a PRE-TILT rest on the axis
# line, a standalone LANDING at t_land = 1.0 s holding that axis, a 0.3 s rest
# tail. Measured there, through the whole segment chain: peak leg velocity
# **3.1 mm/s** (the decompose lever's own shift, against 300 mm/s), peak leg
# acceleration 61.6–64.3 mm/s², peak hand acceleration 1029–1076 rev/s² (against
# 3500), and the cup opening at the touch-down knot exactly on the landing point
# (−50.00, 0.00, 830.00). Without the axis every velocity-target variant of the
# same catch refused LIMIT_VEL at 624–800 mm/s.

_AX_TILT = (0.0, -np.radians(12.0))       # the clamped receive tilt, +x azimuth
_AX_CATCH = np.array([0.02, 0.0, 0.83])
_AX_CATCH_VEL = np.array([1.39, 0.0, -4.28])   # 18° arrival at 4.5 m/s


def _held_axis_vec():
    from jugglebot.motion.trajectory import tilt_geometry as tg
    return tg.cup_axis(*_AX_TILT)


def _on_axis(z, site=_AX_CATCH):
    """The point at height ``z`` on the held-axis line through ``site``."""
    a = _held_axis_vec()
    kappa = a[:2] / a[2]
    return np.array([site[0] + kappa[0] * (z - site[2]),
                     site[1] + kappa[1] * (z - site[2]), z])


def _held_axis_window(cfg=None, *, seed=None, settle=None, axis=None,
                      throw=None, post_release=False):
    cfg = _window_cfg() if cfg is None else cfg
    seed = _on_axis(0.75) if seed is None else seed
    state0 = cc.CupState(pos=np.asarray(seed, float), vel=np.zeros(3),
                         acc=np.zeros(3), detach_axis=None,
                         post_release=post_release)
    catch = cc.CatchEvent(0, 1.0, _AX_CATCH, _AX_CATCH_VEL,
                          axis=(_held_axis_vec() if axis is None else axis))
    events = [catch] + ([throw] if throw is not None else [])
    return cc.plan_window(events, state0, cfg, period_s=1.3,
                          settle_site=(_on_axis(0.75) if settle is None
                                       else settle))


@pytest.fixture(scope='module')
def held_axis_plan():
    """One held-axis window, shared: the solve is ~5x a level window's (the 2n
    slaving rows grow the working-set system), so it is paid once here."""
    return _held_axis_window()


def test_a_held_axis_window_solves_on_the_line(held_axis_plan):
    """Every knot of a held-axis window lies on the line through the touch-down.

    This is the WHOLE physical claim of the held axis: with the platform's
    attitude fixed, the only cup motion that needs no platform translation is
    motion ALONG the cup axis, so the planned cup track must be that line and
    nothing else. The QP states it as ``j_xy = κ·j_z`` per knot (two nonzeros a
    row); this test measures the consequence, which is what the machine sees.

    MEASURED (probe, 2026-09-23): worst off-line residual over the 52-knot
    window is at the QP's own equality-residual floor, ~1e-16 m — the 1e-9 bar
    below is eight orders of slack.
    """
    plan = held_axis_plan
    a = _held_axis_vec()
    kappa = a[:2] / a[2]
    off = ((plan.pos[:, :2] - _AX_CATCH[:2])
           - np.outer(plan.pos[:, 2] - _AX_CATCH[2], kappa))
    assert np.max(np.abs(off)) < 1e-9, np.max(np.abs(off))
    # ...and the touch-down is exactly the landing point, xy included, although
    # only its HEIGHT is written as a row (the line carries the rest).
    k = int(round(1.0 / plan.dt))
    assert np.allclose(plan.pos[k], _AX_CATCH, atol=1e-9)


def test_a_held_axis_catch_matches_the_ball_along_the_axis(held_axis_plan):
    """The velocity match is one term on the AXIAL component, the stroke's.

    The cup's touch-down velocity is ``catch_slider_vel_ratio`` of the arrival
    PROJECTED onto the held axis — the only part of the arrival the cup can meet
    without translating the platform — and it carries no perpendicular
    component at all, because the line has none to give.
    """
    plan = held_axis_plan
    a = _held_axis_vec()
    k = int(round(1.0 / plan.dt))
    v = plan.vel[k]
    perp = v - np.dot(v, a) * a
    assert np.max(np.abs(perp)) < 1e-9, perp
    target = 0.7 * float(np.dot(_AX_CATCH_VEL, a))      # catch_slider_vel_ratio
    assert target < 0.0 and float(np.dot(v, a)) < 0.0   # the cup DIVES to meet it
    # The match is SOFT by construction — it trades against the
    # mean-square-acceleration objective, exactly as the level program's own z
    # term does, and the window here also has to stop the cup 80 mm after the
    # seat. MEASURED (probe, 2026-09-23): −1.584 m/s of −3.133, i.e. 50.6 % of
    # the axial target, reproduced bit-for-bit across runs. The band below says
    # "the term pulls, and it does not overshoot"; a harder pull is a weight
    # decision (``catch_slider_vel_weight``), not a correctness one.
    ratio = float(np.dot(v, a)) / target
    assert 0.4 < ratio < 1.0, ratio


def test_the_held_axis_rows_replace_the_lateral_rows_they_would_duplicate():
    """Structure: 2n slaving rows in, the implied lateral equalities out.

    Not bookkeeping. With the lateral channel slaved to the axial one, a lateral
    terminal row (or a lateral touch-down row) is a LINEAR COMBINATION of the
    slaving rows and the z row that shares its knot — so writing it too makes
    ``Aeq`` rank-deficient, and the KKT step this solver takes is
    ``np.linalg.solve`` on exactly that matrix. Rank is asserted here rather
    than inferred from a solve that happened to converge.
    """
    cfg = _window_cfg()
    state0 = cc.CupState(_on_axis(0.75), np.zeros(3), np.zeros(3), None,
                         post_release=False)
    base = cc.CatchEvent(0, 1.0, _AX_CATCH, _AX_CATCH_VEL)
    held = cc.CatchEvent(0, 1.0, _AX_CATCH, _AX_CATCH_VEL, axis=_held_axis_vec())
    p0 = cc._assemble(state0, None, base, 1.3, cfg, settle_site=_on_axis(0.75))
    p1 = cc._assemble(state0, None, held, 1.3, cfg, settle_site=_on_axis(0.75))
    n = p0.n_steps
    assert p0.Aeq.shape[0] == 9 + 3                      # terminal + touch-down
    assert p1.Aeq.shape[0] == 3 + 1 + 2 * n              # z rows + the slaving
    assert np.linalg.matrix_rank(p1.Aeq) == p1.Aeq.shape[0]
    # The xy jerk box is gone with them: on a held axis the lateral jerk is the
    # axial jerk's projection, already bounded by the z box through κ, and left
    # in place it would cap the STROKE at 300/κ = 1411 m/s³ instead. It does not
    # BIND at the R4 operating point (measured 2026-09-23 — the held-attitude
    # LANDING tests pass either way), so this column count is the only instrument
    # that sees it.
    assert p1.C.shape[1] == p0.C.shape[1] - 4 * n


def test_a_no_axis_catch_assembles_the_program_it_always_did():
    """``axis=None`` changes nothing — the parity claim, stated locally.

    The CasADi fixture tests above are the byte-for-byte gate on this; here it is
    pinned against the field's own default so a future edit to the held-axis
    branch cannot drift the level program without one of the two failing.
    """
    cfg = _window_cfg()
    state0 = _release_state()
    ev = dict(ball_id=0, t_s=_W_FLIGHT_S, site=_W_CATCH, vel=_W_CATCH_VEL)
    a = cc._assemble(state0, None, cc.CatchEvent(**ev), 1.0, cfg,
                     settle_site=_W_REST)
    b = cc._assemble(state0, None, cc.CatchEvent(axis=None, **ev), 1.0, cfg,
                     settle_site=_W_REST)
    for name in ('H', 'f', 'Aeq', 'beq', 'C', 'bc'):
        assert np.array_equal(getattr(a, name), getattr(b, name)), name


def test_a_held_axis_window_refuses_what_it_cannot_hold():
    """Four refusals, one physical fact each, all ``CATCH_AXIS``.

    (A fifth, "this catch can't also throw", was retired at R5 2026-09-30: a
    held catch now carries its throw by holding the line through the touch-down
    only — see the held-span tests below — and what it cannot do there is a
    ``HOLD_WINDOW`` refusal on the room left after the touch-down.)
    """
    cases = {
        # the detach rows pin the first knots' acceleration DIRECTION, which the
        # slaved lateral channel cannot also satisfy
        'post_release': dict(post_release=True),
        # the offset is CARRIED into the seat — the lateral channel has no
        # freedom left to correct it
        'seed': dict(seed=_on_axis(0.75) + np.array([0.01, 0.0, 0.0])),
        # the cup leaves the seat along the axis; it cannot stop elsewhere
        'settle': dict(settle=_on_axis(0.75) + np.array([0.0, 0.01, 0.0])),
        # past the tilt the platform can track — the caller clamps, we check
        'ceiling': dict(axis=np.array([np.sin(np.radians(20.0)), 0.0,
                                       np.cos(np.radians(20.0))])),
    }
    for name, kw in cases.items():
        with pytest.raises(cc.CupCycleInfeasible) as exc:
            _held_axis_window(**kw)
        assert exc.value.reason == 'CATCH_AXIS', (name, exc.value.reason)


def test_a_malformed_held_axis_is_a_caller_bug_not_a_refusal():
    """A non-unit or downward axis cannot come out of ``cup_axis`` at all, so it
    is a programming error (``ValueError``) rather than a physical refusal."""
    for bad in (np.array([0.0, 0.0, 2.0]), np.array([0.0, 0.0, -1.0])):
        with pytest.raises(ValueError):
            _held_axis_window(axis=bad)


# ---------------------------------------------------------------------------
# The HELD SPAN (R5 unit F-b, 2026-09-30): a held catch that carries its throw
# ---------------------------------------------------------------------------
#
# THE RECIPE (scratchpad ``probe_fb_dwell_rank.py``, venv, 2026-09-30): the
# held-axis recipe above (12° axis, seed at rest on the line at z 0.75), the
# touch-down at t = 0.5075 s (k_td = 20, mid-interval) and a vertical throw
# from (0.02, 0, 0.86) m at the window's end, ``n = k_td + 1 + free`` knots.
# The line is held over the jerk knots 0..k_td only, and the lateral channel
# is free afterwards to reach the launch line.

_SPAN_TD_S = 0.5075
_SPAN_K_TD = 20
_SPAN_THROW = np.array([0.02, 0.0, 0.86])


def _held_throw_events(free, dt=0.025):
    n = _SPAN_K_TD + 1 + free
    catch = cc.CatchEvent(0, _SPAN_TD_S, _AX_CATCH, _AX_CATCH_VEL,
                          axis=_held_axis_vec())
    throw = cc.ThrowEvent(1, n * dt, _SPAN_THROW, _SPAN_THROW, 0.857)
    state0 = cc.CupState(_on_axis(0.75), np.zeros(3), np.zeros(3), None,
                         post_release=False)
    return state0, catch, throw, n * dt


def test_a_held_catch_that_throws_needs_3_plus_N_free_steps_after_the_touch_down():
    """``HOLD_WINDOW`` below the rank floor, a full-rank program at it.

    After the held span the lateral jerks ``k_td+1 .. n−1`` are the only
    lateral freedom left, and the rows written after the touch-down need one
    each: the release triple plus the pre-release hold's row per held knot, per
    axis — ``3 + N``.  MEASURED (``probe_fb_dwell_rank.py``, recipe above, the
    refusal disabled): with N = 4 ``Aeq`` is rank 57/58/59 of 60 at 4/5/6 free
    jerks (the solver answers SINGULAR) and full rank from 7; with N = 0 rank
    48/50 of 52 at 1/2 and full from 3.

    FAIL-BEFORE: before R5 every held catch with a throw was refused
    ``CATCH_AXIS`` whatever the dwell, so both halves fail there.
    """
    cfg = _window_cfg()
    for n_pre, short in ((4, 6), (0, 2)):
        state0, catch, throw, period = _held_throw_events(short)
        with pytest.raises(cc.CupCycleInfeasible) as exc:
            cc._assemble(state0, throw, catch, period, cfg,
                         pre_hold_knots=n_pre)
        assert exc.value.reason == 'HOLD_WINDOW', (n_pre, exc.value.reason)
        state0, catch, throw, period = _held_throw_events(short + 1)
        p = cc._assemble(state0, throw, catch, period, cfg,
                         pre_hold_knots=n_pre)
        assert np.linalg.matrix_rank(p.Aeq) == p.Aeq.shape[0], n_pre


def test_a_held_catch_that_throws_holds_the_line_only_through_the_touch_down():
    """The line through the touch-down, then the launch line, in ONE solve.

    Physical claims: every knot up to and including ``k_td + 1`` (the end of the
    interval that holds the touch-down) is on the held line — the cup meets the
    ball moving ALONG the axis, with no platform translation — and the release
    is the full triple on all three axes (site, take-off velocity, ``acc ==
    g``), which from a line that misses the throw site by millimetres is only
    reachable because the lateral channel is free after the span.

    Structure, asserted rather than inferred from a converged solve: the
    slaving rows cover the span only (``2·(k_td+1)``), the lateral release rows
    are written (9 release rows, not the 3 a held rest-terminal writes), and the
    xy jerk box is dropped on the span only.

    MEASURED (this recipe, free = 11, N = 4, 2026-09-30): off-line residual
    through knot 21 at the equality floor (8.8e-14 m); the release site is
    6.38 mm off the held line in x.  FAIL-BEFORE: ``CATCH_AXIS`` at assembly.
    """
    cfg = _window_cfg()
    state0, catch, throw, period = _held_throw_events(11)
    p = cc._assemble(state0, throw, catch, period, cfg, pre_hold_knots=4)
    level = cc._assemble(state0, throw,
                         dataclasses.replace(catch, axis=None), period, cfg,
                         pre_hold_knots=4)
    span = _SPAN_K_TD + 1
    assert p.Aeq.shape[0] == 9 + 1 + 2 * span + 2 * 4
    assert np.linalg.matrix_rank(p.Aeq) == p.Aeq.shape[0]
    assert p.C.shape[1] == level.C.shape[1] - 4 * span   # 2 axes x 2 sides
    plan = cc.plan_window([catch, throw], state0, cfg, period_s=period,
                          pre_hold_knots=4)
    a = _held_axis_vec()
    kappa = a[:2] / a[2]
    off = ((plan.pos[:, :2] - _AX_CATCH[:2])
           - np.outer(plan.pos[:, 2] - _AX_CATCH[2], kappa))
    assert np.max(np.abs(off[:span + 1])) < 1e-9, np.max(np.abs(off[:span + 1]))
    assert np.max(np.abs(off[-1])) > 1e-3            # it LEFT the line
    v_to = cc.takeoff_velocity(_SPAN_THROW, _SPAN_THROW, 0.857)
    assert np.allclose(plan.pos[-1], _SPAN_THROW, atol=1e-9)
    assert np.allclose(plan.vel[-1], v_to, atol=1e-9)
    assert np.allclose(plan.acc[-1], cc.GRAVITY, atol=1e-9)


def test_a_held_steady_still_refuses_a_capture_span():
    """Two refusals the 2026-10-19 capture move (I-CATCH-6) left in place.

    * A CALLER-chosen ``held_from_k > 0`` is still refused by name, with or
      without a throw: the one capture span that is built is chosen by the
      planner from the seed (``CatchEvent.capture``), never stated by a caller.
    * A held catch that CARRIES A THROW (STEADY) refuses an off-line seed even
      with ``capture=True``: its lateral channel after the touch-down is spent
      on the launch line, and nothing dispatches a held STEADY off the line.

    FAIL-BEFORE (first half): the field did not exist.  The capture move itself
    is ``tests/motion/test_cup_capture.py``."""
    cfg = _window_cfg()
    state0, catch, throw, period = _held_throw_events(11)
    for thr in (throw, None):
        with pytest.raises(cc.CupCycleInfeasible) as exc:
            cc._assemble(state0, thr, dataclasses.replace(catch, held_from_k=3),
                         period, cfg, settle_site=_on_axis(0.75),
                         pre_hold_knots=4 if thr is not None else 0)
        assert exc.value.reason == 'CATCH_AXIS'
        assert 'PRE-TILT REST' in str(exc.value)
    off = dataclasses.replace(state0, pos=_on_axis(0.75) + np.array([0.01, 0.0, 0.0]))
    with pytest.raises(cc.CupCycleInfeasible) as exc:
        cc._assemble(off, throw, dataclasses.replace(catch, capture=True),
                     period, cfg, pre_hold_knots=4)
    assert exc.value.reason == 'CATCH_AXIS'
    assert "isn't lined up" in str(exc.value)


def test_a_held_LANDING_assembles_the_program_it_did_before_the_span(monkeypatch):
    """The held-span change moved no row of a held catch that ends at rest.

    A regression GUARD, not a fail-before test: the fingerprints below were
    captured from the pre-R5 code (scratchpad ``probe_fb_landing_fp.py``, run
    2026-09-30 BEFORE any edit, and identical after), on
    ``test_the_held_axis_rows_replace_the_lateral_rows_they_would_duplicate``'s
    window.  Shapes exact; sums to 1e-12 relative, a BLAS-reordering margin
    far under any row the change could have moved (one slaving row is 1.0).

    The catch-runway deceleration is FROZEN at the 3500 rev/s² hand cap the
    fingerprints were captured under: the cap moved to 3900 on 2026-10-02
    (``cc.HAND_ACC_LIMIT_RPS2`` now follows the YAML), which rewrites the
    runway rows of ``bc`` and would fail this guard for a reason it does not
    guard — the held-span rows, not the hand cap, are what it pins.
    """
    # The fingerprints predate the between-knot floor rows (I-PLAN-15,
    # 2026-11-01), which append their own block; this guard pins the held span.
    monkeypatch.setattr(cc, 'Z_BOX_SAMPLES_PER_KNOT', 1)
    cfg = cc.CupCycleConfig(z_min_m=0.690, z_max_m=0.985,
                            catch_runway_z_floor_m=0.690,
                            catch_runway_enabled=True,
                            catch_runway_decel_mps2=3500.0 / cc.HAND_REV_PER_M)
    state0 = cc.CupState(_on_axis(0.75), np.zeros(3), np.zeros(3), None,
                         post_release=False)
    held = cc.CatchEvent(0, 1.0, _AX_CATCH, _AX_CATCH_VEL, axis=_held_axis_vec())
    p = cc._assemble(state0, None, held, 1.3, cfg, settle_site=_on_axis(0.75))
    want = {
        'H': ((156, 156), 188.41338207726022, 432.45536792274066),
        'f': ((156,), 1447.8101077323429, 2229.4320591536516),
        'Aeq': ((108, 156), 137.22172684402, 137.22172684402),
        'beq': ((108,), 2.2631345900983257, 2.2631345900983257),
        'C': ((156, 435), 123.22021694296444, 1363.6301253469796),
        'bc': ((435,), -1059522.5998446967, 1059522.5998446967),
    }
    for name, (shape, total, absum) in want.items():
        M = np.asarray(getattr(p, name))
        assert M.shape == shape, name
        assert float(M.sum()) == pytest.approx(total, rel=1e-12), name
        assert float(np.abs(M).sum()) == pytest.approx(absum, rel=1e-12), name


# ---------------------------------------------------------------------------
# The post-release PLATFORM hold (`hold_axis` / `hold_knots`, 2026-09-28)
# ---------------------------------------------------------------------------
#
# NOT the held RECEIVE axis above (``CatchEvent.axis`` slaves the lateral catch
# channel to the stroke). This is ``unified_cycle.CycleGoals.hold_platform_knots``
# — a caller-supplied axis for the knots RIGHT AFTER a release, stating
# ``vel_xy[k] == hold_axis[:2] * vel_z[k]`` for ``k`` in ``1..hold_knots``: the
# line a FROZEN platform's stroke can reach. It REPLACES the detach-cone
# equalities over those knots (``_assemble``'s own comment block) rather than
# joining them — the cone keeps the cup's specific force axial by translating
# the platform, which on a tilted release is exactly the unplanned sideways
# shove this hold exists to remove (2026-09-27 sitting, see
# ``unified_cycle.POST_RELEASE_HOLD_S``).

#: A REAL tilted release (not a fabricated axis on a level one — probed
#: 2026-09-28: forcing a level release's cup onto an independently-chosen
#: tilted line makes the QP infeasible, because knot 0 is already off the line
#: the hold has no freedom to fix). Same recipe as
#: ``test_detach_rows_are_present_only_when_the_window_follows_a_release``.
_HOLD_TARGET = np.array([0.06, 0.0, 0.86])


def _hold_release_state():
    v = cc.takeoff_velocity(_W_THROW, _HOLD_TARGET, _W_FLIGHT_S)
    axis = v / np.linalg.norm(v)
    return cc.CupState(pos=_W_THROW, vel=v, acc=cc.GRAVITY, detach_axis=axis,
                       post_release=True), axis


def test_the_hold_pins_cup_velocity_on_the_frozen_stroke_line_exactly():
    """``hold_knots`` knots after the release, ``vel_xy == hold_axis_xy * vel_z``
    to the solver's own equality-residual floor — a hard QP row, not a soft
    pull, unlike the detach-cone branch it replaces (whose lateral residual
    GROWS with knot index because it only pins acceleration DIRECTION, not the
    velocity line).

    FAIL-BEFORE / PASS-AFTER: ``hold_knots`` is this layer's own on/off switch
    (the same one ``segments._hold_knots`` flips one layer up), so toggling it
    from 0 to the shipped value exercises the branch exactly as reverting
    production code would. MEASURED (this probe, 2026-09-28): off-line residual
    at knots 1..HK is 8.4 / 16.7 mm/s with the hold off, 2.1e-5 / 1.3e-4 mm/s
    with it on — four to five orders tighter, not merely smaller.
    """
    cfg = _window_cfg()
    state0, axis = _hold_release_state()
    hk = uc_hold_knots()
    off_plan = cc.plan_window([], state0, cfg, period_s=0.6, settle_site=_W_REST,
                              hold_axis=axis, hold_knots=0)
    held_plan = cc.plan_window([], state0, cfg, period_s=0.6, settle_site=_W_REST,
                               hold_axis=axis, hold_knots=hk)
    for k in range(1, hk + 1):
        off_before = float(np.max(np.abs(
            off_plan.vel[k, :2] - axis[:2] * off_plan.vel[k, 2])))
        off_after = float(np.max(np.abs(
            held_plan.vel[k, :2] - axis[:2] * held_plan.vel[k, 2])))
        assert off_before > 1e-4, ('fail-before: knot %d is already on the '
                                   'line without the hold' % k)
        assert off_after < 1e-6, k


def test_hold_knots_zero_assembles_the_program_it_always_did():
    """``hold_knots=0`` (explicit) is bit-identical to the field being absent —
    the pin against "the pre-B solve" this new field cannot have, because
    ``hold_axis``/``hold_knots`` did not exist before it. Same pattern as
    ``test_a_no_axis_catch_assembles_the_program_it_always_did`` above.
    """
    cfg = _window_cfg()
    state0 = _release_state()
    catch = cc.CatchEvent(0, _W_FLIGHT_S, _W_CATCH, _W_CATCH_VEL)
    a = cc._assemble(state0, None, catch, 1.0, cfg, settle_site=_W_REST)
    b = cc._assemble(state0, None, catch, 1.0, cfg, settle_site=_W_REST,
                     hold_axis=None, hold_knots=0)
    for name in ('H', 'f', 'Aeq', 'beq', 'C', 'bc'):
        assert np.array_equal(getattr(a, name), getattr(b, name)), name
    # ...and the full solved plan agrees too, not just the assembled program.
    via_a = cc.plan_window([catch], state0, cfg, period_s=1.0, settle_site=_W_REST)
    via_b = cc.plan_window([catch], state0, cfg, period_s=1.0, settle_site=_W_REST,
                           hold_axis=None, hold_knots=0)
    assert np.array_equal(via_a.pos, via_b.pos)
    assert np.array_equal(via_a.jerk, via_b.jerk)


def test_a_platform_hold_refuses_a_seed_that_followed_no_release():
    """``hold_knots > 0`` off a ``post_release=False`` seed: there is no ball
    leaving this cup to hold the platform still for — ``HOLD_WINDOW``."""
    cfg = _window_cfg()
    state0 = cc.CupState(_W_REST, np.zeros(3), np.zeros(3), None,
                         post_release=False)
    axis = np.array([np.sin(np.radians(6.0)), 0.0, np.cos(np.radians(6.0))])
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_window([], state0, cfg, period_s=0.6, settle_site=_W_REST,
                       hold_axis=axis, hold_knots=uc_hold_knots())
    assert excinfo.value.reason == 'HOLD_WINDOW'


def uc_hold_knots():
    """``unified_cycle.post_release_hold_knots()`` at this module's own ``dt`` —
    a local import so this file need not import ``unified_cycle`` at top level
    for one number."""
    from jugglebot.motion import unified_cycle as uc
    return uc.post_release_hold_knots()


def test_a_platform_hold_longer_than_the_tail_is_refused():
    """A hold that would leave no room for the tail to reach rest is
    ``HOLD_WINDOW``, not a silently-clamped hold. 3-knot window, 2-knot hold:
    only 1 knot of tail is left."""
    cfg = _window_cfg()
    state0, axis = _hold_release_state()
    hk = uc_hold_knots()
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_window([], state0, cfg, period_s=hk * cfg.dt + cfg.dt,
                       settle_site=_W_REST, hold_axis=axis, hold_knots=hk)
    assert excinfo.value.reason == 'HOLD_WINDOW'


def test_a_catch_inside_the_platform_hold_is_refused():
    """A catch whose interpolated touch-down falls inside the hold cannot be
    met: the cup cannot both be on the frozen platform's stroke line and dive
    to a touch-down somewhere off it — ``CATCH_TOO_EARLY``."""
    cfg = _window_cfg()
    state0, axis = _hold_release_state()
    hk = uc_hold_knots()
    catch = cc.CatchEvent(0, 1.5 * cfg.dt, _W_CATCH, _W_CATCH_VEL)   # k_td == 1
    with pytest.raises(cc.CupCycleInfeasible) as excinfo:
        cc.plan_window([catch], state0, cfg, period_s=1.0, settle_site=_W_REST,
                       hold_axis=axis, hold_knots=hk)
    assert excinfo.value.reason == 'CATCH_TOO_EARLY'


# ── I-PLAN-15 row assembly: the broadcast form is bit-identical to the loop ──
# The between-knot rows were first assembled one row at a time (a Python loop
# over 3(n−1) samples, plus a per-column slider rewrite in the pose planner's dz
# block); on the 61-knot pose window that cost ~2.4 ms of the 50 ms core budget
# (2026-11-02).  ``cc._z_span_rows`` and ``cc._slider_rewrite`` replaced them
# with broadcasts.  The ORIGINAL per-row code is kept below as the reference,
# and three production windows are built through both: every assembled program
# (C, bc, H, f, Aeq, beq, labels) and every plan output must be bit-identical,
# and the rows/tags the reference produces from the SAME inputs must match.

def _z_span_rows_reference(n, dt, m_span, Ap, Av, Aa, cp, cv, ca):
    """The pre-2026-11-02 per-row loop, verbatim."""
    zrows, zconst, ztags = [], [], []
    for k in range(1, n):
        for i in range(1, m_span):
            tau = i * dt / m_span
            coef = Ap[k] + tau * Av[k] + 0.5 * tau * tau * Aa[k]
            coef[k] += tau ** 3 / 6.0
            zrows.append(cc._axis_row(n, 2, coef))
            zconst.append(cp[k, 2] + tau * cv[k, 2]
                          + 0.5 * tau * tau * ca[k, 2])
            ztags.append((k, tau))
    return np.array(zrows), np.array(zconst), ztags


def _slider_rewrite_reference(cols, rhss, col_tags, n, cp_dz, cv_dz, ca_dz,
                              margin):
    """The pre-2026-11-02 per-column slider rewrite, verbatim."""
    j = 0
    for blk_i, (blk, rb) in enumerate(zip(cols, rhss)):
        ext = np.zeros((n, blk.shape[1]))
        for jj in range(blk.shape[1]):
            tag = col_tags[j]; j += 1
            if tag is None:
                continue
            kind, k, s = tag[:3]
            ext[:, jj] = -blk[2 * n:3 * n, jj]
            if kind in ('pz', 'rw'):
                rb[jj] += s * cp_dz[k]
            elif kind == 'pzm':
                tau = tag[3]
                rb[jj] += s * (cp_dz[k] + tau * cv_dz[k]
                               + 0.5 * tau * tau * ca_dz[k])
            if kind in ('pz', 'pzm') and s < 0.0:
                rb[jj] += margin
        cols[blk_i] = np.vstack([blk, ext])


def _bit_equal(a, b, path='x'):
    """Exact structural equality: arrays by dtype, shape and ``array_equal``;
    floats by ``==`` (NaN equal to NaN); dataclasses/objects field by field;
    callables by identity of their code."""
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        a_, b_ = np.asarray(a), np.asarray(b)
        assert a_.dtype == b_.dtype and a_.shape == b_.shape, path
        eq = (np.array_equal(a_, b_, equal_nan=True)
              if a_.dtype.kind in 'fc' else np.array_equal(a_, b_))
        assert eq, path
    elif dataclasses.is_dataclass(a) and not isinstance(a, type):
        assert type(a) is type(b), path
        for fld in dataclasses.fields(a):
            _bit_equal(getattr(a, fld.name), getattr(b, fld.name),
                       '%s.%s' % (path, fld.name))
    elif isinstance(a, (tuple, list)):
        assert type(a) is type(b) and len(a) == len(b), path
        for i, (x, y) in enumerate(zip(a, b)):
            _bit_equal(x, y, '%s[%d]' % (path, i))
    elif isinstance(a, dict):
        assert a.keys() == b.keys(), path
        for key in a:
            _bit_equal(a[key], b[key], '%s[%r]' % (path, key))
    elif isinstance(a, float):
        assert type(a) is type(b) and (a == b or (a != a and b != b)), path
    elif callable(a):
        assert getattr(a, '__code__', a) is getattr(b, '__code__', b), path
    elif hasattr(a, '__dict__') or hasattr(type(a), '__slots__'):
        assert type(a) is type(b), path
        slots = [nm for cls in type(a).__mro__
                 for nm in getattr(cls, '__slots__', ()) if hasattr(a, nm)]
        assert slots or vars(a), path
        for nm in slots:
            _bit_equal(getattr(a, nm), getattr(b, nm), '%s.%s' % (path, nm))
        if hasattr(a, '__dict__'):
            _bit_equal(vars(a), vars(b), path)
    else:
        assert type(a) is type(b) and a == b, path


def _hop_start_catch():
    """The hop-start CATCH window (pose, band 0) that
    ``test_validate_cycle.py::test_the_hop_start_catch_no_longer_dips_between_knots``
    rebuilds."""
    from tests.motion import test_validate_cycle as tv
    return tv._holding_start_skill2_pose_plan()[0]


def _oval_rung1_carry():
    """The oval rung-1 carry through the production segment path (level).  At
    these limits the whole segment is refused on its SETTLE tail (LIMIT_VEL, see
    ``test_validate_cycle.py::test_rung1_through_the_production_segment_path_\
passes_the_45_deg_cone``), so the output is every plan the path handed the
    gate plus the refusal's text."""
    from jugglebot.motion import unified_cycle as uc
    from tests.motion import test_validate_cycle as tv
    seen, real = [], uc.fz.validate_cycle

    def spy(plan, *a, **k):
        seen.append(plan)
        return real(plan, *a, **k)
    uc.fz.validate_cycle = spy
    try:
        out = tv._oval_carry_segment(0.50)[0]
    except uc.CycleInfeasible as e:
        out = str(e)
    finally:
        uc.fz.validate_cycle = real
    assert seen
    return seen, out


def _columns_pose_window_band30():
    """The folded columns STEADY in POSE mode with the dz band ON (30 mm), so
    the slider rewrite (``_slider_rewrite``) runs over the 'pzm' columns."""
    from jugglebot.motion import unified_cycle as uc
    from jugglebot.motion.geometry import StewartGeometry
    from jugglebot.motion.trajectory.limits import TrajectoryLimits
    from tests.motion import test_pose_planner as tp
    limits = TrajectoryLimits.from_config(hw).with_sitting_limits(
        leg_vel_mmps=350.0, leg_acc_mmps2=5000.0, leg_jerk_mmps3=200000.0,
        hand_acc_rps2=3900.0)
    return tp._folded(0.50, uc.PLANNER_POSE, limits, StewartGeometry(),
                      pose_cfg=cc.PoseConfig(z_band_mm=30.0))[0]


def _build_through(monkeypatch, build, reference):
    """Run ``build`` with the production (``reference=False``) or the per-row
    reference helpers; return ``(plan, programs, span_calls, rewrite_calls)``,
    the calls carrying each helper's inputs (copied before any mutation) and
    outputs so the two forms can also be compared on IDENTICAL inputs."""
    import copy
    progs, spans, rewrites = [], [], []
    orig_asm = cc._assemble
    span_fn = _z_span_rows_reference if reference else cc._z_span_rows
    rw_fn = _slider_rewrite_reference if reference else cc._slider_rewrite

    def asm(*a, **k):
        p = orig_asm(*a, **k)
        progs.append(p)
        return p

    def span(*a):
        out = span_fn(*a)
        spans.append((copy.deepcopy(a), out))
        return out

    def rewrite(cols, rhss, col_tags, *rest):
        before = (copy.deepcopy(cols), copy.deepcopy(rhss), list(col_tags), rest)
        rw_fn(cols, rhss, col_tags, *rest)
        rewrites.append((before, (list(cols), list(rhss))))

    with monkeypatch.context() as mp:
        mp.setattr(cc, '_assemble', asm)
        mp.setattr(cc, '_z_span_rows', span)
        mp.setattr(cc, '_slider_rewrite', rewrite)
        plan = build()
    return plan, progs, spans, rewrites


@pytest.mark.parametrize('build', [_hop_start_catch, _oval_rung1_carry,
                                   _columns_pose_window_band30],
                         ids=['hop_start_catch', 'oval_rung1_carry',
                              'columns_pose_band30'])
def test_the_between_knot_rows_are_bit_identical_to_the_per_row_loop(
        monkeypatch, build):
    new = _build_through(monkeypatch, build, reference=False)
    ref = _build_through(monkeypatch, build, reference=True)
    plan, progs, spans, rewrites = new
    assert progs and spans, "the window assembled no I-PLAN-15 rows"
    assert len(progs) == len(ref[1]) and len(spans) == len(ref[2])
    assert len(rewrites) == len(ref[3])
    for i, (p, q) in enumerate(zip(progs, ref[1])):
        _bit_equal(p, q, 'program[%d]' % i)
    _bit_equal(plan, ref[0], 'plan')
    # the same inputs through both forms: rows, constants and (k, tau) tags
    for args, (ZR, ZC, tags) in spans:
        RR, RC, rtags = _z_span_rows_reference(*args)
        _bit_equal(ZR, RR, 'ZR')
        _bit_equal(ZC, RC, 'ZC')
        _bit_equal(tags, rtags, 'tags')
        assert all(type(k) is int and type(t) is float for k, t in tags)
    for (cols, rhss, col_tags, rest), (out_cols, out_rhss) in rewrites:
        _slider_rewrite_reference(cols, rhss, col_tags, *rest)
        _bit_equal(out_cols, cols, 'slider cols')
        _bit_equal(out_rhss, rhss, 'slider rhss')
    if build is _columns_pose_window_band30:      # the dz path really ran
        assert rewrites and any(t and t[0] == 'pzm'
                                for (_, _, ct, _), _ in rewrites for t in ct)


# ---------------------------------------------------------------------------
# FEAT-74 P1: the TILTED FRAME (``CatchEvent.lateral_lever``)
# Plan: ``plans/active/tilted-frame-cup-solver.md`` § 1 and § 6 P1.
# ---------------------------------------------------------------------------

def _tf_lever(deg=8.0, az_deg=36.0):
    """decompose's ``axis_xy`` for a Tilt of ``deg`` leaning toward ``az``."""
    from jugglebot.motion.trajectory import tilt_geometry as tg
    a = np.radians(az_deg)
    t = np.radians(deg)
    # the rotation vector that leans the Cup axis toward azimuth ``az``:
    # R(rv)·ẑ = (sin t cos az, sin t sin az, cos t) for rv = t·(-sin az, cos az)
    tilt = (float(-t * np.sin(a)), float(t * np.cos(a)))
    axis = tg.cup_axis(*tilt)
    return tilt, axis[:2].copy()


def _tf_case(lever=None):
    """A LANDING from rest at the wait Site: a lob 40 mm off it."""
    state0 = cc.CupState(pos=np.array([0.0, 0.0, 0.75]), vel=np.zeros(3),
                         acc=np.zeros(3), detach_axis=None,
                         post_release=False)
    site = np.array([0.03, -0.025, 0.83])
    catch = cc.CatchEvent(0, 0.45, site, np.array([0.35, 0.45, -4.0]),
                          lateral_lever=lever)
    settle = np.array([site[0], site[1], 0.75])
    return state0, catch, 0.80, settle


_TF_PROG_FIELDS = ('H', 'f', 'Aeq', 'beq', 'C', 'bc')


def test_a_zero_lateral_lever_is_none_and_assembles_todays_program():
    """Zero Tilt is today's plan bit for bit: ``(0, 0)`` maps to None in
    ``CatchEvent.__post_init__``, so the new branch is never entered (a BLAS
    sum in another order would not be bit-identical)."""
    s0, catch, period, settle = _tf_case(None)
    zero = dataclasses.replace(catch, lateral_lever=(0.0, 0.0))
    assert zero.lateral_lever is None
    a = cc._assemble(s0, None, catch, period, _window_cfg(),
                     settle_site=settle)
    b = cc._assemble(s0, None, zero, period, _window_cfg(),
                     settle_site=settle)
    for name in _TF_PROG_FIELDS:
        assert np.array_equal(getattr(a, name), getattr(b, name)), name


def test_lateral_lever_is_validated():
    with pytest.raises(ValueError):
        cc.CatchEvent(0, 0.4, np.zeros(3), np.zeros(3),
                      lateral_lever=(np.nan, 0.0))
    s0, catch, period, settle = _tf_case(_tf_lever()[1])
    held = dataclasses.replace(catch, axis=np.array([0.0, 0.0, 1.0]))
    with pytest.raises(ValueError, match='excludes axis'):
        cc._assemble(s0, None, held, period, _window_cfg(),
                     settle_site=settle)
    throw = cc.ThrowEvent(1, period, _W_THROW, _W_THROW, _W_FLIGHT_S)
    with pytest.raises(ValueError, match='LANDING'):
        cc._assemble(s0, throw, catch, period, _window_cfg())


def test_tilted_frame_rows_read_the_platform_channel():
    """The lateral jerk box reads ``j_xy - lam·j_z`` and the lateral
    objective is the Platform's mean-square acceleration; every other row
    (equalities, z rows, workspace box, runway) is today's."""
    _tilt, lam = _tf_lever()
    s0, catch, period, settle = _tf_case(None)
    tilted = dataclasses.replace(catch, lateral_lever=lam)
    cfg = _window_cfg()
    a = cc._assemble(s0, None, catch, period, cfg, settle_site=settle)
    b = cc._assemble(s0, None, tilted, period, cfg, settle_site=settle)
    n = a.n_steps
    assert np.array_equal(a.Aeq, b.Aeq) and np.array_equal(a.beq, b.beq)
    assert a.C.shape == b.C.shape
    # The C columns that differ are exactly the lateral jerk box (upper and
    # lower, two axes, every knot), each carrying -lam[axis] on the z jerk of
    # its own knot; the raw bound is still max_jerk_xy.  (``_assemble``
    # scales every column to unit norm, so compare in the lateral entry's
    # own units.)
    diff = np.flatnonzero(np.any(a.C != b.C, axis=0))
    assert len(diff) == 2 * 2 * n
    same = np.setdiff1d(np.arange(a.C.shape[1]), diff)
    assert np.array_equal(a.bc[same], b.bc[same])
    seen = set()
    for j in diff:
        col_a, col_b = a.C[:, j], b.C[:, j]
        nz = np.flatnonzero(col_a)
        assert len(nz) == 1 and nz[0] < 2 * n          # a lateral jerk box row
        ax, k = divmod(int(nz[0]), n)
        expect = np.zeros_like(col_a)
        expect[nz[0]] = 1.0
        expect[2 * n + k] = -lam[ax]
        assert np.allclose(col_b / col_b[nz[0]], expect, rtol=0, atol=1e-15)
        assert (b.bc[j] / col_b[nz[0]]
                == pytest.approx(a.bc[j] / col_a[nz[0]], rel=1e-12))
        seen.add((ax, k, float(np.sign(col_a[nz[0]]))))
    assert len(seen) == 4 * n
    # The objective: the only change to x'Hx/2 + f'x is the lateral term,
    # which moves from the cup's acceleration to the Platform's
    # ``a_xy - lam·a_z`` (the z term and every other term are today's).
    lat_w = float(cc._cfg(cfg, 'lateral_accel_weight'))
    _Ap, _Av, Aa, _Cp, _Cv, Ca = cc._integrator_maps(n, float(cc._cfg(cfg, 'dt')))
    ca = Ca @ np.array([s0.pos, s0.vel, s0.acc])

    def lateral(x, lever):
        acc = np.stack([Aa @ x[i * n:(i + 1) * n] + ca[:, i]
                        for i in range(3)], axis=1)
        return ((1.0 + lat_w) / n
                * np.sum((acc[:, :2] - np.outer(acc[:, 2], lever)) ** 2))

    def qp(prog, x):
        return 0.5 * x @ prog.H @ x + prog.f @ x

    zero = np.zeros(3 * n)
    rng = np.random.default_rng(7)
    for _ in range(3):
        x = rng.normal(scale=50.0, size=3 * n)
        want = ((lateral(x, lam) - lateral(zero, lam))
                - (lateral(x, np.zeros(2)) - lateral(zero, np.zeros(2))))
        assert qp(b, x) - qp(a, x) == pytest.approx(want, rel=1e-9)
        assert abs(want) > 1e-5 * abs(qp(a, x))      # a real change


def test_a_tilted_plan_realises_its_platform_channel_inside_the_box():
    """Decompose-consistency: with the attitude constant, the realised
    centroid jerk (``decompose`` -> pose xy) equals the QP's Platform
    channel ``j_xy - lam·j_z`` and stays inside ``max_jerk_xy``."""
    from jugglebot.motion.trajectory import cup_realize as cr
    tilt, lam = _tf_lever()
    s0, catch, period, settle = _tf_case(lam)
    cfg = _window_cfg()
    plan = cc.plan_window([catch], s0, cfg, period_s=period,
                          settle_site=settle)
    box = float(cc._cfg(cfg, 'max_jerk_xy'))
    chan = plan.jerk[:, :2] - np.outer(plan.jerk[:, 2], lam)      # m/s^3
    assert np.max(np.abs(chan)) <= box * (1.0 + 1e-9)
    # the Platform does translate (the lob is 40 mm off the seed)
    assert np.hypot(*np.ptp(plan.pos[:, :2], axis=0)) > 0.03
    n = plan.pos.shape[0]
    rc = cr.decompose(plan, np.tile(np.asarray(tilt), (n, 1)))
    dt = float(plan.dt)
    centroid = rc.pose[:, :2]                                     # mm
    qp_chan = (plan.pos[:, :2] - np.outer(plan.pos[:, 2], lam)) * 1000.0
    j_real = np.diff(centroid, n=3, axis=0) / dt ** 3             # mm/s^3
    j_qp = np.diff(qp_chan, n=3, axis=0) / dt ** 3
    assert np.max(np.abs(j_real - j_qp)) <= 1e-6 * box * 1000.0
    # A third difference of a piecewise-constant jerk is a convex
    # combination of neighbouring knot jerks, so it is inside the box too.
    assert np.max(np.abs(j_real)) <= box * 1000.0 * (1.0 + 1e-6)


def test_a_tilted_frame_acc_box_bounds_the_platform_channel():
    """FEAT-74 P2: with a lever, the ``max_acc_xy`` box is on the Platform's
    acceleration ``a_xy - lam·a_z``, not on the cup's.  The case is chosen so
    that the two disagree: unboxed, the cup's lateral peak (2.90 m/s^2) is
    already under 3.0 while the Platform's (3.45) is over it, so a cup-frame
    box would not bind and the Platform-channel box must."""
    _tilt, lam = _tf_lever()
    s0, catch, period, settle = _tf_case(lam)
    box = 3.0

    def plan(max_acc_xy):
        cfg = dataclasses.replace(_window_cfg(), max_acc_xy=max_acc_xy)
        return cc.plan_window([catch], s0, cfg, period_s=period,
                              settle_site=settle)

    def channel(p):
        return p.acc[:, :2] - np.outer(p.acc[:, 2], lam)

    free = plan(None)
    assert np.max(np.abs(free.acc[:, :2])) < box
    assert np.max(np.abs(channel(free))) > box + 0.3
    boxed = plan(box)
    assert np.max(np.abs(channel(boxed))) <= box * (1.0 + 1e-6)
    assert np.max(np.abs(channel(boxed))) >= box * (1.0 - 1e-6)   # it binds
    # the Catch is still met: same touch-down site
    k = int(round(float(catch.t_s) / float(boxed.dt)))
    assert np.allclose(boxed.pos[k], free.pos[k], atol=1e-6)
