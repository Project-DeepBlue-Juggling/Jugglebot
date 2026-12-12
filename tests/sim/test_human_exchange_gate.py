"""``sim/human_exchange_gate.py`` / ``skills_gate.py --pattern human_exchange``
(PWAY-11 P4, U2): the argument guards, the MAGAZINE release branch of the sim's
installer, one full policy-driven cycle through the stream chain, the
plan-domain aim grid and the nomination reply.  The 5-seed x 10-Throw run is
`nightly` (a characterisation of aim scatter); everything that asserts the
contract is per-commit and about 5 s each."""
from __future__ import annotations

import math

import pytest

from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import human_catch as hcp
from sim import human_exchange_gate as hxg
from sim import skills_gate as sg


def _run(capsys, argv):
    rc = sg.main(argv)
    return rc, capsys.readouterr().out


# -- arguments -------------------------------------------------------------------

def test_every_exchange_option_defaults_to_the_exchange_config():
    import argparse
    p = argparse.ArgumentParser()
    hxg.add_arguments(p)
    p.add_argument('--apex-m', type=float, default=None)
    p.add_argument('--dwell-s', type=float, default=None)
    hx = hxg.exchange_config_from_args(p.parse_args([]))
    assert hx == xc.ExchangeConfig()


def test_options_override_the_point_the_z_the_apex_and_the_bounds():
    import argparse
    p = argparse.ArgumentParser()
    hxg.add_arguments(p)
    p.add_argument('--apex-m', type=float, default=None)
    p.add_argument('--dwell-s', type=float, default=None)
    hx = hxg.exchange_config_from_args(p.parse_args([
        '--partner-point-mm', '400', '100', '--point-z-mm', '1200',
        '--apex-m', '1.2', '--point-dist-mm', '300', '800',
        '--keepout-mm', '100', '--apex-cap-m', '1.3']))
    assert hx.point_xy_mm == (400.0, 100.0) and hx.point_z_mm == 1200.0
    assert hx.apex_m == 1.2
    assert (hx.bounds.point_min_mm, hx.bounds.point_max_mm) == (300.0, 800.0)
    assert hx.bounds.keepout_mm == 100.0 and hx.bounds.apex_max_m == 1.3


@pytest.mark.parametrize('argv', [
    ['--pattern', 'human_exchange', '--learn'],
    ['--pattern', 'human_exchange', '--reload'],
    ['--pattern', 'columns', '--aim-grid'],
])
def test_a_combination_the_run_cannot_honour_is_an_argument_error(argv):
    with pytest.raises(SystemExit) as e:
        sg.main(argv)
    assert e.value.code == 2


def test_the_nominate_reply_line_carries_the_throw_back_figures(capsys):
    rc, out = _run(capsys, ['--nominate', '--pattern', 'human_exchange',
                            '--no-search'])
    assert rc == 0
    assert out.startswith('nomination OK: human_exchange')
    assert 'Throw back to the Partner point (340, 225, 1100) mm' in out


def test_a_point_beyond_the_reach_limit_is_nominated_clamped_not_refused(capsys):
    rc, out = _run(capsys, ['--nominate', '--pattern', 'human_exchange',
                            '--no-search', '--partner-point-mm', '700', '500'])
    assert rc == 0                 # FEAT-83: aimed at the 700 mm limit
    assert out.startswith('nomination OK: human_exchange')


# -- the plan-domain aim grid ------------------------------------------------------

def test_the_aim_grid_crosses_within_2_mm_and_names_the_tilt_refusal():
    rows = hxg.aim_grid(dists=(450.0, 800.0), zs=(1100.0,), apexes=(1.0, 1.2))
    assert len(rows) == 5 * 2 * 1 * 2
    planned = [r for r in rows if r.code in ('OK', 'MARGIN')]
    assert planned and all(r.err_mm <= hxg.GRID_TOL_MM for r in planned)
    ok = [r for r in rows if r.code == 'OK']
    assert ok and all(r.margin >= 0.0 for r in ok)
    # 800 mm at Apex 1.0 is over the 12 deg release Tilt ceiling, from every seed
    far = [r for r in rows if r.dist_mm == 800.0 and r.apex_m == 1.0]
    assert [r.code for r in far] == ['MAGAZINE_TILT'] * 5
    # 800 mm at Apex 1.2 plans (release Tilt 10.3 deg at z 1100)
    assert all(r.code == 'OK' for r in rows
               if r.dist_mm == 800.0 and r.apex_m == 1.2)


def test_a_refused_nomination_point_has_none_figures_and_text_that_does_not_raise():
    from jugglebot.motion.skills import nominate as nom
    import numpy as np
    hx = xc.ExchangeConfig(
        point_xy_mm=(-50.0 + 750.0 * math.cos(math.radians(33.0)),
                     750.0 * math.sin(math.radians(33.0))),
        point_z_mm=1200.0, apex_m=1.0,
        bounds=xc.ExchangeBounds(point_max_mm=850.0))
    cfg = nom.NominationConfig('human_exchange', apex_m=1.0, separation_mm=0.0,
                               dwell_s=0.1, hx=hx)
    rep = nom.nominate(cfg, nom.default_limits(), search=False)
    assert not rep.ok
    assert rep.exchange.tilt_deg is None and rep.exchange.margin is None
    assert 'n/a' in rep.exchange_text()
    assert any('MAGAZINE_TILT' in ln for ln in rep.lines())
    assert rep.summary().startswith('nomination REFUSED')


# -- the stream chain: the MAGAZINE release branch and the policy's cycle ----------

@pytest.fixture(scope='module')
def one_cycle():
    return hxg.run_seed(0, 1, xc.ExchangeConfig())


def test_one_lob_is_caught_thrown_back_and_the_robot_is_at_rest_in_waiting(
        one_cycle):
    r = one_cycle
    assert (r.cycles, r.catches, r.thrown) == (1, 1, 1)
    assert r.refusals == {} and r.end_code == ''
    assert r.final_phase == hcp.WAITING and r.at_rest == 1
    assert r.pump_rejects == 0 and r.drops == 0


def test_the_magazine_release_puts_the_ball_through_the_partner_point(
        one_cycle):
    c = one_cycle.results[0]
    # the point is the lob's own origin run back to z 1100 (a mean of ONE)
    assert c.n_origins == 1
    assert c.point_mm is not None and c.point_mm[2] == 1100.0
    # the release came 1.238 s after the install, the requested 1.25 s
    # rounded to the shape's whole knots (LEAD_S 0.225 + the earliest
    # 0.9133 + four knots of wait)
    assert abs(c.release_err_s - (1.238 - xc.SHORTEST_RELEASE_LEAD_S)) < 0.02
    # measured 2026-12-12: 9.4 mm / -3.7 ms (the sim Hand lags its command
    # about 7 ms at 4.3 m/s: the Ball leaves ~32 mm under the planned site)
    assert c.cross_err_mm < 15.0 and abs(c.time_err_ms) < 15.0


def test_the_robots_own_throw_is_declined_by_the_policy_never_planned(
        one_cycle):
    c = one_cycle.results[0]
    assert c.own_planned == 0
    assert c.own_reasons == (hcp.OWN_THROW, hcp.OWN_THROW)


def test_a_point_over_the_bound_is_thrown_at_the_limit_and_the_goal_goes_on():
    # origins 900 mm out: the frozen point is over 700 mm from W (FEAT-83:
    # aimed at the 700 mm limit on the same bearing, not refused)
    r = hxg.run_seed(0, 1, xc.ExchangeConfig(),
                     origin_mean_xy_mm=(900.0, 500.0), origin_sd_mm=0.0)
    assert r.catches == 1 and r.thrown == 1
    assert r.refusals == {}
    assert r.final_phase == hcp.WAITING and r.at_rest == 1


@pytest.mark.nightly
def test_five_seeds_of_ten_throws_characterise_the_aim_scatter():
    """The ``--seeds 0 1 2 3 4 --n-throws 10`` run (CHARACTERISATION of the
    crossing scatter; the contract is the one-cycle tests above).  Asserts the
    structure; the crossing numbers are printed by the CLI, not gated here."""
    # the gate's lobs come from 580 mm (the owner stands closer, 2026-12-12),
    # inside the default 300-700 mm bound at the default Apex 1.0 m
    hx = xc.ExchangeConfig()
    rep = hxg.run_gate((0, 1, 2, 3, 4), 10, hx)
    s = rep['summary']
    assert s['catches'] == s['cycles'] == 50
    assert s['thrown'] == 50 and s['bounds_refused'] == 0
    assert s['other_refused'] == 0 and s['own_planned'] == 0
    assert s['at_rest'] == 50
