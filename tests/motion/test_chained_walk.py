"""The chained exchange's nomination walk (``nominate.walk_chained_exchange``,
I-EXCH-5, 3B2H unit 3, 2026-12-14) on the real planner.

The walk plans the robot's real sequence (B's plain Catch + joined upgrade
from a Level rest at W, then C's plain Catch claimed at the plan instant
spliced after B's release, then C's joined upgrade, every solve charged the
latency), asking each install AT the claim instant as the node does (the
executors dispatch with the compile look-ahead; 2026-12-15).  Reduced grids
here (one radius, two Deltas, two latencies) keep the test to a few seconds;
the service grid (9 cells x 8 Deltas x 3 latencies) is run by
``skills/nominate`` and the fine grid (``CHAINED_DELTAS_FINE_S``) at three
Dwells is recorded in ``logbook/2026-12-14-chained-exchange.md``.

Confirmed by the probe of 2026-12-15 (fine grid, Dwell 0.70 / 0.45 / 0.40 s,
Partner point (448, 440, 1100), launch release shape, scratchpad
``deb9/lead/wf_*.txt``): W at Delta 0.59 (the earlier floor) is OK at latency 0.115 (margin 0.346,
worst claim lead 0.615 s) and 0.150 (0.349); at Delta 0.94 latency 0.150 the
late-tick claim (lead 0.725 s) puts C's Splice after B's record end, a Catch
from rest, refused ORIGIN_TOO_LATE by the fresh-origin solve budget (0.150 s,
the fence that refuses B's own plain Catch at that latency).  Re-measured
2026-12-15 for the lowered floor (Delta 0.515, Splice offset 0.075 s): W at
Delta 0.515 is OK at latency 0.115 (margin 0.474, claim lead 0.615 s, upgrade
lead 0.500 s) and at 0.150 (margin 0.474).
"""
from __future__ import annotations

import math

import pytest

from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import segments as sg
from tests.launch_shape import launch_release_acc_step

W = (-50.0, 0.0)


def _hx(**kw):
    kw.setdefault('point_xy_mm', (448.0, 440.0))
    kw.setdefault('point_z_mm', 1100.0)
    kw.setdefault('joined', True)
    kw.setdefault('chained', True)
    kw.setdefault('own_throw_window', False)
    return xc.ExchangeConfig(**kw)


def _walk(**kw):
    cfg = sg.SegmentConfig(planner_mode='pose',
                           release_acc_step=launch_release_acc_step())
    return nom.walk_chained_exchange(_hx(), W, nom.default_limits(),
                                     nom._default_geom(), cfg, **kw)


@pytest.fixture(scope='module')
def rows():
    return _walk(radii=(60.0,), deltas=(0.515, 0.94),
                 latencies_s=(0.115, 0.15))


def test_the_default_grid_is_the_briefed_one():
    assert nom.CHAINED_RADII_MM == (60.0, 120.0)
    assert nom.CHAINED_DELTAS_S == (0.515, 0.57, 0.625, 0.70, 0.80, 0.90,
                                    1.00, 1.10)
    assert nom.CHAINED_LATENCIES_S == (0.08, 0.115, 0.15)


def test_a_known_ok_cell_plans_both_catches(rows):
    r = [v for v in rows if v.cell == 'W' and v.delta_s == 0.515
         and v.latency_s == 0.115]
    assert len(r) == 1 and r[0].ok and r[0].code == 'OK'
    assert r[0].margin == pytest.approx(0.474, abs=0.02)
    assert r[0].stage == 'C upgrade'
    # the worst claim lead: L* 0.665 less two ticks, raised to the minimum
    assert r[0].lead_s in (pytest.approx(0.615), pytest.approx(0.665))
    # the upgrade is asked one solve after the claim (node timing)
    assert 'upgrade lead 0.500 s' in r[0].message


def test_a_known_refused_cell_names_its_code_and_margin_field(rows):
    r = [v for v in rows if v.cell == 'W' and v.delta_s == 0.94
         and v.latency_s == 0.15]
    assert len(r) == 1 and not r[0].ok
    assert r[0].code == 'C_PLAIN_ORIGIN_TOO_LATE'
    assert r[0].lead_s == pytest.approx(0.725)
    assert 'B planned at 0.115 s' in r[0].message
    assert 'REFUSED chained W, Delta 0.94 s, latency 0.150 s' in r[0].line()


def test_b_refused_at_the_slow_latency_is_reported_once_not_hidden(rows):
    b = [v for v in rows if v.stage == 'B']
    assert len(b) == 1 and b[0].latency_s == 0.15 and not b[0].ok
    assert b[0].code == 'B_PLAIN_ORIGIN_TOO_LATE'


def test_the_latency_is_swept_never_one_value(rows):
    assert {v.latency_s for v in rows} == {0.115, 0.15}
    assert {v.delta_s for v in rows if v.stage != 'B'} == {0.515, 0.94}
    # one verdict per (cell, Delta, latency) plus B's single row
    assert len([v for v in rows if v.stage != 'B']) == 5 * 2 * 2


def test_the_summary_line_has_the_joined_walks_shape(rows):
    line = nom.chained_summary(rows)
    cells = [v for v in rows if v.stage != 'B']
    n_ok = sum(1 for v in cells if v.ok)
    # the B-refusal row is not a cell (audit 2026-12-15)
    assert len(cells) == len(rows) - 1
    assert line.startswith('chained OK %d of %d cells; worst margin '
                           % (n_ok, len(cells)))
    assert line.endswith('B itself refused at 1 latency(ies)')
    assert ' at ' in line and 'Delta ' in line and 'latency ' in line
    worst = min((v for v in rows if v.ok), key=lambda v: v.margin)
    assert '%.3f' % worst.margin in line
    assert not math.isnan(worst.margin)


def test_the_reply_lines_list_every_refusal_after_the_summary(monkeypatch):
    fake = [nom.ChainedVerdict('W', 0.45, 0.115, 0.635, True, 'OK', 0.474,
                               'C upgrade', 'ok'),
            nom.ChainedVerdict('left 60', 0.5, 0.15, 0.635, False,
                               'EXCHANGE_JOINED_PLAN', float('nan'),
                               'C upgrade', 'x'),
            nom.ChainedVerdict('toward 120', 0.6, 0.15, 0.675, False,
                               'EXCHANGE_JOINED_MARGIN', -0.046,
                               'C upgrade', 'y')]
    monkeypatch.setattr(nom, 'walk_chained_exchange',
                        lambda *a, **k: list(fake))
    nom._CHAINED_CACHE.clear()
    cfg = sg.SegmentConfig(planner_mode='pose')
    lines = nom.chained_reply_lines(_hx(), W, nom.default_limits(),
                                    nom._default_geom(), cfg)
    assert lines[0].startswith('chained OK 1 of 3 cells; worst margin 0.474')
    assert len(lines) == 3 and all(l.startswith('REFUSED chained')
                                   for l in lines[1:])
    assert 'EXCHANGE_JOINED_MARGIN' in lines[2] and '-0.046' in lines[2]
    nom._CHAINED_CACHE.clear()


def test_the_fine_grid_brackets_every_boundary_of_the_rule():
    """The minimum (0.515), the span-cap kink (0.625: L* 0.770 at 0.62, flat
    0.775 from 0.625), the Splice reaching B's record end (about 0.955) and
    the maximum (1.10) each have a grid point on both sides or at the edge."""
    hx = _hx()
    fine = nom.CHAINED_DELTAS_FINE_S
    assert fine[0] == hx.chain_delta_min_s and fine[-1] == hx.chain_delta_max_s
    assert {0.62, 0.625, 0.63, 0.94, 0.96, 1.09} <= set(fine)
    assert set(nom.CHAINED_DELTAS_S) <= set(fine)
    assert [round(xc.chain_plan_lead_s(d, hx), 3) for d in (0.62, 0.625, 0.63)
            ] == [0.77, 0.775, 0.775]


@pytest.mark.parametrize('delta, leads', [(0.515, [0.665, 0.615]),
                                          (0.80, [0.775, 0.725])])
def test_the_walk_plans_the_plan_instant_and_a_late_tick(delta, leads):
    got = nom.chain_claim_leads_s(xc.chain_plan_lead_s(delta, _hx()), _hx())
    assert got == pytest.approx(leads)


def test_the_walk_asks_each_install_at_the_claim_instant(monkeypatch):
    """2026-12-15: the walk asks as the node does (the plain install IN the
    claim tick, the upgrade one solve later), no longer one dispatch
    look-ahead (0.05 s) late."""
    asks = []
    real = nom._UpgradeEmitter.installer

    def spy(self, kind, terminal, t_abs_s, *, ball_id):
        asks.append(float(t_abs_s))
        return real(self, kind, terminal, t_abs_s, ball_id=ball_id)
    monkeypatch.setattr(nom._UpgradeEmitter, 'installer', spy)
    hx = _hx()
    rows = _walk(radii=(), deltas=(0.65,), latencies_s=(0.115,),
                 both_lead_ends=False, t_now_s=100.0)
    assert len(rows) == 1 and rows[0].ok
    t_rel = 100.0 + nom.JOINED_LEAD_S + hx.joined_dwell_s
    t_claim = t_rel + 0.65 - xc.chain_plan_lead_s(0.65, hx)
    # B plain, B upgrade, C plain, C upgrade
    assert asks == pytest.approx([100.0, 100.115, t_claim, t_claim + 0.115],
                                 abs=2e-6)
