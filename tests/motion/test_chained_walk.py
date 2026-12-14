"""The chained exchange's nomination walk (``nominate.walk_chained_exchange``,
I-EXCH-5, 3B2H unit 3, 2026-12-14) on the real planner.

The walk plans the robot's real sequence (B's plain Catch + joined upgrade
from a Level rest at W, then C's plain Catch at the lead table's plan lead
spliced after B's release, then C's joined upgrade, every solve charged the
latency).  Reduced grids here (one radius, two Deltas, two latencies) keep the
test to a few seconds; the FULL grid (9 cells x 6 Deltas x 3 latencies = 162
verdicts + the B rows) is run by ``skills/nominate`` and recorded in
``logbook/2026-12-14-chained-exchange.md``.

Confirmed by the probe of 2026-12-14 (full grid, Dwell 0.70 s and 0.45 s,
Partner point (448, 440, 1100), launch release shape): W at Delta 0.45 is OK
at latency 0.080 and 0.115 (margin 0.474) and REFUSED at 0.150 with
UPGRADE-LEAD (C's upgrade lead 0.410 s under the 0.430 s floor), and B's own
plain Catch is refused ORIGIN_TOO_LATE at latency 0.150.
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
    return _walk(radii=(60.0,), deltas=(0.45, 0.55),
                 latencies_s=(0.115, 0.15))


def test_the_default_grid_is_the_briefed_one():
    assert nom.CHAINED_RADII_MM == (60.0, 120.0)
    assert nom.CHAINED_DELTAS_S == (0.45, 0.50, 0.52, 0.53, 0.55, 0.60)
    assert nom.CHAINED_LATENCIES_S == (0.08, 0.115, 0.15)


def test_a_known_ok_cell_plans_both_catches(rows):
    r = [v for v in rows if v.cell == 'W' and v.delta_s == 0.45
         and v.latency_s == 0.115]
    assert len(r) == 1 and r[0].ok and r[0].code == 'OK'
    assert r[0].margin == pytest.approx(0.474, abs=0.02)
    assert r[0].stage == 'C upgrade'
    # the worse of the two tick-window ends: L* minus the slack
    assert r[0].lead_s in (pytest.approx(0.610), pytest.approx(0.635))


def test_a_known_refused_cell_names_its_code_and_margin_field(rows):
    r = [v for v in rows if v.cell == 'W' and v.delta_s == 0.45
         and v.latency_s == 0.15]
    assert len(r) == 1 and not r[0].ok
    assert r[0].code == xc.JOINED_PLAN
    assert 'UPGRADE-LEAD' in r[0].message and '0.430' in r[0].message
    assert 'B planned at 0.115 s' in r[0].message
    assert 'REFUSED chained W, Delta 0.45 s, latency 0.150 s' in r[0].line()


def test_b_refused_at_the_slow_latency_is_reported_once_not_hidden(rows):
    b = [v for v in rows if v.stage == 'B']
    assert len(b) == 1 and b[0].latency_s == 0.15 and not b[0].ok
    assert b[0].code == 'B_PLAIN_ORIGIN_TOO_LATE'


def test_the_latency_is_swept_never_one_value(rows):
    assert {v.latency_s for v in rows} == {0.115, 0.15}
    assert {v.delta_s for v in rows if v.stage != 'B'} == {0.45, 0.55}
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


def test_the_grid_samples_both_sides_of_the_lead_table_switch():
    assert 0.52 in nom.CHAINED_DELTAS_S and 0.53 in nom.CHAINED_DELTAS_S
    assert (xc.chain_plan_lead_s(0.52, _hx()), xc.chain_plan_lead_s(0.53, _hx())
            ) == (0.635, 0.675)
