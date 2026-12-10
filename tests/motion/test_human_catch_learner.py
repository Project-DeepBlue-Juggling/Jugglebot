"""``motion/skills/human_catch_learner`` -- the learned Landing correction for
human Throws (I-LEARN-3).

The back-test tests replay the law over the rows and aims of the two
human-Throw Sittings of 2026-12-02 and 2026-12-06 (``tests/motion/data/
human_catch_{rows,aims}_2026-12.csv``, made by ``tools/human_catch_seed.py
rows --truth-max-extrap-ms 1e9 --min-truth-samples 0`` from the 2026-12-06
probe's cached extraction, so every Throw the probe used is in them and the
gates are the law's).  The reference numbers are the probe's
(``bt3.out``, design note section 2): in flown order from an empty file
22/29/34 of 35 (12-06) and 10/20/22 of 23 (12-02) within 35/45/55 mm; frozen
cross-Sitting 23/30/34 and 14/20/23.  This module reproduces them exactly
with the probe's configuration (no heading scale, no minimum Throws, no
truth gate) and pins the owner defaults' numbers beside them (measured
2026-12-06 with the same files).
"""

from __future__ import annotations

import importlib.util
import math
import os

import numpy as np
import pytest

from jugglebot.motion.skills import human_catch_learner as hcl

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROWS = os.path.join(_HERE, 'data', 'human_catch_rows_2026-12.csv')
_AIMS = os.path.join(_HERE, 'data', 'human_catch_aims_2026-12.csv')
_TOOL = os.path.join(_HERE, '..', '..', 'tools', 'human_catch_seed.py')

#: The probe's configuration: the full law at every heading from the first
#: Throw on, every truth kept.
PROBE_CFG = hcl.LawConfig(heading_bw_deg=0.0, min_throws=0,
                          truth_max_extrap_ms=1e9)


def _tool():
    spec = importlib.util.spec_from_file_location('human_catch_seed', _TOOL)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def data():
    tool = _tool()
    return tool, hcl.HumanCatchMemory(_ROWS).rows, tool.load_aims(_AIMS)


def _rows(n_throws, *, head=(1.0, 0.0), along=20.0, across=-30.0, t0=0.0,
          lgs=(0.3, 0.45, 0.6, 0.75), span=0.3, extrap=8.0):
    out = []
    for k in range(n_throws):
        for i, lg in enumerate(lgs):
            f = hcl.error_features(lg, span)
            out.append(hcl.HumanCatchRow(
                t_abs_s=t0 + 10.0 * k, track_id=k, flight_seq=0, revision=i,
                lg_s=lg, span_s=span, head_x=head[0], head_y=head[1],
                err_along_mm=along * f[0], err_across_mm=across * f[0],
                truth_extrap_ms=extrap, outcome='CAUGHT', source='bag'))
    return out


# -- the back-test reproduction -----------------------------------------------

@pytest.mark.parametrize('mode,day,train,expect', [
    ('sequential', '12-06', None, (22, 29, 34)),
    ('sequential', '12-02', None, (10, 20, 22)),
    ('frozen', '12-06', '12-02', (23, 30, 34)),
    ('frozen', '12-02', '12-06', (14, 20, 23)),
])
def test_the_law_reproduces_the_probes_back_test(data, mode, day, train,
                                                 expect):
    tool, rows, aims = data
    E = tool.backtest(rows, aims, PROBE_CFG, mode, day, train)
    assert tool.counts(E)[:3] == expect


def test_the_as_flown_aims_are_the_probes(data):
    tool, _rows_, aims = data
    for day, expect in (('12-06', (5, 10, 24)), ('12-02', (4, 9, 15))):
        E = np.array([a['err'] for a in aims if a['day'] == day
                      and a['scored']])
        assert tool.counts(E)[:3] == expect


@pytest.mark.parametrize('mode,day,train,expect', [
    ('sequential', '12-06', None, (20, 29, 34)),
    ('sequential', '12-02', None, (10, 19, 22)),
    ('frozen', '12-06', '12-02', (23, 29, 34)),
    ('frozen', '12-02', '12-06', (13, 21, 23)),
])
def test_the_owner_defaults_back_test(data, mode, day, train, expect):
    """Owner limits (cap 60, min 3 Throws, ridge 2, heading 30 deg, truth 30
    ms, row gate 150): the seeded transfer keeps at least 20 of 35."""
    tool, rows, aims = data
    E = tool.backtest(rows, aims, hcl.LawConfig(), mode, day, train)
    assert tool.counts(E)[:3] == expect


def test_the_fitted_law_is_the_probes(data):
    _tool_, rows, aims = data
    days = {a['key'] + (round(a['t'], 3),): a['day'] for a in aims}
    six = [r for r in rows if days.get(r.throw_key) == '12-06']
    law = hcl.HumanCatchLaw.fit(six, PROBE_CFG)
    np.testing.assert_allclose(law.coef, [[50.0, 39.0], [18.0, 39.0]],
                               atol=0.6)


# -- an empty file is today's aim ---------------------------------------------

def test_an_empty_or_missing_file_gives_an_empty_law(tmp_path):
    p = str(tmp_path / 'none.csv')
    mem = hcl.HumanCatchMemory(p)
    assert len(mem) == 0 and mem.n_dropped == 0
    law = hcl.HumanCatchLaw.fit(mem.rows)
    assert law.n_throws == 0 and not law.coef.any()
    assert law.correction(0.6, 0.3, (700.0, 500.0)) == (0.0, 0.0, 0.0)
    (tmp_path / 'empty.csv').write_text('')
    assert len(hcl.HumanCatchMemory(str(tmp_path / 'empty.csv'))) == 0


def test_the_path_is_per_plant_and_refuses_a_bad_plant_id():
    assert hcl.memory_path('/r', 'jugglebot') == \
        '/r/temp/learn/jugglebot/human_catch_v1.csv'
    with pytest.raises(ValueError):
        hcl.memory_path('/r', '../x')


# -- min Throws, cap, heading scale, gates ------------------------------------

def test_no_correction_until_min_throws_are_learned():
    cfg = hcl.LawConfig(heading_bw_deg=0.0)
    assert hcl.HumanCatchLaw.fit(_rows(2), cfg).correction(
        0.6, 0.3, (1.0, 0.0)) == (0.0, 0.0, 0.0)
    dx, dy, _ = hcl.HumanCatchLaw.fit(_rows(3), cfg).correction(
        0.6, 0.3, (1.0, 0.0))
    assert dx < 0.0 and dy > 0.0          # minus the error, along and across


def test_the_cap_is_the_last_operation():
    rows = _rows(30, along=5000.0, across=0.0)
    for cap in (60.0, 10.0):
        law = hcl.HumanCatchLaw.fit(rows, hcl.LawConfig(
            cap_mm=cap, heading_bw_deg=0.0, row_gate_mm=1e9))
        for lg in (0.3, 0.6, 1.0, 5.0, 1e6):
            dx, dy, _ = law.correction(lg, 0.3, (0.6, 0.8))
            assert math.hypot(dx, dy) <= cap + 1e-9
        dx, dy, _ = law.correction(1.0, 0.3, (0.6, 0.8))
        assert math.hypot(dx, dy) == pytest.approx(cap)


@pytest.mark.parametrize('lg,span,vel', [
    (float('nan'), 0.3, (1.0, 0.0)), (0.6, float('inf'), (1.0, 0.0)),
    (-0.1, 0.3, (1.0, 0.0)), (0.6, 0.3, (float('nan'), 1.0)),
    (0.6, 0.3, (0.0, 0.0))])
def test_a_non_finite_or_negative_input_gives_zero(lg, span, vel):
    law = hcl.HumanCatchLaw.fit(_rows(10), hcl.LawConfig(heading_bw_deg=0.0))
    assert law.correction(lg, span, vel) == (0.0, 0.0, 0.0)


def test_an_unseen_heading_gets_about_zero_and_a_seen_one_nearly_all():
    rows = _rows(10, head=(1.0, 0.0))
    law = hcl.HumanCatchLaw.fit(rows, hcl.LawConfig(heading_bw_deg=30.0))
    full = hcl.HumanCatchLaw.fit(rows, hcl.LawConfig(heading_bw_deg=0.0))
    dx, dy, s = law.correction(0.6, 0.3, (1.0, 0.0))
    fx, fy, fs = full.correction(0.6, 0.3, (1.0, 0.0))
    assert fs == 1.0 and s == pytest.approx(10.0 / 11.0)
    assert (dx, dy) == pytest.approx((s * fx, s * fy))
    ox, oy, os_ = law.correction(0.6, 0.3, (-1.0, 0.0))    # opposite side
    assert os_ < 1e-6 and math.hypot(ox, oy) < 1e-4
    _x, _y, s30 = law.correction(0.6, 0.3, (math.cos(math.radians(30.0)),
                                            math.sin(math.radians(30.0))))
    w = 10.0 * math.exp(-0.5)
    assert s30 == pytest.approx(w / (w + 1.0))


def test_the_law_is_heading_relative():
    """The same rows turned by 90 deg give the same correction turned by 90
    deg (along and across follow the heading)."""
    cfg = hcl.LawConfig(heading_bw_deg=0.0)
    a = hcl.HumanCatchLaw.fit(_rows(5, head=(1.0, 0.0)), cfg)
    b = hcl.HumanCatchLaw.fit(_rows(5, head=(0.0, 1.0)), cfg)
    dx, dy, _ = a.correction(0.6, 0.3, (700.0, 0.0))
    ex, ey, _ = b.correction(0.6, 0.3, (0.0, 700.0))
    assert (ex, ey) == pytest.approx((-dy, dx))


def test_rows_over_the_row_gate_and_gated_truths_are_dropped():
    cfg = hcl.LawConfig(heading_bw_deg=0.0)
    good = _rows(5)
    base = hcl.HumanCatchLaw.fit(good, cfg)
    poison = _rows(1, along=1e5, t0=1000.0)              # |e| far over 150
    late = _rows(1, along=-100.0, t0=2000.0, extrap=148.0)
    law = hcl.HumanCatchLaw.fit(good + poison + late, cfg)
    assert law.n_throws == 5
    np.testing.assert_array_equal(law.coef, base.coef)
    assert law.n_rows_gated == len(poison) + len(late)
    kept = hcl.HumanCatchLaw.fit(good + late, hcl.LawConfig(
        heading_bw_deg=0.0, truth_max_extrap_ms=200.0))
    assert kept.n_throws == 6


def test_a_throw_with_fewer_than_three_rows_does_not_count():
    rows = _rows(4) + _rows(1, t0=500.0, lgs=(0.3, 0.6))
    assert hcl.HumanCatchLaw.fit(rows).n_throws == 4


@pytest.mark.parametrize('kw', [dict(cap_mm=-1.0), dict(cap_mm=math.inf),
                                dict(ridge=float('nan')),
                                dict(min_throws=-1),
                                dict(heading_bw_deg=-5.0)])
def test_a_bad_limit_is_refused(kw):
    with pytest.raises(ValueError):
        hcl.LawConfig(**kw)


# -- the file -------------------------------------------------------------------

def test_the_csv_round_trips(tmp_path):
    p = str(tmp_path / 'learn' / 'jugglebot' / 'human_catch_v1.csv')
    rows = _rows(3)
    hcl.HumanCatchMemory(p).append(rows[:5])
    hcl.HumanCatchMemory(p).append(rows[5:])
    back = hcl.HumanCatchMemory(p)
    assert back.n_dropped == 0 and len(back) == len(rows)
    for a, b in zip(rows, back.rows):
        assert a.throw_key == b.throw_key and a.revision == b.revision
        assert b.lg_s == pytest.approx(a.lg_s, abs=1e-5)
        assert b.err_along_mm == pytest.approx(a.err_along_mm, abs=0.01)
    assert open(p).readline().strip() == ','.join(hcl.HEADER)


def test_a_wrong_header_refuses_and_a_malformed_row_is_dropped(tmp_path):
    bad = tmp_path / 'bad.csv'
    bad.write_text('schema,t_abs_s\nhuman_catch_v1,1\n')
    with pytest.raises(ValueError):
        hcl.HumanCatchMemory(str(bad))
    p = str(tmp_path / 'ok.csv')
    hcl.HumanCatchMemory(p).append(_rows(1))
    with open(p, 'a') as f:
        f.write('human_catch_v1,1,2,3\n')                     # short
        f.write(','.join(['human_catch_v1', '1', '2', '0', '0', 'nan', '0.3',
                          '1', '0', '1', '1', '5', 'X', 'bag']) + '\n')
        f.write('human_catch_v1,1,2,0,0,0.5,0.3,1,0,1,1,5,X,bag')  # torn
    m = hcl.HumanCatchMemory(p)
    assert m.n_dropped == 2 and len(m) == 5
    m.append(_rows(1, t0=99.0))                    # newline first, then rows
    assert len(hcl.HumanCatchMemory(p)) == 9


def test_make_row_splits_the_error_along_and_across_the_heading():
    r = hcl.make_row(fit_xy=(10.0, 5.0), truth_xy=(0.0, 0.0),
                     vel_xy=(0.0, 900.0), lg_s=0.5, span_s=0.2, t_abs_s=1.0,
                     track_id=1, flight_seq=0, revision=0,
                     truth_extrap_ms=5.0)
    assert (r.err_along_mm, r.err_across_mm) == pytest.approx((5.0, -10.0))
    assert hcl.make_row(fit_xy=(0, 0), truth_xy=(0, 0), vel_xy=(0, 0),
                        lg_s=0.5, span_s=0.2, t_abs_s=1.0, track_id=1,
                        flight_seq=0, revision=0, truth_extrap_ms=5.0) is None


# -- Unit 2: the live rows ----------------------------------------------------

def _evt(key, rev, x, y, vx=700.0, vy=0.0, t_land=1.0, t_last=0.4, span=0.25):
    from types import SimpleNamespace
    return SimpleNamespace(key=key, revision=rev, landing_mm=(x, y, 830.0),
                           landing_vel_mm_s=(vx, vy, -4580.0),
                           landing_time_s=t_land, t_last_s=t_last,
                           span_s=span)


def test_the_recorder_turns_revisions_into_rows_once_and_they_reload(tmp_path):
    from jugglebot.motion.skills import human_catch_learner as hcl
    rec = hcl.ThrowRecorder()
    rec.revision(_evt((7, 0), 0, -20.0, 30.0, t_last=0.40))
    rec.revision(_evt((7, 0), 1, -24.0, 31.0, t_last=0.70))
    rec.revision(_evt((8, 0), 0, 0.0, 0.0))
    rows = rec.rows((7, 0), (-30.0, 10.0), 1.002, 6.0, 'MISSED')
    assert [r.revision for r in rows] == [0, 1]
    assert rows[0].lg_s == pytest.approx(0.6) and rows[1].lg_s == pytest.approx(0.3)
    # heading +x: along = x error, across = y error
    assert (rows[0].err_along_mm, rows[0].err_across_mm) == pytest.approx((10.0, 20.0))
    assert rows[0].source == 'live' and rows[0].outcome == 'MISSED'
    assert rec.rows((7, 0), (0.0, 0.0), 1.0, 6.0) == []      # once
    assert (8, 0) in rec
    path = str(tmp_path / 'human_catch_v1.csv')
    m = hcl.HumanCatchMemory(path)
    m.append(rows)
    back = hcl.HumanCatchMemory(path)
    assert back.n_dropped == 0 and len(back.rows) == len(rows)
    for a, b in zip(back.rows, rows):
        assert a.fields() == b.fields()      # the same text on disk


def test_the_recorder_is_bounded():
    from jugglebot.motion.skills import human_catch_learner as hcl
    rec = hcl.ThrowRecorder(max_keys=2, max_revisions=3)
    for k in range(3):
        for i in range(5):
            rec.revision(_evt((k, 0), i, 0.0, 0.0))
    assert (0, 0) not in rec and (1, 0) in rec and (2, 0) in rec
    assert [r.revision for r in rec.rows((2, 0), (1.0, 1.0), 1.0, 5.0)] == [2, 3, 4]


def test_the_truth_line_names_the_aim_error_the_correction_and_the_law():
    from jugglebot.motion.skills import human_catch_learner as hcl
    law = hcl.HumanCatchLaw()
    line = hcl.format_truth_line((7, 0), truth_xy=(-30.0, 10.0), extrap_ms=6.2,
                                 aim_xy=(-20.0, 30.0), corr=(-3.0, 4.0, 0.8),
                                 rows_new=17, rows_total=412, law=law,
                                 mode='learning')
    assert line == ('HUMAN-CATCH-TRUTH id 7 seq 0 crossing=(-30,10) '
                    'extrap_ms=6 aim=(-20,30) err_aim=(+10,+20) |e|=22 '
                    'corr=(-3.0,+4.0) w=0.80 rows=+17/412 law_throws=0 '
                    'active=no learning')
    assert hcl.format_truth_line((7, 1), reason='SAMPLES', mode='record-only') == (
        'HUMAN-CATCH-TRUTH id 7 seq 1 none reason=SAMPLES (no rows) record-only')
    unclaimed = hcl.format_truth_line((9, 0), truth_xy=(0.0, 0.0), extrap_ms=40.0,
                                      reason='EXTRAP', rows_new=12)
    assert 'gated=EXTRAP' in unclaimed and 'aim=none' in unclaimed


def test_a_law_is_active_from_min_throws():
    from jugglebot.motion.skills import human_catch_learner as hcl
    assert not hcl.HumanCatchLaw.fit([]).active
    law = hcl.HumanCatchLaw()
    law.n_throws = 2
    assert not law.active
    law.n_throws = 3
    assert law.active


def test_a_row_outside_the_physical_bounds_is_dropped_and_counted(tmp_path):
    """Audit 2026-12-07 finding 2: ``lg_s`` and ``span_s`` above
    ``MAX_LG_S`` / ``MAX_SPAN_S`` (5 s, a lob to about 30 m apex) are
    dropped and counted like any malformed row, so a hostile file (lg 1e110)
    can no longer reach the fit; and ``error_features`` never raises."""
    import csv as _csv
    p = tmp_path / 'human_catch_v1.csv'
    good = hcl.HumanCatchRow(
        t_abs_s=1.0, track_id=1, flight_seq=0, revision=0, lg_s=4.9,
        span_s=0.3, head_x=1.0, head_y=0.0, err_along_mm=-5.0,
        err_across_mm=1.0, truth_extrap_ms=8.0)
    with open(str(p), 'w', newline='') as f:
        w = _csv.writer(f)
        w.writerow(hcl.HEADER)
        w.writerow(good.fields())
        for rev, (lg, span) in enumerate(((1e110, 0.3), (5.1, 0.3),
                                          (0.5, 5.1)), start=1):
            row = good.fields()
            row[4], row[5], row[6] = str(rev), repr(lg), repr(span)
            w.writerow(row)
    mem = hcl.HumanCatchMemory(str(p))
    assert len(mem) == 1 and mem.n_dropped == 3
    hcl.HumanCatchLaw.fit(mem.rows, hcl.LawConfig())    # does not raise
    f = hcl.error_features(1e110, 0.0)
    assert not np.all(np.isfinite(f))                   # inf, never raised
