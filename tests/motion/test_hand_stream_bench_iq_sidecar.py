"""BUG-41: the bench's native-rate iq sidecar (<csv stem>_iq.csv).

Synthetic Telemetry + Diagnostic frames at 100 Hz go through the REAL receive
callbacks (_on_telem / _on_diag) and the REAL writer; the main CSV's header is
pinned unchanged and the send loop is pinned free of recorder work.
"""
from __future__ import annotations

import csv
import os
import sys

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
_HW = os.path.join(_REPO, "tests", "hardware")
if _HW not in sys.path:
    sys.path.insert(0, _HW)

import hand_stream_bench as B  # noqa: E402
from teensy_link import Diagnostic, Telemetry  # noqa: E402


def _feed(n, t0, hz=100.0, other_axis_every=0):
    """Frame i: Telemetry then Diagnostic (the bridge's tick order)."""
    for i in range(n):
        t_rx = t0 + i / hz
        B.time.time = lambda v=t_rx: v          # replaced per test via monkeypatch
        tm = Telemetry(t_teensy_us=1_000_000 + i * 10_000,
                       pos_rev=(0.0,) * 6 + (1.0 + 0.01 * i,),
                       vel_rps=(0.0,) * 6 + (10.0 + i,))
        B._on_telem(0, 0, tm.pack(), None)
        d = Diagnostic(axis_id=B.HAND, axis_state=8, iq_setpoint=-1.0 - i,
                       iq_measured=-0.5 - i)
        B._on_diag(0, 100 + i, d.pack(), None)
        if other_axis_every and i % other_axis_every == 0:
            leg = Diagnostic(axis_id=2, axis_state=8, iq_measured=99.0)
            B._on_diag(0, 5000 + i, leg.pack(), None)


def test_sidecar_holds_one_row_per_frame_monotonic_no_dupes(monkeypatch, tmp_path):
    monkeypatch.setattr(B.time, "time", B.time.time)   # restore after the test
    t0 = 1000.0
    B._iq_begin(t0)
    _feed(120, t0 + 0.5, other_axis_every=7)
    rows, got_t0 = B._iq_take()
    assert got_t0 == t0 and len(rows) == 120            # leg frames not recorded
    path = B.iq_sidecar_path(str(tmp_path / "hand_stream_triangle_x.csv"))
    assert path.endswith("hand_stream_triangle_x_iq.csv")
    med, p90, n = B.write_iq_sidecar(path, rows, got_t0)
    with open(path) as fh:
        got = list(csv.DictReader(fh))
    assert n == 120 and len(got) == 120
    assert list(got[0].keys()) == B.IQ_COLUMNS
    ts = [float(r["t"]) for r in got]
    assert all(b > a for a, b in zip(ts, ts[1:]))
    assert abs(ts[0] - 0.5) < 1e-3                       # same zero as the main CSV t
    assert len({int(r["seq"]) for r in got}) == 120      # no duplicates
    assert all(r["repeat"] == "0" for r in got)
    assert abs(med - 0.01) < 1e-3 and abs(p90 - 0.01) < 1e-3
    # Hand position / velocity ride the same row; no interpolation needed.
    assert abs(float(got[5]["pos_rev"]) - 1.05) < 1e-5
    assert abs(float(got[5]["vel_rps"]) - 15.0) < 1e-3
    assert int(got[5]["tel_t_teensy_us"]) == 1_050_000
    assert abs(float(got[5]["iq_measured"]) - (-5.5)) < 1e-4


def test_repeated_cached_value_is_flagged(monkeypatch, tmp_path):
    monkeypatch.setattr(B.time, "time", B.time.time)
    B._iq_begin(0.0)
    for i in range(3):
        B.time.time = lambda v=i * 0.01: v
        B._on_diag(0, i, Diagnostic(axis_id=B.HAND, iq_measured=-3.0, iq_setpoint=-3.0).pack(), None)
    rows, t0 = B._iq_take()
    p = str(tmp_path / "a_iq.csv")
    B.write_iq_sidecar(p, rows, t0)
    assert [r["repeat"] for r in csv.DictReader(open(p))] == ["0", "1", "1"]


def test_recorder_is_off_until_begun_and_closed_after_take():
    B._cache["iqrec"] = None
    B._on_diag(0, 1, Diagnostic(axis_id=B.HAND, iq_measured=1.0).pack(), None)
    assert B._cache["iqrec"] is None
    B._iq_begin(0.0)
    rows, _ = B._iq_take()
    assert rows == [] and B._cache["iqrec"] is None


def test_main_csv_columns_unchanged_and_loop_has_no_recorder_work():
    src = open(os.path.join(_HW, "hand_stream_bench.py")).read()
    hdr = src[src.index('w.writerow(["t", "cmd_rev"'):]
    hdr = hdr[:hdr.index("])") + 2]
    assert '"pred_rev", "iq_measured", "iq_setpoint"])' in hdr
    assert "seq" not in hdr and "repeat" not in hdr
    # the writer is called only from the finally, never from either stage loop
    assert src.count("write_iq_sidecar(iq_path") == 1
    assert src.count("_iq_begin(") == 3     # def + stroke_cut + streamed
