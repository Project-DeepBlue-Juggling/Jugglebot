"""The committed plumb-line resource (resources/plumb_line.json), from the CAD STEP/GLB
'Mocap Plumb Line Assem' exported 2026-11-29."""
from __future__ import annotations

import json
import math
import os

import numpy as np

from jugglebot import plumb_line as pl

RESOURCE = os.path.join(os.path.dirname(pl.__file__), '..', 'resources', 'plumb_line.json')


def _raw():
    with open(RESOURCE) as f:
        return json.load(f)


def test_loads_and_has_the_cad_sides():
    t = pl.load_plumb_template(RESOURCE)
    np.testing.assert_allclose(t.sides_mm, (48.946, 84.491, 90.812), atol=2e-3)
    assert t.line_min_mm == 1000.0 and t.line_max_mm == 2500.0


def test_local_frame_convention():
    M = pl.load_plumb_template(RESOURCE).markers_mm
    assert np.allclose(M[0], 0.0)                                   # origin M1
    assert M[1][1] == 0.0 and M[1][2] == 0.0 and M[1][0] > 0.0      # x = unit(M2 - M1)
    assert M[2][2] == 0.0 and M[2][1] > 0.0                         # M3 in the xy plane, +y


def test_labels_follow_side_length():
    s12, s13, s23 = pl.load_plumb_template(RESOURCE).sides_mm
    assert s12 < s13 < s23                                          # M1 = shortest/middle vertex


def test_design_down_is_the_hole_axis_toward_the_weight():
    d = _raw()
    axis = np.array(d['suspension_mm']) - np.array(d['hole_top_mm'])
    axis /= np.linalg.norm(axis)
    t = pl.load_plumb_template(RESOURCE)
    assert math.isclose(float(np.linalg.norm(t.design_down)), 1.0, rel_tol=1e-12)
    assert np.allclose(t.design_down, axis, atol=2e-4)
    assert np.allclose(t.design_down, [0.2278, -0.5230, 0.8214], atol=2e-4)


def test_declared_sides_match_the_markers():
    d = _raw()
    t = pl.load_plumb_template(RESOURCE)
    for key, v in zip(('M1_M2', 'M1_M3', 'M2_M3'), t.sides_mm):
        assert abs(d['sides_mm'][key] - v) < 2e-3


def test_provenance_names_the_cad_files_and_date():
    prov = json.dumps(_raw()['provenance'])
    assert 'Mocap Plumb Line Assem.step' in prov and 'Mocap Plumb Line Assem.glb' in prov
    assert '2026-11-29' in prov


def test_resource_has_only_the_schema_1_keys():
    assert set(_raw()) == {'schema', 'description', 'units', 'frame', 'markers', 'sides_mm',
                           'suspension_mm', 'hole_top_mm', 'design_down', 'line_length_mm', 'provenance'}
