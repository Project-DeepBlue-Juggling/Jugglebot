---
title: "GUI Platform model refreshed from the owner's new assembly export (six bodies added, placement unchanged)"
type: feature
date: 2026-11-29
status: in-progress
phase: "GUI CAD rendering"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/gui/assets/robots/robot-parts.glb
  - ros_ws/gui/assets/robots/manifest.json
subsystem: [gui]
tags: [docs]
---

## What changed

The owner exported a new Platform assembly GLB. It replaced `temp/gui-robot-source/jugglebot/Platform.glb` (the old file
is kept beside it as `Platform.prev.glb`; `temp/` is gitignored), and the bundle was rebuilt with
`"E:/Programs/Blender 5.2/blender.exe" --background --python tools/build_gui_meshes.py` (build described in
`logbook/2026-09-28-gui-cad-robot-models.md`). Tracked files changed: `ros_ws/gui/assets/robots/robot-parts.glb` and
`manifest.json`. Only the `jb_platform` entry changed; the other nine parts' manifest entries are identical.

## Why it is safe to swap

Checked old against new before replacing:

- Same root node and frame (Z-up, metres) and an identical overall bounding box.
- The four 6.5 mm Mocap marker spheres have centres that agree to 0.0065 mm.
- Six bodies were added, none removed: Hand Motor Cooling Fan Mount, Fan, IMU Mount, ICM-42688-P IMU Breakout Board and
  two M5x8 button head screws. All 260 common bodies moved less than 0.03 mm (bounding box).
- The new export is tessellated more coarsely (source triangles 3,576,679 to 962,853), so small curved parts differ by
  1 to 1.9 mm of chordal error from the old mesh. Placement is unaffected.

## Build numbers

| | before | after |
| --- | --- | --- |
| `jb_platform` output triangles | 72,990 | 49,424 |
| sampled max error (tolerance 0.75 mm) | 0.733762 mm | 0.730577 mm |
| unique components | 198 | 202 |
| bundle size | 19,392,828 B | 18,650,816 B |

Source sha256 `6246275e9325ee03cc63eff55edf19fe2d4556b502b8f282fb187f3830bec033`.

## Verification

- 2026-11-29, Windows dev box, `python -m pytest tests/ros/test_gui_robot_assets.py -v`: 4 passed in 2.02 s.
- 2026-11-29, Windows dev box, `python -m pytest tests/ros/test_gui_geometry.py tests/ros/test_gui_fk_golden.py tests/ros/test_gui_imu_api.py -q`:
  170 passed, 1 skipped in 13.45 s.
- **Open before commit:** `./run_tests.sh` (the default gate, tier 1 because `ros_ws/` is in its list) has NOT been run.
  It runs on the Jetson. Nothing here reaches a motor command; the GUI reads the bundle for display only.
