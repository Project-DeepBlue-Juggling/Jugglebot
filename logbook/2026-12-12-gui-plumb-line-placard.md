---
title: "GUI plumb line: lean drawn at true scale, and a two-column placard with a labelled diagram"
type: feature
date: 2026-12-12
status: complete
phase: "tooling"
subsystem: gui
files_changed:
  - ros_ws/gui/js/plumb-line-model.js
  - ros_ws/gui/js/plumb-line.js
  - ros_ws/gui/js/plumb-line-label.js
  - tests/ros/js/plumb_line_harness.js
  - tests/ros/test_gui_plumb_line.py
---

# GUI plumb line: true scale and a clearer placard

**What and why (owner).** The 3D scene drew gravity's lean at x25, and the placard's "in force" row did not say what it was measured against.

- The lean is drawn at true scale. The floor ring, the spoke and the thick arrows are gone (at true scale they would cover the string); thin lines remain.
- The placard (`plumb-line-label.js`, new) has a lean table on the left and a fixed schematic with the line length and swing (half-range) on the right.
- Both numbers are lean from the Mocap z axis, in mm per metre of drop. "Tracker uses" is the vector held for the flight Fit; "Latest reading" is the newest good measurement. The label cannot tell whether the Tracker's `plumb_line_gravity` parameter is off.

**Verification.**
- 2026-12-12, `pytest tests/ros/test_gui_plumb_line.py -q`: **10 passed**.
- Placard previewed alone in headless Chromium; not viewed inside the 3D scene.
- The default gate was not run (owner's choice for this commit).
