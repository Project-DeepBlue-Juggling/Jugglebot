---
title: "Stow from a held Tilt (FEAT-74 P5): offline probe of the firmware's per-Leg descent from 4, 8, 10 and 12 deg; benign at the wait Site, with one start pose the planner already refuses"
type: feature
date: 2026-12-01
status: complete
phase: "FEAT-74 P5"
related_plan: tilted-frame-cup-solver.md
related_issues: [FEAT-74]
files_changed:
  - tools/probes/stow_from_tilt.py
  - tools/probes/README.md
  - tests/motion/test_stow_from_tilt_probe.py
subsystem: [skills, firmware]
tags: [stow, tilt, deactivate, probe]
---

**What.** `tools/probes/stow_from_tilt.py` models the Stow the firmware runs after a human_catch Attempt ends on a Lane or Guard fault or a node shutdown while the Platform holds a Tilt. From `leg_deactivate.cpp` and `config/hardware_config.yaml`: every Leg gets its own ODrive `TRAP_TRAJ` to 0 rev at 2.5 rev/s cruise (`GENTLE_MOVE_VEL_LIMIT_RPS`) and 30 rev/s^2 accel and decel (`TRAP_ACC/DEC_LIMIT_RPS2`); the targets go out in one tick after every Leg's CLOSED_LOOP is confirmed (FW 53 U8), so the Legs start together; nothing scales the profiles, so each Leg is time-optimal alone and they arrive up to about 1 s apart. The probe takes IK of the start pose, the Leg profiles, and numeric FK at 5 ms. The bridge reaches DEACTIVATE from the `/deactivate` service and from `on_shutdown` (DISARM, 0.2 s settle, then DEACTIVATE capped at 6 s, `teensy_bridge_node.py:1081-1101`); I-FW-19 gates only Leg IDLE (a Leg leaves Closed-loop only at Stow) and never refuses the descent itself.

**Result** (run 2026-12-01, `python tools/probes/stow_from_tilt.py --tilts 0,4,8,10,12 --sync`, lean az +36 deg, centre z 170 mm): from the wait Site (-50, 0) the peak Tilt on the way down is the start Tilt plus 0.2 to 0.4 deg (4 deg to 4.20, 8 to 8.30, 10 to 10.34, 12 to 12.37), at 0.6 to 0.7 s; peak Tilt rate 17, 34, 35, 35 deg/s against 11 deg/s for a Level start; the centre moves 39 to 47 mm toward the origin; the Legs arrive 0.3 to 0.5 s apart; the descent takes 1.1 to 1.2 s. At the Cup workspace box corners the peak is the start plus 0.1 to 3 deg (12.7 deg worst) and the Level start already peaks at 4.3 to 4.6 deg there. Joint angles have no limit in the repo, so none is checked; the Leg inclination stays under 37.3 deg. Jacobian condition stays under 4.1 against the 5.7 hard gate. The one start the planner's gate refuses is the corner (+150, +150) at 10 and 12 deg: the start pose is already 3.3 and 7.8 mm over the 275 mm Leg hard maximum, so no Attempt rests there.

**Not modelled.** Leg loads at the Base joints, a Leg unloading or lifting, the Hand's mass offset (the Hand de-energises first), the drives' real tracking and friction. No logbook entry records a Stow from a Tilt; the 2026-10-19 held tilted REST ended by `go_home` (I-PLAN-9's origin), not Stow.

**Control path.** Offline probe only: no firmware, bridge, node, limit or feed-forward change.

**Verification.** 2026-12-01, `python -m pytest tests/motion/test_stow_from_tilt_probe.py -q -p no:cacheprovider`: 11 passed in 0.89 s (IK/FK round trip at 0, 4, 8, 12 deg and two azimuths; trapezoid shape; a Level start at the origin has start Tilt 0 and never exceeds the calibrated Stow attitude of 0.88 deg; per-Leg arrival spread against zero for `--sync`).
