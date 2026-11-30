---
title: "human_catch (IDEA-16): a sim gate replaying the 27 recorded lobs of 2026-11-30 through the install gate; the held-axis pre-tilt cannot take a lob and the receive-pinned 8 deg pre-tilt is refused on most"
type: feature
date: 2026-11-30
status: in-progress
phase: "PWAY-11 P3 offline"
related_plan: null
related_issues: [IDEA-16]
files_changed:
  - sim/human_catch_gate.py
  - sim/human_catch_lobs_2026-11-30.json
  - tests/sim/test_human_catch_gate.py
subsystem: [skills, sim]
tags: [human-catch, sim-gate, tilt]
---

**What.** `sim/human_catch_gate.py` replays the 27 lobs of the Sitting of 2026-11-30 that have bag-side numbers (`sim/human_catch_lobs_2026-11-30.json`: the plan-instant Fit, its velocity, the plan lead and the final Fit) through `HumanCatchPolicy.edge_aim`, `schedule.compile_human_catch` and the executor's own `check_segment` from REST at the wait Site, and prints each lob's code, Leg vel / acc / jerk peaks, aim error against the final Fit and the Cup-axis residual angle. `--pretilt-deg/--pretilt-az-deg` seed the REST at a static pre-tilt (clamped at `MAX_TILT_DEG` 12 deg); `--catch-mode receive|held` picks the CATCH branch. It scores planning admissibility only: no skid or bounce-out model.

**Why.** Every later step of the IDEA-16 plan (drag-corrected aim, trim, pre-tilt) needs a gate; none existed (`sim/skills_gate.py` has no `human_catch` mode).

**Oracle check** (the plan's step 2 criterion, at the limits that Sitting flew, 600 / 8000 / 200000, Hand 4500): 10 of the 11 live `SETTLE_SITE` refusals reproduced (480 is edge-aimed and planned here: its plan-time Fit is 31-33 mm outside the box, live it was refused); 15 of the 16 live installs plan OK (541 refuses `LIMIT_JERK` 264k at plan lead 0.544 s, live it installed). Within the plan's "a lob or two".

**Pre-tilt finding (2026-12-01, `python sim/human_catch_gate.py --pretilt-deg N [--catch-mode held]`, limits 600 / 5200 / 200000 / 4500).** Level: 15 OK, 1 MARGIN (480), 1 `LIMIT_JERK` (541), 10 `SETTLE_SITE`; installs' max peaks 386 mm/s, 4438 mm/s^2, 143k mm/s^3. Held-axis branch (the report's design, `hold_tilt`): `CATCH_AXIS` on all 27 (its capture move slides at most 46 mm onto the held line; lob 490, 24 mm from the wait Site, needs 52.6 mm at 8 deg). Receive-pinned at the pre-tilt: 8 deg plans 3 of the 17 (jerk 165-295k, `LIMIT_ACC` to 6839 mm/s^2, `HAND_LIMIT_C2`); 4 deg plans 11 OK, 3 MARGIN, 2 `LIMIT_JERK` (jerk 92-283k). The report's "no Leg cost during the lob" does not hold with either existing CATCH branch.

**Verification.** 2026-12-01, `python -m pytest tests/sim/test_human_catch_gate.py tests/sim/test_sim_import_style.py -q`: 11 passed in 19.18 s.
