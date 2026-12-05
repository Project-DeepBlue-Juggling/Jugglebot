---
title: "Bistable-petal Hand design study lands in experimenting/bistable_hand: a cup-relative Catch dataset from 28 bags (4,661 Landings), the hand-frame contact model checked against it, and a standalone bench prototype plan"
type: feature
date: 2026-12-05
status: complete
phase: "bistable-petal Hand study"
subsystem: hand
files_changed:
  - experimenting/bistable_hand/
---

# Bistable-petal Hand study: measured Landings, calibrated model, prototype plan

**What.** `experimenting/bistable_hand/` is a self-contained design study for a passive catching Hand (three rockers with TPU strap hinges and O-ring over-centre toggles). Nothing in it is imported by the robot stack, the sim or any test. It was developed in `temp/grasping_hand_design/` and committed at the owner request on 2026-12-05. Its `README.md` is the entry point; `PROTOTYPE.md` is the bench plan; `CAD_TOUCHUP_PROMPT.md` hands the CAD to a session on the Windows machine, because CadQuery has no build for this Jetson.

**Why it is worth a logbook line.** The study produced a measurement the repo did not have: the real Cup catch rate against the ball entry offset relative to the Cup.

- `calib/extract_landings.py` and `calib/landings.py` cut every announced Landing on the Hand out of 28 bags (2026-11-18 to 2026-12-02), fit a per-bag seat line and telemetry-to-Mocap lag (11 to 13 ms), and record the entry point, the relative velocity and the raw Hand ball sensor outcome.
- Result (`data/real_stats.txt`, run 2026-12-05, `python calib/real_stats.py`): 4,661 usable Landings, 76.9 % caught; 98 % inside 10 mm of the Cup axis, 96 % at 10-15 mm, 84 % at 15-20 mm, 59 % at 20-25 mm, 41 % at 30-40 mm. The ball crosses the Cup sideways at a median 0.68 m/s because the Platform is still translating. Self Throws 79.4 % (n 4,197), Feeds 53.9 % (n 464).
- The real Cup geometry was read from an Onshape STEP export without a CAD kernel (`cad/real_hand/`): rim inner radius 42.65 mm, cone 34.85 degrees from the axis, and the seated ball centre is 3.5 mm above the rim plane.

**Contact model.** The owner measured the ball (Norwik, sand-filled): it slides on ASA at 14 degrees (friction 0.25) before it rolls, and rebounds about 20 mm from 300 mm. With those values and no fitting the hand-frame MuJoCo model reproduces the real Cup out to 25 mm of entry offset and is too pessimistic beyond. An earlier fit (friction 0.8) is withdrawn in the README.

**Prediction, simulated** (`data/cmp_M1_measured.txt`, run 2026-12-05, `python sim/replay.py ... e_cup=0.26 mu_cup=0.25 roll_cup=0.01 mu_rocker=0.25 e_rocker=0.26` on 2,399 measured Landings): real Cup 77.2 % seated on time, modelled bare cup 73.6 %, flaps fixed open 73.4 %, live petals 81.7 %. The ball leaves the hand in 11.5 % of Landings with the bare cup and 2.9 % with petals. Petals are worse than the bare cup between 10 and 20 mm.

**Not committed.** The extracted Landing windows (440 MB) and per-Landing result JSONs stay in `temp/grasping_hand_design/data/` on the Jetson; the text summaries are in `data/`.

**Verification.** No code outside the new directory changed. Tests that read the changed paths, run 2026-12-05 in the commit worktree: `pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_docs_links.py -q` (result in the commit message).
