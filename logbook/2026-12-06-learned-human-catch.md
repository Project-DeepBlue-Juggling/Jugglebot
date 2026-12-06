---
title: "A learned Landing correction for human Throws (Unit 1): the error-against-lead law, its rows file, the true crossing and the hook, off by default"
type: feature
date: 2026-12-06
status: complete
phase: "learned human Catch, Unit 1"
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch_learner.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/tracking/crossing_truth.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tools/human_catch_seed.py
  - tests/motion/test_human_catch_learner.py
  - tests/motion/data/human_catch_rows_2026-12.csv
  - tests/motion/data/human_catch_aims_2026-12.csv
  - tests/motion/test_skills_human_catch_policy.py
  - tests/tracking/test_crossing_truth.py
  - tests/ros/test_skill_node_human_catch.py
  - logbook/2026-12-06-learned-human-catch.md
  - logbook/INDEX.md
---

# A learned Landing correction for human Throws (Unit 1)

## Context

On human Throws the robot aims at the Tracker's Fit, made with gravity fixed and no other horizontal
acceleration. Offline on 58 human Throws of two Sittings (2026-12-02, 2026-12-06) the Fit's error at
the committed aim was 46 to 49 mm mean, the same sign both days, and it grows with lead: about 16 to
21 mm under 0.3 s, 46 mm at 0.45 to 0.6 s, 63 to 68 mm at 0.6 to 0.75 s. On 2026-12-02 the Cup went
to the aim to a median 5 mm, so the miss is in the Fit, not in placement. The owner approved a
learned correction at the Fit's Landing (2026-12-06), built in two units, off by default until flown,
with six limits as launch parameters: cap 60 mm, no correction until 3 Throws are learned, ridge 2,
heading bandwidth 30 deg, truth extrapolation gate 30 ms, row gate 150 mm.

## What was built (Unit 1)

- `INVARIANTS.md` row **I-LEARN-3**: the correction is a function of the Fit revision alone, learned
  only from human Throws' own Catch-plane crossings; off or with an empty file the aim is the Fit bit
  for bit; capped last; applied before `landing_drag_k` and the edge aim; never on a Ball Butler or
  robot-Throw Fit.
- `motion/skills/human_catch_learner.py`: the law `e = c2*(lg^2 + span*lg + span^2/6) + c3*lg^3` per
  component along and across the revision's heading; the row type and the append-only CSV
  `temp/learn/<plant_id>/human_catch_v1.csv` (exact header, malformed rows dropped and counted);
  the ridge fit with each Throw weighted as one unit; the row gate and truth gate at the fit; the
  heading-evidence scale `w/(w+1)`; the minimum-Throws gate; the cap as the last operation.
- `tracking/crossing_truth.py`: `CrossingTruth`, the true crossing from one flight's samples (cut at
  the first descending sample under plane + 45 mm, last 0.15 s fitted with gravity fixed), gated
  `SAMPLES` (under 20), `NO_CROSSING`, `EXTRAP` (over 30 ms).
- `human_catch.py`: `HumanThrowEvt` gains `span_s` and `t_last_s` (NaN default: no correction);
  `HumanCatchPolicy(landing_law=None)` and `landing_corrected(evt)`, called in `_claim` and
  `reaim_target` before `drag_corrected`; a `HUMAN-CATCH-LEARNED` line on the plan when it moved the aim.
- `skill_node.py`: `human_catch_learned_landing` (default false) and `human_catch_learn_<limit>`
  parameters (defaults from `LawConfig`); `_hc_landing_law` loads and fits the file at goal accept
  (read only) and logs one `HUMAN-CATCH-LAW` line; a bad file or limit refuses the goal. The event
  carries `span_s` and `t_last_s` (header stamp less `fit_age_s`) from fields the message already
  has: no interfaces change.
- `tools/human_catch_seed.py`: `rows` builds the rows file from per-Throw records (the probe's
  extraction from the bags, with the Fit re-run from the samples as `FlightFit.fit` does it), and
  `backtest` replays a law over rows and aims. It does not read a bag itself.

## Discussion

**Why a law of the error against lead, and not a constant offset, a drag number, or a Memory keyed on
where the thrower stood.** All four do about equally well at the committed aim on these two days,
because every aim was made at about 0.57 s of lead, so a constant fitted there is right there. They
differ at other leads, which is where re-aims are asked (0.3 to 0.5 s) and where a changed plan lead
would put the aim. Leave one Throw out on 2026-12-06, the share of aims within 35 mm at a fixed 0.30 s
lead is 35 of 35 plain against 23 of 35 with a constant learned at the aims (worse than plain); the
law holds every lead band (0.30 to 0.45 s: plain 67 %, law 92 %; 0.45 to 0.6 s: 15 % against 68 %;
0.6 to 0.75 s: 5 % against 37 %). A single drag number (constant horizontal acceleration) cannot fit
long leads even as an oracle: refitting each Throw with its own whole-flight acceleration leaves 81.6
mm at 0.70 to 0.85 s against 82.3 plain, because the acceleration changes through the flight; the
`lg^3` term carries that. The `landing_drag_k` evidence of 2026-12-01 said the same thing from the
other side (fitted k 0.013 to 0.061 across three bags). A Memory keyed on release position learns one
row per Throw and starts cold at every new standing place, and the release position predicts nothing
(each Throw's acceleration against release position, heading and speeds: |r| at most 0.43; a context
kernel no better than the pooled mean). The law learns from every revision of every Throw (15 to 25
rows each, self-measured, caught or not) with four numbers, in heading-relative axes that transfer.

**The back-test this unit reproduces** (`tools/human_catch_seed.py backtest` over
`tests/motion/data/human_catch_{rows,aims}_2026-12.csv`, aims within 35/45/55 mm):

| | probe (design note) | this code, probe config | this code, owner defaults |
|---|---|---|---|
| as flown 12-06 / 12-02 | 5/10/24, 4/9/15 | 5/10/24, 4/9/15 | (same) |
| sequential from empty, 12-06 | 22/29/34 | 22/29/34 | 20/29/34 |
| sequential from empty, 12-02 | 10/20/22 | 10/20/22 | 10/19/22 |
| frozen 12-02 to 12-06 | 23/30/34 | 23/30/34 | 23/29/34 |
| frozen 12-06 to 12-02 | 14/20/23 | 14/20/23 | 13/21/23 |

The probe configuration is the full law at every heading from the first Throw on, every truth kept.
The owner defaults lose two aims of the cold 12-06 run to the 3-Throw gate and the heading scale (the
first Throws get a damped or no correction) and one frozen 12-02 aim to the truth gate (three Throws
of the 63 have a truth extrapolated 148 ms or more; the design note said two).

**Tradeoffs accepted.** The ridge is the probe's lambda 2 in the units of the per-Throw weighted normal
matrix. The design note called it "worth 2 Throws"; on these rows one Throw adds about 0.28 to the
`q` diagonal and 0.08 to the `lg^3` one, so lambda 2 is worth about 7 Throws on `c2` and 26 on `c3`.
The back-test numbers are for lambda 2 as built. The row headings are stored in the schedule frame
(what the live query sees), so the heading evidence is relative to the robot, not to Mocap.

**What it does not fix.** Per-Throw scatter (about 26 by 22 mm sd at the plan lead remains: the
ceiling is about 22 to 23 of 35 within 35 mm on 12-06 numbers); late re-aims declined for lead or
refused for jerk; refusals outside the Catch box beyond the 35 mm edge aim (the box, the gate and every
limit are untouched); the Cup's capture radius and bounce-outs; Cup placement and the Mocap-to-Robot
frame; the cause of the time-varying acceleration (spin, drag or Mocap).

**Untested.** Throws from the opposite side (both Sittings lie inside one fan of headings, so a
world-fixed and a heading-relative effect cannot yet be told apart; the heading scale holds the
correction near zero there); the 2026-12-06 Cup placement (not measured: one `/robot_state` +
`/hand_telemetry` pass of that bag is the first step of the Sitting check); live truth and row
appending (Unit 2); the seed tool's bag front end (not built).

## Control-system check

The correction moves only the Landing xy the Catch is aimed at (z, arrival velocity and Landing time
are the Fit's), before `landing_drag_k` and the edge aim, on the first plan and on every re-aim target.
Association to the wait Site, the wait Site's running mean, the lob line's plan Fit and the re-aim
rule's lead read the raw Fit. A revision's correction depends only on its own lead from its last
sample, span and heading, so the same revision gives the same aim at plan time and at re-aim and no
correction can step between ticks for the same revision. Successive revisions have shorter leads and
smaller corrections, so the re-aim target moves smoothly toward the raw Fit as the ball comes down;
the re-aim's 50 mm lateral authority and its install gate judge it as before. The re-aim ask
comparison (`REAIM_ASK_TOL_MM`) compares a raw revision with the corrected aim the Catch holds, so with
the law on a declined ask prints its once-per-Throw line more often; the decision is unchanged. The
edge-aim rule sees the corrected point: a correction can move a Landing into the box (no clip, no
`SETTLE_SITE`) or out of it (clipped within 35 mm, else refused `SETTLE_SITE` by the install gate as
any Fit would be). The Feasibility gate, the Sitting limits and the Teensy guard judge the plan exactly
as before. No row content can give a NaN or an unbounded aim: rows must be finite to load, the fit
refuses a non-finite solution, any non-finite input gives zero, and the cap is the last operation (60
mm by default); the edge aim and the install gate then judge the capped point as they judge any Fit.

## Verification

GATE_PLACEHOLDER
