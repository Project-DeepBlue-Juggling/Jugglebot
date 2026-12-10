---
title: "A learned Landing correction for human Throws: the error-against-lead law, its rows file, the true crossing and the hook (Unit 1), then live truth, rows recorded during a Sitting and the law refitted between Throws (Unit 2), correction off by default"
type: feature
date: 2026-12-06
status: complete
phase: "learned human Catch, Units 1 and 2"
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
  - ros_ws/src/jugglebot_interfaces/msg/HumanThrowTruth.msg
  - ros_ws/src/jugglebot_interfaces/CMakeLists.txt
  - ros_ws/src/jugglebot/jugglebot/ball_tracker_node.py
  - ros_ws/src/jugglebot/jugglebot/tracking/ball.py
  - ros_ws/src/jugglebot/jugglebot/tracking/matcher.py
  - ros_ws/src/jugglebot/jugglebot/runtime_paths.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - tools/runtime_records.py
  - .gitignore
  - .claude/commands/sitting-debrief.md
  - tests/ros/conftest.py
  - tests/ros/test_ball_tracker_human_event.py
  - tests/ros/test_runtime_writes_untracked.py
  - tests/sim/test_runtime_records.py
  - logbook/2026-12-06-learned-human-catch.md
  - logbook/INDEX.md
---

# A learned Landing correction for human Throws (Units 1 and 2)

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
appending (Unit 2, below); the seed tool's bag front end (not built).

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

## What was built (Unit 2): the correction learns during a Sitting

- **Live truth, one interfaces change.** The truth needs the raw matched markers down to 45 mm above
  the Catch plane; the Tracker's Fit keeps samples only above its freeze floor (250 mm above the
  plane) and `/balls` carries the Kalman state, so no consumer of today's topics can compute it. The
  Tracker therefore computes it: `tracking/ball.py` gains `last_marker_mm` (set beside `last_seen` at
  both match sites in `matcher.py`), `crossing_truth.TruthCollector` opens one `CrossingTruth` per key
  at its first published `/human_throws` event, feeds it each frame's raw marker and finishes it once
  (cut, track gone, next flight, or 0.3 s with no sample), and `ball_tracker_node._step_human_truth`
  publishes it on the new topic `/human_throw_truth` as the new message `HumanThrowTruth` (crossing
  xy world, plane z, crossing time, extrapolation, window and sample counts, reason). A failure there
  is logged once and stops only the truth (`/balls` and `/human_throws` go on). The topic is in the
  bag list; the test mock is in `tests/ros/conftest.py`. **Both `jugglebot_interfaces` and
  `jugglebot` must be rebuilt** (`colcon build --packages-select jugglebot_interfaces jugglebot`).
- **Rows during a Sitting.** `human_catch_learner.ThrowRecorder` keeps each key's revisions as
  published (schedule frame, uncorrected) from `_on_human_throw`; `skill_node._on_human_truth` turns
  them into rows against the truth (moved into the schedule frame by the same `_world_to_schedule` as
  the Landing), with the aim the Catch held (`ctx.latest` while catching, else the `ThrowEnd` noted at
  retire) and an outcome word (`CATCHING`, the lob line's outcome, or `UNCLAIMED`). Rows for every
  human Throw this Attempt saw, caught, missed, refused or never claimed; a truth gated `EXTRAP`
  still gives rows (the law's gate drops them, as for the seed); `SAMPLES`, `NO_CROSSING` and
  `NO_SAMPLES` give none.
- **The file.** `runtime_paths.live_human_catch_path`: the runtime copy
  `temp/runtime/learn/<plant_id>/human_catch_v1.csv`, seeded from the tracked
  `temp/learn/<plant_id>/human_catch_v1.csv` with a `.seed` that counts rows, as the Memory.
  `tools/runtime_records.py` lists it (`human_catch <plant_id>`, for `jugglebot` always) and merges it
  by the Memory's append-only rule; `.gitignore` re-includes `temp/learn/jugglebot/human_catch_v1.csv`
  so the debrief can commit it; the debrief command names it. Unit 1's goal-start load now reads the
  runtime copy (seeded), not the tracked file.
- **Write and refit off the tick.** `_hc_learn_submit` hands the append and the refit to one worker
  thread (`hc_learn`). A write failure is one WARN (`HUMAN-CATCH-ROWS-NOT-WRITTEN`) and the law stays
  as it was. Learning on, the worker refits on every row and calls `HumanCatchPolicy.set_landing_law`.
- **Frozen per Throw.** `HumanCatchPolicy.law_for(key)` snapshots the law at a Throw's first correction
  (its claim) and every later revision of that Throw uses it; a refit only reaches Throws claimed
  after it.
- **Parameters.** `human_catch_learn_record` (default true): record rows whatever
  `human_catch_learned_landing` says. Both false: nothing is read or written. Record only: the goal
  never refuses on a bad rows file (one WARN, the Attempt runs unrecorded); learning on it still
  refuses. Learning on, record off: Unit 1's frozen law.
- **Operator lines.** Goal start: `HUMAN-CATCH-LAW rows=.. throws=.. ... correction=active|inactive (n of
  min 3 Throws) record=on` or `HUMAN-CATCH-LAW record-only rows=.. correction=off ... record=on`. Per
  claimed Throw while a law is in force: `HUMAN-CATCH-LEARNED ... corrected by (dx, dy) mm = along ..
  across .. mm of its heading, heading evidence .., law from N Throws (M rows), min 3`, or `... not
  corrected: correction inactive; ...`. After each Throw: `HUMAN-CATCH-TRUTH id .. seq ..
  crossing=(x,y) extrap_ms=.. aim=(x,y) err_aim=(dx,dy) |e|=.. corr=(dx,dy) w=.. rows=+n/N
  law_throws=.. active=yes|no learning|record-only`, or `... none reason=SAMPLES (no rows)`.
- **The ridge, documented not changed.** `LawConfig`, the `_HC_LEARN_NAMES` comment and I-LEARN-3 now
  say what ridge 2 means: about 7 learned Throws of weight on `c2` and 25 on `c3` on the 2026-12 rows
  (re-measured: 0.286 and 0.079 per Throw, 60 Throws, 942 rows after the gates).

**Discussion (Unit 2).** *Where the truth is made:* skill_node has the revisions but not the raw
samples, and the Tracker has the samples but not the schedule frame, the aim or the file. Computing
the truth in the Tracker and the rows in skill_node keeps each fact where it already lives, at the
cost of one message type (a rebuild of both packages); re-deriving raw samples in skill_node from
`/mocap_data` would have duplicated the Tracker's association, and the Kalman positions on `/balls`
would have biased the truth with the filter's lag. *Why a worker thread:* every skill_node
subscription shares one mutually exclusive callback group, so an `fsync`-class stall in a callback
would delay `/balls` and `/human_throws` for the next Throw; on the tick it would delay the plan. *Why
freeze per Throw, not swap only between Throws:* a truth can arrive while the next Throw is already
claimed; the snapshot makes "never under a committed Catch" hold whatever the order, and the swap
itself needs no phase check. *Why record by default:* recording reads a topic and appends a file on
its own thread and never reaches an aim (the record-only test pins the Catch at the Fit, bit for bit,
and no extra install), so the first flight collects live rows and the A/B is one parameter.
*Accepted:* the live `span_s` is the surviving-sample span after the Fit's residual gate, while the
seed rows used the window span (Unit 1's note), so live and seed rows differ slightly in `span`; check
on the first Sitting's rows. A goal that starts while the previous Attempt's last write is still
queued loads the file without those rows until the next goal (one worker serialises the writes).

## Control-system check (Unit 2)

Nothing on the 40 Hz emit path or the planning path waits on the rows file: the emitter is its own
worker process and never sees this code; the tick never calls the truth path; the truth callback does
O(revisions) arithmetic under `_reload_lock` (no I/O) and submits; the append, the `ensure_seeded`
stat calls and the refit run on the `hc_learn` thread, which takes `_reload_lock` only for the
pointer swap. The refit is Python and numpy on at most a few thousand rows (a few ms), so the tick can
see at most the interpreter's switch interval (5 ms) of GIL wait while it runs, once per Throw, after
the truth. A refit never changes a committed Catch's aim or its re-aims (`law_for`), so there is no
step in a plan in flight from learning; the next Throw's first plan uses the new law through the same
path, cap and gates as Unit 1. Recording only changes nothing that moves. In the Tracker the collector
adds one O(1) append per served ball per frame and one 3-axis least squares per flight at its end,
inside a guard that cannot raise into the Mocap callback.

## Audit fixes (2026-12-07)

- Hostile rows: `error_features` uses `lg * lg * lg` (no OverflowError), rows with `lg_s` or
  `span_s` outside [0, 5] s are dropped and counted (the 999 bag rows peak at 0.93 s), and
  `_hc_learn_open` fits inside its try, so any exception refuses the goal by name (record only: one
  WARN, unrecorded).
- Drag: live rows (`ThrowRecorder`, the raw Fit) and seed rows (`tools/human_catch_seed.py`, a
  gravity-only refit) are both errors of the Fit WITHOUT `landing_drag_k`, so an active law now
  replaces the drag term (`learned_replaces_drag`, one WARN at goal start). `landing_drag_k` defaults
  to 0, so this was latent. `CrossingTruth` keeps only its 0.15 s window (a Ball held above the plane
  no longer grows the sample list); the HOP-COMMAND text for an old-API Learner says no row.

## Verification

Full-tier gate on the integration branch offline/fixes-2026-12-06-int-audit at d94f529e (this change merged with the other four of 2026-12-06), run 2026-12-07, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`: parallel phase 13,012 passed, 58 skipped, 1 xfailed in 1008.51 s; serial phase 18 passed; RESULT PASS. An earlier run on 863b64ad (2026-12-07) failed with 222 failures in four classes, each fixed on the branch before this run. Not yet flown.

- Integration gate (2026-12-07): `ros_ws/docs/choreography.md` lacked the new `human_throw_truth` topic (`ball_tracker_node` to `skill_node`, `HumanThrowTruth`); regenerated with `python tools/gen_choreography_map.py`, a 6-line addition and nothing else.
- `python -m pytest tests/ros/test_choreography_map.py -q` (2026-12-07): **29 passed in 14.06 s**.
