---
title: Learner efficacy - measure the launch term (a floor of this Hand); Learner correctness; Catch robustness
created: 2026-11-24
status: completed
archived: 2026-12-06
completed: 2026-12-06
owner: Harrison
last_updated: 2026-12-06
pathway: learner-generalisation
branch: main
scope: >-
  Fewer Attempts lost to Throw accuracy. Re-scoped 2026-11-25 after E0 (owner): the launch term is a
  property of the ball leaving the Cup, so the plan measures it on the robot's Hand (a Self-throw baseline). E1 found about 15 mm/s per axis,
  accepted 2026-11-28 as this Hand's floor (E4 retired); the Catch absorbs it. The Learner keeps only its two correctness fixes; the transit
  term, yaw, the shrinkage estimator and the IMU study are retired from this plan and stay as Items.
steps:
  - {id: PE0, title: Unsettled-ball test from existing bags, kind: phase, status: complete, completed: 2026-11-25, effort: m, hardware: none}
  - {id: PE1, title: Launch baseline on the robot's Hand, kind: phase, status: complete, completed: 2026-11-27, effort: s, hardware: robot}
  - {id: PE2, title: Learner correctness fixes, kind: phase, status: complete, completed: 2026-11-28, effort: m, hardware: none}
  - {id: PE3, title: The transit term and yaw, kind: phase, status: retired, date: 2026-11-25, effort: l, hardware: robot}
  - {id: PE4, title: Hand change against the baseline, kind: phase, status: retired, date: 2026-11-28, effort: m, hardware: robot}
  - {id: PE5, title: Catch-side robustness, kind: phase, status: complete, completed: 2026-12-06, effort: m, hardware: robot}
  - {id: PE6, title: The Platform IMU's part, kind: phase, status: retired, date: 2026-11-25, effort: m, hardware: robot}
  - {id: PE7, title: Close-out, kind: phase, status: complete, completed: 2026-11-28, effort: s, hardware: none}
related_logbook:
  - 2026-11-24-learner-efficacy-review-and-scatter-decomposition.md
  - 2026-11-25-learner-efficacy-e0-unsettled-ball-test.md
  - 2026-11-27-learner-efficacy-e1-launch-baseline.md
  - 2026-11-26-plant-model-lateral-law-per-release-kind.md
  - 2026-11-27-plant-model-process-noise-on-b.md
  - 2026-11-28-learner-efficacy-close-out.md
  - 2026-12-06-sitting-debrief.md
  - 2026-12-06-sitting-debrief-2.md
  - 2026-12-06-learner-efficacy-archived-pway-2-closed.md
related_code:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/{learner,plant_model,memory,executor,schedule}.py (Learner.command at learner.py:296, the most-recent-k selection at learner.py:270, the exact-match key at learner.py:261, SkillExecutor._command_u, the yaw refusal BEAT_YAW_NOT_SUPPORTED at schedule.py:822 and :1507)
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md (I-LEARN-1, I-BEAT-1)
  - tests/motion/test_plant_model.py (line 206 is the only far-Site guard test)
  - tools/probes/release_settle_bag_probe.py (E0's release-state and settle-measure extractor), temp/learn/jugglebot/memory_v2.csv
---

# Learner efficacy

## Archival note (2026-12-06)

Archived as completed (owner, 2026-12-06) together with PWAY-2. Shipped: the launch scatter measured and traced to the release (E0, E1: about 15 mm/s per axis, this Hand's floor), the Learner's two correctness fixes and the lateral law per release kind (E2), the 15 mm outward Catch authority with its refusal above it (E5; the 25 mm trial failed, BUG-78 passed at 15 mm), the INVARIANTS rows (E7). E3, E4 and E6 were retired. Not demonstrated: fewer Attempts lost to Throw accuracy (the two Sittings of 2026-12-06 lost about 5 Attempts per 100 Throws, to a lost ball in nearly every case). Residue: the bounce-out causes are not pursued and the four inherited items of § 8 are dropped, none filed (owner). BUG-79 moved to the two-ball-oval Pathway; FEAT-65 and IDEA-31 are parentless. Loss-rate work is carried by BUG-74 (in progress), BUG-186 (inbox) and PWAY-8. Entry: `logbook/2026-12-06-learner-efficacy-archived-pway-2-closed.md`.

Branch `main`. Follow-on to `plans/archived/learner-generalisation.md`, whose step P5 it replaces. Same
Pathway (PWAY-2, `map/pathway-learner-generalisation.md`). The narrative of the review that produced this
plan (eight read-only studies, 2026-11-23, one hypothesis withdrawn) is in
`logbook/2026-11-24-learner-efficacy-review-and-scatter-decomposition.md`; this file keeps decisions,
interfaces and status. Every number below is a study's own and was not independently re-verified.

## 1. Context

The question (owner, 2026-11-23): the front page said PWAY-2 was at "P5 Close-out". It was formally true
and substantively misleading: P5 held most of the Destination's hardware proof, and the Learner as built
cannot deliver the efficacy the owner wants. What stands (box retirement, the global plant model f0 with K
1.077-1.088 over 7 flying days, polygon_walk 25/25 on 2026-11-20) is not reopened.

What the review found:

- **The scatter is not predictable from what the Learner sees.** Over 2,051 live Memory rows (CV grouped by
  Attempt and by day) the best held-out R2 of the model-only error from every pre-Throw column plus history
  is x +0.044, y -0.016, Apex -0.028: a ceiling of 2-4 % rms on x and nothing on y or Apex. Landing error sd
  is x 21.1 / y 20.3 mm, Apex robust sd 15 mm, flat by Throw index (27.0 mm at Throw 1, 27.1 mm from Throw 21).
  Without the residual correction lateral rms is 29.7 mm against 29.2 mm actual.
- **Variance by source** (mm sd, x / y / Apex): between-day 1.5 / 2.0 / 0.4; between-Attempt 1.8 / 1.4 / 3.6;
  between-configuration 6.9 / 3.8 / 4.4; slow within-Attempt about 0; white 19.9 / 19.3 / 17.2.
- **Release-state decomposition from bags** (held-out R2 of lateral landing error x / y within Attempt by
  Site groups; n=205 Self-throw 2026-11-06, n=129 Columns 2026-11-20):

| Covariate set | 11-06 | 11-20 |
|---|---|---|
| Mocap full-flight landing to Memory landing (Tracker check) | 0.96 / 0.95 | 0.99 / 0.98 |
| Ball launch state (release position + launch velocity) | 0.82 / 0.78 | 0.85 / 0.87 |
| Commanded Cup position + velocity at release | 0.10 / -0.04 | 0.02 / -0.06 |
| Measured Platform error (Mocap velocity, tilt, tilt rate vs command) | 0.16 / 0.05 | 0.34 / 0.26 |
| Hand velocity/position error; release dz; transit; seat | <= 0.03 | <= 0 |
| g: ball launch velocity minus (commanded Cup + measured Platform error) | 0.50 / 0.69 | 0.35 / 0.42 |
| Command + Platform error + g + release position | 0.93 / 0.88 | 0.93 / 0.92 |

  g is about 16 mm/s per axis (about 14 mm of landing), random (lag-1 |r| <= 0.11) and invisible in the
  Platform's measured motion. The Tracker is cleared (2-4 mm of the full-flight fit). The hypothesis that the
  Platform is still settling at release after the lateral move was withdrawn: release state explained 5-34 %,
  transit nothing measurable, and the pre-registered rule (if release state explained most of the variance a
  two-stage learner would lead) did not fire.
- **Limits of the evidence.** Two Sittings carry the release decomposition (n=205, n=129); five others, the IMU
  and carried Throws are not covered; targets y_d are inferred and Attempt boundaries come from 120 s gaps; the
  replay is a prediction-quality test with no confidence intervals; the Platform velocity errors are upper bounds.
- **Owner's physical account (2026-11-24).** No lateral play in the Hand carriage; the Cup is a rigid cone; a
  ball that has not settled can circle inside it, usually for no more than about a second. The owner strongly
  suspects this is the primary cause of Throws leaving in an unexpected direction, and has Cup hardware ideas
  (not specified). Markers cannot easily go on the robot's Cup and an IMU cannot go on the Cup; markers can go
  on the bench Hand. This is a hypothesis, untested: E0 and E1 test it.
- **Attempt-end census** (149 ends: four 2026-11-06 sets, 11-07, 11-18): Throw accuracy 35 % strict, 46 %
  ceiling (landing far or beyond the Catch clamp 19 %, mid-air collision 16 %, smooth miss unresolved 11 %);
  on-target ball bounced out or lost at the Catch 18 %; planner, lane stops, admissibility refusals and Leg
  separation 21 %; drive fault 5 %; unknown 9 %; Ball Butler 1 %. Tails kill: colliding flights 60-78 mm off a
  straight line, nine lost flights >= 100 mm off on 11-18.
- **Learner defects** (code review, file:line in the logbook entry): A, the 16 most recent rows rather than
  the nearest 16 (49 % of queries get under half the evidence nearest-k would give); B, the far-Site guard
  fails on long single-Site memories (b forgets, s does not; past about 150 rows an invented slope is
  applied, -18.7 mm at x = +0.125 on a real oval-only memory); C, f0 pools carried and free_cup rows (607
  oval rows move the applied offset at the +62.5 mm Site from -3.3 to +4.8 mm). Memories are siloed per plant
  (23 under `temp/learn`), so cross-Pattern sharing has never happened on hardware.
- **Jerk is not a Learner matter**: landing offset explains <= 10 % of peak acceleration or jerk. Recorded as
  an Item (IDEA-29), not a step.

## 2. Owner decisions 2026-11-23/24

- The heart is now learner efficacy: "the heart is getting the learner working better"; attempt at once and
  change mid-Pattern "are nice and I'm glad we have them".
- The scatter is "very largely plant, and it could (/should) be improved".
- A fresh plant per experiment was not deliberate; "happy to stop doing this".
- An arrival term: "wouldn't be a bad idea to add a term for this to our learner".
- Re-scope: keep the same Pathway (PWAY-2), written up as a new plan. Write-up and commit approved.

**2026-11-25, after E0.** "It might not be worth going too deep down this rabbit hole ... the true solution
here would be a fix to the hand itself." The plan is cut to what can move repeatability: a launch baseline
(E1, moved from the bench Hand to the robot's Hand the same day), a Hand change judged against it (E4), the Catch (E5), and the Learner's two correctness bugs (E2).
The owner's account stands as his prediction for E1: the scatter comes mostly from the ball not seating
properly during the Dwell, so a hand-placed, settled ball should show little of it. E0's reading predicts the
opposite (the term arises at separation, and Throws from rest on the robot carry about the same g). E1 is
built to tell the two apart.

## 3. What this plan does not do

- **A mid-Pattern operator channel on the robot** and **per-Site xy**: unbuilt by owner priority (2026-11-23).
- **The transit term, yaw, the shrinkage estimator and the IMU study** (retired 2026-11-25, see E3, E6 and
  E2): none can be felt while the scatter is about 20 mm sd. They stay as Items (BUG-79, IDEA-12, IDEA-18,
  FEAT-65, IDEA-27) and are worth reopening only if something new cuts the launch scatter (E4 is retired; the floor stands).
- **The Pathway's Destination was narrowed 2026-11-28 (owner)** to match: no bias for new configurations or
  yaw, and carried Throws only as far as BUG-138. Those stay as Items.
- Reducing scatter by a better landing-space law: the ceiling is 2-4 %.
- Jerk and Leg-separation roughness (BUG-72). (The 15 mm outward-authority trial is in scope, under E5.)

## 4. Phase summary

Step ids: the frontmatter ids are `PE0` to `PE7` (a constraint of the plan tooling); prose, the logbook entry and the Items say E0 to E7 for the same steps.

| Phase | Scope | Hardware | Status | Decides |
|---|---|---|---|---|
| E0 | Unsettled-ball test from existing bags | none | COMPLETE 2026-11-25: BETWEEN, leaning against | what E1 asks |
| E1 | Launch baseline on the robot's Hand (FEAT-68, report FEAT-67) | robot | COMPLETE 2026-11-27 | separation; baseline 15 mm/s per axis in every block |
| E2 | Learner correctness fixes (BUG-137, BUG-138, one Memory) | none | COMPLETE 2026-11-28: fixes merged, one-Memory rule written (I-LEARN-1), first flight passed (BUG-158: 10 Attempts, Memory loaded with 0 unusable rows, no Learner refusal, landing error unchanged) | nothing downstream; independent |
| E3 | The transit term and yaw | robot | RETIRED 2026-11-25 | - |
| E4 | Hand change against the baseline | robot | RETIRED 2026-11-28 | - |
| E5 | Catch-side robustness | robot | COMPLETE 2026-12-06: the 15 mm trial flew (2026-11-28, 0 of 105 Landing Catches missed), the 25 mm trial failed (BUG-78, BUG-163), BUG-78 passed at 15 mm 2026-12-06; the bounce-out causes are NOT PURSUED (owner) | none: no Item filed |
| E6 | The Platform IMU's part | robot | RETIRED 2026-11-25 | - |
| E7 | Close-out | none | COMPLETE 2026-11-28 | archive of this plan, once E2's first flight and E5's trial have flown |

Order: BUG-158 flew first (passed 2026-11-28), then the 15 mm trial; the 25 mm trial (BUG-78) flies after BUG-160's Feed bias trim so the two are not confounded.

## 5. Phases in detail

### Phase E0: Unsettled-ball test from existing bags — COMPLETE 2026-11-25

**Purpose.** Without it E1 and E4 are built on the owner's strong suspicion alone. It prevents a Cup
hardware change aimed at a term that the existing data would have shown to be elsewhere.

**Preconditions.** None. Bags and scripts: `temp/analysis/learner-review-2026-11-23/release/` in the
checkout `~/Desktop/Jugglebot` (local, gitignored).

**Work.** Test whether ball motion relative to the Cup before release (Mocap ball marker in the
Platform/Cup frame over the last 100-500 ms, Hand ball sensor state and settle time, time since the Catch,
Dwell) predicts g and the >= 60 mm tails. Promote the reusable extractors to `tools/probes/` per
`tools/probes/README.md`. Known limit: rim occlusion of the marker in the Cup (the 2026-11-23 check of the
last 35 ms gave r 0.09-0.48 with g, inconclusive).

**Criterion (pre-registered in the review).** SUPPORTED if a settle measure explains >= 30 % of g's variance
held out, or separates the >= 60 mm tail from the rest at AUC >= 0.75. NOT SUPPORTED if < 10 % and
AUC < 0.6 on >= 300 Throws including carried Throws and Dwell <= 0.32. Between the two: go to E1 for a direct
measurement.

**Hardware and safety.** None; read-only. The 2026-11-23 sample had no carried Throws and did not cover
Sittings 11-07, 11-08, 11-10, 11-13, 11-18, which is why the >= 300 Throws including carried is required.

**Decides.** SUPPORTED: E1 measures the size, E4 is aimed at settling. NOT SUPPORTED: g stays unexplained,
E1 is dropped or becomes a pure seat-sensitivity study, E4 reconsiders (in-flight curvature, spin).

**Outcome (2026-11-25): BETWEEN, leaning NOT SUPPORTED.** 28 settle measures on 3,950 Throws from 21 bags
(3,125 with g; 1,154 carried, 1,971 at Dwell <= 0.32), Sitting 2026-11-18 held out
(`logbook/2026-11-25-learner-efficacy-e0-unsettled-ball-test.md`). No measure reaches SUPPORTED: best on the
held-out Sitting 4 % of g (Memory seat offset), a 10-12 % variance drop (Catch entry radius), AUC 0.72 on 9 far
Throws. Every velocity and offset measure is at zero (-0.6 to +2 % of g): in the last 35 ms the ball's centre moves against the Cup at
2.6 / 3.6 mm/s, the noise floor of a rested ball, against a g of 18.0 / 17.1 mm/s, so a circling centre is not the
source of g. Not NOT SUPPORTED by the letter: Throws from rest show 27 % less g variance than running Throws of
matching configuration (95 % CI 2-46 %, n=81, median unchanged; pooled across Sittings, and reversed in the two
Sittings that hold both kinds in one configuration), and off-axis Catches are followed by slightly
larger g. Separate result: g appears in the 35 ms after the announced release (the ball's velocity against the
Cup there explains 20-22 % of g; before release, 0 %). **Phase E1 cleared to start**, re-scoped
2026-11-25 as a launch baseline on the robot's Hand that tests the owner's seating account against this reading. On
the bags a perfect settle fix is bounded at about a quarter of g's variance (17 to about 14.5 mm/s).

### Phase E1: Launch baseline on the robot's Hand — COMPLETE 2026-11-27

**Purpose.** A number for the launch scatter of the current Cup, and a test that tells the owner's account
(poor seating during the Dwell) from E0's reading (the release contact at separation). Without it a Hand
change cannot be judged: Attempt length is too noisy to show whether a Cup change worked.

**Where (owner, 2026-11-25).** The robot's Hand, not the bench Hand: the bench Hand has no ball sensor, so
it cannot throw a fixed time after the ball lands. On the robot the Throw is the real one, the bag already
holds everything `tools/probes/release_settle_bag_probe.py` needs, and no markers go on the Hand.

**Work.** FEAT-68 is the Sitting row: Self-throw at one Site, Apex 1.00 m, Platform Active and Level, on a
scratch plant. Block S: 30 one-Throw Attempts with the ball hand-placed and rested 3 s. Blocks D27, D50,
D100: about 66 running Throws each at Dwell 0.27, 0.50 and 1.00 s, flown in two mirrored halves. FEAT-67
builds the per-block report. All eight goals were rehearsed offline at the default limits on 2026-11-25
(`nomination OK`).

**Criterion (pre-registered 2026-11-25, before any Throw).** The figure is the sd per axis of the lateral
launch velocity about its block mean, with the measured Platform motion removed; about 17 mm/s on the E0
bags.
- **Seating (the owner's account):** S at 6 mm/s or less AND D27 at twice S's variance or more, falling as
  the Dwell grows. E4 then targets seating: a Cup that seats the ball faster, or a Catch that lands it
  on-axis.
- **Separation (E0's reading):** S at 12 mm/s or more, with D27, D50 and D100 within 1.5 times S's
  variance. E4 then targets the release: Cup geometry and surface at the contact, Hand deceleration.
- **Mixed:** anything between, reported with both shares.

**Hardware and safety.** Robot, an ordinary Self-throw Sitting; `./run_tests.sh --full` first, and the row's
own nominate calls are its rehearsal at the live limits. The robot Hand motor has slid roughly since the
2026-11-20 overheat: this measures that Hand, and a repair before E4 means re-flying the row first.

**Decides.** What E4 changes, and the numbers each Hand iteration is judged against.

**Result (2026-11-27, `logbook/2026-11-27-learner-efficacy-e1-launch-baseline.md`).** Separation on the
point estimates (the ratio intervals reach 1.52 to 1.62 against 1.5); seating is rejected outright. Launch sd
per axis, Platform-corrected: S 14.9 mm/s (95 % 12.2..17.2), D27 15.5, D50 14.7, D100 15.0; variance against
S 1.08, 0.98 and 1.01. Landing sd 14 to 17 mm per axis in every block. The ball is at rest in the Cup before
release in every block. The measured Platform motion explains about a fifth of block S's variance and yaw
none. Not measured: the Cup's own lateral motion against the Platform during the stroke. **Owner, 2026-11-28: about 15 mm/s is accepted as the launch-scatter floor of this Hand** (see E4).

### Phase E2: Learner correctness fixes

**Purpose.** Two measured faults make the Learner wrong in ways that do not depend on scatter: the far-Site
guard can apply a slope with no rows behind it (-18.7 mm at x = +0.125 on a real oval-only Memory), and oval
rows move Columns commands (the applied offset at the +62.5 mm Site moves from -3.3 to +4.8 mm).

**Preconditions.** None. **Safety-bearing: this changes commanded u.**

**Work.**
- (a) BUG-137. Fix the far-Site guard and pin it with a long single-Site test, at 60 rows and past 150.
- (b) BUG-138. Split or term the plant model by release kind: theta must not be pooled across carried and
  free_cup rows.
- (c) One Memory for the robot: plant `jugglebot` always, a new plant only when hardware physically changes
  (ball type, Hand motor, recalibration, a new Cup); experiments load the main Memory and write
  to a scratch copy.
- (d) Tests for the two fixes: a long single-Site memory against the guard, leakage between release kinds.

Retired from this step 2026-11-25: the shrinkage estimator (FEAT-65, stays an Item; it buys a quieter
command, not accuracy) and the transfer, out-of-family and closed-loop tests that went with it.

**Control-implication walk-through (required before the code lands).** One Throw cycle step by step:
`executor._command_u` builds the context, `Learner.command` returns u_m = f0^-1(y_d) plus the residual
clipped about u_m (cap 30 mm lateral, 20 mm Apex), the executor installs u in the Segment's release. Both
fixes change u_m only. They must keep (i) identity at an empty Memory, (ii) the cap about the MODEL command
(I-LEARN-1), (iii) install-time `validate_cycle` and the Teensy `MAX_DEVIATION` guard on the path. Failure
mode to test: a step in u between consecutive Throws when the guard switches. Nothing in the 40 Hz tick
changes; the Learner runs at command time.

**Criterion (proposed, owner to confirm).** Both new tests pass; sequential replay rms no worse than
production on every axis; sim gate green; first flown as a normal Columns Attempt.

**Hardware and safety.** None to build. `./run_tests.sh --full` before the commit, the sim gate
(`sim/skills_gate.py`) green, and a dress rehearsal against the live `/robot_state` on the loaded Jetson
before any Sitting that flies it. Wrap every run in `flock /tmp/jugglebot-tests.lock`.

**Decides.** Nothing downstream; E7's I-LEARN-1 row describes the result.

**Status (2026-11-28).** (a) BUG-137 is on main. (b) BUG-138 merged 2026-11-28 as TKT-93 option 3 (K shared,
the lateral law per release kind), together with BUG-139 (process noise on b in each kind's filter); (d) their
tests are in. On the live Memory (5,811 rows) the next launch's command moves by at most 3.9 mm (the +125 mm
Site) and 0.3 mm at the +/-62.5 mm Sites; replay rms 23.86 / 22.42 / 21.00 mm against 23.86 / 22.41 / 21.00,
accepted by the owner as no worse. `./run_tests.sh --full` and the sim gate ran green but for one stale
source-scan test, fixed. A cold release kind's 100 mm gate is left pinned and filed as BUG-153 (owner).
(c) written 2026-11-28 (owner-agreed), in I-LEARN-1: plant `jugglebot` always; a new plant only when the hardware physically changes (ball type, Hand motor, recalibration, a new Cup); an experiment loads the main Memory and writes to a scratch copy, made by `tools/memory_scratch.py` (copies the main plant's Memory CSV under `temp/runtime/learn/` to a scratch plant name and refuses to overwrite; the scratch plant gets an empty seed, so the debrief merge archives its rows on their own and never touches the main plant). Owed on the robot: a `/skills/nominate` rehearsal with the launch up and Homed, and a first normal Columns Attempt, both in BUG-158's Sitting row. Entries: `logbook/2026-11-26-plant-model-lateral-law-per-release-kind.md`,
`logbook/2026-11-27-plant-model-process-noise-on-b.md`.

### Phase E3: The transit term and yaw — RETIRED 2026-11-25

Retired by the re-scope (owner, 2026-11-25). The expected gain is a bias of 9-15 mm on two-ball Throws under
about 20 mm sd of scatter, which barely moves the rms. BUG-79, IDEA-12 and IDEA-18 stay open as Items;
`BEAT_YAW_NOT_SUPPORTED` (schedule.py:822, :1507) stays. **What would reopen it:** a cut in the launch scatter
(E4 is retired, so a new cause found) large enough that the bias is a visible share of the landing error.

### Phase E4: Hand change against the baseline — RETIRED 2026-11-28

Retired by the owner after E1. The launch scatter, about 15 mm/s per axis (landing sd 14 to 17 mm), is
accepted as the floor of this Hand. Why: the Cup cannot move sideways against the Platform during the stroke
and the Hand is stiff and symmetric; no marker can go on the Hand; the ball is wholly covered in
retroreflective tape. There is nothing left to measure or change on the Hand side. The scatter is angular
(about 0.2 degrees), so landing scatter grows with flight time: a lower Apex lands tighter.

**What would reopen it.** The one unflown idea is a ball-orientation check, not filed as an Item. Mark the ball
with a pen, for the operator's eye. Place it in one orientation for 30 settled one-Throw Attempts, then rotated
90 degrees for 30 more. If the launch direction follows the mark, the ball is the cause. Also: a Hand repair or
a new Cup, which means re-flying FEAT-68's row first.

### Phase E5: Catch-side robustness

**Purpose.** Scatter that is random has to be absorbed at the Catch, or it keeps ending Attempts: outward
Catch authority is 10 mm (35 mm inward) against about 20 mm sd, and on-target bounce-outs are 18 % of ends
(6 of 11 diagnosed entered 3-15 mm from the Cup axis; 10 of 11 were Ball 2; two far Throws followed a
late-seating Catch). E1 did not support the seating account (2026-11-27) and E4 is retired, so the scatter is a floor and
this step stands on absorbing it at the Catch.

**Preconditions.** None beyond E1's result. BUG-158 flew first (passed 2026-11-28).

**Work.** The 15 mm outward-authority trial flew 2026-11-28 (leaning positive; the clamp still bound the median demand of 20 mm). Owner, 2026-11-28: try 25 mm next. It flew that evening and FAILED: a late re-aim passed every Leg limit and Leg 1 separated from the Base (BUG-78, BUG-163). Owner, 2026-11-29: the default becomes 15 mm (a value above it refused) and the Leg acceleration limit 5200 mm/s^2; BUG-160's Feed trim also failed, so BB's aim table is refitted first and BUG-78 re-flies at 15 mm after it. Then the bounce-out causes.

**Hardware and safety.** Robot; the Catch clamp is a safety-adjacent bound, so a change is analysed against
`validate_cycle` and the Teensy `MAX_DEVIATION` guard first.

**Outcome (2026-12-06).** BUG-158 passed 2026-11-28; BUG-160 (Ball Butler aim learner, median Feed offset 9.5 / 5.8 mm), BUG-161, BUG-163, BUG-165 and BUG-153 are complete. BUG-78 passed at the Sitting of 2026-12-06 by owner ruling: 16 fed Columns Attempts at 15 mm outward Catch authority, planned Leg acceleration at most 4924 mm/s^2 over 385 installed Catches, tilt at most 0.22 deg above hold, no Guard latch (Leg 2 Base joint audibly lifted and reseated on some hard Catches, documented, not acted on). Still, the two Sittings of 2026-12-06 (28 Attempts and 571 Throws in the first; 27 Columns Attempts and 567 Throws in the second) lost about 5 Attempts per 100 Throws, to a lost ball in nearly every case (each debrief records two ABORTED_NO_RELEASE ends, BUG-183), against a mean run of about 22 Throws, about 4.5 per 100, in the endurance set of 2026-11-06 (a rough comparison, not like for like); the rate is not lower. **Decision (owner, 2026-12-06): the bounce-out causes are NOT PURSUED and no Item is filed** (BUG-78's 300 Hz replay of 2026-11-25 found no feature separating the 32 final missed Catches from 338 caught entries).

**Decides.** Whether these become Items: no.

### Phase E6: The Platform IMU's part — RETIRED 2026-11-25

Retired by the re-scope (owner, 2026-11-25): the IMU cannot see the ball against the Cup, and E0 placed the
launch term there. IDEA-27 (the ring at Dwell 0.40) stays on `plans/parked/carry-ring-zvd.md`. **What would
reopen it:** an Apex-scatter question, which this plan no longer carries.

### Phase E7: Close-out — COMPLETE 2026-11-28

**Purpose.** Leave the normative rows true to what was built.

**Done** (`ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md`): the new row I-LEARN-2 (the Learner's
lateral authority is a Learner bound, never an actuator bound; widening c_max is safe only while install-time
`validate_cycle` and the Teensy `MAX_DEVIATION` guard stay on the path); I-BEAT-1's yaw clause re-pointed to
IDEA-12; I-LEARN-1's stale "verified at the plan's P5" clause replaced by the one-Memory rule. The oval on the
shared Memory (old P5 item 4) is not flown under this plan: it needs `compile_oval` on `compile_beats`, which
does not exist, and is IDEA-31 with E2(b) as its precondition. PWAY-2's Destination was narrowed (§ 3).

**Decides.** Archive of this plan: archived 2026-12-06 (BUG-158 and BUG-78's trial have flown).

## 6. Mapping from the old plan's P5

| Old P5 item | Disposition |
|---|---|
| 1 Arrival pull (BUG-79) | Retired with E3 (2026-11-25); the Item stays open |
| 2 Per-beat yaw (IDEA-12) | Retired with E3 (2026-11-25); the Item stays open |
| 3 Mid-Pattern change on the robot | Not pursued (owner priority 2026-11-23); see § 3 |
| 4 The oval on the shared Memory | IDEA-31 (filed 2026-11-28), conditional on E2(b) |
| 5 INVARIANTS rows | E7 |

The old plan's stance "stays open until these have flown" (owner, 2026-11-06) was reversed by the owner on
2026-11-24: the old plan is archived as superseded in part by this one.

## 7. Open questions

All answered. 1: PWAY-2's Destination was narrowed (owner, 2026-11-28; § 3). 2: E4's criterion is moot, E4
is retired (owner, 2026-11-28). 3: E2's replay gate (rms no worse on every axis) was accepted by the owner
on 2026-11-28 as no worse.

Answered 2026-11-24 (owner): Mocap will cover the bench Hand (E1); E5 stays in this plan;
`learner-generalisation.md` is archived. Answered 2026-11-25 (owner): the re-scope of § 2.

## 8. Residue inherited from `plans/archived/learner-generalisation.md`

Open at that plan's archival (2026-11-24) and carried by no step above. Each is a candidate Item, not
scheduled work.

1. **D9, a measured overrun in place of the fixed 10 % margin.** `MARGIN_FRAC` 0.9 (on Leg velocity and jerk; `MARGIN_FRAC_ACC` 0.94 on Leg acceleration since 2026-12-02, BUG-170) is the online acceptance
   criterion; replacing it with a per-limit-class tracking overrun measured from bags was left as a follow-up
   Item and never filed.
2. **P3a slack.** Whether the early start (`admissibility_early_command`, on by default) or the literal slot
   flies first; what buys slack when a check spills past the dispatch; a `--kind check` run of
   `loaded_budget.py` under a launch.
3. **The carried oval's release contact.** Whether the carried release shows the release-contact
   discontinuity, and whether the plant model needs release-velocity terms for it. E0 found the same g for
   carried and free_cup Throws (15-16 against 16-19 mm/s).
4. **Cosmetic:** the `box:` label key in `ros_ws/gui/js/juggle-panel.js` and the `dwell_s` comment in
   `Juggle.action` that still describes the box.

**Closed 2026-12-06 (owner): all four items are dropped and none is filed.** PWAY-2 closed the same day; BUG-79 (the arrival pull) moved to the two-ball-oval Pathway.
