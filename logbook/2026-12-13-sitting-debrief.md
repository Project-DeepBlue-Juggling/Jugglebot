---
title: "Robot Sitting 2026-12-13 debrief: the joined exchange rehearsal is refused on the robot because every offline check planned the stepped Hand release while the robot plans the continuous one; the stand-still exchange on main returns 7 of 11 Catches (four held back by the 700 mm reach limit) and is ready 0.81 s after its release"
type: investigation
date: 2026-12-13
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [IDEA-16, FEAT-82, BUG-146, BUG-174, BUG-214, BUG-187, BUG-219, BUG-224, FEAT-83, BUG-216, BUG-217, BUG-218]
files_changed:
  - logbook/2026-12-13-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-13-robot.results.yaml
---

# Robot Sitting 2026-12-13 debrief

## Summary

Sheet `2026-12-13-robot` (18 steps) was flown to step 10 and the joined steps were skipped.

- **Launch 1 ran `main`**, not the held branch `offline/joined-exchange`: the checkout in step 1 was missed. So the fed Columns (3 Attempts, 24 of 24 each) and the stand-still exchange flew `main`'s code.
- **Launch 2 ran the branch.** Its rehearsal `human_exchange,joined=1,dwell_s=0.70` was refused by the planner at the wait Site and at 6 of 8 offsets. Nothing flew.
- **Verdicts** (owner confirmed 2026-12-13): IDEA-16 fail; BUG-174 pass by owner flip (not reproduced); BUG-146, FEAT-82, BUG-214 and BUG-187 inconclusive (not flown).
- Nothing merged. The branch stays held. Both packages were rebuilt on `main` after the Sitting.

## Big picture

What went well: the fixes that landed on `main` on 2026-12-12 held on their first flight. The robot was ready for the next lob 0.81 s after its release (2.53 s before), the release clock now reads right, and three Activates passed the Leg current check with no "could not read" line. Columns flew 72 of 72. Leg 0 gave no fault.

What did not: the joined Throw never left the rehearsal. The cause is mine. Every offline check of the joined Segment (design probes, unit tests, the sim gate) planned the stepped Hand release, which is the code's module default. The robot plans the continuous release, the launch default since 2026-12-05. With the continuous release the joined Segment plans for none of 39 real lobs; with the stepped release it plans for 20 of 39. The rehearsal did its job: nothing moved.

The stand-still exchange returned 7 of 11 Catches. The other four were held because the owner stood 705 to 747 mm from the wait Site and the Throw back refuses past 700 mm. That is a true limit, not a wrong measurement.

What it means: an offline gate is only as good as its match to the launch configuration, and this one did not match (BUG-224). The Throw back still flies 3.4 deg anticlockwise and 90 mm high, 7 of 7 times, so that error is systematic and can be corrected (BUG-219).

Next steps, by owner decision: keep the continuous release and make the joined Throw plan with it, releasing near the Catch position and aiming for the Ball to arrive at the target place and time; when the stand is out of reach, throw toward it as far as the Throw reaches (FEAT-83); fly the branch again.

## Results

| Item | step | derived | measured |
|---|---|---|---|
| BUG-146 | 7 | inconclusive | launch 1 ran `main`; the fix was not flown. `main`: 3 x 24/24, 0 `HAND_LIMIT_C2` |
| BUG-174 | 7 | pass (owner flip) | no cause found; Leg 0 flew 72 Throws and both exchange goals with no drive fault |
| IDEA-16 | 10 | fail | 11 of 17 caught, 7 thrown back, longest run 4 (needs 10) |
| FEAT-82 | 13 | inconclusive | not flown; rehearsal refused |
| BUG-214 | 14 | inconclusive | not flown; on `main` 7 own Balls declined by the time window, none planned |
| BUG-187 | 15 | inconclusive | no Hand jam recovery and no wild release happened |

## Stand-still exchange (launch 1, `main`)

Log `temp/logs/launch_2026-12-13_1.log` lines 370 to 664, bag `2026-12-13_01-10-45`.

- 17 lobs: 11 caught, 3 missed, 1 not confirmed, 2 refused as out of reach (`SETTLE_SITE`).
- 7 thrown back, miss at the Partner point p50 42 mm, max 83 mm.
- 4 not thrown, `EXCHANGE_POINT_TOO_FAR`: Partner point 716, 747, 724 and 705 mm from the wait Site against 700 mm. The owner stood further out and more to the side than on 2026-12-12 (mean origin 695 mm against 610 mm; bearing 40 to 53 deg against 21 to 32 deg). A back-extrapolation of the bag reproduces the logged origins within 10 to 35 mm, and no own Ball entered the mean.
- Misses: one aim miss and one late Fit, both with the re-aim declined at 0.426 and 0.427 s against the 0.43 s floor; one rim strike at 39 mm.
- Release to ready 0.81 s, 7 of 7 (was 2.53 s). The owner's earliest lob came 2.2 s after the release, so the window from 0.8 to 2.2 s is untested.
- Touch-down to release 1.90 s, unchanged, as expected for the stand-still Throw.
- Throw back: crossing +103 ms late (was +150 ms; the difference is the 51 ms clock fix), Apex 1.09 m against 1.00 m planned, across +36 mm (3.4 deg anticlockwise), 7 of 7 with the same sign.
- No Hand stall (trapped-Ball scan, `temp/logs/trapped_2026-12-13_01-10-45.txt`).

## Discussion: why the joined rehearsal was refused

The belief going into the Sitting was that the joined Segment plans at the wait Site at the live limits, because the design probes and the sim gate (40 of 40 Catches) said so. The robot refused it. The candidates were the Partner point distance, the live limits or Level offset, the assumed arrival, the Dwell and tail, and a fault in the nomination walk.

All five were tested offline and none is the cause. Running the walk with the continuous release reproduces the robot's reply to the digit: toward 60 mm OK at margin 0.291, toward 100 mm OK at 0.462, right 100 mm `HAND_LIMIT_ACC` 4559.23 rev/s², the rest QP infeasible. With the stepped release the same inputs plan 9 of 9.

- The reply header on the robot already said "continuous release (release_acc_step=false)".
- The binding quantity is the take-off speed that an Apex of 1.0 m needs, not the Tilt: Apex 0.8 m at 9.1 deg plans, Apex 1.3 m at 5.3 deg does not.
- Under the continuous release, changing the Dwell (0.45 to 0.70 s), the tail (0.60 s) or the release height (+60, +120 mm) does not rescue it. At the owner's real distance no Apex plans: 0.9 m runs the Hand 0.017 rev below its zero, 0.8 m and lower needs more than the 12 deg Tilt ceiling.
- Why the checks missed it: `SegmentConfig` defaults to stepped and no probe, test or gate set the shape. One test did run the exact nominate string, but it only counted the reply lines.
- The same gap is on `main`: `nominate.walk_exchange` calls `plan_magazine` with `cfg=None`, so the MAGAZINE nomination checks the stepped shape too.

The earlier belief is withdrawn. The sim gate's joined results describe the stepped release only.

Owner decisions at the confirmation (2026-12-13):
- Keep the continuous release; make the joined Throw work with it.
- The joined Throw releases from about where the Ball was caught, re-posed a little if needed. A Ball does not need to come from a set place; it needs to arrive at a set place and time.
- A stand beyond reach is thrown toward, as far as the Throw reaches. For three-ball partner juggling the Throw and Catch positions of both partners are meant to differ.

## Follow-ups filed

- BUG-224: nomination and offline gates plan the stepped release while the robot flies continuous.
- FEAT-83: a Partner point beyond reach is thrown toward, as far as the Throw reaches.
- BUG-174 closed. BUG-219 noted (recurs). IDEA-16, FEAT-82, BUG-146, BUG-214, BUG-187 stay open for the next sheet.

## Verification

- 2026-12-13, `python -m mapkit sheet derive | confirm | close 2026-12-13-robot`: wrote 6 Sitting results.
- 2026-12-13, `colcon build --packages-select jugglebot_interfaces jugglebot` on `main`: 2 packages finished.
- Analysis files: `/tmp/claude-1000/s/488690367557/scratchpad/deb6/` (`verdicts.md`, `exchange.md`, `joined.md`).

## Estimates

```
columns                    15       276         89.9             0.77
human_exchange              2         6          7.2             1.41
```
