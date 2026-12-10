---
title: "Robot Sitting 2026-12-09 debrief 2: seven human Catch goals on the Hop branch, with the learned Landing correction halving the aim error (54 to 23 mm, BUG-188 passes) and no TILT_PIN refusal at 4 and 8 deg (BUG-176, FEAT-74 pass). The result line hides 16 real Catches (BUG-205). A Level human Catch commands a Level Cup, not one along the arrival (IDEA-34). A quick Columns launch on main ran 94/95."
type: investigation
date: 2026-12-09
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [BUG-176, BUG-188, FEAT-74, BUG-201, IDEA-16, IDEA-32, BUG-187, BUG-84, BUG-179, IDEA-34, BUG-203, BUG-204, BUG-205]
files_changed:
  - logbook/2026-12-09-sitting-debrief-2.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-09-robot-2.results.yaml
---

# Robot Sitting 2026-12-09 debrief 2

This debrief covers the two launches after the first debrief of the day (`2026-12-09-sitting-debrief.md`). Both ran on can-bridge FW 56 / PROTOCOL 15.

| Launch | Time | Code | Log | Bag | What |
|---|---|---|---|---|---|
| 2 | 22:35 to 22:54 | `offline/fixes-2026-12-07-hop` at `73e867fc` | `~/.ros/log/2026-12-09-22-35-56-166917-jetson-1433073/launch.log` | `~/Desktop/rosbags/2026-12-09_22-35-56` | sheet `2026-12-09-robot-2`: 7 human_catch goals, Ball Butler off |
| 3 | 23:12 to 23:21 | `main` at `573df563` | `~/.ros/log/2026-12-09-23-12-21-112909-jetson-1811909/launch.log` | `~/Desktop/rosbags/2026-12-09_23-12-21` | quick sheet-less launch: 5 Columns goals, Ball Butler on |

The records and Memory of both launches went to `main` first, in `573df563` and `75fe62fa`. Those two commits carry the trailer `Logbook-Entry: 2026-12-09-sitting-debrief`, because this entry's `-2` slug was chosen only after they were pushed.

## Summary

| Item | Step | Verdict | Measured |
|---|---|---|---|
| IDEA-16 | 8 | fail | goal 1: 7 of 17 against a gate of 10 of 15 |
| IDEA-32 | 9 | data | Banking 0: 11/15 planned; Banking 1.0: 7/15 (Cup sensor, p=0.26) |
| FEAT-74 | 13 | pass (owner flip) | tilted goals ended Level by the log; Mocap read 0.54-0.63 deg, which is this bag's Level floor (0.4-0.6) |
| BUG-176 | 13 | pass | 0 TILT_PIN refusals in 34 tilted lobs (29 of 53 on 2026-12-06) |
| BUG-188 | 17 | pass | median aim error 23 mm (n=8) with learning on, against 54 mm (n=9), p=0.0007 |
| BUG-201 | 17 | pass (owner flip) | `robot_frame_settled=0` fired 13 times inside goals 6-7; all 7 goals ended by themselves |
| BUG-187 | 19 | inconclusive | neither event happened |

- **Merged:** nothing. The four passed Items live on `offline/fixes-2026-12-07-hop`, which is not a `night-shift/<date>-<ID>` branch, so `tools/sitting_merge.sh` refuses it. The branch stays held and needs a hand merge with a `--full` gate at the owner's say-so.
- **Still unflown on that branch:** BUG-187 (no jam or wild release happened) and BUG-197 (needs a Fault during a waiting goal).
- **Rebuild:** none, because nothing merged into `ros_ws/`.

## Big picture

**What went well.** The human Catch is now clearly working. By the Cup sensor the later goals caught 12-14 of every 15 Throws the planner took:
- 4 deg: 12 of 15
- 8 deg: 14 of 15
- Level with the re-aim floor at 0.43 s: 14 of 15
- learned correction on: 12 of 15

The learned Landing correction halved the aim error, from 54 to 23 mm. The offline replay had predicted 33-38 mm, so it did better than predicted. The tilted holds no longer refuse Throws, and the skill_node deadlock trigger fired 13 times without a hang. The quick Columns launch on `main` ran 94 of 95, with a median Landing of 25 mm.

**What did not.** The result lines undercount real Catches: 16 Catches are hidden in the "not confirmed" bucket (BUG-205). The undercount happened again and again across goals 2-7; goal 7 read 7 of 16, but the Cup sensor says 12. Goal 1 was poor at 7 of 15. It was the launch's first goal, and 5 of its 8 rim strikes came in its first 40 s. That undercount is why IDEA-16 failed: it was measured on goal 1. Three of the Columns ends had the Catch aim clamped at the 15 mm outward authority, against Throws landing 50-104 mm outboard (BUG-203).

**What it means.** Almost every failure is a rim strike: the ball arrives 37-65 mm from the Cup centre, while Catches arrive at a median of 27 mm. Two were clean misses. So the limit is now aim and capture radius, not refusals or hangs.

A Level human Catch does not tilt the Cup toward the arrival: it commands Level, so the Cup axis misses the ball's path by about 8 deg. The 8 deg hold happened to line up within 1.5 deg, and it was the best goal. But rim strikes did not correlate with that miss angle in this sample. IDEA-34 is therefore promising but unproven, and it is cheap to try, because `tilt_to_receive` already exists.

The Base did not creep in either later launch (3 mm at most), so BUG-179's 94 mm stays unexplained.

**Next.**
- Land the Hop branch, with the BUG-205 counting fix.
- Decide the defaults for the learned correction and the re-aim floor.
- Prototype per-Throw receive tilt in sim, then fly it against a Level goal and an 8 deg goal.

## Launch 2: the human Catch goals

| Goal | Step | Setting | Logged caught | Cup-sensor caught / planned | Rim / clean miss | Refused | Median aim error (mm) |
|---|---|---|---|---|---|---|---|
| 1 | 8 | Level, Banking 1.0, record-only | 7/17 | 7/15 | 8 / 0 | 2 | 54 |
| 2 | 9 | Level, Banking 0 | 9/21 | 11/15 | 3 / 1 | 6 | 32.5 |
| 3 | 11 | 4 deg, 2 lobs | 1/2 | 1/2 | 1 / 0 | 0 | - |
| 4 | 12 | 4 deg | 9/17 | 12/15 | 3 / 0 | 2 | 50.5 |
| 5 | 13 | 8 deg | 11/17 | 14/15 | 1 / 0 | 2 | 55 |
| 6 | 15 | Level, re-aim floor 0.43 s | 11/17 | 14/15 | 1 / 0 | 2 | 36 |
| 7 | 17 | Level, learned correction ON | 7/16 | 12/15 | 2 / 1 | 1 | 23 |

**Significance.** Fisher's exact test on caught out of planned (n=15 per goal): only goal 1 against goals 5 or 6 clears the noise (p=0.014). The aim-error drop with learning on is real (Mann-Whitney p=0.0007 against goal 1; p=5e-5 against the 41 record-only Throws of the earlier launches), but it did not show as more Catches than goals 5 and 6.

**Re-aim floor at 0.43 s.** Goal 6 refused no re-aims in the 0.43-0.49 s band, against 9 in goal 1 and 14 in goal 7. Goal 2 reached 32.5 mm without the change, so this data cannot credit the floor itself.

**Hidden Catches (BUG-205).** 21 of 22 NOT_CONFIRMED Throws had a Cup window marked "NOT LIVE": the node's sensor history had a gap of over 50 ms. In 16 of them the window held SEATED samples, while the bag's own Cup-sensor stream is complete there. The cause is the gap clause, which also guards the SEATED side.

**Hand stall (BUG-84).** One instance at 22:38:20: the Catch dive pressed on Ball 13, which had missed low under the Cup. Peak current 67.5 A, and the trapped marker coincides with it.

**Base creep (BUG-179).** The Robot frame moved at most 3 mm over the launch, with no jolts. The Base was not chocked.

## Launch 3: the quick Columns launch on `main`

| Goal | Pattern | Start | Result | Landing median / worst (mm) |
|---|---|---|---|---|
| A | columns | Empty | done 20/20 | 24 / 51 |
| B | columns_rotating | Empty | MISSED_CATCH, 7/9 | 27 / 38 |
| C | columns_rotating | Holding | MISSED_CATCH, 46/47 | 28 / 55 |
| D | columns_rotating | Holding | MISSED_CATCH, 9/10 | 40 / 55 |
| E | columns | Holding | MISSED_CATCH, 94/95 | 25 / 50 |

- **The four ends are real misses** of Hand Throws.
- **C, D and E** had the Catch aim clamped at the outward authority (BUG-203, the BUG-78 class). D also had a late Fit change. In B the re-aim was refused with LIMIT_ACC after a 27 mm Fit change.
- **End-line naming (BUG-204, a BUG-114 regression):** in C, D and E the final ENDED line names the carried skill (+2), not the lost Catch.
- **Other open Items:**
  - BUG-67 is refuted for these ends: none was a final Catch.
  - BUG-183 does not apply: every end window was live.
  - BUG-74 cannot be told: one candidate collision in C, at a 74 mm centre distance.
  - BUG-202 cannot be told.
- **Bus health:** no Fault and no LANE_REFUSED; every `can3_errors` counter read 0.
- **Base:** the Robot frame moved about 2.6 mm.
- **Trapped-Ball scan:** no Hand stall. One UNDER_HAND dwell, at 23:14:37 in goal A.

## Discussion

**Withdrawn: "a Level human Catch already pins the Cup along the arrival".** The code-reading unit found that `unified_cycle._receive_pin_for` returns `tilt_to_receive(arrival velocity)`, and concluded that IDEA-34 was half-built. The bag read refutes that for human Throws:
- `compile_human_catch` (`schedule.py`) passes `receive_tilt=(0,0)`, so a Level human Catch gets an explicit Level pin.
- The commanded tilt at the Catch is 0.14 deg (FK of `/leg_cmd_executed`; checked against the 4 and 8 deg holds, which read 3.97 and 7.95 deg).
- The measured tilt is 0.13 deg.
- The miss angle between the Cup axis and the arrival is therefore the arrival angle itself: a median of 7.9 deg over 92 Throws, and the 12 deg clamp never binds.

This settles the 2026-12-03 observation that the Platform tilt barely moved. The machinery for a per-Throw receive tilt exists (Ball Butler Feeds use it); the human Catch path does not ask for it.

**Not yet supported: "rim strikes come from the miss angle".** Failed and caught Throws had the same miss angle on the Level goals (7.4 against 7.9 deg, p=0.55). The test has little power: there were 21 failures in all. The best goal was the 8 deg hold, with a 1.5 deg miss angle. That fits the hypothesis, but it is one goal.

**Withdrawn as a standing cause: "the Base creeps every launch".** Launches 2 and 3 moved under 3 mm without chocks: one with Ball Butler off and one with it on. Launch 1's 94 mm remains a fact without a mechanism.

## Follow-ups filed

- **BUG-205** (high): the human Catch result undercounts Catches whose Cup window is NOT LIVE although it holds SEATED samples. The fix changes no limit, margin or guard. It is deferred to the offline batch that lands the Hop branch, so it goes in with the code that counts.
- **BUG-203** (medium, owner decision): Columns ends with the aim clamped at the 15 mm outward authority.
- **BUG-204** (low): the final ENDED line names the carried skill again.

## Estimates

```
Pattern                sheets  attempts   flying min   median min/Att
columns                    11       264         84.8             0.77
columns_rotating            5        44         14.9             0.67
human_catch                 6        33         53.4             1.98
```

## Verification

The Night Shift report of 2026-12-10 reads the nightly as GREEN: 12958 of 13011 passed, 0 failed. The debrief's own gate run is recorded in the commit message.
