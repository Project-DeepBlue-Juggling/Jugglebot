---
title: "Robot Sitting 2026-12-13 (third) debrief: the joined exchange flies for the first time (24 of 30 joined Segments caught and thrown), 10 upgrades fall back to the slow Throw back on one stale rule, and the branch lands on main"
type: investigation
date: 2026-12-13
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [FEAT-82, FEAT-83, FEAT-84, BUG-146, BUG-214, BUG-178, BUG-187, BUG-227, FEAT-85, IDEA-37, BUG-228, BUG-221]
files_changed:
  - logbook/2026-12-13-sitting-debrief-4.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-13-robot-3.results.yaml
---

## Summary

Sheet `2026-12-13-robot-3`, one launch on branch `offline/joined-exchange` (tip `f614e138`, can-bridge v56), launch log `temp/logs/launch_2026-12-13_4.log` (1165 lines), bag `~/Desktop/rosbags/2026-12-13_23-26-46`. One Columns Attempt, one stand-still exchange goal, four joined goals. The joined Segment, which never moved at the previous Sitting, flew 30 times. The owner then said to land the branch, and it is on `main` as `358a5708`.

## Big picture

What went well: the joined exchange works. Of 43 lobs in the four joined goals, 30 flew a joined Segment, and 24 of those were caught and thrown back with no Fault. The owner called the catches and returns very clean and confirmed that most returns were caught. The stand-still exchange also threw back 10 Catches from a stand past the reach of the Throw, and two Balls in play worked: 10 lobs thrown while the robot's own Throw was in the air were caught.

What did not go well: 10 of 40 upgrades fell back to the slow stand-still Throw back, and those lobs sat about 1.8 s in the Cup against 0.6 s. These are the slow dwells the owner noticed. Also 6 of 30 joined Segments were empty strokes.

What it means: all 10 fallbacks have one cause, a splice rule that refuses a Splice at Knot 2 or earlier even though a Catch from rest follows no release. It is a timing coincidence, not a limit of the plan. The empty strokes are not yet explained.

Next step per Item: BUG-227 is fixed on a held branch and needs one joined goal to fly. FEAT-85 steps the Dwell parameter down at Level, which needs no code. IDEA-37 (a pre-tilted wait) stays an idea until FEAT-85 shows more time is wanted. BUG-228 needs more joined lobs with the re-aim outcome recorded. BUG-178 and BUG-187 stay open.

## Results

| Item | step | criterion (short) | measured | verdict |
|---|---|---|---|---|
| BUG-178 | 7 | data row: Columns Attempt after a Hop entry | 17 of 18, ended `MISSED_CATCH` at the Catch of Ball 2, first Attempt of the launch, `HAND_LIMIT_C2` 0 | data |
| FEAT-83 | 9 | 3 Catches from past 700 mm thrown back clamped, you catch the returns | 10 `HUMAN-EXCHANGE-POINT-CLAMPED` lines (784 to 959 mm), 0 `EXCHANGE_POINT_TOO_FAR`; owner caught most returns | pass |
| FEAT-82 | 12 | 5 joined lobs caught and thrown, fallbacks caught, no Fault | 7 joined caught and thrown in the 15-Throw goal, 0 Faults; one fallback lob missed | pass by owner flip (derived fail on the literal text: lob 132's fallback was a plain-Catch miss) |
| FEAT-84 | 13 | no plan on the robot's own Ball, 3 lobs caught that were thrown while its Throw was in the air | 0 `HUMAN-CATCH-PLANNED` on 37 own flight ids, 10 such lobs caught and thrown back | pass |
| BUG-187 | 14 | jam recovery wording | no Hand jam, no wild release | inconclusive |
| BUG-146, BUG-214 | | passed at the second Sitting of 2026-12-13 | waited only for the landing | closed with this landing |

The owner confirmed the table 2026-12-14 00:25 and flipped FEAT-82 from the derived fail to pass.

## Numbers

Sources: launch log `temp/logs/launch_2026-12-13_4.log`; bag `/human_throws` and `/rigid_body_poses`; the fallback diagnosis and per-lob table in the scratch study.

- 54 lobs, 43 caught (`human_catch result:` lines at log lines 366, 465, 726, 909, 1102).
- 30 joined Segments flown, 24 caught and thrown, 6 empty strokes (lobs 71, 103, 121, 149, 177, 233).
- 10 fallbacks, all one cause. 4 planner refusals, all `SETTLE_SITE` (lobs 36, 127, 175, 223).
- Time in the Cup (Ball sensor rise to planned release, bag `/hand_telemetry`): median 0.61 s joined, 1.81 s fallback, 1.84 s stand-still.
- Tilt sweep from Catch to release (mocap `/rigid_body_poses`): joined median 8.5 deg.
- The human stood at bearing 44.6 deg and 756 mm from the wait Site (24 origin lines in the launch log).
- Two-Ball lobs caught while the robot's Throw was in the air: 10 (6 in goal 4, 4 in goal 5; bag `/human_throws` `flight_start`).
- Columns: 17 of 18, `columns ENDED (MISSED_CATCH)` at log line 146.
- Trapped-Ball scan (`temp/logs/trapped_2026-12-13_23-26-46.txt`): no Hand stall; one under-Hand dwell of 0.70 s at 23:33:03 traced to Ball 74.

## Discussion

Withdrawn belief: the slow lobs were expected to be `UPGRADE-LEAD` declines, caused by thin lead headroom. None were: `UPGRADE-LEAD` appears 0 times in the log. All 10 were the Knot 2 rule.

The mechanism. The plain Catch installs as a fresh origin from rest, with Knot 0 at the grid-snapped dispatch time plus 0.225 s. The upgrade is a Splice onto that record, and its Knot is the number of 25 ms knots that pass between the two installs. When the plain solve returns quickly (27 to 48 ms), that gap is at most 50 ms, the Splice lands at Knot 2, and `_refuse_splice_into_a_detach_cone` (`unified_cycle.py:3597`) refuses it. The rule applies unconditionally by design, and its message talks about the cone of the release the window follows. A plain Catch from rest follows no release, so its Knots 1 and 2 carry no cone. The 10 refused lobs had a gap of 31 to 49 ms; the upgraded lobs 60 to 98 ms. The fallback does not depend on the lob's lead or on the previous Throw back: 3 of 10 lobs thrown soon after the previous release fell back, 7 of 30 of the others.

The class of failure. The offline tools (`nominate.walk_joined_exchange` and `sim/human_exchange_gate.py`) charged one fixed latency of 0.125 s, the 99th percentile. A percentile is conservative for a lead but anti-conservative for a lower-bound fence like this rule, so the ask always landed at Knot 5 and the rule could never fire. This is the third time an offline gate that did not exercise the robot's real path cost a Sitting. The lesson: sweep latency from its minimum to its maximum, with the grid phase, and fail if any point refuses.

Fix chosen: the owner chose to scope the rule, so it applies to a record that follows a release. That is on held branch `offline/splice-rule-scope` (BUG-227), unflown. No gate result is claimed for it.

Empty strokes (BUG-228): not determined. 6 of 30 against 1 of 20 plain Catches gives a one-sided Fisher p of about 0.14, not significant. By code and offline replay the upgrade does not move the Catch (Cup position within 0.44 mm, Tilt within 0.02 deg). 5 of the 6 had a late Fit move of 13 to 34 mm that was never applied; the 13 joined lobs whose re-aim installed were all caught. The rim-strike probe failed its own frame validation, so its labels are not trusted.

## What landed

`offline/joined-exchange` merged with `main` and pushed as `358a5708`. Gate: 2026-12-14, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q`, RESULT PASS (parallel phase 1102 s rc=0, serial phase 78 s rc=0, total 1180 s). Both ROS packages rebuilt on `main` 2026-12-14 (2 min 28 s). Joined mode stays off by default.

## Held

- `offline/splice-rule-scope` (BUG-227): the scoped rule. Unflown, not on `main`, no gate result claimed.
- `offline/bug221-lost-reply` (BUG-221): unflown, still held.

## Follow-ups filed

- BUG-227: joined upgrade refused when its request arrives within 50 ms of the plain Catch install (high, in progress, fix on the held branch).
- FEAT-85: shorter time in the Cup for the joined Throw, by parameter (high).
- IDEA-37: wait and Catch already tilted toward the human in joined mode (medium).
- BUG-228: joined Segments end in an empty stroke more often than plain Catches (medium).
- Progress notes on BUG-178 and BUG-187; FEAT-82, FEAT-83, FEAT-84, BUG-146 and BUG-214 closed.

## Offline study of the pre-tilt

Real planner, launch release shape, 0.125 s solve latency charged, 9 Site cells around the wait Site, lobs from the measured mean stand. Margin is the planner's minimum admissible margin.

Shortest Dwell that plans in all 9 cells, by Catch Tilt: Level 0.35 s (margin 0.115); 4 deg 0.28 s; 6 deg 0.24 s; 8.6 deg 0.18 to 0.20 s. The Cup axis colinear with the incoming lob is about 10 deg, and from there 0.22 s plans. At Level, 0.45 s has the same margin as the flown 0.70 s, 0.40 s keeps the minimum margin 0.305, and below 0.33 s Leg jerk refuses.

Cost of a pre-tilt: joined mode refuses any held Tilt today in three places (`EXCHANGE_JOINED_TILTED`, the `Skill` validation, the executor terminal), so about 5 code sites change, with amendments to I-EXCH-2 and I-LEVEL-5. The Segment's tail must end at the held Tilt, or each next lob waits about 1.0 s for the Platform to tilt again, and lobs arrived as soon as 1.3 s after the previous Segment with two Balls. Peak Leg extension rises to 233 to 242 mm against the 275 mm limit. Ball seating in a Dwell under 0.3 s was not modelled.

Recommendation: parameter steps at Level first (FEAT-85), then build the pre-tilt only if more time is wanted. A Dwell of 0.70 to 0.40 saves 0.30 s per joined lob with no code; fixing the fallbacks saves 0.33 s on average; the pre-tilt would add about 0.20 s more.

## Verification

Named tests for this change are listed in the commit message (2026-12-14). Sheet closed earlier with `python -m mapkit sheet close 2026-12-13-robot-3`.

## Estimates

```
columns                    17       280         92.1             0.77
human_exchange              4        15         18.3             1.64
```
