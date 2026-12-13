---
title: "Robot Sitting 2026-12-13 (second) debrief: the joined exchange never moves because its feasibility check and its install are two solves 0.1 s apart and the second lands past the Catch-from-rest limit; the stand-still exchange returns 20 of 20 Catches, the identity rule declines the robot's own Ball 20 of 20, and Columns sets a 102 record"
type: investigation
date: 2026-12-13
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [IDEA-16, FEAT-82, FEAT-83, FEAT-84, BUG-146, BUG-214, BUG-187, BUG-219, BUG-221, BUG-178, BUG-225]
files_changed:
  - logbook/2026-12-13-sitting-debrief-2.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-13-robot-2.results.yaml
---

## Summary

Sheet `2026-12-13-robot-2`, one launch on held branch `offline/joined-exchange` (tip `11632b02`, can-bridge v56), launch log `temp/logs/launch_2026-12-13_3.log`, bag `~/Desktop/rosbags/2026-12-13_13-10-57`. Columns flew three Attempts (42 of 42, 4 of 5, 102 of 102, a record). The stand-still exchange caught 8 of 15 and 12 of 15 lobs and threw every caught Ball back (20 of 20). Joined mode was tried in two goals: 9 of 9 lobs were refused and nothing moved. Steps 12 and 14 were skipped.

## Big picture

What went well: the stack under the joined work is sound on hardware. The Hand-rate fix flew 148 Columns Throws with no `HAND_LIMIT_C2`, Columns reached 102 in one Attempt, and the identity rule recognised the robot's own Ball on every one of 20 Throws back with no human lob wrongly declined. The stand-still exchange now returns every Ball it catches.

What did not: the joined Throw, the step toward a cascade, did not move once. The plan was accepted and then refused at the install on 8 lobs, and at the plan on 1. The fallback Catch was then planned too late and refused too, so joined mode was worse than stand-still mode, not merely no better.

What it means: the joined Segment itself is not disproved. The refusals come from when it is solved, not what it is. The check solved at about 0.61 s lead and the install solved the same request again about 0.1 s later, at 0.47 to 0.51 s, just past the limit for a Catch from rest. My offline checks all used one solve at the earlier time, so they could not see it; this is the second Sitting lost to an offline gate that did not exercise the robot's real path.

Next steps. FEAT-82: install the plain Catch first at the normal lead, then splice the joined Segment onto it as an upgrade, so a refused upgrade costs nothing; the sim gate must charge real solve time. BUG-146 and BUG-214 passed and stay on the held branch by owner decision until joined mode flies. BUG-219 (every Throw back about 33 mm anticlockwise and about 0.1 s late) is now systematic over 27 Throws and is being diagnosed. BUG-221 (a 2 s blocked tick) ended a clean 42 of 42 and is on `main` too. FEAT-83 needs lobs from clearly past 700 mm; none were.

## Results

| Item | step | criterion (short) | measured | verdict |
|---|---|---|---|---|
| BUG-146 | 7 | 20 consecutive Columns Catches, no `HAND_LIMIT_C2`, no Hand Fault, no knock | 42/42, 4/5, 102/102; 0 `HAND_LIMIT_C2` | pass (branch held) |
| IDEA-16 | 9 | 10 consecutive exchanges in one Attempt | 8/15 and 12/15, longest run 3 and 7, 20 of 20 thrown back | pass by owner flip (derived fail) |
| FEAT-83 | 9 | 3 Catches from past 700 mm thrown back clamped | all 20 origins 579-688 mm, 0 clamped lines | inconclusive |
| FEAT-82 | 12 | 5 joined lobs caught and thrown | 0 flown, 9 refused, fallback refused too | fail |
| BUG-214 | 13 | every own-Ball decline by rule identity over 15 Throws back | 20 of 20 identity, 0 window, 0 planned on an own Ball | pass (branch held) |
| FEAT-84 | 14 | two Balls with the window off | skipped | inconclusive |
| BUG-187 | 15 | jam recovery wording | no jam, no wild release | inconclusive |

Owner confirmed the table 2026-12-13 and chose to keep `offline/joined-exchange` held. Nothing merged.

## Discussion: why joined mode never moved

Withdrawn belief: "nomination 9 of 9, the replay of 26 of 27 real lobs and the sim gate 50 of 50 show the joined Segment installs on the robot". All three ran one solve at the claim's lead. On the robot `skill_node._jx_check_and_install` runs a blocking `check_only` solve (80-123 ms), and the install is a second solve at the executor's next dispatch, so the same terminal is planned at 0.47-0.51 s lead instead of about 0.61 s. Reproduced offline for all 8 lobs with `check_segment` in the launch release shape: OK at the check lead, refused at the install lead with the robot's codes (Hand acceleration 4606-4811 against 4500 rev/s^2, Leg acceleration 5330-6070 against 5200 mm/s^2, or `CATCH_CLOSING_SPEED`). Nomination at an install-realistic lead plans 0 of 9 cells. The request, terminal, limits and release shape are identical on both paths (ruled out: the lever-box flag lost in the service, a different config, the learned correction moving the aim).

The same delay kills the fallback: after a refused joined install the plain Catch is planned at 0.34-0.43 s lead, which can never install.

Options weighed. (1) A longer joined plan lead, about 0.75 s (0.90 s to fit the fallback): rejected, it plans on a Fit that is 70-99 mm off at that lead and is a threshold change. (2) Install the plain Catch first at the normal lead, then splice the joined Segment on as an upgrade: chosen. Probed offline, the splice at +0.10 and +0.15 s plans with margins 0.32-0.48 on all 8 lobs, and a refused upgrade leaves the plain Catch streaming. No limit changes.

The class: an offline gate that solves once at an idealised instant cannot vouch for a path that solves twice. The sim gate's check costs zero sim time; it must charge the measured latency. Tracked under FEAT-82.

## Other findings

- Columns Attempt 1 ended `WINDOW_TOO_SHORT` after 42 of 42: the skill tick blocked 2.137 s in a bump install wait (`SERVICE_TIMEOUT`). Second occurrence of BUG-221; the flown branch does not touch that path.
- Columns Attempt 2 (Holding start) lost Ball 1 at the third Throw, Landing 75 mm from its scheduled Landing (BUG-178 note).
- Columns Attempt 3 ended on a Ball with no Fit after a +17 ms late release; the lost Throw was booked as neither a Throw nor a drop, so the record reads 102 of 102 where the owner counts 102 of 103 (BUG-225, filed). The release offset stepped +25 ms at Throw 98.
- Stand-still Throws back: across error anticlockwise on 20 of 20, mean +32 to +37 mm (3.1-3.3 deg), crossing 90-146 ms late (BUG-219, second Sitting, same sign and size).
- Human Catch misses (10 of 30): edge-aim lobs and 77-90 mm aim errors with a declined late re-aim; none refused.
- Trapped-Ball scan (`temp/logs/trapped_2026-12-13_13-10-57.txt`): no Hand stall; two under-Hand dwells of 0.65 s and 0.36 s during the refused joined lobs.

## Follow-ups filed

- BUG-225: a Columns Attempt ending `MISSED_CATCH` on a Ball with no Fit books no Throw and no drop.
- Progress notes on BUG-146, BUG-214, IDEA-16, FEAT-82, FEAT-83, FEAT-84, BUG-187, BUG-221, BUG-178, BUG-219.

## Verification

Reproduction of the refusals: 2026-12-13, `check_segment` on the 8 refused lobs in the launch release shape (script and output in the diagnosis report, scratch), result: 8 of 8 OK at the check lead, 8 of 8 refused at the install lead with the robot's codes. Sheet closed with `python -m mapkit sheet close 2026-12-13-robot-2` (7 results written).

## Estimates

```
columns                    16       279         91.7             0.77
human_exchange              3        10         14.2             1.41
```
