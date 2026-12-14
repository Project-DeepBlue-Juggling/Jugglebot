---
title: "Robot Sitting 2026-12-14 debrief: the splice-rule fix ends the joined fallbacks (60 joined lobs, 0 REPLAN_WINDOW), joined Dwell 0.40 flies, turned Columns loses Balls to a fixed pillar beside the Cup, Leg 0 SPINOUTs again; both flown fixes land on main"
type: investigation
date: 2026-12-14
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [BUG-221, BUG-75, BUG-227, FEAT-85, BUG-178, BUG-228, BUG-219, BUG-212, BUG-187, BUG-174, BUG-84, BUG-74, BUG-210, BUG-229, BUG-230, FEAT-86]
files_changed:
  - logbook/2026-12-14-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-14-robot.results.yaml
---

# Robot Sitting 2026-12-14: debrief

## Summary

One launch, 45 minutes, sheet `2026-12-14-robot` (22 steps), flown on branch
`offline/flight-2026-12-14` (`b2053ed9`: main plus the splice-rule scope fix and the
BUG-221 lost-reply fix). Log `temp/logs/launch_2026-12-14_1.log`, bag
`~/Desktop/rosbags/2026-12-14_18-18-54`. The owner confirmed the derived verdicts on
2026-12-14 19:45 with no flips.

| Item | step | derived | measured |
|---|---|---|---|
| BUG-221 | 8 | pass | about 181 fed Columns Throws, no `WINDOW_TOO_SHORT` end; the lost-reply branch never fired |
| BUG-178 | 8 | data | 8 Empty starts (4 completed), 1 Holding start (completed) |
| BUG-75 | 9 | pass | 12 SECOND-WINDOW lines (DEBUG, full ROS log only), 0 fenced, no Catch missed for it |
| BUG-227 | 12 | pass | 15 of 15 upgrades installed at Dwell 0.70; 0 `REPLAN_WINDOW` in 60 joined lobs |
| FEAT-85 | 14 | pass | Dwell 0.45: 7 of 10; 0.40: 8 of 9 joined Segments caught and thrown |
| BUG-228 | 15 | data | two Balls: 20 joined, 18 caught and thrown, 0 fallbacks |
| BUG-219 | 17 | data | miss vector turns with the bearing: a yaw, 16 to 21 mm across |
| BUG-212 | 19 | inconclusive | marker side not recorded |
| BUG-187 | 20 | inconclusive | no Hand jam happened |

Landed on main (`8a477ca9`): the splice-rule scope fix (closes BUG-227), the lost-reply
fix (closes BUG-221) and the Night Shift exempt change
(`logbook/2026-12-14-night-shift-plans-exempt.md`). BUG-75 and FEAT-85 closed as plain
checks. BUG-174 reopened. Filed: BUG-229, BUG-230, FEAT-86.

## Big picture

The joined exchange is now reliable enough to build on. The splice-rule fix removed every
fallback of the kind that spoiled the last Sitting, and the robot handed the Ball back
after 0.40 s in the Cup instead of 0.65 s. Dwell 0.35 is too short: four of ten lobs fell
back because a Leg jerk bound was 4 to 8 % over its cap. Two Balls in the air at once
worked with no fallback and no confusion of the robot's own Ball with the owner's.

Turned Columns did not work, and the cause is mechanical, not the new code. A fixed
pillar stands beside the Cup on the Platform's -y side. When a Catch approaches from that
side while the Cup is still sliding in, the Ball strikes the pillar. The same pillar shows
in the human Catches: lobs arriving from that side missed 45 % against 10 % elsewhere, so
part of what was read as rim strikes (BUG-210) is this.

Leg 0 dropped out with SPINOUT again, at rest and under 1.2 A, with a one-sample step of
its position estimate. Afterwards its drive reset itself twice while Idle. The owner's
idea that hard braking trips the detector was checked against nine events and does not
hold for seven of them. The readback of Leg 0's index offset decides between the encoder
slipping and the drive.

Next steps. Human partner Pathway: a 3-Ball exchange is feasible on paper if the robot
may claim the next lob while it still holds the previous Ball; the build started the same
evening on a held branch. BUG-229: measure the pillar and fly the 270 deg mirror.
BUG-174: the index offset readback before the next long Sitting. BUG-212 and BUG-187 stay
on the next sheet.

## Discussion

**The turned Columns failures were first suspected to be a regression** from the flown
branch, because the splice-rule fix newly allows a stand-still re-aim Splice at Knot 1 or
2. Withdrawn: no turned Attempt installed a Splice at Knot 2 or lower, the only two such
Splices of the Sitting were plain Feed Catches that went on to 18 and 29 more Catches,
and the same end killed 4 of 5 Attempts at 90 deg on 2026-11-30 under the old code. The
diagnosis unit then proposed "something on the Hand or Cup's -y side" from the approach
bearings alone (all seven killed Catches met the Cup at -60 to -128 deg; every healthy
Catch came from elsewhere). The owner, who watched, named it: a Platform strut. The model
agrees: `sim/model/meshes/platform.stl` holds one pillar at bearing -65 to -115 deg and
nothing at +y, visual only in the sim. Its height against the Cup is a fit to the
symptom, not a measurement, so BUG-229 asks for one.

**Two of the nine turned failures are other mechanisms.** The first 90 deg Attempt was a
real mid-air collision (74 mm closest approach) seeded by a Feed 59 mm off that was
re-aimed 35 mm inward. The two 135 deg failures were Hops that landed about 70 mm outward.

**The two `ABORTED_NO_RELEASE` ends were lost Balls, not stuck Balls** (BUG-230): the
Catch verdict abstained on SEATED samples left by the previous Ball.

**Leg 0.** A demand-driven trip is refuted for today: the Leg had stopped, and Leg 0 sat
shorter and drew less at that stand than at the other. The owner asked whether SPINOUT is
a false positive of hard braking (copper loss holding electrical power above its
threshold while mechanical power goes negative). Reconstructed from recorded current and
velocity, with the drive's thresholds of +10 and -10 W and 20 rad/s filters: 7 of 9 trips
had the Leg at rest or under 6 A before the estimate step, a trip needs about 19.9 A held
for tens of ms, and no Leg met the condition in 96 minutes of flight while Legs 1 and 2
brake harder than Leg 0. The mechanism may still be how the flag is raised after the
estimate steps. The reconstruction falls 2 to 10 W short of the thresholds at the flag,
so the drive's own formula is not reproduced. Thresholds were left alone: above a sum of
about 25 to 30 W SPINOUT is unreachable at the 20 A limit.

**The 3-Ball exchange study** (offline, real planner, flown branch, launch release shape,
solve latency charged). Holding a Ball until the next lob is seen and then throwing is not
feasible at today's lob heights: trigger to release is at least 0.78 s against a median
first-Fit lead of 0.68 s. Chaining works: keep the joined Segment and let the next lob's
Catch splice onto it after the release. The lob must touch down at least 0.45 s after the
robot's release, which gives a period near 0.9 s per hand. A Throw back and a lob in one
vertical plane pass within 16 to 22 mm (contact is 74 mm), so the two must be separated
sideways. The owner approved the build on 2026-12-14.

## Verification

- 2026-12-14, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q` on the landing
  tip `8a477ca9`: parallel 1185 s rc=1, serial 84 s rc=0, RESULT FAIL on one test,
  `tests/motion/test_unified_cycle_splice.py::test_splice_at_the_terminal_knot_is_extend_bit_for_bit`,
  at its wall-clock comparison (`plan_wall_s` 0.0300 against 0.0289 s) with the box at a
  load of 15 to 24 from the debrief's own analysis units. The test is unchanged by the
  landing.
- 2026-12-14, `pytest tests/motion/test_unified_cycle_splice.py -q`, three runs at a load
  near 2: 23 passed each time. Landed on that basis; the nightly re-runs the tier.
- The same code passed the full gate earlier the same day on `b2053ed9` (1170 s).
- Both ROS packages rebuilt on main after the landing.

## Estimates

```
ledger docs/sitting-times.csv: 510 rows, 26 sheet(s), 52 launch(es), 48 Pattern row(s), 384 step row(s)
Pattern                sheets  attempts   flying min   median min/Att
columns                    18       289         95.8             0.77
columns_turned              3        39         12.5             0.67
human_exchange              5        23         24.8             1.86
launch: median overhead 3.4 min over 52 launch(es); median duration 12.0 min over 52
```
