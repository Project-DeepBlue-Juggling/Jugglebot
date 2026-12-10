---
title: "Robot Sitting 2026-12-10 debrief: the adaptive held Tilt's first flight passes (24 of 24 flown lobs caught, IDEA-34), the 10-of-15 gate passes at 14 (IDEA-16) and a waiting goal ends at the IDLE hold (BUG-197 closed). A held Tilt slides the Platform 17 to 37 mm after each Catch (BUG-207). Tilt's benefit is unproven: 3 of 5 failures were aim misses, not rim strikes. Columns ran 74/75."
type: investigation
date: 2026-12-10
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [IDEA-34, IDEA-16, BUG-197, BUG-187, BUG-207, BUG-208, BUG-183, BUG-203, BUG-204]
files_changed:
  - logbook/2026-12-10-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - docs/records.md
  - map/sheets/2026-12-10-robot.results.yaml
---

# Robot Sitting 2026-12-10 debrief

## Summary

One launch on `main` (17:47 to 18:07, can-bridge v56), sheet `2026-12-10-robot`, all flown steps done. Seven human Catch goals (92 lobs), the BUG-197 IDLE hold, and one off-sheet Ball-Butler-fed Columns Attempt.

| Item | Step | Derived | Measured |
|---|---|---|---|
| IDEA-16 | 11 | pass | 14 of 19 caught (15 flown, 4 refused); the gate is 10 |
| IDEA-34 | 13 | pass | both adaptive goals 12 of 12 flown; 8 attitude changes, largest 2.00 deg, all on returns; no rollback, no Tilt refusal; both ended Level; Cup residual median 5.4 to 1.5 deg in the goal from Level |
| BUG-197 | 16 | pass | END ABORTED_MODE_CHANGED 0.17 s after the mode left TRAJECTORY; nothing live after the next Activate |
| BUG-187 | 17 | inconclusive | no Hand jam and no refused release happened |

The owner confirmed all four. No Item had a held branch, so nothing merged. BUG-197 is closed; IDEA-16 and IDEA-34 stay open for their next stages.

## Big picture

The adaptive held Tilt works as designed on its first flight. It caught every lob it flew in both goals, never moved the Platform with a Ball in the air, never needed its rollback, and from a Level start it walked to 6 deg over nine Throws while the Cup's miss angle fell from about 6 deg to 1.5 deg.

What it has not shown is that tilting catches more Balls. Level goals caught 35 of 39 flown lobs and tilted goals 35 of 36, which is inside noise. More important, the belief that failures are rim strikes did not hold today: of five real failures, three missed the Cup cleanly by 76 to 96 mm because the aim was wrong, one of them with the Cup almost perfectly along the arrival. Aim error, not Cup angle, is now the larger loss.

The jerk the owner felt after each Catch is real and is not the adaptive logic. Any held Tilt, fixed or adaptive, makes the Platform slide sideways 17 to 37 mm just after touch-down, because the Cup's rest point is pinned to the Landing while the tilted frame converts the Cup's descent into sideways travel. The fix is a design choice for the owner (BUG-207).

One lob in eight was refused before anything moved, every one because it was aimed outside the Platform's 150 mm box. That rate is not new, but the learned correction now pushes a few reachable lobs out of the box (BUG-208, a clear fix).

The 100-Throw try ended at 74 of 75. One Throw landed 62 mm out, a tail event of the usual scatter, and the robot then threw from an empty Cup before noticing (BUG-183 again).

Next: decide BUG-207's fix, fix BUG-208, look at the three aim misses, and move IDEA-16 on to its cascade steps.

## The human Catch goals

| Step | Goal | Result line | Flown | Caught (Cup sensor) | Mean Cup residual |
|---|---|---|---|---|---|
| 7 | warm-up, Level | 4 of 7 | 5 | 4 | 7.5 deg |
| 8 | Level | 10 of 13 | 12 | 10 | 8.3 deg |
| 9 | fixed 8 deg | 10 of 13 | 12 | 11 | 1.6 deg |
| 10 | Level | 11 of 14 | 12 | 11 | 9.6 deg |
| 11 | Level, the gate | 14 of 19 | 15 | 14 | 8.5 deg |
| 12 | adaptive from 8 deg | 12 of 12 | 12 | 12 | 1.9 deg |
| 13 | adaptive from Level | 12 of 14 | 12 | 12 | 4.1 deg |

- **Not confirmed lobs.** Of four lobs the result lines call "not confirmed", three (52, 109, 151) fell to the floor and one (61, step 9) was a real Catch.
- **Failures.** Lobs 49 and 109 are borderline rim strikes (32 and 38 mm from the rim). Lobs 52, 78 and 151 crossed 76 to 96 mm clear of the rim, with aim errors of 76, 111 and 54 mm against a maximum of 51 mm over the 52 caught lobs that have a truth line. Lob 78 failed at a Cup residual of 0.6 deg.
- **The probe.** `tools/probes/cup_frame_ball_track.py` failed its own frame validation on this bag (67 % of resting Balls within tolerance, 80 % needed), so the rim distances carry about 25 mm of doubt.
- **Refusals.** 12 of 92 lobs (13 %) were refused SETTLE_SITE, against 27 of 163 (17 %) on 2026-12-09. All were aimed outside the 150 mm box, 8 of them with y over 185 mm. The Platform was waiting in all 12; only lob 131 was thrown during a return. The learned correction averaged (+13, +46) mm and turned 2 to 4 reachable lobs into refusals (BUG-208).
- **Thrower position.** The Tracker shows no change of throwing position between steps 12 and 13 (launch point moved 25 mm), which matches the owner's note that they stood in about the same spot.
- **Attitude changes.** Step 12: 8.0 to 8.8 to 9.5 deg. Step 13: 0 to 2.0 (step-bounded), 3.2, 3.8, 4.9, 5.4, 6.0 deg, azimuth 38 to 40 deg.

## The slide after each Catch (BUG-207)

The owner reported a mostly translational jerk just after each Catch in both adaptive goals. The bag shows the Platform nearly stopping at touch-down and then sliding toward the thrower from about 0.15 to 0.45 s later, attitude held: 28 mm in step 9, 37 mm in step 12 (with four out-and-back reversals of up to 31 mm), 17 mm in step 13 and 5 mm in a Level goal, at 200 to 260 mm/s. The slide divided by sin(tilt) is 190 to 225 mm in all three tilted goals, which is the Cup's descent to the 685.5 mm settle height. The tilted-frame solver maps the Cup to the Platform as `centroid_xy = cup_xy - sin(tilt) x (cup_z - C)` and `compile_human_catch` pins the Cup's rest to the Landing xy, so the descent has to appear as sideways travel.

## The Columns Attempt (off-sheet)

74 of 75 caught, landing median 22 mm, not a record (the best is 95 Throws on 2026-12-09). Ball 1's Throw 73 landed (+62, -17) mm, the worst of the run and at the Cup's reach of about 61 mm. It got no verdict, the next Ball 1 Throw was released from an empty Cup, and the Attempt ended one flight later naming skill 76. Release speed, timing, apex and Platform pose for that Throw were all within the run's normal range, and with about 20 mm sd per axis the largest of 75 Throws is expected near 59 mm. The trapped-Ball scan found no Hand stall and no dwell under the Hand.

## Discussion

**The rim-strike belief is weakened, not rescued.** The debrief of 2026-12-09 read failures as rim strikes 54 to 87 mm off the Cup axis, and IDEA-34 was built on that. Today three of five failures were clean misses with aim errors larger than any caught lob's. The Tilt does what it was built to do to the Cup angle (8.8 deg down to 2.5 deg), and the catch rates lean its way, but with one tilted failure and four Level ones the comparison cannot carry a conclusion. The verdict on IDEA-34 is a pass of its stated criterion (the mechanism is safe and converges), and the benefit question stays open.

**The adaptive-specific explanations for the jerk were all refuted.** Three were tested: that the adaptive goal plans its return differently (it calls the same REST builder, and step 12's returns were the gentlest of the four goals), that the Catch ends at a different attitude than the REST starts from (constant to 1e-4 deg), and that the retilt's pivot moves the Cup (only 2 of 12 returns retilted). The fixed 8 deg goal slides too. Why the owner felt it in the adaptive goals and not in step 9 is not explained by the data: step 12 had the largest slide and the reversals, but step 13 had the smallest. BUG-207's Sitting section is a short comparison that separates Tilt size from the adaptive switch.

**No fix was made in this debrief.** BUG-207's two options both change planned motion on the Leg path and one changes a stated contract, so they are the owner's choice. BUG-208 is a clear, small fix and is filed for the next working Session, not rushed into the close-out.

## Follow-ups filed

- BUG-207: a held Tilt slides the Platform after each human Catch (owner decision; Sitting section written).
- BUG-208: the learned correction pushes a reachable Landing out of the settle box.
- Progress notes on IDEA-16, IDEA-34, BUG-187, BUG-183, BUG-203 and BUG-204.
- Not filed: the Level goal's return REST undoes Banking at 837 deg/s2 median (recorded in BUG-207); the probe's failed frame validation (recorded here).

## Estimates

```
Pattern                sheets  attempts   flying min   median min/Att
columns                    12       265         85.8             0.77
human_catch                 7        41         61.6             1.87
```

The sheet's estimate was 23 min data-based beside 68 min hand-written; the launch ran 20 min.

## Verification

- Derived verdicts: `python -m mapkit sheet derive`, `confirm` and `close` on `2026-12-10-robot` (2026-12-10), wrote 4 Sitting results.
- Trapped-Ball scan: `python tools/trapped_ball_finder.py ~/Desktop/rosbags/2026-12-10_17-47-13` (2026-12-10), sections (b) and (c) "none".
- Tests: see the commit message for the (date, command, result) triple.
