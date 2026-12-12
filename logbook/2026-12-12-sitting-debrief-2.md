---
title: "Robot Sitting 2026-12-12 debrief: the Throw back to the owner flies for the first time (11 of 15 caught and thrown back, returns catchable, miss p50 39 mm; IDEA-16 passes by owner flip), Homing after an E-stop button release runs the index search by itself, and the new Leg current check at Activate turns out to be blind on every Activate"
type: investigation
date: 2026-12-12
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [IDEA-16, BUG-174, BUG-187, BUG-214, BUG-218, BUG-219, BUG-217, BUG-220, BUG-216, BUG-178, BUG-75, BUG-209]
files_changed:
  - logbook/2026-12-12-sitting-debrief-2.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - docs/records.md
  - plans/active/human-partner-juggling.md
  - map/sheets/2026-12-12-robot.results.yaml
---

# Robot Sitting 2026-12-12 debrief

## Summary

One launch on `main` (16:22 to 16:37, can-bridge v56), sheet `2026-12-12-robot`, 17 steps, all done. Four `human_exchange` goals (1, 1, 5 and 15 planned Throws), then four Ball-Butler-fed Columns Attempts. First flight of `human_exchange`, the Leg current check at Activate, the Homing changes of 2026-12-11 and the axis-rest default.

| Item | Step | Derived | Measured |
|---|---|---|---|
| IDEA-16 | 11 | pass (owner flipped a literal fail) | 11 of 15 caught and thrown back; longest run of consecutive exchanges 4 against 10; no Catch planned on the robot's own Ball (14 of 14 declined) |
| BUG-174 | 14 | inconclusive | no cause found at the inspection; Leg 0 flew four Columns Attempts and four Activates with no drive fault; paint lines still aligned; the current check gave no evidence |
| BUG-187 | 15 | inconclusive | the deliberate Hand jam ended ABORTED_NO_RELEASE with no recovery, so neither wording was printed |

Nothing merged: no Item had a held branch. Plan steps P4 and P5 of `human-partner-juggling.md` are complete.

## Big picture

What went well. The robot caught the owner's lob and threw it back to where it came from, and the owner could catch the returns. Fourteen Throws back flew; the measured ones crossed the Partner point 22 to 62 mm from it. The robot never tried to catch its own Throw. After the E-stop button was pressed and released, Homing restarted by itself and ran the index search first, as built on 2026-12-11. Leg 0 gave no trouble and its paint lines did not move.

What did not. The Leg current check at Activate saw nothing: on all four Activates it could not read all six Legs, and a replay shows it could not have tripped on the real fault of 2026-12-11. The exchange never reached 10 in a row. Seven lobs were missed, and four more were refused because the robot sat idle for 1.7 s after each Throw back while already at rest. The pause from Catch to Throw back is 1.92 s, which the owner finds too long. A Columns Attempt ended because the skill tick blocked for 2 s on a lost reply.

What it means. The stand-still Throw back is sound as a first step: the Ball stays seated through the carry and the tilt, and the aim is good enough for a person. Its limits are the timing, not the accuracy. The owner's "Platform hitting the Ball" was the idle gap, not a Platform that was still moving: every counted miss was planned from rest with full lead. The current check was tested against held values, not against the firmware's real refresh rate, and that hid the defect.

Next steps. IDEA-16: the idle gap, the release clock and the miss scoring are being fixed offline; the joined Throw (plan P6) is in design, with questions for the owner. BUG-216: the host fix for the current check is approved and in hand. BUG-174: stays open; the encoder is still suspect and the check that would catch a wrong reference has not yet worked. BUG-187: still waits for a real Hand jam recovery. BUG-219: an offline probe of the Tilt azimuth before any correction.

## The exchange goals

| Step | Goal | Result |
|---|---|---|
| 9 | 1 Throw | caught, thrown back, miss 24 mm |
| 9 | 1 Throw | caught, Throw refused `EXCHANGE_POINT_TOO_FAR` (717 mm against 700), Ball held, stopped by the operator |
| 10 | 5 Throws, returns not caught | 2 of 5 caught and thrown back |
| 11 | 15 Throws, returns caught | 11 of 15 caught and thrown back, miss p50 39 / max 62 mm over 10 |

The Stop during the tilt (the rehearsal of step 9) was not flown: the first goal completed and the second was refused before the tilt. It stays on IDEA-16's section.

The seven missed Catches (bag `2026-12-12_16-22-40`, `tools/probes/cup_frame_ball_track.py`): four rim strikes (lobs 44, 62, 65, 95; 65 to 76 mm off the Cup axis), two lobs outside the reach box (38, 83), one undetermined (35). All seven were planned from rest at the wait Site, Level, with 0.60 to 0.62 s of lead. Same population as BUG-210.

Four more lobs (34, 57, 61, 69) were declined `phase RETURNING`. After a Throw back the record ends at rest 0.81 s after the release, but the robot waits in a RETURN REST until 2.53 s after it: the period is the larger of `return_s` 1.0 s and the opening-rest floor `FLOOR_LIFT_S` 1.5 s. Three of those lobs came down on or near the still Platform. Filed as BUG-217; the owner approved skipping the padded rest.

Throw back, 14 flights measured from the samples:

| Quantity | Plan | Measured |
|---|---|---|
| Apex above the Catch plane | 1.00 m | 1.08 m (1.03 to 1.10) |
| Crossing of z 1100 on the way down, after the logged release | 0.831 s | 0.981 s (+150 ms) |
| Error along the throw line | 0 | +20 mm mean |
| Error across the throw line | 0 | +35 mm mean to the left, 3.6 deg anticlockwise |

Of the 150 ms, about 51 ms is a clock error in the logged release (`_hx_install` uses the tick time from before the blocking install call; BUG-218). The rest is real: the Ball leaves the Cup about 50 ms after the release Knot and about 80 to 100 mm above it, and the Hand's peak speed is 2 to 4 % over the command. The across error has no found cause (BUG-219); the Platform's measured Tilt azimuth is rotated the same way.

Two wild miss readings (580 and 1224 mm) and one `NO_TRACK` were scoring errors: `_hx_miss` takes the track with the most samples, and a phantom track (the seated Ball seen during the carry, or a static object 2.28 m up) outcounted the real flight (BUG-218).

Catch to release, medians: touch-down to the CAUGHT verdict 0.55 s, Dwell and tick 0.12 s, install to release 1.25 s (0.913 s fixed by the MAGAZINE shape). Total 1.92 s.

The Tracker reported the robot's own Ball as a human lob 14 times; the OWN_THROW window declined each one with about 0.9 s of margin (BUG-214, still open).

## Activate current check

Every Activate printed `Leg current check could not read all six Legs for 1.5-1.7 s`. Cause: the firmware sends a Leg's Diagnostic current when the setpoint moves by more than 0.5 A, plus a staggered refresh about once a second; the host treats a reading older than 0.5 s as unknown and needs all six. Once the Legs are at rest at least one is always unknown. All six are known only during the 1.0 to 1.6 s of motion, shorter than the 2.0 s the rule needs. Replaying the 2026-12-11 Leg 0 fault through the check as built gives no trip. The tests used held values with no freshness rule. Filed as BUG-216; the owner approved a host fix (readings up to about 2.2 s old count while the 100 Hz stream is live; 3x, 8 A and 2.0 s unchanged).

## Homing and the E-stop button check

Step 4: the button press at 16:23:42 raised the undervoltage Fault and `encoder search owed again`. On release the guard cleared at 16:23:50, the robot went FAULT, BOOT, HOMING, the index search found all six Legs in 1.9 s, and Homing finished at 16:23:57. No Clear Errors was needed, because the Fault was entered from IDLE and not from HOMING.

## Columns

Attempts 1 and 3 were Empty starts and Attempts 2 and 4 were Holding starts, as their end lines say. (This entry first said all four were Holding starts and filed BUG-220 against the end-line suffix. That was a misreading of the Ball 2 feed text; BUG-220 is withdrawn and a test now pins the suffix through goal accept.)

| Attempt | Result |
|---|---|
| 1 | ended `WINDOW_TOO_SHORT` at Throw 5 with 4 of 4 caught: a bump `install_segment` reply was lost, the skill tick blocked 2.04 s until `SERVICE_TIMEOUT`, and the next CATCH was dispatched 1.2 s after its Landing |
| 2 | 20 of 20, worst Landing 52 mm, median 22 mm |
| 3 | `MISSED_CATCH`: the Hop Ball's first Catch was 27 mm off and 18 ms late after its re-aim was skipped (PINNED-BUDGET) and three bumps declined; the Ball bounced out. The Cup window read NOT LIVE (read gap 60 ms against 50 ms), the Catch abstained, and the next Catch ended the Attempt cleanly, as the BUG-183 fix intends |
| 4 | deliberate Hand jam: stall at 16:36:44.9, 70.9 A, `ABORTED_NO_RELEASE` at Throw 13, 10 of 11 caught |

No LANE_REFUSED, no MAX_DEVIATION, no Leg drive fault outside the button check.

## Discussion

Withdrawn: "some misses were the Platform hitting the Ball on its way down" as a cause of the counted misses. The Platform was at rest for every one. The observation is real but belongs to the four declined lobs of the idle gap.

Withdrawn: "the Activate completed with no `Leg N draws` line, so the Legs were balanced". The check could not see, so its silence is no evidence. BUG-174's second clause stays unjudged.

Withdrawn by this debrief itself: "the end-line suffix `Empty start` is wrong". The suffix is right; both early Columns ends were Empty starts, as the owner noted. Neither end was caused by the start: one was the tick stall, the other a Hop Ball lost at its first Catch.

The owner flipped IDEA-16 to pass against a literal fail. The criterion's run of 10 was not met; what the flip records is that the first flight of the Throw back worked and the plan moves on to the joined Throw. The run of 10 is expected to be easier once the idle gap is gone, and stays the check of the next exchange flight.

## Follow-ups filed

BUG-218 (release clock and miss scoring), BUG-219 (Throw back azimuth and Apex), BUG-217 (idle gap after the Throw back), BUG-220 (end-line suffix; withdrawn), BUG-216 (current check blind). Progress notes on IDEA-16, BUG-174, BUG-187, BUG-214, BUG-178 and BUG-75. BUG-221: the lost bump reply of Columns Attempt 1 blocked the skill tick for 2.0 s.

## Estimates

```
columns                    14       273         88.7             0.75
human_catch                 8        48         67.8             1.98
human_exchange              1         4          4.7             1.41
```

## Verification

- (2026-12-12, `python -m mapkit sheet derive | confirm | close 2026-12-12-robot`) three Sitting results written: IDEA-16, BUG-174, BUG-187.
- (2026-12-12, `python tools/sitting_times.py record 2026-12-12-robot`) five step rows written.
