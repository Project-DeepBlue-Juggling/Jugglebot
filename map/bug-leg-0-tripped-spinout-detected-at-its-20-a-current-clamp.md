---
id: BUG-174
kind: bug
title: Leg 0 tripped SPINOUT_DETECTED at its 20 A current clamp during a Columns Catch
status: in_progress
created: '2026-12-02'
updated: '2026-12-14T10:06:50Z'
owners: []
priority: high
effort: s
hardware: robot
owner: hands
radius: subsystem
diagnosis: unknown
area: legs
blocked_by: []
links:
- logbook/2026-12-01-sitting-debrief.md
- bug-a-catch-re-aim-that-passes-every-leg-limit-can-lift-a-leg
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-03-offline-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-06-sitting-debrief.md
- logbook/2026-12-11-sitting-debrief.md
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
- logbook/2026-12-14-sitting-debrief.md
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-15'
night_skip_note: 'Reopened 2026-12-14: Leg 0 SPINOUT at rest after a 59 mrev estimate step. The index_offset readback against 2.9308 is hands-on work.'
---

At the Sitting of 2026-12-02 (sheet 2026-12-01-robot, second launch, 08:50:51) Leg 0 tripped SPINOUT_DETECTED alone during a two-ball Columns Attempt at 14/14 caught. It was back-driven at its 20 A current clamp near the end of a routine fast move, during a Catch re-aim planned at 5054 mm/s^2 (97.2 % of the 5200 limit).

Its peak current in normal flight that day was 9.3 A. Log: `~/.ros/log/2026-12-02-08-43-19-589238-jetson-2111740/launch.log` line 5477; bag `~/Desktop/rosbags/2026-12-02_08-43-19`.

The cause is not determined. Candidates: an external load on the Leg; the Leg-lift class of BUG-163 (the owner saw Leg 2 almost lift at the same Sitting); a Leg frame that arrived late; a drive-side fault like the 2026-08-10 case that a config reset cured.

What followed worked as designed: the firmware froze Legs 1 to 5 and held the Platform for 33 s, and the orchestrator refused the mixed-case recovery (SPINOUT_DETECTED is not known to keep the position reference, and Leg 0 sagged 0.36 rev against 0.25 rev). Diagnosis and timeline: `logbook/2026-12-01-sitting-debrief.md`.

A comparison of Leg 0's ODrive configuration with its backup JSON is also worth doing (a config reset cured the 2026-08-10 case). It is not a Sitting step yet: it needs USB access to the drive and a command a Session has checked first.

## Sitting

- setup: level, armed, bb-fed
- why: Leg 0 dropped out twice on 2026-12-02 with its position reading frozen mid-move before the current rose, so its encoder is the leading suspect (slipping on the shaft, or its cable or connector dropping out). Flying before the cause is found risks the machine.
- do:
  - Before powering: check that Leg 0's motor encoder is screwed tight and cannot rotate on its mount, and that its sleeve or coupling to the motor shaft is seated. Put a paint line across the coupling and the shaft so a later slip shows.
  - Before powering: check the encoder cable and its connectors at the encoder and at the ODrive for seating, damaged pins and pinching, and that the cable runs away from the motor phase leads.
  - With the drive logic powered and the axis Idle, turn Leg 0's motor by hand with its position estimate on screen in the ODrive GUI, and wiggle the encoder cable at both ends. Do the same on Leg 1 to compare.
  - Launch down, over USB: read Leg 0's commutation index offset and compare it with 2.9308 (the readback of 2026-12-11). Moved again means the encoder slipped on its shaft again. Unchanged means it is not the shaft: suspect the drive, its supply or its connectors, because on 2026-12-14 Leg 0's drive reset itself twice while Idle after the fault.
  - Only if a cause was found and fixed, or all four checks found nothing: fly the Sitting's fed two-ball Columns Attempts (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21) and watch Leg 0.
  - At the first Activate of the Sitting (the current check, built 2026-12-12): note that the Activate takes about 2 s longer than before, and read the launch log for a `Leg N draws` Fault line (`grep -n "LEG_CURRENT_IMBALANCE\|draws" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log`). None is expected on a healthy robot.
  - If Leg 0 drops out again: support the Platform, press the E-stop button without Ctrl-C, do not use clear_errors on it, and note the time and what the Leg was doing. Re-home after the power cycle.
- pass: a cause is found at the encoder, its coupling or its cable and is fixed, and Leg 0 then flies the Sitting's Columns Attempts with no drive fault. The Activate also completes with no `Leg N draws` Fault line on a healthy robot.
- record: how long the Activate took and whether any `Leg N draws` line appeared; what was found at the encoder mount, the coupling and each connector; whether the estimate froze or jumped when turned by hand or when the cable was wiggled; the index offset; the paint line's state after the flights.
- minutes: 20

## Sitting result (2026-12-02)

- verdict: fail
- notes (split into bullets):
  - (sheet 2026-12-02-robot, step 8) [derived: bag ~/Desktop/rosbags/2026-12-02_21-58-05: Leg 0 peak 10.1 A measured in launch 1 Columns (other Legs 14.1, 14.2, 9.5, 8.7, 8.8 A), no SPINOUT_DETECTED; step 2 inspection marked done with no comment.
  - Pass on the wording only: Leg 0 faulted again in launch 3 (~/.ros/log/2026-12-02-22-36-49-593560-jetson-3313562/launch.log line 5176, CURRENT_LIMIT_VIOLATION then SPINOUT_DETECTED) with the same estimate-freeze signature. The owner flipped pass to fail at the debrief: the Item stays open on the encoder diagnosis.]

## Sitting result (2026-12-06 13:40)

- verdict: pass
- notes: (sheet 2026-12-06-robot, step 13) [derived: Owner flipped fail to pass 2026-12-06: closed as not reproduced; it reopens if Leg 0 faults again. owner inspection found nothing at the encoder, coupling or cable and the paint line is intact, so no cause was found or fixed; Leg 0 then flew 571 Throws (peak 11.3 A) with 0 SPINOUT, MISSING_ESTIMATE or drive-fault lines in launch.log]

## Sitting result (2026-12-12 17:25)

- verdict: inconclusive
- notes (split into bullets):
  - Attempts: 1 - ended WINDOW_TOO_SHORT 2 - clean finish 3 - Ended with a messy Ball1 throw 4 - Delibrately caused a hand jam for BUG-187 (sheet 2026-12-12-robot, step 14) [derived: No cause was found or fixed (owner: nothing loose at the step 1 inspection; paint lines still aligned after the Sitting).
  - Leg 0 flew four Columns Attempts (lines 1469-1640) and four Activates with no drive fault, SPINOUT or MISSING_ESTIMATE. The Leg current check printed 'could not read all six Legs' at every Activate (lines 907, 916, 958, 1056), so the absence of a 'Leg N draws' line is no evidence.]

## Sitting result (2026-12-13 01:53)

- verdict: pass
- notes: No obvious fault found, but this seems to have passed, for now... (sheet 2026-12-13-robot, step 7) [derived: Owner flipped inconclusive to pass at the confirmation (not reproduced). temp/logs/launch_2026-12-13_1.log: no cause found or fixed. Leg 0 flew 72 Columns Throws with no drive fault; grep could not read|BLIND|LEG_CURRENT|draws|SPINOUT empty in both launch logs.]

## Progress

- 2026-12-03: Failed at the Sitting of 2026-12-02: Columns flew clean (Leg 0 peak 10.1 A) but Leg 0 faulted again in launch 3, CURRENT_LIMIT_VIOLATION then SPINOUT_DETECTED. In both events of the day its position estimate froze mid-move at 3.2 to 3.7 rev/s before the current rose.
- 2026-12-03: Launch 3 numbers: 34.1 A measured against a 20 A setpoint, bus steady at 45.3 V, Leg 0 the least-loaded Leg at that Tilt. External-load hypothesis withdrawn; leading cause the encoder losing track (slip or cable). Sitting section rewritten to encoder checks before powering; FEAT-76 covers the Stow after such a fault.
- 2026-12-03: Mocap against encoder, 2026-12-03: in the morning fault Leg 0's encoder stepped +0.090 rev (6.4 mm, about 20 sigma) in one step at the freeze, flat through the fast moves before it. That fits frozen or lost counts better than a slow slip. In the evening fault there is no step at the freeze; a 0.06 to 0.08 rev offset appears only in the recovery descent.
- 2026-12-03: Same check, controls: no slow drift in the two fault-free launches (Leg 0 against the others' mean, 0.5 to 0.6 mm peak to peak). The morning step is 0.63 of a pole pair; a half pole pair is not excluded for the evening. Slip of the coupling against an electrical dropout is not separated: the paint mark and the cable-wiggle check decide it.
- 2026-12-06: Closed as not reproduced at the Sitting of 2026-12-06 (owner ruling): encoder mount, coupling, cable and Base joints inspected, nothing found, paint line intact; Leg 0 then flew 571 Throws (peak 11.3 A) with no SPINOUT, MISSING_ESTIMATE or current-limit line. Reopen if Leg 0 faults again.
- 2026-12-11: Reopened 2026-12-11: Leg 0 SPINOUT again (18:44, a mild Catch at 63 % of the acceleration limit). The position estimate stepped 31 mrev in one 10 ms sample with the Leg still; current followed to 20 A. After the power cycle Leg 0 held at 20 A (neighbours 1.8 to 3.2 A) until the owner recalibrated. CAN clean. Owed: read the new index_offset against the backup (slip or lost counts).
- 2026-12-11: 2026-12-11 USB readback (temp/odrive_configs/20261211_readback): Leg 0 commutation index_offset 2.9308, was 1.7471 on 2026-11-08 and 0.4770 on 2026-08-12; the other five Legs are unchanged to the last digit. If the unit is electrical radians the shift is 68 deg, 27 mrev of shaft, against the 31 mrev estimate step at the trip. Reads as the encoder slipping on its shaft, twice.
- 2026-12-12: Leg current check at Activate built 2026-12-12, unflown: a Leg above 3x the median of the others and above 8 A for 2.0 s fails the Activate by name and holds FAULT. Replay trips the bad rise at 2.07 s and spares 7 good ones (max 5.6 A). Every Activate takes about 2 s longer. The host cannot abort the 10 s firmware ladder (logbook 2026-12-12-activate-current-check).
- 2026-12-12: Sitting 2026-12-12: inconclusive. Inspection found nothing loose; paint lines still aligned after four Columns Attempts and four Activates with no drive fault. The Activate current check was blind (could not read all six Legs, 1.5 to 1.7 s each time), so it gave no evidence; its fix is approved.
- 2026-12-13: Passed at the Sitting of 2026-12-13 by owner flip (not reproduced): Leg 0 flew 72 Columns Throws and the exchange goals with no drive fault; no cause was found. Reopen on the next SPINOUT or index_offset move.
- 2026-12-14: Reopened 2026-12-14: Leg 0 SPINOUT at 18:55:57 in a stand-still exchange. Leg at rest under 1.2 A, estimate stepped 59 mrev in one 10 ms sample (31 on 2026-12-11), current to 20 A in 30 ms, in the same sample as a Hand stroke onset. Then the drive reset itself twice while Idle and SPINOUTed on the first Activate after the index search. Owed: index_offset readback against 2.9308.
- 2026-12-14: 2026-12-14 check of the braking false-positive idea (owner): reconstructed from the bags, 7 of 9 Leg 0 trips had the Leg at rest or under 6 A before a one-sample estimate step; 2 cannot be told. A trip needs about 19.9 A held for tens of ms. No Leg met the condition in 96 min of flight; Legs 1 and 2 brake harder and never trip. Thresholds left alone.
