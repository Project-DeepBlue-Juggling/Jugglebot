---
title: "Robot Sitting 2026-12-02 debrief: the 0.94 Leg acceleration margin flew 50 Columns Attempts with no refused command; the stream forwarder removed the bridge stalls; Leg 0 faulted again and its encoder is the suspect; tilted human Throws were refused by the Tilt pin"
type: investigation
date: 2026-12-02
status: complete
phase: "Sitting debrief"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - logbook/2026-12-02-sitting-debrief.md
  - logbook/INDEX.md
  - docs/records.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-02-robot.results.yaml
---

# Robot Sitting 2026-12-02 debrief

Sheet `2026-12-02-robot`, three launches flown the evening of 2026-12-02 (21:58, 22:17, 22:36).
Launch logs under `~/.ros/log/2026-12-02-21-58-04-*`, `2026-12-02-22-17-40-*`, `2026-12-02-22-36-49-*`;
bags `~/Desktop/rosbags/2026-12-02_21-58-05`, `_22-17-40`, `_22-36-49`.

## Summary

| Item | Step | Measured | Verdict |
|---|---|---|---|
| BUG-160 | 8 | Feed offset median from Feed 4 on: 8.1 mm (executor Fit against the Site, log), 11.3 mm (raw bag against Ball Butler's aim); 2 or 3 of 25 Attempts lost to Ball 2's Feed | inconclusive |
| BUG-78 | 8 | No Base joint moved in launch 1 (owner); max installed Catch 5023 mm/s²; Platform tilt against the hold not read | inconclusive |
| BUG-163 | 8 | Launch 2 Attempt 6: Leg 1 lifted on a re-aim installed at 5034 mm/s² (96.8 %) | fail (owner flip) |
| BUG-170 | 8 | 50 Attempts, 0 `NO_ADMISSIBLE_COMMAND` ends, 0 check refusals, 0 first installs refused; 31 `LIMIT_ACC` refusals, all Catch re-aims | pass (owner flip), closed |
| BUG-174 | 8 | Columns clean, Leg 0 peak 10.1 A; Leg 0 faulted in launch 3 | fail (owner flip) |
| FEAT-72 | 15 | Arm B: one forwarder stall, 21.7 ms. Arm A: 39 bridge stalls above 30 ms. Lane refusals 2 of 26 against 0 of 25 | pass, kept open |
| IDEA-16 | 21 | 5 of 15 human Throws caught | fail |
| IDEA-32 | 22 | Banking full 5 of 11 flown Catches, off 3 of 10; two off goals ended on Hand jams | data |
| FEAT-74 | 25 | 4° goal ended on the Leg 0 fault at its Tilt; `REFUSED_TILT_PIN` on 22 of 31 Throws in three tilted goals | fail |

Columns completed 7 of 25 Attempts in arm A (launch 1) and 12 of 25 in arm B (launch 2).

## Big picture

The acceleration-only margin did what it was for. In 50 Columns Attempts no command was refused and
no first install was refused; the highest admitted plan was about 4760 mm/s². BUG-170 is closed.

The stream forwarder removed the bridge stall mechanism: one 21.7 ms stall against 39 above 30 ms,
and no refused lane against two. One launch per arm does not prove the outcome, so the default stays
off and the next Sitting flies arm B again with a forwarder fault path.

Leg 0 faulted a second time in one day, and the data overturns the earlier reading. Its position
estimate froze mid-move before its current rose, the current loop then lost regulation (34.1 A
against a 20 A setpoint), and the Tilt loaded Leg 0 least of all six. That points at the encoder
(slip or cable), not at load. The Platform still reached Stow, which the owner liked, but
`clear_errors` re-engaged a Leg whose reference had shifted. FEAT-76 asks for a current-limited Stow.
The next step is the owner's encoder check before any powered flight.

A Catch re-aim under the limit lifted Leg 1 (BUG-163): the planned-acceleration bar does not protect
the Base joints by itself.

Human Throws went badly: 5 of 15 Level, and tilted goals were mostly refused by a 0.057° attitude
tolerance (BUG-176), which is the "no attempt was made" the owner saw. Human-Throw detection has no
height floor (BUG-175).

Columns still ends mostly on missed Catches. Attempts entered by the hop completed 3 of 19 against
16 of 31 for the Feed entry (BUG-178). The bag confirms 10 of the owner's 12 mid-air collision calls.

## Discussion

**BUG-174's hypothesis is withdrawn.** The Item framed the morning event as Leg 0 back-driven at its
20 A clamp by an external load. The evening event has the same signature and rules that out: the
estimate stops at 2.595 rev while the command and Leg 1, on the same move, carry on; only then does
the current setpoint climb to the clamp; the estimate then jumps non-physically and the measured
current reaches 34.1 A with the setpoint at 20 A. Neighbouring Legs show no reaction load, the bus is
steady at 45.3 V, and the static share of the tilted pose on Leg 0 is 0.07, the lowest of six.
Ranked causes: the encoder losing track of the rotor (slip on the shaft, or cable or connector
dropout), then the ODrive itself; a mechanical bind is unlikely. The 2026-08-10 Leg 0 SPINOUT is a
third event on the same Leg.

**The recovery re-engaged a corrupted Leg.** `CURRENT_LIMIT_VIOLATION` is in `KEEPS_REFERENCE`
(`leg_reference.py`), so `clear_errors` judged the reference kept and lowered all six Legs to Stow.
Leg 0 met its stop at +0.049 rev against -0.01 for the others and pushed at up to -20 A until
`SPINOUT_DETECTED`. Removing the fault from `KEEPS_REFERENCE` and a Leg estimate-freeze Guard were
offered as owner decisions. The owner chose a different route: keep the Stow, limit its current per
Leg as Homing does (FEAT-76).

**BUG-170's pass line was worded too broadly.** "No install refused `LIMIT_ACC`" fails on the 31
re-aim refusals, a class that predates the margin and that the command check does not gate. The
intent was a first install of an admitted command, and there were none. The owner flipped the
verdict to pass.

**The bridge-stall hypothesis survives for refused lanes and is withdrawn for `ABORTED_NO_RELEASE`.**
Both arm A lane refusals follow a bridge stall (54.6 and 44.6 ms), a firmware STOP and a Hand
`MAX_DEVIATION`. None of the three `ABORTED_NO_RELEASE` ends has a stall or STOP near it: one had a
ball under the Hand for 1370 ms, one had no Fit, one had the ball's identity refused.

**BUG-160 could not be judged.** The criterion asks for a bag measure against the schedule Site and
no such tool exists; the two measures that do exist straddle the 10 mm bar. BUG-78's tilt bar has the
same problem. Both tools are offline work.

## Trapped-Ball scan

Reports under `temp/logs/trapped_2026-12-02_{21-58-05,22-17-40,22-36-49}.txt`. A marker under the
Hand coincides with a 70 A Hand stall in launch 1 Attempts 3 and 7 and launch 2 Attempt 6 (the last
not in the owner's notes); launch 1 Attempt 8 was not seen. Both launch 3 Hand jams followed Catches
with a Fit error of 77 and 62 mm.

## Paperwork

- Records and Memory (552 rows) committed first, on their own.
- No held branch landed: BUG-170 and FEAT-72 have none; BUG-163's stays held.
- Closed: BUG-170. Kept open with notes: FEAT-72, BUG-174, BUG-163, BUG-78, BUG-160, IDEA-16,
  IDEA-32, FEAT-74, BUG-84.
- Filed: FEAT-76 (current-limited Stow), BUG-175 (height floor), BUG-176 (`REFUSED_TILT_PIN`),
  BUG-177 (GUI records), BUG-178 (hop entry).
- Sitting sections rewritten: FEAT-72 (arm B again, a forwarder fault path) and BUG-174 (encoder
  checks before powering).
- No rebuild: nothing landed under `ros_ws/`.

## Estimates

```
Pattern                sheets  attempts   flying min   median min/Att
columns                     7       174         55.4             0.77
human_catch                 2        12         12.2             1.75
self_toss                   1         1          0.1             0.12
```

## Verification

- 2026-12-03, `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q`: parallel phase green (rc=0, 961 s; the run printed no counts); serial phase
  red on one wall-clock test, `tests/motion/test_unified_cycle_budget.py` (50.46 ms against a 50.0 ms budget) while four
  build agents loaded the box. This commit changes no code.
- 2026-12-03, `flock /tmp/jugglebot-tests.lock python -m pytest tests/motion/test_unified_cycle_budget.py -q`: 3 passed.
- 2026-12-03, records readers before the records commit: every test file naming `records.md` or `memory_v2.csv` plus
  `tests/motion/test_solver_worker.py`, 1237 passed.
