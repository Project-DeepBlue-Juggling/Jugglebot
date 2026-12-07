---
title: "Robot Sitting 2026-12-07 debrief: stopped at step 14 of 28 by core CAN bus BUS_OFF storms (bit1, transmit side, the 2026-07-31 signature); a separate Activate ladder bug stepped the Legs down at 12 rev/s; the Hop learned but now meets Ball 2"
type: investigation
date: 2026-12-07
status: complete
phase: "Sitting debrief"
related_plan: pattern-progression.md
related_issues: []
files_changed:
  - logbook/2026-12-07-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-07-robot.results.yaml
  - plans/active/pattern-progression.md
---

# Robot Sitting 2026-12-07 debrief

Sheet `2026-12-07-robot`, two launches. Launch 1 ran 10:51 to 11:36 (log
`~/.ros/log/2026-12-07-10-51-02-285943-jetson-2112622/launch.log`, bag `~/Desktop/rosbags/2026-12-07_10-51-02`).
The owner then rebooted the Jetson. Launch 2 ran 11:41 to 11:45 (log
`~/.ros/log/2026-12-07-11-40-58-076082-jetson-10344/launch.log`, bag `~/Desktop/rosbags/2026-12-07_11-40-58`).
The code flown was not `main`: it was the held branch `offline/fixes-2026-12-06-int` at tip `21998fdb`, both packages
rebuilt, can-bridge FW 56 / PROTOCOL 15, stream forwarder on, `stall_watchdog_timeout_s:=0.03`.
Records and Memory were committed first (`docs(sitting): records and Memory from the Sitting of 2026-12-07`): 271
Memory rows, 20 of them `holding_start` Hop rows that `main` skips with a warning until the branch lands.

## Summary

The Sitting stopped at step 14 of 28 on core CAN bus faults. Steps 15 to 25 were not flown. Nine Items got a Sitting
result. Two passed by owner flip (BUG-184, BUG-186), BUG-178 is data, and six are inconclusive. Nothing merges: the
code for BUG-184 and BUG-186 sits on the held branch with three unflown Items (BUG-176, BUG-187, BUG-188), so the
branch stays held and both Items stay `in_progress` with a note. Seven new Items were filed (BUG-193 to BUG-199).

## Big picture

The Sitting stopped at step 14 of 28. The robot's core CAN bus (Legs, Hand, Platform Teensy) developed bit-error storms, and three times
the bridge's controller went BUS_OFF for a few milliseconds. One 100 ms status sample of that is enough to force a Fault and a Stow, which
is why the machine kept lowering and then recovering by itself. No drive faulted; the Jetson, the UDP link and the commanded motion are
ruled out, and so is the held branch. The errors are almost all bit1 errors on the bridge's own transmissions with no ACK errors:
something holds the bus dominant while the bridge transmits. It is the 2026-07-31 signature again. Faint blips began at 10:57:53, sustained
storms at 11:26:57 with the Platform still, and it survived a Jetson reboot and a bridge restart. The failing part is not identified.

The fast lowering was a second, separate defect. The bridge's own Activate ladder timed out after 10 s because the Hand never reached its
park band, and its return to Stow sent 0 rev to Legs the host had already switched to passthrough. All six Legs stepped down at the drives'
12 rev/s limit. For 8.6 s before that the armed stream was silently suppressed. This does not need a bus fault to happen.

Before the faults, the Hop learner worked: the Hop's median error fell from 64 mm to 21.5 mm. That uncovered a collision. An accurate Hop
passes Ball 2's first Throw with about 29 mm to spare, and five Attempts lost both balls at once. The emitter backstop never false-tripped;
the one LANE_REFUSED was a 75 ms frame gap, which is BUG-185. Rotating Columns completed 0 of 10 Attempts, cause unknown. The human Catch
Items were not decided.

Next: find the bus fault on the bench (resistance, scope or sniffer, swap the bridge controller), fix the Activate ladder class before the
robot is armed again, land the console lines, then refly the held branch.

## Verdicts

The derived column is the debrief's reading of the log against the Item's `pass:` line. The confirmed column is what the
owner confirmed and what `sheet close` wrote to the Items.

| Item | Step | Criterion (short) | Measured | Derived | Confirmed |
|---|---|---|---|---|---|
| BUG-186 | 8 | median first-Throw error under 35 mm over Attempts 4 on, and no Attempt lost at Throw 1 with error under 70 mm | median 21.5 mm (n 22); 5 Attempts (6, 8, 9, 11, 12) lost at Throw 1 with first-Throw error 19 to 42 mm | fail | **pass (owner flip)** |
| BUG-178 | 8 | data row: Empty against Holding starts after a failure | Empty 7 (1 completed, 4 early, mean 7.0 Catches), Holding 8 (2 completed, 4 early, mean 9.6) | data | data |
| BUG-184 | 10 | no emitter freeze line, no LANE_REFUSED, wake gaps over 45 ms counted | 0 freeze lines; 1 LANE_REFUSED (rotating Attempt 2, 11:13:04); 5 wake gaps of 45 ms or more | fail | **pass (owner flip)** |
| IDEA-16 | 14 | C of 15 human Throws caught with C at least 10, no Catch planned on a phantom | 4 of 8 (launch 1, stopped by the operator), 1 of 9 (launch 2, ABORTED_FAULT); no replay | inconclusive | inconclusive |
| IDEA-32 | 15 | both goals end by themselves, data row | step not flown | inconclusive | inconclusive |
| FEAT-74 | 19 | tilted goals end Level, 4 deg Catches at least the level goal's | steps 17 to 19 not flown | inconclusive | inconclusive |
| BUG-176 | 19 | no TILT_PIN refusal, or a re-seat follows and the next lob plans | step not flown | inconclusive | inconclusive |
| BUG-188 | 23 | learned human Catch aim error below the record-only goal's | step not flown | inconclusive | inconclusive |
| BUG-187 | 25 | jam recovery reads host recovery, wild release reads wild | neither event happened; step not flown | inconclusive | inconclusive |

The two flips: BUG-186 because the Hop did learn its offset and the lost Attempts are a collision with Ball 2 (BUG-198,
its own Item), not a Hop miss. BUG-184 because the backstop never false-tripped in either goal, and the one LANE_REFUSED
is the BUG-185 mechanism, not the backstop's.

## The bus fault

**Evidence.** The bridge's own transmitter on the core bus failed. TEC climbed with REC near 0, nearly all errors were
`bit1` (the bridge sends recessive and reads dominant) with `txctx` about equal, bit0 was 0 and ACK errors were +2 in
45 minutes. Launch 1 totals: tecInc +134,577, bit1 +10,815, stuff +3,307, form +2,193, crc +105. Launch 2: tecInc +72,514,
bit1 +7,002, form +3,041, stuff +1,628, ack 0. Every axis stayed Closed-loop with `active_errors` 0 and `disarm_reason` 0,
bus voltage held 45.2 V, FET temperatures were flat at 33 to 39 C, and there was no `/robot_state` gap over 75 ms and no
UDP link loss. It is the signature of `logbook/2026-07-31-can3-drive-path-fault-jugglebot-to-can2.md`, now on the CAN2
controller that took the Jugglebot role then. `/link_status` still calls the bus `bus1_health` and `can3_errors`; the
names follow the role.

**Timeline.** Seven one-second blips from 10:57:53 (699 TX errors in 36 minutes, TEC 0). The first sustained storm began
at 11:26:57 with the Platform holding still (570 to 3439 errors per second, TEC 147) and stopped by itself at 11:27:30.
The second storm ran 11:34:07 to 11:35:45. Each of three BUS_OFF samples (11:34:10, 11:35:41 in launch 1, 11:44:31 in launch
2) set `has_fatal_can_error` for one 100 ms publish, and the orchestrator forced FAULT and a profiled Stow at about
2.5 rev/s. The storm continued with the Legs Idle and nothing streaming. Launch 2 had counters moving at its first
sample, 2.5 minutes after the bridge booted and before Homing. Balls hit a Platform strut and the Platform top before the
onset; that is a lead, not a finding.

**Ruled out.** The Jetson, the UDP link, commanded motion and the stream (storms ran with the Legs Idle and survived a
Jetson reboot and a bridge restart); the held branch (counters moved before any motion in launch 2); a drive fault; bus
voltage sag; temperature; one axis worse than the others; the firmware CAN_BUS_DOWN Stow (`fault_state` stayed NONE).

**Not determined.** Which part fails: the bridge CAN2 transceiver, the hub connector, the Platform loom, termination or one
node pulling the bus dominant. Why storms start and stop abruptly (0 to over 1000 errors per second in 2 s); an
intermittent contact fits better than a load weakness. Filed as BUG-193, with the bench checks in order (end-to-end
resistance, loom connector wiggle test, listen-only sniffer or scope during a 2 minute hold, swapping which controller
carries the bus). The owner asked what triggered the Fault because the console did not print it: console lines naming a
CAN bus fault, its onset and its counters are approved, logging only, and are being built separately.

## The fast lowering

At 11:34:44.43 all six Legs went from about 2.2 rev to Stow in 0.26 s at 11.8 to 12.4 rev/s, the drives' own velocity
limit and 4.7 times a normal Stow, overshooting to -0.12 rev against the -0.11 rev Stow window. The mover was the
can-bridge Activate ladder, not a bus fault and not the firmware deferred Stow (`bridge_stow_pending` 0).

- ACTIVATE_TO waits for the Hand too. The Hand sat at 0.0613 rev for 10 s and its park target never took effect (not
  delivered or overwritten, undetermined).
- The host watched only the Legs, declared success at 11:34:35.60, switched them to PASSTHROUGH and armed.
- At the 10 s timeout the ladder ran its return to Stow: Hand IDLE, 8 A limit (the bag shows -8.0 A on all six), Set_Input_Pos
  0.0 on Legs now in PASSTHROUGH.
- For 8.6 s the firmware sent no stream frame while the host believed it was streaming.
- Consequences: the Guard latched MAX_DEVIATION on all six, then the clear_errors returned FAULT to ACTIVE on Idle Legs
  (BUG-196) and the arm was refused 11 times; a WAITING human_catch goal had survived the earlier Fault (BUG-197).

The class is a Leg move whose safety depends on a TRAP_TRAJ mode frame that is never read back (nine direct send sites).
Filed as BUG-194 with the non-threshold fixes, the owner limits with numbers and the records to add. Confidence that the
ladder was the mover is about 95 percent; the DEACTIVATE variant is under 5 percent.

## Columns findings

- **The Hop learned.** Median first-Throw error 21.5 mm over Attempts 4 to 25 (64 mm on 2026-12-06). The correction settled
  by Attempt 3 at about (-20, -16) mm. The 70 mm Hop authority was never reached in fed Columns (largest 30 mm).
- **It now meets Ball 2.** Five of 25 fed Attempts (6, 8, 9, 11, 12) lost both balls at once; the owner saw an immediate
  mid-air collision at each. All five Hops landed inward (dx -17.7 to -34.2 mm). Nominal ballistics give about 103 mm
  centre to centre for a Hop on its Site and 79 mm for one 30 mm inward (contact below 74 mm). Log fits only; the bag was
  not read. Filed as BUG-198, owner decision on the remedy.
- **Fed Columns:** 25 Attempts, 9 completed, 15 MISSED_CATCH, 1 LIMIT_ACC. Loss rate about 5.7 per 100 Throws (4.9 on
  2026-12-06). Feed losses: 1 before the owner moved Ball Butler's Base after Attempt 10, 5 after. BUG-179's fix is not in.
- **LANE_REFUSED (rotating Attempt 2, 11:13:04):** the emitter stalled about 50 ms, the next frame was stamped 75 ms after
  the playing one, the Hand cover (about 70 ms) lapsed and the resume was refused. No emitter freeze line printed all
  Sitting, so the BUG-184 backstop behaved. This is the BUG-185 mechanism; GIL contention is the lead.
- **Negative re-aim margin class:** LIMIT_ACC at fed Attempt 25 (5388 and 5396 mm/s2 against 5200) and NO_ADMISSIBLE_COMMAND
  at rotating Attempt 6 (4933 against 4888 mm/s2, 100.9 percent). Every nomination warned RE-AIM MARGIN NEGATIVE. Noted on BUG-75.
- **Rotating Columns:** 0 of 10 Attempts completed (99 Catches; 8 MISSED_CATCH, 1 LANE_REFUSED, 1 NO_ADMISSIBLE_COMMAND),
  worse than 2026-12-06, cause not determined. Noted on `plans/active/pattern-progression.md` P8.

## Human Throw findings

- 134 human_throw tracks started in 9.5 minutes before the first goal. 127 were stopped by the 500 mm/s start-speed rule.
  92 of 134 started at one fixed point (358, 767, 1254) mm: constant unlabeled markers flickering in and out of view.
- Three fast tracks (ids 509, 513, 514, 11:25:18 to 11:25:31) reached `/human_throws`: 4.4 to 5.0 m/s, vz +3.3 to
  +4.3 m/s, apex 2.5 m. The owner threw nothing for the robot. What the object was is not determined. No goal was
  running, so nothing moved and nothing was learned (240 learned rows, none before the goal).
- The height floor held (BUG-175 not back). Options with numbers are on BUG-199; vz at least 2500 mm/s plus horizontal
  speed at most 1500 mm/s keeps 47 of 47 real lobs and passes 1 of 52 non-real tracks.
- Real lobs: launch 1 goal 4 of 5 planned caught, 3 refused SETTLE_SITE; launch 2 goal 1 of 9, 3 refused SETTLE_SITE, ended
  ABORTED_FAULT by the bus fault. Re-aim was declined every time (0.42 to 0.46 s lead against 0.49 s).

## Discussion

**Withdrawn: the fast lowering was the firmware's deferred CAN_BUS_DOWN Stow at 2.5 rev/s.** The log reading guessed that
the lowering at 11:34:44 was the firmware's deferred Stow after a bus-down trip. The bag refutes it: the Legs moved at
11.8 to 12.4 rev/s, not 2.5, with `teensy_stow_pending` 0, `bridge_stow_pending` 0 and `fault_state` NONE until the Guard
latched afterwards. The Legs stayed Closed-loop, braked at the bottom and pulled back from the overshoot, so it was a step
target followed at the drive limit. The mover is the Activate ladder's return to Stow onto PASSTHROUGH Legs. Two other
corrections from the same reading: the onset is 11:26:57, not 11:27:01, and the log reading's "zero bus episodes during
Columns" is seven one-second blips from 10:57:53.

**Why the owner's flips stand.** BUG-186's second clause asked that no Attempt be lost at Throw 1 with an error under
70 mm. The clause was written when the Hop's miss was the only way to lose Throw 1. It missed the case where an accurate
Hop meets Ball 2, which is a different defect with a different remedy (BUG-198). BUG-184's clause counted any
LANE_REFUSED; the one that happened is the BUG-185 mechanism, so the backstop is not what failed.

**Why the bus fault is physical, with low confidence on the part.** The signature (bit1 transmit side, no ACK errors,
REC near 0, storms with nothing streaming, persistence across a Jetson reboot and a bridge restart) points at the wire
layer. It cannot tell the transceiver from the loom: the bag holds only the bridge's own counters. The settling
evidence is a sniffer or scope plus the controller swap, in the order listed in BUG-193.

## Owner decisions made

1. The two flips above (BUG-186 and BUG-184 pass). The Hop meeting Ball 2 becomes its own Item (BUG-198); the LANE_REFUSED
   goes to BUG-185.
2. Console lines naming a CAN bus fault, its onset and its counters: approved, on `main`, logging only, built separately
   (logbook entry `2026-12-07-can-bus-fault-console-lines`, not written here).
3. Fix scope stands: non-threshold bugs are fixed, limits come back with numbers.

## Open owner decisions

- Should a single 100 ms BUS_OFF sample force a Fault and a Stow, or must it be sustained (BUG-195)?
- Hop target: bias it outward, or delay Ball 2's first Throw (29 mm clearance at the Site against a Hop scatter of sd 18 mm
  in x; BUG-198).
- Fast-lowering limits (BUG-194): per-frame slew bound (0.024 rev per tick hard backstop, 0.005 rev per tick for ladder
  moves), a Stow deceleration ramp (0.31 rev at 10 rev/s2, 0.10 rev at 30 rev/s2), Hand park tolerance (0.01 rev today, for
  example 0.03 rev for the Hand only).
- Stricter human Throw test (BUG-199): vz at least 2500 mm/s plus horizontal speed at most 1500 mm/s, or a Fit-landing radius
  of 700 mm; plus a fixed-cell exclusion for the static markers (GUI and log only).
- `human_catch_reaim_min_lead_s` 0.49 s: every re-aim arrived at 0.42 to 0.46 s and was declined again (IDEA-16).
- Whether to land the held branch before its three unflown Items (BUG-176, BUG-187, BUG-188) fly.

## Follow-ups filed

| ID | Priority | Title |
|---|---|---|
| BUG-193 | high | The core CAN bus goes BUS_OFF in bit1 error storms on the bridge's transmit side with no ACK errors, the 2026-07-31 signature again |
| BUG-194 | high | The bridge Activate ladder timed out on an unparked Hand and its return to Stow stepped all six Legs down at the drives' 12 rev/s limit |
| BUG-195 | medium | A single 100 ms BUS_OFF sample forces a Fault and a Stow and the host does not latch it, so the operator re-arms onto the same bus |
| BUG-196 | medium | After clear_errors on a Guard-only latch the state machine goes from FAULT to ACTIVE with the Legs Idle |
| BUG-197 | medium | A waiting human_catch goal survives a FAULT and is live when the operator re-arms |
| BUG-198 | high | An accurate Hop passes Ball 2's first Throw with about 29 mm of clearance and 5 of 25 fed Attempts lost both balls at once |
| BUG-199 | medium | Human Throw detection passes phantom static markers into /balls and three unexplained fast tracks reached /human_throws |

Progress notes (no status change) on BUG-184, BUG-186, BUG-185, BUG-178, BUG-179, BUG-74, BUG-75, IDEA-16, IDEA-32, FEAT-74,
BUG-176, BUG-188 and BUG-187.

## What was not done or not verified

- Steps 15 to 25 were not flown: IDEA-32, FEAT-74, BUG-176, BUG-188 and BUG-187 have no result beyond inconclusive.
- The bag was not read for the Hop collision (BUG-198), the bag wake-gap count over 45 ms (BUG-184's record), or IDEA-16's
  phantom replay.
- Unshown on FW 56 hardware: a staleness E-stop, a hold forming on the robot to a clean resume, the hold release on Legs,
  a mid-stroke STOP on the robot.
- Why the Hand's park target did not act, which trigger fired (timeout or the bus command gate), and what held the emitter
  thread for 50 ms are undetermined. Whether the Activate ladder bug happened on earlier Sittings was not scanned.
- No code was changed and nothing was merged or flashed. The mechanical check of the Legs and stops after the fast lowering
  is owed (BUG-194).

## Estimates

`python tools/sitting_times.py record 2026-12-07-robot` wrote 27 step rows (two launches, 55 min wall, 37 Attempts, 12.5
min flying, hand-written total 177 min; the human_catch Attempt started 11:33:27 had no end line and was counted to 11:36:18);
then `report`:

```
Pattern                sheets  attempts   flying min   median min/Att
columns                    10       236         75.7             0.77
columns_rotating            4        39         13.4             0.72
human_catch                 4        22         30.1             1.84
launch: median overhead 3.9 min over 39 launch(es); median duration 11.1 min over 39
2026-12-07-robot              1     55      177          64        +16%      +222%
next sheet: data-based = hand-written x 0.36 (median wall/hand-written over 16 sheet(s))
```

The data-based estimate for this sheet (64 min) was 16 percent above the 55 min flown; the hand-written total ran 222
percent high.

## Verification

- Sources: launch 1 log `~/.ros/log/2026-12-07-10-51-02-285943-jetson-2112622/launch.log` and bag
  `~/Desktop/rosbags/2026-12-07_10-51-02`; launch 2 log `~/.ros/log/2026-12-07-11-40-58-076082-jetson-10344/launch.log` and
  bag `~/Desktop/rosbags/2026-12-07_11-40-58`; sheet `map/sheets/2026-12-07-robot.yaml` and its results file.
- This entry is analysis and paperwork: no code changed, so there is no test count to claim beyond the check below.
- 2026-12-07, `flock /tmp/jugglebot-tests.lock python -m pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_docs_links.py tests/sim/test_plans_index.py tests/sim/test_glossary_avoid_words.py tests/sim/test_mapkit*.py tests/sim/test_sitting_debrief_protocol.py -q -p no:cacheprovider`, run after `python -m mapkit gen`: **404 passed in 39.94 s**. Documentation, map and ledger files only, so these named tests stand in for the gate.
