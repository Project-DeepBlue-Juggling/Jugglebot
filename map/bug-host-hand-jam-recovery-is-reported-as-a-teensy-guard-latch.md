---
id: BUG-187
kind: bug
title: Host Hand jam recovery is reported as a Teensy guard latch, and a wild release refused by the tracker identity bound as never left the Hand
status: in_progress
created: '2026-12-06'
updated: '2026-12-14T09:40:29Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-06-fault-wording.md
- logbook/2026-12-10-hop-branch-lands.md
- logbook/2026-12-11-sitting-debrief.md
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-15'
night_skip_note: 'Flown again 2026-12-14, still unresolved: no Hand jam recovery and no wild release happened. The new wording is read when one does.'
---

Two end messages say the wrong thing. Both were found at the Sitting of 2026-12-06 and the owner approved the wording fixes. No threshold changes.

## Wording 1: a host jam recovery is reported as a firmware latch
- `fault_state` RECOVERING (the host Hand jam recovery) is printed as "Teensy guard latched" in `motion/skills/executor.py` (the ABORTED_FAULT end message, about line 5404) and "Teensy guard LATCHED" in `trajectory_node.py` (about lines 2391 and 2456).
- At 15:46:30 no firmware Guard latched: every STOP_EVENT read latched 0. It would wrongly count against the "no Guard latch after any STOP" line.
- Fix: for RECOVERING say "host recovery in progress (Hand jam or guard-recovery park), no firmware latch"; keep "Guard latched" for firmware states.

## Wording 2: a wild release is reported as "never left the hand"
- A release the tracker confirmed at the release instant, whose fitted landing was refused by the 200 mm identity bound (221 and 350 mm), ends ABORTED_NO_RELEASE "never left the hand".
- Fix: end it as a wild Throw (MISSED_CATCH, "left the Hand wild: landed N mm from the Site") and keep ABORTED_NO_RELEASE for no confirmed launch. `INVARIANTS.md` section 8 is amended first. The identity bound does not move.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`. Related: BUG-183.

## Sitting

- setup: level
- why: text-only fix (RECOVERING is a host word, a wild release says so); it needs no flight of its own, so this is a low-priority check that rides along if a Hand jam or a wild release happens during another Item's flight.
- do:
  - Nothing to fly. If a Hand jam or a wild release happens in any flight of the Sitting, read the end line: `grep -E "RECOVERING|left the hand wild|never left the hand" launch.log`.
- pass: a Hand jam recovery reads "a host recovery is in progress" and never "Teensy guard latched"; a refused-by-identity-bound release reads "left the hand wild: landed N mm from the Site"; if neither happened, the check is not flown and no verdict is drawn.
- record: the end line word for word, or that neither event happened.
- minutes: 2

## Sitting result (2026-12-07 12:05)

- verdict: inconclusive
- notes: (sheet 2026-12-07-robot, step 25) [derived: step 25 not flown: the Sitting stopped at step 14 on core CAN bus Faults]

## Sitting result (2026-12-09 20:30)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 25) [derived: neither named event happened as worded: grep RECOVERING|left the hand wild in ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log and ~/.ros/log/2026-12-09-19-34-38-456411-jetson-932546/launch.log prints nothing.
  - Two ends read 'never left the hand (no release evidence by +0.5 s)' at ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log lines 7497 (Attempt 11, throw 19/21) and 9506 (Attempt 14, throw 21/21); operator note for Attempt 14 is 'messy catch rolled out of the hand right at the end' (a Ball that may have left the Hand), Attempt 11 'messy catch led to messier throw'.
  - Step 10 Attempt 6 had a Ball briefly jammed under the Hand but produced no RECOVERING end line (ended MISSED_CATCH, line 20503). The criterion says no verdict if neither happened.]

## Sitting result (2026-12-09)

- verdict: inconclusive
- notes: Neither event happened. (sheet 2026-12-09-robot-2, step 19) [derived: grep RECOVERING / left the hand wild / never left the hand / Teensy guard in launch.log: 0 lines; owner: neither event happened.]

## Sitting result (2026-12-10 18:42)

- verdict: inconclusive
- notes: Nothing was printed. Great result! (sheet 2026-12-10-robot, step 17) [derived: temp/logs/launch_2026-12-10_1.log: the sheet grep printed nothing; no Hand jam and no refused release happened in this launch, so the check was not flown.]

## Sitting result (2026-12-11 19:18)

- verdict: inconclusive
- notes (split into bullets):
  - Even after running three attempts at the 101-throw cycle (with the third being successful!!), there weren't any jams or wild releases this Sitting. (sheet 2026-12-11-robot, step 14) [derived: grep -E "RECOVERING|left the hand wild|never left the hand" finds 0 lines in temp/logs/launch_2026-12-11_1.log and in the full ROS log; the trapped-Ball scan finds no Hand stall.
  - Neither event happened, in the sheet steps or in the four Columns Attempts after them, so the check was not flown.]

## Sitting result (2026-12-12 17:25)

- verdict: inconclusive
- notes (split into bullets):
  - Detected!
  - (venv) jetson:/home/jetson/Desktop/Jugglebot/ (main) $ grep -nE "RECOVERING|left the hand wild|never left the hand" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-12_1.log [16:33:10] 1640:16:36:48.210 skill ERROR columns ENDED (ABORTED_NO_RELEASE): throw 13/21 never left the hand (no release evidence by +0.5 s) · 10/11 caught · apex 0.82–0.96 m · worst landing 43 mm · landing median 31 mm over 11 ·
  - release +8 ms..+11 ms (sheet 2026-12-12-robot, step 15) [derived: Not flown: the deliberate Hand jam at 16:36:48 ended the Attempt ABORTED_NO_RELEASE (line 1640) with no Hand jam recovery, no fault_state change and no wild release line, so neither wording the criterion names was printed.]

## Sitting result (2026-12-13 01:53)

- verdict: inconclusive
- notes: (sheet 2026-12-13-robot, step 15) [derived: Not flown: step skipped; no Hand jam recovery and no wild release in either launch log.]

## Sitting result (2026-12-13 13:41)

- verdict: inconclusive
- notes: No output (sheet 2026-12-13-robot-2, step 15) [derived: launch_2026-12-13_3.log: grep RECOVERING|left the hand wild|never left the hand|Teensy guard latched prints 0 lines; no Hand jam or wild release; check not flown]

## Sitting result (2026-12-13)

- verdict: inconclusive
- notes: Empty output (sheet 2026-12-13-robot-3, step 14) [derived: launch_2026-12-13_4.log whole log: 0 lines for RECOVERING, left the hand wild, never left the hand, guard latched; no Hand jam or wild release happened, so no verdict is drawn]

## Sitting result (2026-12-14 19:45)

- verdict: inconclusive
- notes (split into bullets):
  - (venv) jetson:/home/jetson/Desktop/Jugglebot/ (offline/flight-2026-12-14) $ grep -nE "RECOVERING|left the hand wild|never left the hand" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-14_1.log 389:18:25:20.358 skill ERROR columns ENDED (ABORTED_NO_RELEASE): throw 21/21 never left the hand (no release evidence by +0.5 s) · 19/20 caught · apex 0.94–0.97 m · worst landing 115 mm · landing median 29 mm
  - over 20 · release +5 ms..+8 ms · Empty start 683:18:29:24.471 skill ERROR columns ENDED (ABORTED_NO_RELEASE): throw 32/40 never left the hand (no release evidence by +0.5 s) · 29/30 caught · apex 0.89–0.97 m · worst landing 216 mm · landing median 32 mm over 30 · release +7 ms..+13 ms · Empty start (sheet 2026-12-14-robot,
  - step 20) [derived: temp/logs/launch_2026-12-14_1.log: grep RECOVERING|left the hand wild|never left the hand prints only the two ABORTED_NO_RELEASE ends (L389, L683, missed release evidence, not a Hand jam or an identity-bound refusal); RECOVERING 0 and wild 0 in the tee and full logs, so neither event named happened. The Leg 0 SPINOUT (L2609) is a real Teensy guard latch, not a Hand jam.]

## Progress

- 2026-12-07: Wording fix built and gated on the held branch offline/fixes-2026-12-06-int; awaits a robot Sitting (entry logbook/2026-12-06-fault-wording.md): RECOVERING is a host word, a wild release says so. Text only; needs no flight, read the text if a Hand jam or wild release happens.
- 2026-12-07: Not flown at the Sitting of 2026-12-07 (neither a Hand jam recovery nor a wild release happened); verdict inconclusive.
- 2026-12-09: Not flown at the Sitting of 2026-12-09: no Hand jam recovery and no wild-release refusal happened. Two ABORTED_NO_RELEASE ends (Attempts 11 and 14) read the old 'never left the hand' wording; their release in the bag is unread (see BUG-183).
- 2026-12-10: Flown at the Sitting of 2026-12-09, verdict unresolved: neither a Hand jam recovery nor a wild release happened, so the new wording was not shown.
- 2026-12-10: Landed on main 2026-12-10 with the Hop branch, still unshown: no Hand jam recovery or wild release has happened since. The Sitting section now flies main.
- 2026-12-10: Flown at the Sitting of 2026-12-10, verdict unresolved: no Hand jam and no refused release happened, so the wording check was not exercised (third Sitting without the event).
- 2026-12-11: Flown at the Sitting of 2026-12-11, verdict unresolved: no Hand jam and no wild release happened in six human Catch goals and four Columns Attempts (151 Catches).
- 2026-12-12: Sitting 2026-12-12: not flown. The owner jammed the Hand on purpose (stall 70.9 A at 16:36:44.9); the Attempt ended ABORTED_NO_RELEASE with no Hand jam recovery and no wild release, so neither wording was printed. Verdict inconclusive.
- 2026-12-13: Flown at the Sitting of 2026-12-13, verdict unresolved: no Hand jam recovery and no wild release happened.
- 2026-12-13: Flown at the Sitting of 2026-12-13 (sheet 2), verdict unresolved: no Hand jam and no wild release happened, so neither message was printed.
- 2026-12-14: Flown at the Sitting of 2026-12-13, verdict unresolved: no Hand jam or wild release happened
- 2026-12-14: Flown at the Sitting of 2026-12-14, verdict unresolved: no Hand jam recovery and no wild release happened, so neither wording was exercised. New: two Columns ends read ABORTED_NO_RELEASE although the Ball was lost at the Catch before (the Catch verdict abstained on SEATED samples left by the previous Ball).
