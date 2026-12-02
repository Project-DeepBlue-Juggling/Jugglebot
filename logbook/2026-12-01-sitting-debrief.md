---
title: "Robot Sitting 2026-12-01 debrief (flown 2026-12-02): merged bridge timers cut stalls 2.5 to 3 times but not the refused lanes; the aim learner's first flight puts Ball 2's Feed at 7 mm; Leg 2 nearly lifted; four Hand SPINOUTs after late release knots; Leg 0 dropped alone and the five-Leg hold worked"
type: investigation
date: 2026-12-01
status: complete
phase: "Sitting debrief"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - logbook/2026-12-01-sitting-debrief.md
  - logbook/INDEX.md
  - docs/records.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-01-robot.results.yaml
  - ros_ws/src/jugglebot/jugglebot/leg_reference.py
  - ros_ws/src/jugglebot/jugglebot/orchestrator_node.py
  - ros_ws/src/jugglebot/jugglebot/stall_watchdog.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
subsystem: [skills, can-bridge, ball-butler, hand, legs, orchestrator]
tags: [sitting, debrief, columns, bridge-stall, aim-learner, spinout, mixed-case]
---

## Summary

One Sitting, flown 2026-12-02 08:26 to 09:00 from sheet `2026-12-01-robot` (42 steps, 5 launches planned; steps 1 to 16 flown, launches 3 to 5 not), on main with can-bridge v53, `gc_freeze` on and Ball Butler's aim learner on. 36 Ball-Butler-fed two-ball Columns Attempts (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21): 18 in bridge arm A (plain bridge) and 18 in arm D (`bridge_merge_timers:=true`, two launches because a Leg 0 fault ended the first). Six Attempts completed 20/20. Verdicts were derived from the logs and bags and confirmed once by the owner (2026-12-02), no row flipped.

| Item | Step | Verdict | What was measured |
|---|---|---|---|
| BUG-160 | 8 | inconclusive | Ball 2's Feed from the fourth Feed on: median \|dx\| 7.0 mm against the announced Site (radial 13.5 mm, n=17); no cap or OUTLIER WARN in 60 Feeds. Loss clause 0 of 8 by the log, 2 of 8 by the owner's notes |
| BUG-78 | 8 | fail | Owner: Leg 2 almost lifted out of its Base joint in a few Attempts. No Leg guard latch in launch 1; max planned Leg acceleration 5175 of 5200 mm/s^2 |
| BUG-163 | 8 | fail | No planned Leg acceleration above 5200 mm/s^2 at any installed Catch (max 4737; 5175 over all accepted moves), yet Leg 2 nearly lifted |
| FEAT-72 | 29 | data | Arms A and D only; see the table below. The arm A clause is met; arm B was not flown |
| IDEA-16, IDEA-32, FEAT-74 | 35, 36, 39 | inconclusive | Not flown |

Bridge arms, from `~/.ros/log/2026-12-02-08-26-37-*` (A) and `-08-43-19-*`, `-08-53-24-*` (D):

| | Arm A | Arm D |
|---|---|---|
| Armed time / Attempt time (min) | 12.82 / 4.90 | 12.08 / 5.56 |
| `setpoint loop stall` lines of 30 ms or more, per armed minute | 8.27 | 3.06 |
| Stalls of 60 ms or more (max) | 7 (98.2 ms) | 0 (51.1 ms) |
| Firmware STOP counter rise | +44 | +26 |
| Attempts ended LANE_REFUSED | 8 | 3 |

Attempt ends, A / D: LANE_REFUSED 8 / 3; ABORTED_FAULT 3 / 2; MISSED_CATCH 1 / 7; ABORTED_NO_RELEASE 3 / 1; NO_ADMISSIBLE_COMMAND 1 / 1; completed 2 / 4.

## Big picture

What went well. Ball Butler's aim learner flew for the first time and did what its replay promised: Ball 2's Feed landed a median 7 mm from its Site against 20 to 38 mm two days earlier, and Ball 2 stopped being the Ball that ends Attempts. Merging the bridge's timers cut the bridge stalls two and a half to three times and removed every stall above 60 ms; the owner has made it the launch default. The garbage-collection freeze held: no collection after startup in 25 armed minutes. And when Leg 0 dropped out alone mid-Catch, the firmware froze the other five Legs and held the Platform still for 33 seconds, the first real flight of that hold.

What did not. Lanes were still refused with the timers merged, three times in 18 Attempts, and those three were not bridge stalls: the frames reached the bridge 60 to 93 ms late. The Hand tripped SPINOUT_DETECTED four times, after none in the previous 1,392 Throws, each time braking into its top stop after a release that followed a bridge stall. Leg 2 nearly lifted out of its Base joint at the limits that were meant to prevent it. Leg 0's fault has no known cause.

What it means. The bridge's own stalls are one of two causes of refused lanes, and the smaller one once the timers are merged; the late arrival upstream is now the open question, and the stream forwarder is not aimed at it. The Hand SPINOUTs support the late-release-knot mechanism (BUG-111). BUG-163's claim stands: a Catch that passes every Leg limit can still nearly lift a Leg. The main Columns killer is now a Ball whose own Throw lands far from its Site.

Next. FEAT-72: fly a baseline on the new default, then the forwarder. BUG-111: run the 500 Hz replay on the four events, then fly its emit-lead arm. BUG-160: measure the Feed at the Catch plane from the bag. BUG-170: settle which channels the 0.94 margin covers, land it, then fly it and watch the Base joints. Leg 0 and the Hand's top stop: inspect before the next Sitting. The Human Catch steps wait for the next sheet.

## Discussion

**FEAT-72's two hypotheses, tested.** (b) "Merging the timers removes the stalls" is refuted as worded and confirmed as a reduction: per armed minute, stalls of 20 ms or more fell from 66.2 to 27.1, of 30 ms or more from 8.27 to 3.06 (conditional binomial test of Poisson rates, p = 3.4e-8), of 40 ms or more from 2.03 to 0.66. The two arm D launches agree within 11 %. What stayed: 3.1 stalls of 30 ms or more per armed minute, a maximum of 51 ms, and the 20 to 30 ms mass. (a) "Bridge stalls of 34 to 58 ms are behind the Hand MAX_DEVIATION and LANE_REFUSED ends" is not confirmed as worded. Every one of the 11 refusals followed a firmware STOP within 120 ms, and a stall of 34 ms or more sits in the 300 ms before 7 of the 11, far above chance. But the three refusals that classify as pure bridge stalls had loop gaps of 98, 63 and 88 ms, above the band, and the 34 to 58 ms stalls always came with a forward gap of 62 to 93 ms, a stream already late at the bridge input. Four refusals had no stall above 33 ms. All three of arm D's refusals were of the late-input kind. No `emitter wake gap` WARN falls near any of them, so the late arrival is not yet named: emitter, transport, or the bridge's receive side.

Caveats on the comparison: one arm A launch, flown first; about 5 minutes of Attempt time per arm against the 15 the Item asked for; stalls cluster, so the p-values are optimistic. A further one was found in the debrief: once the stall watchdog reaches its cap of 200 reports it kept capturing every thread's stack on each stall and then discarded it, so both arms ran with that load (arm A's 200 dumps cover only its first 117 s). That is fixed (below), which also means later arms are not load-matched to these two.

The 600 stack dumps show the setpoint thread waiting (`Event.wait` or `recv`) in 83 to 87 % of captured stalls in both arms and the executor main thread idle in `rclpy_wait`: no long Python callback shows as the stall, and merging the timers did not change that picture.

**Hand SPINOUT_DETECTED (BUG-111, BUG-57, BUG-84).** Four events in 375 Throws (arm A Attempts 7, 8 and 15, arm D Attempt 2). All four came in the brake right after a release, with the Hand overshooting to 10.52 to 10.80 rev (the clip is 10.501; clean launches top out at 9.51) and braking at -35 to -58 A. All four followed a can-bridge stall of 21 to 53 ms in the 60 ms before the release peak; about 5 % of clean launches have one. That supports BUG-111's late-release-knot mechanism at medium to high confidence. BUG-57's torque loss cannot be separated without the 500 Hz replay, which was not run; the Hand captures exist. BUG-84 is neither confirmed nor refuted: the trapped-Ball scan cannot see a marker at any of the four, and the Hand's telemetry shows no stall in the dive. The Hand was re-homed after the three arm A faults and not after the arm D one (the log goes FAULT, BOOT, IDLE, ACTIVE with no Homing); nothing enforces the re-home after a SPINOUT. No harm showed.

**Leg 0, 08:50:51.** Leg 0 tripped SPINOUT_DETECTED alone, back-driven at its 20 A current clamp near the end of a routine fast move during a Catch re-aim planned at 5054 mm/s^2; its peak in normal flight that day was 9.3 A. Cause not determined (candidates: an external load, the BUG-163 lift class, a late Leg frame, a drive-side fault as on 2026-08-10). The firmware froze Legs 1 to 5 and the Platform settled in 0.3 s at 3.76 degrees of tilt, 3 mm lower, and held for 33 s. The orchestrator refused the mixed-case recovery, which is the designed behaviour (ARMING_CONTRACT A6): SPINOUT_DETECTED is not among the errors known to keep a Leg's position reference, and Leg 0 had also sagged 0.36 rev against the 0.25 rev tolerance, though only the first reason was printed. The only designed way out is the E-stop button with the Platform supported.

The debrief confirmed from source that the Ctrl-C shutdown Stow bypasses that refusal: `_shutdown_stow` sends DEACTIVATE to all axes with no mixed-case check, and FW 53's `leg_deactivate.cpp` then re-seeds the dropped Leg at its measured length and re-engages it. The five live Legs descended 8 to 12 mm before the firmware held them. The owner decided (2026-12-02) not to change this: in the mixed case they press the E-stop button without Ctrl-C, which also keeps one continuous launch log.

**Missed Catches.** Arm D's 7 MISSED_CATCH against arm A's 1 is a labelling effect and an exposure effect, not a worsening: three of A's four loss ends were labelled ABORTED_NO_RELEASE (each a missed Catch of the Ball before, then its carried Throw), and A flew fewer Throws because 11 of its 18 Attempts ended on a lane or a fault. Per Throw the loss rate is the same (5 of 77 against 9 of 165, p = 0.77). BUG-78's "Ball 2 dominates" is withdrawn for this Sitting: Ball 2 was the first Ball lost in 5 of 14 ends, against 19 of 22 on 2026-11-30. The main class is a Ball whose own Throw lands 80 to 240 mm from its Site (8 of 14), which the owner saw as a collision in 4; the `/balls` topic could not separate a collision from a wild Throw. Throw landing scatter is unchanged (median 26.2 and 24.9 mm, p90 44.9 and 42.6 mm, inside the range of the last two Sittings).

**NO_ADMISSIBLE_COMMAND (BUG-170).** Both ends bound on Leg acceleration against 0.9 x 5200 = 4680 mm/s^2 (candidates 4824 and 4802). The link to the learned command is withdrawn: the plain model commands (4765 and 4726) were refused too. The owner decided to raise `MARGIN_FRAC` to 0.94 (4888 mm/s^2), accepting that Leg 2 nearly lifted at this Sitting at the old margin. The change is not on main: the one fraction gates Leg velocity, acceleration and jerk alike, and at 0.94 an Oval nomination that was refused at P4 passes, a high-low alternative changes and two more human lobs plan level. The work is parked on branch `debrief/margin-094` (four tests failing) for the owner to say whether all three channels move or acceleration only.

**Owner decisions, 2026-12-02.** `bridge_merge_timers` becomes the launch default. `MARGIN_FRAC` 0.90 to 0.94 (decided, not yet landed; see above). The shutdown Stow is left as it is.

## Trapped-Ball scan

`tools/trapped_ball_finder.py` on the three bags (`temp/logs/trapped_2026-12-02_*.txt`): the only ON_PLATFORM dwells are the last Ball resting on the Platform after a completed Attempt, none under the Hand. At the Hand SPINOUT windows the scan reads "cannot see". Nothing touches a missed Catch.

## Paperwork

- Records and learner Memory merged back from `temp/runtime` and committed first (Memory +394 rows, 6824 total). No record was beaten.
- Sheet `2026-12-01-robot` derived, confirmed (no flips) and closed: seven `## Sitting result` sections written.
- No held branch was flown, so nothing merged through `tools/sitting_merge.sh`.
- Fixes on main with this entry's trailer: the shutdown line and the ignored `clear_errors` now give the mixed-case remedy; a refused recovery names every reason; the stall watchdog stops capturing stacks at its report cap; then `bridge_merge_timers` as the launch default (node parameter default unchanged, as with `gc_freeze`).
- Progress notes on BUG-160, BUG-78, FEAT-72 (and its Sitting section rewritten for the new default), BUG-170, BUG-111, BUG-84, BUG-74, IDEA-16, IDEA-32, FEAT-74. BUG-163 and BUG-58 are held by other Sessions and carry only what the sheet close wrote; BUG-58's reading is in the Discussion above.
- Filed: BUG-174 (the Leg 0 SPINOUT, with its inspection as a Sitting section), BUG-173 (nothing forces a re-home after a Hand SPINOUT), IDEA-33 (a tee name for a relaunch within a sheet step).
- Three launches on the evening of 2026-12-01 (20:38, 21:41, 23:10; Columns and Hop, no fault lines) were flown without a sheet and are in the records ledger only.

## Estimates

From `python tools/sitting_times.py report` after recording this sheet (ledger: 175 rows, 9 sheets, 24 launches):

- `columns`: 6 sheets, 124 Attempts, 40.6 flying minutes, median 0.77 min per Attempt.
- Launch: median overhead 4.0 min and median duration 11.6 min over 24 launches.
- Sheet `2026-12-01-robot`: wall 34 min against hand-written 155 and data-based 63. The sheet was only flown to step 16 of 42, so this row understates a full sheet and will pull later data-based totals down.

## Verification

- Records and Memory commit (2026-12-02): `flock /tmp/jugglebot-tests.lock python -m pytest tests/sim/test_skills_gate.py tests/sim/test_runtime_records.py tests/sim/test_memory_scratch.py tests/motion/test_learner_replay.py tests/motion/test_memory.py tests/motion/test_records.py tests/ros/test_gui_records_api.py tests/ros/test_runtime_writes_untracked.py tests/sim/test_docs_links.py -q -p no:cacheprovider`: 249 passed in 152.55 s.
- Operator-message and watchdog fixes (2026-12-02): `flock /tmp/jugglebot-tests.lock ./run_tests.sh`: RESULT: PASS, 12472 passed, 53 skipped, 2 xfailed; serial 9 passed.
- `bridge_merge_timers` launch default (2026-12-02): `flock /tmp/jugglebot-tests.lock ./run_tests.sh`: RESULT: PASS, 12472 passed, 53 skipped, 2 xfailed in 837.13 s; serial 9 passed.
- This entry, the Items and the generated pages are documentation: the debrief commit's message names the scoped tests that read them and their result.
