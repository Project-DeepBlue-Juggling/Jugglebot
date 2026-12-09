---
title: "Robot Sitting 2026-12-09 debrief: 26 fed Columns Attempts with the Hop biased 15 mm outward (BUG-198 passes, 3 mid-air collisions in about 550 Throws); the core CAN bus clean for 45 min 50 s (BUG-193 closed); human Catch cut short by a skill_node self-deadlock in the held BUG-197 code (BUG-201, fixed on the branch)"
type: investigation
date: 2026-12-09
status: complete
phase: "Sitting debrief"
related_plan: pattern-progression.md
related_issues: [BUG-198, BUG-193, BUG-199, BUG-201, BUG-197]
files_changed:
  - logbook/2026-12-09-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-09-robot.results.yaml
---

# Robot Sitting 2026-12-09 debrief

Sheet `2026-12-09-robot`, two launches, can-bridge FW 56 / PROTOCOL 15, stream forwarder on,
`stall_watchdog_timeout_s:=0.03`.

| Launch | Time | Log | Bag | Steps |
|---|---|---|---|---|
| 1 | 18:58 to 19:34 | `~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log` | `~/Desktop/rosbags/2026-12-09_18-58-43` | 3 to 14 |
| 2 | 19:34 to 19:44 | `~/.ros/log/2026-12-09-19-34-38-456411-jetson-932546/launch.log` | `~/Desktop/rosbags/2026-12-09_19-34-38` | 15 to 18 |

- **Why two launches:** the owner relaunched after the first skill_node hang. The bridge kept its homed and levelled
  state, so launch 2 ran no Homing.
- **Code flown:** not `main` but `sitting/2026-12-09` at `173666aa`, which is the held branch
  `offline/fixes-2026-12-07-hop` (93c53c5d) merged with `main`.
- **Records and Memory:** committed first as `e7094a5f`: `docs/records.md`, and 480 rows of `jugglebot` Memory
  (8923 in all). That includes the 2026-12-08 juggle test.

## Summary

- **Passed (3).**
  - BUG-198: the Hop's 15 mm outward bias. The branch stays held.
  - BUG-193: the core CAN bus was clean for 45 min 50 s. Closed.
  - BUG-199: the human Throw speed rule. Closed.
- **Data (2):** BUG-178 and IDEA-32.
- **Inconclusive (5):** IDEA-16, FEAT-74, BUG-176, BUG-188 and BUG-187. Steps 19 to 23 were skipped after the
  second hang.
- **Merged:** nothing. The Hop branch still carries unflown Items (BUG-176, BUG-187, BUG-188), as on 2026-12-07.
- **New bug fixed on the branch:** skill_node deadlocked on its own lock twice during human Catch goals (BUG-201). It
  was fixed on `offline/fixes-2026-12-07-hop` at `a54bd386`, with the logbook entry following at `848f5357`.
- **New follow-up:** BUG-202, balls lost onto the Platform top in rotating Columns.
- **Owner decisions:**
  - all verdicts confirmed as derived;
  - no change to the 5200 mm/s² Leg acceleration limit after 2 LIMIT_ACC ends.

## Big picture

**What went well.**
- Fed two-ball Columns is now dependable. Of 26 Attempts with the Hop aimed 15 mm outward, 18 ran their full 20
  Catches, and the owner called it "an exceptional run".
- The bias did its job:
  - no Hop was lost or refused in 16 Holding starts;
  - no Attempt died at the Hop's collision point;
  - mid-air collisions fell to 3 in about 550 Throws (0.55 per 100, against 0.9 and 2.1 on 2026-12-06).
- The core CAN bus was clean for the whole Sitting, which supports the 2026-12-08 loom connector repair. BUG-193 is
  closed.

**What did not.**
- The human Catch half failed on software, not on the robot. The held BUG-197 code made skill_node deadlock on its
  own lock whenever mocap reported the Robot frame unsettled between lobs. It happened twice, both times the node went
  deaf, and the owner stopped at step 18.
- The hangs were physically benign, but the action cancel was dead while they lasted.
- Human Catches still sit too far back in -y, and 6 to 7 lobs per goal land outside the reach box.

**What it means.**
- The Hop bias belief is confirmed, and the bus repair holds so far.
- Offline gates miss conditions that only live mocap creates. This deadlock needed an unsettled frame, which no test
  produced until today.
- LIMIT_ACC is not the dominant miss (2 of 33 starts), so BUG-5's margin stays as it is.

**Next.**
- Rebuild the Hop branch (now with the BUG-201 fix) and refly the human Catch half: steps 14 to 23. That covers IDEA-16,
  IDEA-32, FEAT-74, BUG-176, BUG-188 and BUG-201.
- Once BUG-176, BUG-187 and BUG-188 have flown, land the Hop branch. It carries the passed BUG-184, BUG-186 and BUG-198.
- Rotating Columns still ends on mid-air and Platform-top losses (BUG-74, BUG-202).
- BUG-179's Robot frame moved 94 mm between the two launches. That needs an answer before trusting frame-based aims.

## Verdicts

Derived from the logs and confirmed by the owner once, with no flips (`mapkit sheet confirm`, 2026-12-09 20:30).

| Item | Step | Verdict | Measured |
|---|---|---|---|
| BUG-178 | 8 | data | After a failure: Empty starts 2 of 2 completed, Holding starts 6 of 6 completed. No early end followed a failure. |
| BUG-198 | 10 | pass | 16 Holding starts: no Hop lost, no refusal on skill 0 or the Hop's Catch, no 0/2 at skill 3. |
| IDEA-16 | 14 | inconclusive | 7 of 13 caught when skill_node hung, so "C of 15" is undecided. |
| BUG-199 | 14 | pass | In the 60 s standing still, no track reached `/human_throws`. None of the 13 lobs was rejected by the new rules. |
| IDEA-32 | 15 | data | Banking off: 7 of 21 (6 refused). Full Banking: 7 of 13, cut short by the hang. |
| FEAT-74 | 19 | inconclusive | Step skipped. At 4 deg: 0 TILT_NOT_HONOURED. |
| BUG-176 | 19 | inconclusive | Step skipped. At 4 deg: 0 TILT_PIN. |
| BUG-188 | 23 | inconclusive | Step skipped. Record-only rows grew from 240 to 868. |
| BUG-187 | 25 | inconclusive | Neither a jam recovery nor a wild release happened. |
| BUG-193 | 25 | pass | `/link_status` from 18:58:48 to 19:44:38: every counter 0, bus OK. No degraded or Fatal CAN line. |

BUG-193's span covers both launches. It is one continuous bridge session with no power cycle, and the counters are the
board's since its boot.

## The skill_node hang (BUG-201)

- **When it hung:**
  - Launch 1 at 19:28:55, HOLDING after a Catch. Last skill_node line 21831; the result was printed only at shutdown,
    line 22988.
  - Launch 2 at 19:41:23, RETURNING after the REST retired. Last line 2919; result at line 3808.
- **The trigger:** the bag's `/mocap/status` shows `robot_frame_settled=0` 0.08 s and 0.57 s after each last line.
  - These were the only unsettled reports inside a human Catch between-executors window.
  - Five unsettled reports during Columns did no harm.
- **The cause:** BUG-197's check runs inside `_hc_service`'s `_reload_lock`. It builds `_observations`, which calls
  `_attempt_running()` when the frame is unsettled, and that takes the same non-reentrant lock.
- **Why everything stopped:** the reentrant 25 ms tick then parked all five executor threads. The parameter services
  and the action cancel died with them.
- **Confirmation:** the hang was reproduced offline on `173666aa`.
- **The fix and its tests:** the details are in
  `logbook/2026-12-09-human-catch-reload-lock-deadlock.md` (on the branch).

## Columns findings

- **Ends:** in fed Columns, 18 Attempts reached 20/20. The ends were 11 MISSED_CATCH, 2 LIMIT_ACC and 2
  ABORTED_NO_RELEASE, across fed and rotating Columns. There were no LANE_REFUSED, MAX_DEVIATION or Guard latch ends.
- **Mid-air collisions (BUG-74 mechanism confirmed):**
  - three in the bag, Attempt 7 and the two plain Attempts in the rotating block;
  - contact about 0.39 m below the Apex, with 140 to 270 mm/s kicks.
- **The operator's "Ball 2 drifting -x":** this is not a steady drift; caught Ball 2 landings average -7 to +13 mm.
  The lost flights went 48 to 163 mm outward, past the 15 mm authority.
- **LIMIT_ACC:**
  - both ends were the skill 2 first install, Leg 2 at +0.100 s;
  - peaks of 5373.7 and 5317.05 against 5200 mm/s², each after an outward-clamped skill 1 re-aim of the Feed;
  - the owner decided on no change.
- **ABORTED_NO_RELEASE:** both are real ends, not the Stop Throw convention.
  - Attempt 11 is BUG-183 exactly: the windows read NOT LIVE, then the Hand threw from an empty Cup.
  - Attempt 14 is a variant: the windows read SEATED, then the ball rolled out.
- **Hand stall:** 70.1 A for 156 ms at 19:24:13, in rotating Attempt 6, with the motor at 35 C and no Guard.
  - It fits BUG-84: the operator saw a ball jammed under the Hand.
  - The finder cannot see a marker, so it is not independently confirmed.
  - Four other under-Hand dwells sit at the `done` of 20/20 Attempts and look like the held ball in the Cup.
- **Robot frame:** its origin moved 93.7 mm in x between the launches, with a yaw change of 0.22 deg and a fit rms of
  1.3 mm (BUG-179).

## Discussion

**Why BUG-198 is a pass, when the first reading said fail.**
- The criterion forbids "a LIMIT_ or REJECTED refusal on skill 0 or the Hop's Catch". The verdict unit counted four
  `RESEND-REFUSED ... REJECTED_CYCLE_INFEASIBLE` lines "at skill 1", at lines 3135, 4445, 8939 and 20189, and read
  them as the Hop's Catch.
- All four are in Empty (Feed) starts. There, skill 1 is the Catch of Ball Butler's Feed, and an Empty start has no Hop.
- The Hop is skill 0 of a Holding start (`HOP-COMMAND skill 0: P1 holding_start`), and its Catch is that start's
  skill 1. None of the 16 Holding starts has a LIMIT_ or REJECTED line on skill 0 or 1.
- The criterion was judged by which skill is the Hop, not by the skill number alone. The owner confirmed.

**Ruled out for the hang.**
- The CAN bus: all counters were zero.
- The teensy_bridge stall dumps: they come from another process.
- A long solve: no skill_node line was printed for 195 to 318 s.

**BUG-5's "dominant miss" hypothesis.** It is refuted for this Sitting: 2 LIMIT_ACC against 11 missed Catches.

## Owner decisions made

- All ten verdicts confirmed as derived.
- The Leg acceleration limit stays at 5200 mm/s².
  - 5374 or more would have cleared both ends.
  - The alternatives (absorb the Feed's lateral error in the re-aim; drop the Hop bias from the second Catch after an
    outward clamp) are recorded on BUG-5.

## Follow-ups filed

- BUG-201: the skill_node self-deadlock. Fixed on the Hop branch, unflown, with a `## Sitting` section.
- BUG-202: rotating Columns loses a ball onto the Platform top after a missed Ball 2 Throw. Low priority, the third
  Sitting with it.
- Progress notes went on BUG-5, BUG-74, BUG-84, BUG-179, BUG-183, BUG-194 and BUG-197, and on every verdict Item above.

## What was not done or not verified

- **Not read from the bags:** the Hop landing dx/dy against the biased point, and the release in Attempts 11 and 14.
  Neither changes a verdict.
- **BUG-194:** the log does not print the Hand position at Activate. All Activates were clean (1.2 to 1.3 s), but
  that is no evidence for the fix class.
- **Rebuild and checks:** no rebuild was needed, because nothing merged and step 27 had already returned the checkout
  to `main` and its build. `tools/runtime_records.py status` reads `in step` after the merge.
- **Sitting times:** `tools/sitting_times.py record` counted one launch, because launch 2's tee log is
  `launch_2026-12-09_1-1.log`. The wall time is right.

## Estimates

```
Pattern                sheets  attempts   flying min   median min/Att
columns                    11       264         84.8             0.77
columns_rotating            5        44         14.9             0.67
human_catch                 5        26         44.0             1.87
2026-12-09-robot              1     54      185          66        +23%      +244%
next sheet: data-based = hand-written x 0.36 (median wall/hand-written over 17 sheet(s))
```

## Verification

- 2026-12-09, `flock /tmp/jugglebot-tests.lock ./run_tests.sh` on the Hop branch with the BUG-201 fix (over
  93c53c5d): parallel 13067 passed, 60 skipped, 1 xfailed in 990.59 s; serial 9 passed; **RESULT PASS**.
- 2026-12-09, `flock /tmp/jugglebot-tests.lock ./run_tests.sh` on `main` with this debrief's changes: parallel 12931
  passed, 52 skipped, 1 xfailed in 931.35 s; serial 9 passed; **RESULT PASS**.
