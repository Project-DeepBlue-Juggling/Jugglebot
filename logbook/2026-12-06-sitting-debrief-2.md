---
title: "Robot Sitting 2026-12-06 debrief, second Sitting: main as landed flew cleanly (411 fed Columns Throws, no forwarder stall); rotating Columns 37 of 37 at 10 deg; the hop is the fed Columns killer; tilted human Catch refused TILT_PIN 29 of 53"
type: investigation
date: 2026-12-06
status: complete
phase: "Sitting debrief"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - logbook/2026-12-06-sitting-debrief-2.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - docs/patterns.md
  - map/sheets/2026-12-06-robot-2.results.yaml
  - plans/active/stream-delivery-contract.md
  - plans/active/pattern-progression.md
---

# Robot Sitting 2026-12-06, second Sitting

Sheet `2026-12-06-robot-2`, flown 15:26 to 16:30, one launch: log
`~/.ros/log/2026-12-06-15-26-33-386900-jetson-162517/launch.log`, bag
`~/Desktop/rosbags/2026-12-06_15-26-33`, 43 bridge-node stall dumps. It flew `main` as landed:
can-bridge FW 56 / PROTOCOL 15, the stream forwarder on (its own FIFO20 process), Setpoint frames 3 Knots
deep. 20 fed Columns Attempts (411 Throws), 7 rotating Columns Attempts at 10 deg (156 Throws) and 8
human Catch goals. The bag was not opened for the verdicts; two clauses that need it are named below.

## Summary

| Item | Step | Criterion | Measured | Verdict |
|---|---|---|---|---|
| FEAT-72 | 7 | no forwarder loop stall above 25 ms, no LANE_REFUSED or Hand MAX_DEVIATION, Columns after the Soft E-stop flies as before | 0 forwarder stall lines (loop gap max 6.1 ms, latency p50/max 4.6/6.2 ms, 0 drops); 20 Attempts in 17.3 min with 0 LANE_REFUSED and 0 MAX_DEVIATION; Soft E-stop clause omitted by the sheet | pass, closed |
| IDEA-12 | 9 | one Attempt of 36 consecutive Catches at 10 deg per Beat, no install refusal | Attempt 7: 37 of 37, one full turn, Memory 211 rows; 6 Catch re-aim installs refused in it, each Catch still caught | pass, closed |
| BUG-175 | 13 | `human_throw_min_start_z=150 mm`, no human_throw track for the resting balls, lobs planned | startup line present; in the first 60 s 5 speed rejects, 0 plans, no Platform move; owner saw no track in the GUI; lobs planned as before | pass (owner flip from the log proxy), closed |
| IDEA-16 | 13 | at least 10 of 15 human Throws caught | 8 of 15 (4 missed, 3 refused SETTLE_SITE) | fail |
| FEAT-74 | 16-18 | tilted goals end Level, no TILT_NOT_HONOURED, 4 deg Catches at least the level goal's | 4 deg goals caught 1 of 2, 4 of 15, 2 of 15 against 8 of 15; every goal ended with a level REST, 0 TILT_NOT_HONOURED | fail |
| BUG-176 | 17-18 | no TILT_PIN refusal, every lob within reach planned and flown | 29 of 53 tilted lobs refused TILT_PIN (4 deg 7/15 and 9/15, 8 deg 10/13 and 3/8) | fail |
| BUG-178 | 7 | a data row: Empty against Holding starts | after a failure, early ends (skill 6 or earlier): Empty 5 of 7, Holding 4 of 12; mean Catches 11.1 against 25.4 | data |
| IDEA-32 | 14 | both goals end by themselves, a data row | Banking off 4 of 15 against 8 of 15, with 6 SETTLE_SITE refusals against 3 | data |

Closed: FEAT-72, IDEA-12, BUG-175. Open with notes: IDEA-16, FEAT-74, BUG-176, BUG-178, IDEA-32,
BUG-84, BUG-183. No Item has a held branch, so nothing merges.

## Big picture

Main as landed flew cleanly. FW 56 with the forwarder on and 3-Knot frames carried 411 fed Columns Throws, 156 rotating Throws and eight
human Catch goals with no forwarder stall (worst loop gap 6.1 ms), no drop, and 43 bridge-node stalls of up to 64 ms ridden without an
end. FEAT-72 is closed.

Rotating Columns made its full turn: 37 of 37 at 10 degrees on the seventh Attempt. IDEA-12's gate is met and closed.

One LANE_REFUSED ended a rotating Attempt. It is not the Hand step handover that Option A accepted. The emitter skipped one tick, so
its step backstop compared frames 50 ms apart against a 25 ms bound and froze the Hand mid-Throw. Delivery on the wire was on time.
Option A stands; the backstop gets fixed.

Fed Columns still loses about 5 Attempts per 100 Throws, and the cause now has a name. The first Throw of every Attempt, the hop,
lands on a fixed offset of about (+44, -47) mm and cannot learn, because it writes no Memory row. With a first-Throw error of 70 mm or
more, 6 of 10 Attempts were lost at once; under 70 mm, none of 10. BUG-178's idea that a ball left in the Hand is the worse start is
not supported.

A Ball trapped under the Hand stalled it at 70 A once; the jam detector caught it and recovery took 6.9 s. BUG-84 is confirmed again.

Human Catch: the tilted Catches that were flown were the cleanest yet (12 of 20 caught), but FEAT-74 and BUG-176 fail, because after
one Catch far from the wait Site every later lob is refused TILT_PIN (29 of 53). The 2026-12-03 fix only covers Catches within about
100 mm of the wait Site. The level goal caught 8 of 15, short of IDEA-16's 10. The owner's "aiming too far negative y" is real: 22 mm.
The height floor works (BUG-175 closed).

Next: build the four approved fixes on held branches (backstop, TILT_PIN, wording, the hop's Memory row), then fly them.

## Discussion

**Withdrawn: the LANE_REFUSED is the handover signature.** The one LANE_REFUSED (rotating Attempt 3,
15:53:49) came just after a dropped ball and looked like the Catch to fresh-origin REST handover that
open question 5 of the stream plan accepted (Option A). It is not. There was no fresh-origin install
before the stop (the one at 829.652 came after the refusal and never played), the Hand was moving at
about 100 rev/s and not at rest, and no frame was late on the wire: bridge loop gap 6.2 ms, largest
frame age 14.9 ms, forward gap 70.6 ms only because the emitter had stopped sending. The cause is the
emitter. One tick woke 10 to 14 ms late, the next was skipped by the loop's overrun skip-forward, and
the step backstop compared the new frame with the last shipped one 50 ms back against a one-Knot
(25 ms) bound: 5.780 rev against 5.000 rev, which is 116 rev/s, the Throw stroke's own speed. Three
timings agree (frame arrival 15 ms after its stamp, the 39.7 ms emitter gap in `/trajectory/status`,
the freeze logged at tick k+2). The same backstop tripped on 2026-11-06 (Hand, 5.310 rev) and
2026-12-02 (Leg, 0.354 rev against 0.3): three false trips in a month. Why tick k ran late is not
proven; a `check_segment` result landing 0 to 4 ms before it makes GIL contention a lead.
Hand current peaked at +33.5 A and the motor stayed at 37.4 C, so no stall or thermal cause exists.
The dropped Ball 2 0.26 s earlier is coincidence in time: the trip is a Hand-only step on Ball 1's
stroke. Frame depth would not have prevented it, since the freeze installs a Hand-less hold at any
depth. Option A stands, and the 3-committed-Knot handover step on FW 56 is still unmeasured.

**Why the freeze ends the Attempt (BUG-185).** The freeze installs `HoldPlan(last pose)` with no Hand
track, at the last frame's first Knot, while the firmware had already played that frame's next two.
The forwarder then synthesised a pure hold at the Hand's final position 85.5 ms after the playing
frame, before the firmware's stop curve (tens of rev/s, settling by about 50 ms later) had ended. A
Hand still on its curve refuses it against the 0.05 rev, 8 rev/s resume tolerance: STOP_EVENT Hand
REFUSAL, latched 1, then LANE_REFUSED. Confidence medium: the stop curve length and the refusal
reason are not logged. This is the first forwarder hold to form on the robot, and it ended in a
refusal, so the plan's S7 "a hold forming on the robot" stays unshown as a pass.

**Withdrawn: BUG-178's direction.** The 2026-12-02 pattern said a Holding start is the worse start.
Here, of the Attempts that followed a failure, Empty starts ended early (skill 6 or earlier) 5 of 7
and Holding starts 4 of 12; mean Catches 11.1 against 25.4. K3's early-end count (11 of 20 Attempts
ended within 8 Throws, 6 of 8 Empty against 5 of 12 Holding) points the same way, two-sided Fisher p
about 0.18. The log's start lines match the owner's OUT/IN list 20 of 20. The alternation after a
failure was not flown (8 Empty and 12 Holding, in runs of 3 and 5), a Holding start only follows a
failure while an Empty start can follow anything, and n is small, so this is data, not a verdict.

**Withdrawn: the Ball Butler Feed is the dominant early killer.** Feed Landing error median 12 mm
(2 to 55), 12 mm before and after the Base move before Attempt 14. Three Feeds were not caught
(Attempts 7, 9, 13), 3 of 13 before the move and 0 of 7 after, p about 0.5. The Feed explains at most
3 of 19 ends, and in two of those three the ball lost was Ball 1's first Throw. BUG-75 (re-aim
refused) is withdrawn for the early ends too: every `RESEND-REFUSED` came after the lost ball was
already gone.

**Withdrawn: "ball still in the Cup" and other sticky states for the stopped human lobs.** The owner
saw the robot stop attempting the last few lobs of every tilted goal. Ball in the Cup or the ball
sensor: refuted (each flown Catch logs the Cup reading EMPTY for 0.3 s, then RETURNING and WAITING, and
later lobs reach PLANNED). Hand not at rest: refuted (the REST returns the Hand to +0.0614 rev, no Hand
refusal). Stale track or detection disarmed: refuted (a fresh track id per lob). Guard or Sitting
limit: refuted (only SETTLE_SITE and TILT_PIN codes). What remains is the BUG-176 mechanism, sticky:
a TILT_PIN refusal moves nothing, so the seed, the record and the gap stay identical for every later
lob of the goal (one constant gap per goal: 0.1714, 0.1263, 0.2389, 0.1447 deg).

**Why the 2026-12-03 fix did not hold.** It lets a fixed-Tilt Catch inherit the record's levelling frame
only when the live frame differs by less than `FRAME_INHERIT_TOL` = 2e-3 rad per matrix element,
sized from the 0.09 deg of 2026-12-02. After a Catch far from the wait Site the tilt-map lookup
differs by 0.126 to 0.239 deg (2.2e-3 to 4.2e-3 rad), so the fix stands aside and the pin
(`HOLD_TILT_SEAM_TOL_RAD` 1e-3, 0.0573 deg) refuses. Onset in each goal followed one Catch off the
wait Site (aims (127, 10), (-34, 124), (150, -70), (65, -136) mm). A probe of `tilt_map.lookup` on the
loaded map reproduces the gaps (0.136, 0.171, 0.247, 0.134 deg against 0.171, 0.126, 0.239, 0.145
observed); 35 percent of the +-150 mm Catch box is more than 2e-3 rad from the wait Site. The
owner-approved fix is an identity test, not a wider size bound: inherit the record's frame unless a
re-level or a `level_trim_deg` change happened since it was planned. Widening the pin tolerance was
rejected again (it would walk the centroid 1.4 to 1.65 mm under a line the QP holds fixed). Per flown
lob the Tilt does not look worse: caught per flown lob Level 57 percent, 4 deg 50 percent, 8 deg 83
percent. The level REST at the end of every tilted goal worked.

**Wrong label: "Teensy guard latched" for the jam (BUG-187).** At 15:46:30 nothing latched in
firmware; every STOP_EVENT reads latched 0. The host Hand jam detector fired and held
`fault_state=RECOVERING`, and `executor.py` and `trajectory_node.py` print that word as a Teensy
guard latch. The sheet's pass line "no Guard latch after any STOP" would wrongly count it.

## Findings per killer class

**Fed Columns ends (19 of 20 Attempts, the guard-latch end excluded).**

| Killer | Attempts | n | Share |
|---|---|---|---|
| First Throw of Ball 1 lost (80, 146, 72, 86, 126, 73 mm) | 6, 9, 11, 12, 13, 15 | 6 | 32 % |
| Other wild Throw, 60 to 222 mm, mostly outward on the pair axis | 2, 3, 4, 5, 7, 10, 14 | 7 | 37 % |
| Wild release after a late-seating ball, ended ABORTED_NO_RELEASE | 17, 18 | 2 | 11 % |
| Cup-side miss (Throw within 42 mm of the Site) | 1, 8, 16, 20 | 4 | 21 % |

The hop (BUG-186). The first Throw of Ball 1 lands at a mean (+44, -47) mm from its Site with scatter
(16, 11) mm, against (+0.3, -1.6) mm for every later Throw. The earlier Sitting of the day had
(+24, -30) mm; rotating Columns (+25, -35) mm. First-Throw error of 70 mm or more lost the Attempt at
Throw 1 in 6 of 10; under 70 mm in 0 of 10 (one-sided Fisher p 0.005). The hop's own correction
(`HOP-COMMAND`, a model-only command, `executor._hop_command`) writes no Memory row, so the Learner
cannot see its error, and its y part sits at the 30 mm clip in 13 of the first 17 Attempts. The
correction does move the landing in the commanded direction over 52 Attempts of both Sittings, so it
is not a sign error. Why the offset grew between the two Sittings is not diagnosed. The hazard shape
moved: 9.4 ends per 100 Throws inside the first 8 Throws against 2.4 earlier, 3.1 after Throw 8
against 6.0; the total stayed at 4.9 per 100 (earlier 4.7 to 4.9). Expected effect of removing the
bias: the 6 first-Throw ends go away and the loss rate falls to about 3.4 per 100 Throws. The outward
Catch authority is 15 mm against 35 mm inward, and that clamp text appears on 3 of the 7 later wild
Throws as well: it is the common mechanism in 9 of the 19 ends. Open owner question below.

The two ABORTED_NO_RELEASE ends (Attempts 17 and 18) are not "the Cup was empty and the Schedule
threw from it" at the Throw that ended them. In both the Ball 2 flight before it did leave the Hand,
wild at 350 mm (Attempt 17, after the widest settle of the 220 Catches, 326 ms) and 221 mm (Attempt
18, no seated read in the window), and was refused by the tracker identity bound (200 mm), so no
release evidence was recorded and the next Throw asked for a Ball from an empty Cup. BUG-183 as filed
has the right symptom and the wrong first cause. This is an inference from the log: the Cup read
around those Throws needs a bag check before the Item text is rewritten. The bound itself does not
move; the wording fix is in BUG-187.

**Rotating Columns.** Seven Attempts: 33 of 35 (collision-like, two consecutive wild balls), 20 of
21 (one wild ball), 14 of 15 (LANE_REFUSED above), 25 of 26 and 9 of 10 (Cup-side, matching the
owner's "a ball hit the top of the Platform"), 10 of 12 (two consecutive wild balls), and 37 of 37.
The log cannot tell a collision from a wild Throw (apex 0.93 to 0.97 m and release +3 to +18 ms in
all of them); the bag `/balls` closest approach is the instrument (BUG-74 stays open). The loss rate
is 3.8 per 100 Throws (3.2 without the lane end), as fixed Columns. The 211-row Memory was the one
opened.

**Hand jam, Attempt 19 (fed Columns, 15:46:30, ABORTED_FAULT, 57 of 58 caught).** Ball 2 of Throw 56
missed (on target, unseated); the next stroke dived and the Hand stalled at 2.13 to 2.08 rev against
a command falling to 0.14, iq -70.5 A for about 130 ms, with the Hand sensor reading held. The jam
detector fired at 390.354 (relief to 10 A first). The armed plan's next Throw stroke still played
for 83 ms and drove the Hand up to +50.9 A, which is what freed the Ball (the trapped Ball was
thrown from 2.08 rev and cut short by the disarm-edge stop, apex 0.77 m, no Memory row). Detection
to the Hand parked and the wire re-armed took 6.9 s, clean (1 raise, 1 anchor, no lower stall), and
the 57 s before the next Hand RESUME was the operator starting the next Attempt, by design (BUG-119).
Motor 40.3 C before, 42.3 C peak, 38.7 C by 430 s. BUG-84 is confirmed again.

**Human Catch.** 83 lobs claimed over 8 goals: 25 caught, 13 refused SETTLE_SITE (all outside the
+-150 mm box; 10 of the 13 at x of -180 mm or further, the thrower's side), 29 refused TILT_PIN. Two
facts about the counting: the goal ends the instant the cap-th Throw is claimed, and a refused Throw
is claimed before the planner answers, so refused lobs consume the cap (G4: "4 of 15" after 7
refusals, only 6 lobs flown); and the result line's "not confirmed" lumps real no-verdicts with every
refused lob. Both are in the approved fix for BUG-176. Banking off (4 of 15) against
Banking on (8 of 15) is confounded by lob placement: 6 refused SETTLE_SITE against 3 before any Cup
motion, and the owner threw wider; flown lobs were 12 against 9.

**The y offset (BUG-188).** Over 35 flown lobs the committed aim sits a mean 22.1 mm (sd 15.0) lower
in y than the latest Fit landing, 32 of 35 lobs; x +1.4 mm (sd 19.9). Level +23.1, Tilt +21.1, so it
is not a Tilt conversion; no re-aim installed +28.2 (sd 6.1), re-aim installed +19.6. It does not
correlate with the aim or with lead. The log cannot say whether the late Fit is the true crossing,
so the model constant is not touched.

## Trapped-Ball scan

The full-launch scan (`temp/logs/trapped_2026-12-06_15-26-33.txt`) was still running and still 0
bytes when this entry was written (process started 16:27), so its section (b) and under-Hand dwell
summary are not here. The windowed run on the one Hand stall answers the one event: 15:46:30,
`tools/trapped_ball_finder.py --window 1796532388.5 1796532392.0`, TRAPPED MARKER COINCIDES, an
unlabelled marker at (-1, 8, -32) then (-3, 6, -43) mm in the Platform frame, almost on the Hand
axis, traced to Ball 458 (the missed Ball 2 of Throw 56), for 0.27 s, under the 0.30 s section (a)
threshold so only section (b) shows it. The Hand sensor read held through the stall, which suggests
the Ball was pinched at the Cup rim rather than loose on the Platform; the finder cannot separate
the two. BUG-84 is confirmed for this event.

Added 2026-12-06 18:20, once the full-launch scan finished (94 minutes behind the test runs): it
agrees with the windowed run. Section (b) lists one Hand stall in the whole launch, 15:46:30.231 to
.385, position 2.10 rev against 0.08 commanded, peak 70.5 A, TRAPPED MARKER COINCIDES with Ball 458.
Section (a) lists four under-Hand dwells: two short ones at 15:47:48 (0.46 s and 0.34 s, Balls 475
and 480, at the end of the last fed Columns Attempt), one of 3.09 s at 15:57:42 (Ball 667, the last
ball resting on the Platform after the completed rotating Attempt, as its end line says), and one
of 0.38 s at 16:03:15 (Ball 693, a human lob). None of the four coincides with a Hand stall.

## Owner decisions

Made at this debrief (2026-12-06), each to be built on its own held branch for a Sitting check, not
part of this commit:
1. Emitter step backstop time base (BUG-184): scale the Leg and Hand step bounds by the Knots elapsed
   since the last shipped frame; the 200 rev/s Hand bound and the Leg bounds unchanged.
2. TILT_PIN (BUG-176): `executor._held_seed_frame` inherits the record's frame unless a re-level or
   trim change happened (an identity test, not the 2e-3 rad size test), I-LEVEL-3 rewritten first;
   refused lobs stop counting toward the Throw cap; the result line gains a refused count.
3. Wording (BUG-187): host RECOVERING is no longer reported as a Teensy guard latch; a wild release
   refused by the identity bound ends as a wild Throw, not "never left the hand" (INVARIANTS.md
   section 8 amended first).
4. The hop writes a Memory row in its own context (BUG-186).

Also decided: the fix scope stands (non-threshold bugs fixed, limits come back with numbers), and
Option A of open question 5 stands because the LANE_REFUSED was not the handover signature.

Open, listed and not acted on:
- Human lob y aim (BUG-188): a model constant. A bag check that the late Fit is the true crossing
  comes first.
- SETTLE_SITE box (+-150 mm) refused 13 of 83 human lobs, 10 at x of -180 mm or further. Widen on
  the -x side or leave it (Hand and Leg reach is the question)? Noted on IDEA-16.
- `human_catch_reaim_min_lead_s` 0.49 s: re-asks arrive at 0.31 to 0.46 s and are declined. The
  2026-12-04 entry suggests a trial at 0.43 s. Noted on IDEA-16.
- Whether refused lobs should count toward the Throw cap is in the approved BUG-176 fix; whether the
  Throw cap itself changes is not asked.
- After a detected Hand jam the armed plan played on for 83 ms and its upward stroke drove the Hand at
  up to 50.9 A, which freed the Ball. Acceptable, or should the detector's fire edge freeze the Hand
  lane? Noted on BUG-84.
- An emitter freeze cannot resume cleanly on the scheduled wire and the forwarder holds before the
  stop curve ends (BUG-185): design-bearing, for the plan.
- The outward Catch authority, 15 mm against 35 mm inward, is the common mechanism in 9 of 19 fed
  Columns ends. Widen it for Throw 1 only, or leave it once the hop learns (BUG-186)?
- The owner's design view on Catch orientation is filed as IDEA-34 (per-Throw Cup axis colinear with
  the ball velocity at the Catch; the held attitude falls out of the motion; the owner prefers a 4 deg
  Tilt to Level on today's evidence).

Owner decisions from the verdict step: BUG-175 passes on the owner's reading of the GUI (no human_throw
track for the resting balls), flipped from the log proxy; IDEA-12 passes on the Item's own bookkeeping
of "install refusal" (a refused nominated plan or segment that ends or drops an Attempt: none; Catch
re-aim refusals are data, as in every earlier rotating entry).

## Follow-ups filed

| ID | Priority | Title |
|---|---|---|
| BUG-184 | high | Emitter step backstop compares frames 2 Knots apart against a one-Knot bound after a skipped tick, freezing the Hand mid-Throw |
| BUG-185 | medium | After an emitter freeze the hold has no Hand track and the forwarder holds before the stop curve ends, so any freeze on FW 56 ends the Attempt in a refusal |
| BUG-186 | high | The hop (first Throw of Ball 1) lands about 44 mm and 47 mm off every Attempt and writes no Memory row, so it never learns |
| BUG-187 | medium | Host Hand jam recovery is reported as a Teensy guard latch, and a wild release refused by the tracker identity bound as never left the Hand |
| BUG-188 | medium | Human lob aim is a mean 22 mm lower in y than the latest Fit landing |
| IDEA-34 | medium | Owner design view: orient each human Catch per Throw so the Cup axis is colinear with the ball velocity at the Catch |

The B1 safety-net idea (run a pre-tilt REST in place after a TILT_PIN refusal) was not adopted: it
moves the Platform where "nothing moved" was the promise, so it needs the owner.

## What was not shown or not read

- Bag clauses not read: the Mocap platform tilt under 0.5 deg within 2 s of each tilted goal's end
  (FEAT-74; the log's own level time is dispatch plus 1.7 s and every goal has its level REST line),
  the replay for a Catch planned on a phantom (IDEA-16, moot at 8 of 15), the bounce-outs and peak Leg
  jerk of the Banking arms (IDEA-32), and the Cup sensor stream around the two ABORTED_NO_RELEASE
  Throws (BUG-183).
- The Soft E-stop recovery Catch of FEAT-72 was omitted by the sheet (no control raises a Soft E-stop
  and killing the forwarder would end in an unflown 250 ms staleness E-stop). FEAT-72 passes on the
  sheet's scope.
- Mid-air collisions in fixed Columns (BUG-74) cannot be told from wild Throws without the bag
  `/balls` tracks; Attempts 9 and 13 (first-Throw errors of 146 and 126 mm, larger than the offset plus
  scatter usually gives) are the candidates.
- Still unshown on FW 56 hardware: a staleness E-stop, the hold release on Legs, a mid-stroke STOP on
  the robot. The hold that did form ended in a refusal (BUG-185).
- The 3-committed-Knot Catch to fresh-origin REST handover step on FW 56 is still unmeasured.
- The solve-time growth seen in the first Sitting is not reproduced: median 72 ms in the first 5 s,
  80 ms to 40 s, flat, but only 5 samples exist past 40 s (the longest Attempt was about 33 s).
- Why tick k woke late before the emitter skip is unproven (a `check_segment` result 0 to 4 ms before
  it is a lead).
- The two-sided Attempt counts for IDEA-12 and fed Columns (Memory growth, records) are in
  `docs/records.md`; the Learner showed no new effect here.

## Paperwork

- Sheet closed (verdicts confirmed by the owner 2026-12-06 16:43). Closed: FEAT-72, IDEA-12, BUG-175.
  Open with notes: IDEA-16, FEAT-74, BUG-176 (fail), BUG-178, IDEA-32 (data), BUG-84, BUG-183. No
  `set-status` refusal (no Item was held by the Night Shift). No progress notes were written for
  BUG-75 and BUG-74: K3 reported no real reading (the BUG-75 refusals followed the loss; BUG-74 needs the
  bag).
- Filed: BUG-184, BUG-185, BUG-186, BUG-187, BUG-188, IDEA-34.
- Records and Memory: committed first in `58a72c92` (docs(sitting): records and Memory from the
  second Sitting of 2026-12-06).
- No merges (no Item has a held branch) and no rebuild (`ros_ws` unchanged).
- `plans/active/stream-delivery-contract.md`: a dated note under open question 5 (second flight,
  Option A stands). `plans/active/pattern-progression.md`: the P8 row now reads gate MET.
  `docs/patterns.md`: a rung status line for JP-11 (hand-written prose there, not generated).
- The board stays on FW 56 as flown; nothing was flashed by this entry.

## Estimates

`python tools/sitting_times.py record 2026-12-06-robot-2` wrote 15 step rows (one launch, 60 min
wall, hand-written total 170 min); then `report`:

```
Pattern                sheets  attempts   flying min   median min/Att
columns                     9       211         69.2             0.77
columns_rotating            3        29         10.9             0.77
human_catch                 3        20         26.5             1.87
launch: median overhead 3.4 min over 37 launch(es); median duration 11.1 min over 37
2026-12-06-robot-2            1     60      170          61         +1%      +182%
next sheet: data-based = hand-written x 0.36 (median wall/hand-written over 15 sheet(s))
```

The data-based estimate for this sheet (61 min) was within +1 percent of the 60 min flown; the
hand-written total ran 182 percent high.

## Verification

- 2026-12-06, `pytest tests/sim/test_mapkit_sheet.py tests/sim/test_sitting_sections.py tests/sim/test_docs_links.py tests/sim/test_glossary_avoid_words.py tests/sim/test_map_items.py tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_plans_index.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_runtime_records.py tests/sim/test_sitting_times.py tests/sim/test_sitting_debrief_protocol.py` plus every `tests/sim/test_mapkit*.py` (`-q`, run after `python -m mapkit gen`): **512 passed in 554.56 s**. The two readers of `docs/sitting-times.csv` (`test_sitting_times.py`, `test_sitting_debrief_protocol.py`) came from `grep -rln "sitting-times\|sitting_times" tests/`.
- Documentation, map and records files only (no code, no limit, no plan decision), so the named tests stand in for the gate. The run was not under `flock /tmp/jugglebot-tests.lock`: the lock was held in turn by another working session's runs for over 30 minutes, and none of these tests is marked `serial`.
- The Items were written with `python -m mapkit item set-status` and `item new` (no `--commit`); the map-write check ran on each. Nothing was merged and no code changed.
