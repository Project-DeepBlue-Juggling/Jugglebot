---
id: IDEA-16
kind: idea
title: JP-17 Three-ball cascade with the owner as the second Hand, Platform held tilted toward them
status: in_progress
created: '2026-10-30'
updated: '2026-12-13T02:42:05Z'
owners: []
priority: medium
effort: xl
hardware: robot
owner: decision
radius: cross-cutting
area: skill-stack
blocked_by: []
links:
- logbook/2026-11-02-jb113-human-throw-bench.md
- logbook/2026-11-13-sitting-debrief.md
- pathway-human-partner-juggling
- logbook/2026-11-20-sitting-debrief.md
- logbook/2026-11-30-sitting-debrief.md
- logbook/2026-11-30-human-catch-fit-and-pretilt.md
- logbook/2026-11-30-human-catch-reaim-rule.md
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-04-human-throw-late-re-aim-drag-and-flight-bend.md
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-11-sitting-debrief.md
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
filed_by: claude (jugglebot-f5, pattern exploration 2026-10-30)
night_skip: sitting
night_skip_on: '2026-12-15'
night_skip_note: The stand-still exchange passed 2026-12-13. The joined Throw (FEAT-82), then two Balls (FEAT-84), are the next Sitting steps.
---

Owner 2026-10-30: a plain three-ball cascade, every throw at an equal Apex and timing, the Platform held tilted toward the owner the whole Attempt, catch and throw sites free.

## Timing

- Each ball's period is 3 Beats = flight + Dwell for both hands, so the robot's Dwell equals the owner's.
- The robot's empty gap 2 Beat - Dwell must clear about 0.30 s (transit-free if it catches and throws at one Site, which drops the floor toward 0.15 s).
- At a human-comfortable Dwell of 0.5 s that gives Beat 0.40-0.45 s, flight 0.70-0.85 s, apex 0.60-0.89 m.

## Pass distance at a held tilt

- Pass distance is g t_f^2 tan(theta) / 2: 0.51 m at 12 deg and flight 0.70, 0.75 m at flight 0.85; 9 deg gives 0.38 / 0.56 m.
- A cup tilted toward the owner faces the incoming ball squarely (its velocity reversed is the cup axis), so one held tilt serves both the throw and the catch.

## Blockers, in order

1. Perception of a human throw: `detect_human_throws` exists but is off and spawned 158 phantom tracks on a static marker 2026-09-15; R5 Block C registered 0 lobs 2026-09-30, undiagnosed; a human track has no throw_time so no identity latch resolves it.
2. A reactive CATCH anchored to the observed flight, as `compile_columns(feed=...)` anchors to the Ball Butler's release, with the robot's THROW time derived from the owner's tempo and the catch re-aimed after the fit.
3. A held-tilt planner mode (the aimed-throw reach inside a catch-and-throw window measured only 250-300 mm with the tilt acquired inside the window; untraced).

## First rung

A tracker diagnosis replaying the 2026-09-30 bag through the parabolic detector.

## Human-throw bench (2026-11-02)

Two human-only Sittings (robot moved aside) scored by `tools/probes/human_throw_bench.py`; detail in logbook `2026-11-02-jb113-human-throw-bench.md`.

| | passes, 91 s | cascade, 61 s |
|---|---|---|
| Throws (crossing the plane) | 44 (42) | 82 (71) |
| Good landing estimate (50 mm, 30 ms) 0.30 s before the plane | 24 of 42 | 41 of 71 |
| Good at any lead | 30 of 42, lead median 0.65 s | 55 of 71, lead median 0.56 s |
| Phantoms (upper bound: lost flights count) | 12.5 per minute | 27.3 per minute |
| Landing sd at the robot-spot hand | 75 x 125 mm | 129 x 90 mm |
| Landing vs mean of the previous five | median 140, p90 278 mm | median 108, p90 223 mm |

- **Tracks carry across throws**, and many failing rows hold a landing time 0.5-1.5 s early (hypothesis: the previous flight's frozen fit).
- Phantoms start on Ball Butler markers, on balls handled low, and near the Cup position at z 0.8 m.
- A hand-region gate passes 0 of 19 and 3 of 28 phantoms, mostly through its rising-start test (17 and 21 never rise); its retention of real Throws waits on the carried-track fix.

## Decisions (owner, 2026-11-02)

- The Pattern prior gates association (which marker, when) and confirms earlier through the announced-ball path; it never pulls the landing estimate.
- The Cup moves to the running Pattern-mean landing before the release and re-aims as the fit arrives; the final aim is the fit's.
- The owner expects tighter throws when juggling with the robot (better lighting, one hand); the bench re-measures at the next data Sitting.

## Carried-track fix (2026-11-03)

Confirmed: a ball carried through a hand kept its previous flight in its fit. A human ball's fit now starts fresh at the re-throw. Usable landing 0.3 s ahead: 24 to 37 of 42 passes, 41 to 51 of 71 cascade Throws; phantoms unchanged. Entry `logbook/2026-11-03-jb113-human-ball-fit-segments-flights.md`.

## Next

1. Low Throws: a human ball's fit admits only samples above the Cup's freeze floor (1080 mm), so Throws with apex under about 1160 mm never get a fit (15 of the cascade's 20 remaining failures). Decide a floor for human balls (their push is in a hand near z 450).
2. Phantom rejection and the hand-region gate, scored on the bench.
3. The predicted-Throw announcement (the Pattern prior).
4. Offline reach check: the Cup re-aiming over 150-300 mm in the last 0.5-0.8 s.

## Perception and reach (2026-11-18)

Read-only unit on the 2026-11-18 launch 3 bag (11 cascade Throws beside the robot, apex 1.85 to 2.07 m) and a re-run of the two 2026-11-02 bags. The replay used main's Tracker, so BUG-92's box was not applied. Now worked under PWAY-11, plan `plans/active/human-partner-juggling.md`.

| | 2026-11-18 cascade | 2026-11-02 cascade | 2026-11-02 passes |
|---|---|---|---|
| Good landing estimate (50 mm, 30 ms) 0.30 s before the plane | 10 of 11 | 51 of 71 | 37 of 42 |
| Lead of the first usable estimate, median | 0.71 s | 0.60 s | 0.72 s |
| Landing vs the mean of the previous five, median (p90) | 101 to 163 mm (122 to 387 mm) across the three bags | | |

- Phantoms outside BUG-92's box are static unlabelled markers: two high cells near (-898,-265,2150) and (-913,-254,2305), occupied in every frame, and a floor cell near (809,-398,74), occupied in 28 % of frames.
- A first-state speed of at least 500 mm/s rejects all 9 idle phantoms outside the box and loses 0 of 11, 1 of 44 and 4 of 82 real Throws. "Must rise" loses 16 of 82; a 600 mm height floor loses 15 of 44 and 26 of 82.
- The low-Throw floor is `flight_fit.py:141` (samples at or below 1080 mm are dropped from the landing fit). On 2026-11-02, 23 of 113 crossing Throws had an apex under 1160 mm and 19 of the 25 misses were among them; a floor of 1000, 950, 900 or 850 mm for human balls recovers at most 2, 5, 8 or 11.
- The Catch path takes only a Ball Butler announcement (`skill_node.py:6225`). A human track has landing position, velocity and time but no `throw_time`, so the announced-track latch (`ball_possession.py:2050`) cannot resolve it.
- Re-aim limits today: 35 mm inward, 10 mm outward, 30 mm across, two re-sends, none within 0.25 s of touch-down, at least 0.35 s of lead.
- Rough Cup travel, rest to rest under the Sitting limits less the 0.225 s splice lead: 96 mm at 0.50 s of lead, 156 mm at 0.60 s, 216 mm at 0.70 s (ignores the Jacobian, the contact window and the skid bound).

Not checked: a replay on the candidate Tracker, a replay with a lowered floor, what the static markers physically are.

## Sitting

- setup: level, armed
- why: the Throw back flew 2026-12-12 (P5 passed by owner flip: 11 of 15, longest run 4). This flight checks the offline fixes: the robot is ready about 0.9 s after its release instead of 2.5 s (a lob first seen less than 1.4 s after the release is still declined), the release time is logged right, and the miss is scored on the real flight. Still unflown: the Stop during the tilt. The run of 10 is the check.
- do:
  - Check out the held branch and build both packages (the install service changed): `cd ~/Desktop/Jugglebot && git fetch && git checkout offline/joined-exchange && cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`. This goal flies the stand-still Throw back: leave `human_exchange_joined` false.
  - Launch as on 2026-12-12 (`ros2 launch jugglebot jugglebot_launch.py stall_watchdog_timeout_s:=0.03 2>&1 | tee -ia ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log`). Wait for homing, then hold LEVELLING in the GUI, Cup empty. Check the GUI shows the Hand ball sensor answering.
  - Rehearse, nothing moves: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'human_exchange'}"`. The reply must read success: True. Write down its Partner point, release Tilt and Catch-to-release (expected: (340, 225, 1100) mm, 7.08 deg, 1.888 s).
  - `ros2 param set /ball_tracker_node detect_human_throws true`
  - Read the Hand (it must be between -0.12 and 0.02 rev), stand clear, hold ACTIVE:TRAJECTORY in the GUI to Activate, and stay clear for 15 s. The Activate takes about 2 s longer than before; `grep -n "could not read\|BLIND\|LEG_CURRENT" <launch log>` must print nothing (BUG-216).
  - Stop rehearsal, nobody else near: click into Terminal 2 first. Send `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_exchange, num_cycles: 1}" --feedback`, lob one Ball from your usual release spot, step sideways out of the line, and press Ctrl-C as the Platform starts to tilt (about 0.7 s after the Catch). At most two lobs. Then stay clear, hold IDLE, wait for Stow, take the Ball out and Activate again. The sheet's step has the full text.
  - Release the Ball about 580 mm from the Cup's waiting spot (about 130 mm closer than on 2026-12-11), one Ball in the air at a time. First goal, 5 planned Throws: `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_exchange, num_cycles: 5}" --feedback`. Do NOT catch the returned Ball: hands away, let it drop, and watch where it lands against where your hand released. Pick it up only when it is clear of the Platform.
  - Second goal, 15 planned Throws, same goal with `num_cycles: 15`. Catch the returned Ball where you released it: hold your hand out over the spot it left your hand, at about the same height. Count every lob and every Ball you caught.
  - Rule for every goal: hands off the Cup once the Platform starts to tilt. Lob again no sooner than about 1.5 s after the robot's release (when you have caught its Throw is a good cue). The E-stop button stays in reach; Ctrl-C on the goal stops it early.
  - `grep -n "HUMAN-EXCHANGE\|HUMAN-CATCH-DECLINED\|HUMAN-CATCH-PLANNED\|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -60`
  - `ros2 param set /ball_tracker_node detect_human_throws false`
- pass: 10 consecutive exchanges in one Attempt (a Catch by the robot followed by a Throw back that you catch), and no Catch planned on the robot's own Throw (no `HUMAN-CATCH-PLANNED` line follows a `HUMAN-EXCHANGE-THROWN` line before your next lob).
- record: the result line word for word, the `HUMAN-EXCHANGE-*` lines the grep prints, where each returned Ball arrived against your hand (short, long, left or right, by about how much in mm), what the Platform did when you stopped the PRE, the clock times of each goal, and where you stood.
- minutes: 45

## Sitting result (2026-11-13 13:12)

- verdict: pass
- notes: Done with no drops. (sheet 2026-11-13-robot, step 29)

## Sitting result (2026-11-13 13:13)

- verdict: pass
- notes: Done with no drops. I noticed in the GUI that there were a few 'predicted throws' that were actually just the Ball Butler frame markers. Perhaps the tolerance for a human throw ought to be tightened? (sheet 2026-11-13-robot, step 29)

## Sitting result (2026-11-20 15:11)

- verdict: data
- notes (split into bullets):
  - Started at 12:52 and finished at 12:56. I wasn't keeping track of how many throws I made, but I think it was around 40-50. Only the very first throw landed in the cup. After that one, I realised it would be difficult for me to reliably throw into the cup, so I caught the rest by hand, near where the cup usually sits (though I dropped a few) (sheet 2026-11-20-robot, step 7) [derived:
  - temp/probes/human_catch_2026-11-20/2026-11-20_12-49-25_replay.md (bag 2026-11-20_12-49-25, 12:52-12:57): the replay ran and reported 55 lobs, 49 crossing the Catch plane, 23 inside the Cup's reach, 16 of those with an admitted plan; planned Cup centre to real crossing median 30.5 mm, worst 52.0 mm. Derived as data, not pass: this is the plan's data row, and most Balls were caught by hand above the Cup, which the replay does not model.]

## Sitting result (2026-11-27 15:08)

- verdict: pass
- notes: Threw approximately 35 lobs (sheet 2026-11-27-robot, step 11) [derived: Bag ~/Desktop/rosbags/2026-11-27_13-49-34 replayed through human_catch_replay.py (13:50:30 to 13:54:30): 33 lobs, 26 crossed the Catch plane, 12 inside reach, 9 of those with an admitted plan; planned Cup centre to real crossing median 28 mm, p90 48 mm over the 14 planned lobs.]

## Sitting result (2026-11-30 22:03)

- verdict: fail
- notes (split into bullets):
  - Started around 20:21. Went quite well! When the Platform starts tilting to receive the balls, this will be really good! (sheet 2026-11-30-robot, step 29) [derived: launch log 2026-11-30-19-47-17 (lines 17779-19147 and the result lines after each done line): goal 1 '5 of 15 human Throws caught, 0 missed, 10 not confirmed', goal 2 '7 of 15 caught, 7 missed, 1 not confirmed'; C is 5 and 7.
  - Goal 1: 10 lobs refused SETTLE_SITE (landing 0.20 to 0.46 m out, outside the 0.150 m box), all 5 aimed lobs Caught. Goal 2: 14 aimed, 7 Caught. No phantom: all 30 claimed lobs are real flights in bag 2026-11-30_19-47-17.]

## Sitting result (2026-12-01 10:23)

- verdict: inconclusive
- notes: (sheet 2026-12-01-robot, step 35) [derived: Not flown: the Sitting stopped after launch 2 (step 16); steps 17 to 42 were not reached, so there is no evidence either way.]

## Sitting result (2026-12-02)

- verdict: fail
- notes (split into bullets):
  - Only 5 of 15 throws caught: 6 missed, 4 not confirmed (cup history blind or the Attempt ended first); not counted as Feeds' (sheet 2026-12-02-robot, step 21) [derived: ~/.ros/log/2026-12-02-22-36-49-593560-jetson-3313562/launch.log line 1467: 5 of 15 human Throws caught, 6 missed, 4 not confirmed; the criterion needs 10.
  - The 4 unplanned Throws were out of reach (outside the 150 mm box); the 6 misses were aimed within 10 mm of the last Fit. Phantom replay of the bag not run; the log shows no Catch planned on a phantom.]

## Sitting result (2026-12-06 16:43)

- verdict: fail
- notes: (sheet 2026-12-06-robot-2, step 13) [derived: launch.log line 22940: human_catch result 8 of 15 human Throws caught, 4 missed, 3 not confirmed (the 3 were refused at SETTLE_SITE, nothing moved); the gate needs at least 10. Bag replay for phantoms not run.]

## Sitting result (2026-12-07 12:05)

- verdict: inconclusive
- notes: (sheet 2026-12-07-robot, step 14) [derived: no C of 15 result line: launch 1 line 20740 reads 4 of 8 caught (goal cut short by Faults), launch 2 line 1234 reads 1 of 9 after ABORTED_FAULT; core CAN bus BUS_OFF episodes ended both goals]

## Sitting result (2026-12-09 20:30)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 14) [derived: ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log line 21222 goal accepted 19:27:46 (Level, full Banking: HC-ATTITUDE line 21221); skill_node hung, goal result printed only at shutdown, line 22988 (19:34:13): 'human_catch result: 7 of 13 human Throws caught, 4 missed, 2 not confirmed, 0 refused by the planner'.
  - The line does not read 'C of 15' and C=7 (at most 11 if the 2 not-confirmed were Catches and the 2 unflown ones were too); no phantom replay run. The skill_node hang cut the goal short, so the gate (C >= 10 of 15) is not decided, though the counted C is 7. No Catch planned on a phantom is visible in the log (planned ids 662 onward all follow a real lob, but no bag replay).]

## Sitting result (2026-12-09)

- verdict: fail
- notes (split into bullets):
  - Result: success: true outcome: COMPLETED throws: 17 caught: 7 per_throw: - 'human_catch result: 7 of 17 human Throws caught, 4 missed, 4 not confirmed (cup history blind or the Attempt ended first), 2 refused by the planner (nothing moved); not counted as Feeds' Goal finished with status: SUCCEEDED (sheet 2026-12-09-robot-2,
  - step 8) [derived: launch.log (~/.ros/log/2026-12-09-22-35-56-166917-jetson-1433073) :1451 goal 1 'human_catch result: 7 of 17 human Throws caught, 4 missed, 4 not confirmed, 2 refused'; bag shows no hidden Catch in goal 1 (corrected 7 of 15 planned); phantom replay not run. Later goals reached 14 of 15 planned by the Cup sensor (goals 5, 6).]

## Sitting result (2026-12-10 18:42)

- verdict: pass
- notes (split into bullets):
  - Looks good to me! " Result: success: true outcome: COMPLETED throws: 19 caught: 14 per_throw: - 'human_catch result: 14 of 19 human Throws caught, 0 missed, 1 not confirmed (cup history blind or the Attempt ended first), 4 refused by the planner (nothing moved);
  - not counted as Feeds' Goal finished with status: SUCCEEDED " There was one ball that I threw and then caught myself because I realised that the Platform hadn't settled yet. (sheet 2026-12-10-robot, step 11) [derived: temp/logs/launch_2026-12-10_1.log L905: 14 of 19 human Throws caught, 0 missed, 1 not confirmed, 4 refused (15 flown; the not-confirmed lob id 151 was not caught by the Cup sensor).
  - 14 is at least 10. No phantom: all 14 Catches seated the Cup sensor and the bag shows lob 151 falling to the floor.]

## Sitting result (2026-12-11 19:18)

- verdict: pass
- notes (split into bullets):
  - Result: success: true outcome: COMPLETED throws: 19 caught: 13 per_throw: - 'human_catch result: 13 of 19 human Throws caught, 2 missed, 0 not confirmed (cup history blind or the Attempt ended first), 4 refused by the planner (nothing moved);
  - not counted as Feeds' Goal finished with status: SUCCEEDED (venv) jetson:/home/jetson/Desktop/Jugglebot/ (main) $ grep -n "HC-ATTITUDE\|HC-LEVEL-ON-END\|HUMAN-CATCH-ATTITUDE\|AXIS-REST-FALLBACK\|HUMAN-CATCH-REFUSED\|TILT_PIN\|TILT_NOT_HONOURED\|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-11_1.log | tail -12 79:18:38:06.339 skill HC-ATTITUDE human_catch goal: Level (Tilt 0);
  - full Banking (scale 1); RETURN REST level, no Banking (the Cup is empty, I-LEVEL-7) 102:18:38:17.141 skill HUMAN-CATCH-REFUSED SETTLE_SITE (nothing moved) 159:18:38:38.521 skill HUMAN-CATCH-REFUSED SETTLE_SITE (nothing moved) 191:18:38:55.205 skill HUMAN-CATCH-REFUSED SETTLE_SITE (nothing moved) 213:18:39:03.706 skill HUMAN-CATCH-REFUSED LIMIT_ACC (nothing moved) 294:18:39:42.840 skill human_catch
  - result: 13 of 19 human Throws caught, 2 missed, 0 not confirmed (cup history blind or the Attempt ended first), 4 refused by the planner (nothing moved); not counted as Feeds (sheet 2026-12-11-robot, step 7) [derived: temp/logs/launch_2026-12-11_1.log:294 reads 13 of 19 human Throws caught with 15 planned (2 missed, 4 refused, nothing moved).
  - Phantom check: the bag replay was not run; all 19 planned lobs have a Tracker chain, the 13 Catches were confirmed by the Cup sensor, missed lob 12 has a measured crossing and missed lob 9 came to rest on the Platform (trapped-Ball scan, 18:38:19).]

## Sitting result (2026-12-12 17:25)

- verdict: pass
- notes (split into bullets):
  - Result: success: true outcome: COMPLETED throws: 15 caught: 11 per_throw: - 'human_catch result: 11 of 15 human Throws caught, 4 missed, 0 not confirmed (cup history blind or the Attempt ended first), 0 refused by the planner (nothing moved); not counted as Feeds; 11 thrown back (miss at the Partner point p50 39 / max 62 mm over 10 seen flights),
  - 0 not thrown' Goal finished with status: SUCCEEDED A few of the missed catches were because of my bad throws, but some of them were a result of the Platform hitting the Ball on its way down. It seemed that catch reliability was a little worse than yesterday's Sitting.
  - (sheet 2026-12-12-robot, step 11) [derived: Owner flipped a literal fail to pass at the confirmation (first flight of the Throw back; the returns were catchable). temp/logs/launch_2026-12-12_1.log lines 1173-1455: the 15-Throw goal ended 11 of 15 caught and thrown back; the longest run of consecutive exchanges is 4 (lobs 66, 73, 76, 81) against 10 required.
  - Second clause holds: no HUMAN-CATCH-PLANNED follows any of the 14 HUMAN-EXCHANGE-THROWN lines; the robot's own Ball was declined 14 of 14 times. The 4 misses: 3 rim strikes (62, 65, 95), 1 lob outside reach (83).]

## Sitting result (2026-12-13 01:53)

- verdict: fail
- notes (split into bullets):
  - Decent! I was a bit confused why some catches weren't returned, though.
  - Result: success: true outcome: COMPLETED throws: 17 caught: 11 per_throw: - 'human_catch result: 11 of 17 human Throws caught, 3 missed, 1 not confirmed (cup history blind or the Attempt ended first), 2 refused by the planner (nothing moved); not counted as Feeds; 7 thrown back (miss at the Partner point p50 42 / max 83 mm over 7 seen flights), 4 not thrown (EXCHANGE_POINT_TOO_FAR 4,
  - NOT_CONFIRMED 1)' Goal finished with status: SUCCEEDED (sheet 2026-12-13-robot, step 10) [derived: temp/logs/launch_2026-12-13_1.log lines 370-664: 11 of 17 lobs caught, 7 thrown back; longest run caught and thrown back 4 (lobs 98, 101, 104, 107); 4 Catches not returned, EXCHANGE_POINT_TOO_FAR 705-747 mm against 700 mm. No HUMAN-CATCH-PLANNED on an own Ball.]

## Sitting result (2026-12-13 13:41)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-13-robot-2, step 9) [derived: launch_2026-12-13_3.log lines 743 and 1024: 8 of 15 and 12 of 15 caught (8 and 12 thrown back); longest run of consecutive robot-Catch-and-Throw-back lobs 3 and 7 (upper bound; return catches by the owner are not logged), never 10; 0 HUMAN-CATCH-PLANNED on an own Ball. Owner called pass (not 10 consecutive, 'good enough').
  - Owner flipped fail to pass at the confirmation (2026-12-13): 8 of 15 and 12 of 15 with every caught Ball thrown back is good enough for the stand-still exchange stage.]

## Progress

- 2026-11-03: Human-throw bench landed: two human-only Sittings scored, owner decisions recorded, data Sitting section written (detail below)
- 2026-11-13: Complete at the Sitting of 2026-11-13: bench report run offline (human_throw_bench.py, 130 s slice of the launch 3 bag): landing sd 73 x 101 mm at the Cup side, phantoms 13.8 per minute against 27.3 on 2026-11-02. The lighting change was not recorded. 26 of 30 phantoms are static Ball Butler frame markers (BUG-92).
- 2026-11-18: Reopened 2026-11-18 (owner): the 2026-11-13 debrief closed the whole Item on its bench re-measure row; the cascade itself has not been attempted. Open: the three Blockers (perception, a reactive Catch on the observed flight, the held-tilt mode) and the owner safety rules for a person inside the Platform reach.
- 2026-11-18: Promoted to Pathway PWAY-11 (plan human-partner-juggling.md): perception and reach numbers from the 2026-11-18 bag are in the body; the owner decided no safety rules are needed and set the ladder (one Ball caught, caught and thrown back, held tilt, three Balls).
- 2026-11-18: P1 and P2 of plan human-partner-juggling.md are built, audited and on main (Pattern human_catch, unflown). The Sitting section is now the single-lob data row. Owner 2026-11-18: the person is assumed not to drop; a Ball is dropped only when neither tracked nor felt by the Hand.
- 2026-11-20: Sitting of 2026-11-20 (data): single lobs recorded 12:52-12:57. Replay (temp/probes/human_catch_2026-11-20/2026-11-20_12-49-25_replay.md): 55 lobs, 49 crossing the Catch plane, 23 inside the Cup's reach, 16 of those with an admitted plan (5 refused BUSY, 2 NO_EVENT); planned Cup centre to real crossing median 30.5 mm, worst 52.0 mm.
- 2026-11-20: Most Balls were caught by hand near the Cup, which the replay does not model.
- 2026-11-20: Rerun on the owner's window 12:53:20-12:56:45 (temp/probes/human_catch_2026-11-20/2026-11-20_12-49-25_125320_125645_replay.md): the same 55 lobs, first at 12:53:20.6, last at 12:56:39.6. Hand frame unchanged (23 in reach, 16 planned, median 30.5 mm, worst now 57.2 mm); robot frame 19 in reach, 13 planned, median 25.8 mm. Declines overall: SETTLE_SITE 19, BUSY 8.
- 2026-11-21: 2026-11-21 replay sweep of the 2026-11-20 lobs: 26 of 49 crossing lobs land outside the 150 mm Cup box (the SETTLE_SITE declines), so aim scatter limits first. Of 23 in reach: 16 planned, 5 BUSY, 2 no event. The wait-Site rule (D7) changes nothing. Clear 0.3 s with return 1.0 s plans 21 and scores 11 good.
- 2026-11-21: Same sweep: the 30 mm median error is the Fit's convergence at 0.62 s of lead (39/30/22/15 mm at 0.70/0.62/0.55/0.45 s); the gate admits plans only at 0.55-0.62 s. D10 good of 23: 8 at 30 mm, 10 at 35, 13 at 40. The 80 % target (19) is out of reach while 7 in-reach lobs get no plan.
- 2026-11-21: 2026-11-21: owner ruled the defaults: clear 0.3 s, return 1.0 s, plan window 0.62 s, first lead 0.55 s, fixed wait Site, D10 bar 35 mm. On the 2026-11-20 lobs these plan 21 and score 13 good of 23 in reach. Other D2-D11 parameters stay proposed.
- 2026-11-26: the untraced 250 to 300 mm aimed-Throw reach is reproduced at Apex 1.5 m (250 mm, refused at 300); 400 mm at 1.8 m, 550 mm at 2.1 m, the same in all directions. The Hand C2 check binds past about 6.3 deg of release tilt, not tilt authority. P4 design note: temp/probes/pway11-p4/design.md.
- 2026-11-27: Sitting 2026-11-27 lob row flown: 33 single lobs replayed (human_catch_replay.py). 26 crossed the Catch plane, 12 inside the Cup's reach, 9 of those had an admitted plan; planned Cup centre to real crossing median 28 mm, p90 48 mm over 14 planned lobs. The 19 rejected tracks were under 500 mm/s (hand motion), no real lob lost.
- 2026-11-27: 2026-11-27 replay (offline): at the 0.62 s plan window the Fit overshoots along the flight by 11 mm (sd 15) and predicts touch-down 5.6 ms early over 20 lobs (likely drag, unchecked). /human_throws reaches subscribers a median 44 ms after its frame stamp (Mocap itself 8.5 ms). human_catch_replay.py now takes --transport-ms.
- 2026-11-27: 2026-11-27 replay, Robot frame: 14 lobs in reach, 10 planned, 7 inside 35 mm at zero delay; 5 to 6 of 14 with the measured 44 ms delay. 3 in-reach lobs were refused SETTLE_SITE with the Fit 1 to 11 mm outside the 150 mm box though the Ball crossed inside it. Every re-aim was refused (0 of 12). Owner decisions listed for step P3 of the partner plan.
- 2026-11-30: Failed at the Sitting of 2026-11-30 (first armed flight): 5 of 15 and 7 of 15 lobs Caught, gate 10. Goal 1: 10 lobs refused SETTLE_SITE (landing 0.20 to 0.46 m out, box 0.150 m) and all 5 aimed lobs Caught. Goal 2: 14 aimed, 7 Caught. 11 of 30 lobs had their re-aim refused LIMIT_JERK. No Catch was planned on a phantom. The owner's note: tilting the Platform to receive would help.
- 2026-11-30: (analysis) none of the 7 misses was late detection (lead at least 0.61 s). Six were Fit error at the plan instant (42 to 74 mm against a 35 mm Cup) with a drag-like bias of about (+17, +21) mm; three arrived steeper than any Caught lob (13.0 to 15.3 deg against 12.6).
- 2026-11-30: Re-aims are refused on lead, not size: below about 0.50 s even 5 mm fails LIMIT_JERK (9 refusals, peaks 244k to 437k mm/s^3, plus 1 REPLAN_WINDOW).
- 2026-11-30: (design) a full dynamic tilt in the 0.335 s window is refused (LIMIT_JERK, HAND_LIMIT_C2); 3 deg always passes. Proposed: an 8 deg static pre-tilt toward the thrower at the wait Site plus a trim of up to 3 deg at the plan instant, and a drag term in the lob Fit (0.0515 x v_xy x lead lifts Fits inside 35 mm from 35 % to 50 % in sample).
- 2026-11-30: A larger reach box admits at most 4 to 5 of the 11 refused lobs (owner decision).
- 2026-12-01: (built 2026-12-01) sim/human_catch_gate.py replays the 27 recorded lobs through the install check and reproduces 10 of 11 live refusals and 15 of 16 installs. Policy parameter landing_drag_k, default 0: the lob lands short of the Fit by k x v_xy x lead (the analysis had the sign reversed); k fitted 0.013, 0.036 and 0.052 to 0.061 on three bags, so no default is chosen.
- 2026-12-01: (2026-12-01) pre-tilt not built yet: with today's planner an 8 deg pre-tilt plans 0 of 17 lobs with the held-axis Catch (CATCH_AXIS) and 3 with only the touch-down attitude pinned (Leg jerk 204k to 295k mid-move); 4 deg pinned plans 11. It needs a Catch that holds a constant attitude from the wait pose through touch-down, and every goal exit must level the Platform before Stow.
- 2026-12-01: (built 2026-12-01) re-aim rule: an ask under 0.49 s of lead, or after the Throw's one re-aim, is declined before the solve (0.53 would have declined the installed re-aim of lob 462, which was Caught; four installs in the sample). One HUMAN-CATCH-LOB summary line per lob.
- 2026-12-01: (built 2026-12-01) constant-attitude Catch in the planner and sim gate only; no pre-tilt reaches the node (FEAT-74 holds the solver that would make a tilt free). The live Leg acceleration limit on 2026-11-30 was 5200 mm/s^2.
- 2026-12-01: Owner confirmed 2026-12-01: 0.49 s as the starting minimum re-aim lead; revisit from the HUMAN-CATCH-LOB lines after the next human Throw run.
- 2026-12-02: Not flown at the Sitting of 2026-12-01 (flown 2026-12-02): the Sitting stopped after launch 2, before the Human Catch steps. Verdict unresolved; stays for the next sheet.
- 2026-12-03: Failed at the Sitting of 2026-12-02: 5 of 15 human Throws caught. 4 were out of reach (outside the 150 mm box); 6 were aimed within 10 mm of the last Fit and the ball was not kept.
- 2026-12-03: Bag analysis 2026-12-03: the 6 aimed Catches were lost because the Fit was 49 to 74 mm off the true crossing; the Cup was within about 9 mm of its aim. Human lobs are not clean parabolas (a fit to the early flight misses by a median 51 mm; horizontal speed falls about 7 %); drag explains at most 5 mm. All 4 Catches under a 35 mm true miss were kept; 4 of 17 between 35 and 80 mm.
- 2026-12-03: Same analysis: Fits made under 0.3 s before landing were right to 10 to 28 mm, but the re-aim was declined (minimum lead 0.49 s). Owner decisions are listed in the logbook entry: a late second re-aim, a flight-bending term in the Fit, landing_drag_k 0.055, a wider Cup mouth. Without code: flat lobs, no side-spin, from straight behind the x axis.
- 2026-12-04: Replay 2026-12-04 of the 21 aimed Catches of 2026-12-02 through the real planner: a re-aim at 0.30 s of lead cannot be built (it takes effect 0.225 s after it is asked; fences at 0.35 and 0.425 s). Inside the limits a later re-aim gains one aim inside 35 mm (4 against 3); 6 of 8 late re-aims are refused on Leg jerk. landing_drag_k 0.055 gains nothing (7 aims better, 10 worse).
- 2026-12-04: Same work: the bend in the lobs is not a sand wobble at 2 Hz or above (residual 0.2 mm, no periodic line) and not a frame tilt (Columns flights show 0.26 deg). It is a smooth sideways acceleration, median 180 mm/s^2, that the early flight cannot identify. Open owner choices: a trial at reaim_min_lead_s 0.43, a spin trial, re-measuring the Fit's gravity vector.
- 2026-12-04: Owner 2026-12-04: the later re-aim trial (human_catch_reaim_min_lead_s 0.43) and a spin trial (no spin, heavy backspin, a Ball without sand) are added to the Sitting section. The gravity vector needs no check: the Tracker ran on the plumb line's (12.5, 20.1) mm/s^2 on 2026-12-02.
- 2026-12-06: Failed at the Sitting of 2026-12-06: level goal caught 8 of 15 (gate 10), 3 of the 15 refused SETTLE_SITE. Open owner questions: SETTLE_SITE box refused 13 of 83 lobs, 10 at x <= -180 mm (thrower side); re-aims arrive at 0.31 to 0.46 s against human_catch_reaim_min_lead_s 0.49 and are declined (detail in the logbook)
- 2026-12-07: Its 2026-12-06 human_catch failure was the TILT_PIN refusals of BUG-176, fixed on the held branch offline/fixes-2026-12-06-int; fly this with BUG-176 after the Sitting build.
- 2026-12-07: Flown at the Sitting of 2026-12-07, verdict inconclusive: launch 1 goal 4 of 8 (3 refused SETTLE_SITE, stopped by the operator), launch 2 goal 1 of 9 (ABORTED_FAULT on the CAN bus fault). Re-aim declined again at 0.42 to 0.46 s against 0.49 s. Phantom replay not run. (detail in logbook/2026-12-07-sitting-debrief.md)
- 2026-12-09: Flown at the Sitting of 2026-12-09, verdict unresolved: the goal reached 7 of 13 caught when skill_node hung (BUG-201), so C of 15 is undecided; no phantom replay run.
- 2026-12-10: Owner adopted the 0.43 s re-aim floor as the default 2026-12-10, on offline/hc-land-2026-12-10 (after the Sitting of 2026-12-09).
- 2026-12-10: Failed at the Sitting of 2026-12-09 (sheet 2, step 8): goal 1 7 of 17. Later goals reached 14 of 15 planned by the Cup sensor (8 deg; Level with re-aim floor 0.43 s); the result line undercounts Catches when the Cup window is NOT LIVE (new Bug filed today).
- 2026-12-10: Sitting 2026-12-10: the 10-of-15 gate passed at the defaults (learned correction on, re-aim floor 0.43 s), 14 of 15 flown lobs caught, 4 more refused SETTLE_SITE. Over the Sitting 12 of 92 lobs were refused, every one aimed outside the 150 mm box; 3 of 4 not-confirmed lobs were real misses. Next: the cascade steps.
- 2026-12-11: Sitting 2026-12-11: the gate passes again, 13 of 19 with 15 planned, on the flat Level return (no tilt change in 15 returns). 11 misses over six goals: 7 rim strikes or edge cases, 4 aim misses, no bounce-out; 10 of 11 fell to the same side of the Cup at every Tilt. The owner's worry that the aim ignores the Tilt is refuted (no growth with Tilt).
- 2026-12-11: Correction 2026-12-11: the misses of the last two Sittings are all rim or edge events (40 to 89 mm at the Cup plane); none was an aim miss and they are not one-sided. They are the lobs whose Fit at plan time scatters most. A later or better Fit is the lever, not the aim; a thrower at another azimuth would tell a robot-frame Fit bias from a heading one.
- 2026-12-12: P4 built offline 2026-12-12 (human_exchange: a stand-still Throw back to the Partner point); sim gate 50 of 50 Catches and Throws, unflown. The owner stands about 130 mm closer (lob origin measured 708 mm, bound 700 mm). Logbook 2026-12-12-human-exchange-throw-back.
- 2026-12-12: Sitting section rewritten for plan step P5 (nomination rehearsal, a Stop rehearsal, a 5-Throw goal, a 15-Throw goal). The old re-aim trial and spin trial are dropped: the 0.43 s floor is the default since 2026-12-10, and spin lobs would feed the learned-correction rows.
- 2026-12-12: Sitting 2026-12-12: P5 passed by owner flip (literal fail: longest run 4 of 10). 15-Throw goal: 11 caught and thrown back, returns catchable, miss p50 39 mm. Misses: 3 rim strikes, 1 out of reach. 4 more lobs declined in a 1.7 s idle gap after the Throw back (fix approved). Catch to release 1.92 s; owner chose to design the joined Throw next.
- 2026-12-13: Failed at the Sitting of 2026-12-13: 11 of 17 lobs caught, 7 thrown back, longest run 4. Four Catches not returned: stand 705-747 mm against the 700 mm limit. Ready 0.81 s after release (was 2.53). Owner: when too far, throw toward the stand as far as it reaches.
- 2026-12-13: Sitting 2026-12-13 (sheet 2): stand-still exchange 8 of 15 and 12 of 15 caught, every caught Ball thrown back (20 of 20); longest run 7, not the 10 of the text; owner flipped to pass as good enough for this stage. Next stage is the joined Throw (FEAT-82), then two Balls (FEAT-84).
