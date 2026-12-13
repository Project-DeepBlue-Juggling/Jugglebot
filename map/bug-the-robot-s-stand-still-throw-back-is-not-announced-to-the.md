---
id: BUG-214
kind: bug
title: The robot's stand-still Throw back is not announced to the Tracker, so its own Ball can be promoted to a human Throw
status: complete
created: '2026-12-12'
updated: '2026-12-13T22:20:26Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-human-exchange-throw-back.md
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
- logbook/2026-12-13-sitting-debrief-4.md
filed_by: claude
---

The robot's stand-still Throw back (Pattern `human_exchange`) is not announced to the Tracker, so the Tracker can promote the robot's own Ball to a human Throw. The policy's `OWN_THROW` decline is the only guard.

## Findings

- `_release_physics` in `skill_node.py` returns None for a MAGAZINE Throw, so `_maybe_announce` returns early. Only a THROW and a CATCH carrying `then_throw` are announced. (The P4 design note said MAGAZINE releases were announced; that was wrong.)
- The Tracker's shape rule for a human Throw (up at least 2500 mm/s, horizontal at most 1500 mm/s) admits the robot's Throw: about 4.4 m/s up.
- In the sim the policy declined 22 of 22 own events and planned 0. On the robot it is unproven that the Tracker's first event for the Ball arrives inside the decline window.

## Wanted

- Decide whether to announce the MAGAZINE release. It would change the `magazine` Pattern too, so it needs its own gate run.
- Until then, the first flight watches for any `HUMAN-CATCH-PLANNED` line after a Throw back.

## Sitting

- setup: level, armed
- why: the robot's own Throw is now told apart from yours by where the flight began (within 75 mm of the Cup box, or below 500 mm), not by a time window. On replay it classed 14 of 14 robot Throws and 103 of 103 of your lobs right. The old time window stays on as a backstop for this flight; if it never has to act, it can be switched off, which the three-ball cascade needs.
- do:
  - Fly on `offline/joined-exchange` (the exchange goals of IDEA-16 or FEAT-82 are the flight; nothing extra to throw).
  - After those goals: `grep -n "OWN-THROW-BACKSTOP\|rule identity\|rule window" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -40`
- pass: over at least 15 Throws back, every decline of the robot's own Ball names `rule identity`, none is caught only by `rule window`, and no `HUMAN-CATCH-PLANNED` follows on an own Ball.
- record: the lines the grep prints, and the `OWN-THROW-BACKSTOP` count on each result line (a lob of yours that the window declined).
- minutes: 5
- branch: offline/joined-exchange

## Sitting result (2026-12-13 01:53)

- verdict: inconclusive
- notes: (sheet 2026-12-13-robot, step 14) [derived: Not flown: step skipped; the identity rule is only on the branch and the exchange flew on main.]

## Sitting result (2026-12-13 13:41)

- verdict: pass
- notes (split into bullets):
  - This had a big output. Here's the last part of it: " 952:13:21:09.650 skill HUMAN-CATCH-PLANNED id 256 seq 0 rev 0: lead 0.560 s, 183 mm from the wait Site 965:13:21:12.372 skill HUMAN-CATCH-DECLINED id 258 seq 0: rule identity (I-HX-OWN-1): the flight began at the Cup (origin (-53, -15) 0 mm outside the Cup box, Fit z 1105 mm at its first sample, margin 75 mm, floor 500 mm): the robot's Ball,
  - declined for good 966:13:21:13.022 skill HUMAN-EXCHANGE-THROWN: the Throw back's record ended at rest, Level, at (-50, 0) mm with the Hand at REST; ready, no RETURN REST 973:13:21:15.574 skill HUMAN-CATCH-PLANNED id 260 seq 0 rev 9: lead 0.617 s, 95 mm from the wait Site 982:13:21:18.337 skill HUMAN-CATCH-DECLINED id 261 seq 0: rule identity (I-HX-OWN-1): the flight began at the Cup (origin (-53,
  - -12) 0 mm outside the Cup box, Fit z 1083 mm at its first sample, margin 75 mm, floor 500 mm): the robot's Ball, declined for good 983:13:21:18.994 skill HUMAN-EXCHANGE-THROWN: the Throw back's record ended at rest, Level, at (-50, 0) mm with the Hand at REST; ready, no RETURN REST 990:13:21:21.323 skill HUMAN-CATCH-PLANNED id 263 seq 0 rev 6: lead 0.608 s,
  - 180 mm from the wait Site 999:13:21:24.045 skill HUMAN-CATCH-DECLINED id 264 seq 0: rule identity (I-HX-OWN-1): the flight began at the Cup (origin (-53, -14) 0 mm outside the Cup box, Fit z 1230 mm at its first sample, margin 75 mm, floor 500 mm): the robot's Ball, declined for good 1000:13:21:24.692 skill HUMAN-EXCHANGE-THROWN: the Throw back's record ended at rest, Level, at (-50,
  - 0) mm with the Hand at REST; ready, no RETURN REST 1008:13:21:26.984 skill HUMAN-CATCH-PLANNED id 267 seq 0 rev 1: lead 0.606 s, 183 mm from the wait Site 1019:13:21:29.700 skill HUMAN-CATCH-DECLINED id 269 seq 0: rule identity (I-HX-OWN-1): the flight began at the Cup (origin (-55, -15) 0 mm outside the Cup box, Fit z 1091 mm at its first sample, margin 75 mm, floor 500 mm): the robot's Ball,
  - declined for good 1020:13:21:30.368 skill HUMAN-EXCHANGE-THROWN: the Throw back's record ended at rest, Level, at (-50, 0) mm with the Hand at REST; ready, no RETURN REST 1024:13:21:30.687 skill human_catch result: 12 of 15 human Throws caught, 3 missed, 0 not confirmed (cup history blind or the Attempt ended first), 0 refused by the planner (nothing moved); not counted as Feeds;
  - 12 thrown back (miss at the Partner point p50 46 / max 101 mm over 12 seen flights), 0 not thrown; own Balls declined: identity 12 1071:13:22:47.254 skill HUMAN-CATCH-PLANNED id 287 seq 0 rev 0: lead 0.397 s, 71 mm from the wait Site 1090:13:22:55.211 skill HUMAN-CATCH-PLANNED id 292 seq 0 rev 6: lead 0.426 s,
  - 106 mm from the wait Site 1119:13:23:19.463 skill HUMAN-CATCH-PLANNED id 299 seq 0 rev 7: lead 0.387 s, 82 mm from the wait Site 1135:13:23:23.964 skill HUMAN-CATCH-PLANNED id 303 seq 0 rev 17: lead 0.410 s, 64 mm from the wait Site 1150:13:23:27.931 skill HUMAN-CATCH-PLANNED id 306 seq 0 rev 7: lead 0.376 s,
  - 51 mm from the wait Site 1158:13:23:33.997 skill human_catch result: 0 of 7 human Throws caught, 0 missed, 0 not confirmed (cup history blind or the Attempt ended first), 7 refused by the planner (nothing moved); not counted as Feeds; 0 thrown back (miss not measured: the Tracker saw no flight), 0 not thrown; joined: 0 Segments flown, 0 caught and thrown, 0 empty strokes (missed), 0 not confirmed;
  - 7 fallbacks to the stand-still Throw back (CATCH_CLOSING_SPEED 2, HAND_LIMIT_ACC 3, LIMIT_ACC 2) 1190:13:25:01.516 skill HUMAN-CATCH-PLANNED id 320 seq 0 rev 5: lead 0.508 s, 249 mm from the wait Site 1202:13:25:03.697 skill HUMAN-CATCH-PLANNED id 321 seq 0 rev 0: lead 0.430 s, 149 mm from the wait Site 1212:13:25:09.824 skill human_catch result: 0 of 2 human Throws caught, 0 missed,
  - 0 not confirmed (cup history blind or the Attempt ended first), 2 refused by the planner (nothing moved); not counted as Feeds; 0 thrown back (miss not measured: the Tracker saw no flight), 0 not thrown; joined: 0 Segments flown, 0 caught and thrown, 0 empty strokes (missed), 0 not confirmed; 2 fallbacks to the stand-still Throw back (EXCHANGE_JOINED_PLAN 1,
  - HAND_LIMIT_ACC 1) " (sheet 2026-12-13-robot-2, step 13) [derived: launch_2026-12-13_3.log lines 484-1024: 20 Throws back, 20 'rule identity (I-HX-OWN-1)' declines (8 + 12), 0 'rule window', 0 OWN-THROW-BACKSTOP, no PLANNED id shares an id with an identity-declined own Ball, no human lob declined by identity]

## Progress

- 2026-12-12: Sitting 2026-12-12: the Tracker reported the robot's own Throw back as a human lob 14 times; the skill's OWN_THROW window declined all 14 (first event 1.44 to 1.50 s in, about 0.9 s margin). No Catch was planned on an own Ball. The seated Ball seen during the PRE also becomes a phantom track.
- 2026-12-12: 2026-12-12: identity rule I-HX-OWN-1 built on offline/joined-exchange: a flight that began within 75 mm of the Cup box or below 500 mm is the robot's. Replay: 14 of 14 robot Throws and 103 of 103 owner lobs classed right. The time window stays as a backstop (human_exchange_own_throw_window). Unflown.
- 2026-12-13: Flown at the Sitting of 2026-12-13, verdict unresolved: step skipped, the identity rule is only on the branch and the exchange flew on main (7 own Balls, all declined by main's window).
- 2026-12-13: Passed at the Sitting of 2026-12-13 (sheet 2): 20 Throws back, 20 declined by rule identity, 0 by the time window, no Catch planned on an own Ball, no human lob declined. Not closed: the fix is on held branch offline/joined-exchange (owner keeps it held until joined mode flies).
- 2026-12-14: Passed at the second Sitting of 2026-12-13 and waited only for the joined-exchange landing; landed on main 358a5708
