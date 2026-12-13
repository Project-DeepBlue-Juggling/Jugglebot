---
id: FEAT-83
kind: feature
title: A Partner point beyond reach is thrown toward, as far as the Throw reaches
status: complete
created: '2026-12-13'
updated: '2026-12-13T22:20:20Z'
owners: []
priority: high
effort: s
hardware: robot
owner: none
radius: subsystem
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-13-sitting-debrief.md
- map/idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand.md
- logbook/2026-12-13-exchange-reach-and-release-shape-parity.md
- logbook/2026-12-13-sitting-debrief-4.md
filed_by: claude
---

Owner decision 2026-12-13: when the owner's stand is past the Throw back's reach (EXCHANGE_POINT_TOO_FAR, 700 mm; four Catches were not returned at 705-747 mm), the robot throws toward the stand as far as it can reach instead of holding the Ball; the owner moves a hand to catch it. For three-ball partner juggling the Throw and Catch positions of both partners are meant to differ.

## Sitting

- setup: level, armed
- why: four Catches were held on 2026-12-13 because the stand was past 700 mm. The robot now aims 700 mm along the bearing to your stand and throws. Built and gated 2026-12-13, unflown.
- do:
  - In a 10-Throw stand-still `human_exchange` goal, release every lob from about 850 mm from the Cup's waiting spot (2026-12-13: every origin was 579 to 688 mm, so nothing was clamped). The returns are aimed at 700 mm, so hold your hand in to catch them, about 150 mm nearer the robot than where you released.
  - `grep -n "HUMAN-EXCHANGE-POINT-CLAMPED\|EXCHANGE_POINT_TOO_FAR" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -20`
- pass: at least 3 Catches from a stand past 700 mm are thrown back with a `HUMAN-EXCHANGE-POINT-CLAMPED` line, none is held with `EXCHANGE_POINT_TOO_FAR`, and you catch those returns.
- record: the lines the grep prints, and where each clamped return arrived against your hand.
- minutes: 5

## Sitting result (2026-12-13 13:41)

- verdict: inconclusive
- notes: (sheet 2026-12-13-robot-2, step 9) [derived: launch_2026-12-13_3.log: 0 HUMAN-EXCHANGE-POINT-CLAMPED and 0 EXCHANGE_POINT_TOO_FAR; all 20 Partner points 580-688 mm from W, so no stand past 700 mm was flown]

## Sitting result (2026-12-13)

- verdict: pass
- notes (split into bullets):
  - A great result: Result: success: true outcome: COMPLETED throws: 11 caught: 10 per_throw: - 'human_catch result: 10 of 11 human Throws caught, 0 missed, 0 not confirmed (cup history blind or the Attempt ended first), 1 refused by the planner (nothing moved); not counted as Feeds; 10 thrown back (miss at the Partner point p50 31 / max 57 mm over 10 seen flights),
  - 10 of them clamped to the reach limit, 0 not thrown; own Balls declined: identity 10' Goal finished with status: SUCCEEDED --- Many clamped throws: (venv) jetson:/home/jetson/Desktop/Jugglebot/ (offline/joined-exchange) $ grep -n "HUMAN-EXCHANGE-POINT-CLAMPED\|EXCHANGE_POINT_TOO_FAR\|human_catch result" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-13_4.log | tail -20 182:23:30:42.467 skill
  - HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 959 mm from the wait Site, aiming 700 mm along the same bearing (259 mm short) 200:23:30:47.863 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 925 mm from the wait Site, aiming 700 mm along the same bearing (225 mm short) 227:23:30:55.490 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 933 mm from the wait Site,
  - aiming 700 mm along the same bearing (233 mm short) 245:23:31:00.486 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 902 mm from the wait Site, aiming 700 mm along the same bearing (202 mm short) 264:23:31:05.490 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 874 mm from the wait Site,
  - aiming 700 mm along the same bearing (174 mm short) 283:23:31:10.542 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 842 mm from the wait Site, aiming 700 mm along the same bearing (142 mm short) 303:23:31:15.942 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 799 mm from the wait Site,
  - aiming 700 mm along the same bearing (99 mm short) 322:23:31:21.348 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 790 mm from the wait Site, aiming 700 mm along the same bearing (90 mm short) 340:23:31:26.954 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 791 mm from the wait Site,
  - aiming 700 mm along the same bearing (91 mm short) 359:23:31:32.312 skill HUMAN-EXCHANGE-POINT-CLAMPED: Partner point 784 mm from the wait Site, aiming 700 mm along the same bearing (84 mm short) 366:23:31:34.642 skill human_catch result: 10 of 11 human Throws caught, 0 missed, 0 not confirmed (cup history blind or the Attempt ended first), 1 refused by the planner (nothing moved);
  - not counted as Feeds; 10 thrown back (miss at the Partner point p50 31 / max 57 mm over 10 seen flights), 10 of them clamped to the reach limit, 0 not thrown; own Balls declined: identity 10 (sheet 2026-12-13-robot-3, step 9) [derived: launch_2026-12-13_4.log lines 182-359: 10 HUMAN-EXCHANGE-POINT-CLAMPED lines (Partner point 784-959 mm to 700), 0 EXCHANGE_POINT_TOO_FAR,
  - result line 366 miss p50 31/max 57 mm; owner confirmed 2026-12-14 that most returns were caught]

## Progress

- 2026-12-13: Built and gated 2026-12-13 (full gate PASS), unflown: a Partner point past 700 mm is aimed at 700 mm on the same bearing; the limit is unchanged.
- 2026-12-13: Flown at the Sitting of 2026-12-13 (sheet 2), verdict unresolved: all 20 lob origins were 579-688 mm from W, so no Partner point passed 700 mm and no POINT-CLAMPED line was written. Needs lobs from a stand clearly past 700 mm (stand at about 850 mm).
- 2026-12-14: Passed at the Sitting of 2026-12-13 (third robot Sitting, sheet 2026-12-13-robot-3); landed on main 358a5708
