---
id: FEAT-83
kind: feature
title: A Partner point beyond reach is thrown toward, as far as the Throw reaches
status: in_progress
created: '2026-12-13'
updated: '2026-12-13T02:42:09Z'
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

## Progress

- 2026-12-13: Built and gated 2026-12-13 (full gate PASS), unflown: a Partner point past 700 mm is aimed at 700 mm on the same bearing; the limit is unchanged.
- 2026-12-13: Flown at the Sitting of 2026-12-13 (sheet 2), verdict unresolved: all 20 lob origins were 579-688 mm from W, so no Partner point passed 700 mm and no POINT-CLAMPED line was written. Needs lobs from a stand clearly past 700 mm (stand at about 850 mm).
