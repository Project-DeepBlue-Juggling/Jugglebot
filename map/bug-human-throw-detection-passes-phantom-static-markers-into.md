---
id: BUG-199
kind: bug
title: Human Throw detection passes phantom static markers into /balls and three unexplained fast tracks reached /human_throws
status: in_progress
created: '2026-12-07'
updated: '2026-12-07T04:28:47Z'
owners: []
priority: medium
effort: s
hardware: robot
owner: decision
radius: subsystem
diagnosis: confirmed
area: tracking
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
filed_by: claude
---

Human Throw detection passes phantom static markers into /balls, and three unexplained fast tracks reached /human_throws. Nothing moved because no goal was running, but a goal running would have claimed them. Related and closed: BUG-92 (static Ball Butler frame markers, an exclusion box) and BUG-175 (resting balls, a height floor); these markers sit outside both.

## Findings (2026-12-07, launch 1, 11:23:56 to 11:33:30)

- 134 human_throw tracks started in 9.5 minutes. 127 were stopped by the 500 mm/s start-speed rule. 92 of the 134 started at one fixed point (358, 767, 1254) mm; the rest cluster at other fixed points, including near the Platform at z 700 to 720.
- The raw /mocap_data shows constant-position unlabeled markers flickering in and out of view. The BUG-92 exclusion box does not cover them.
- Three fast tracks (ids 509, 513, 514 at 11:25:18 to 11:25:31) reached /human_throws: 4.4 to 5.0 m/s, vz +3.3 to +4.3 m/s, horizontal speed 2.7 to 2.9 m/s, apex 2.5 m, landing 2 to 3 m behind the Platform. The owner threw nothing for the robot. What the object was is not determined.
- The height floor held (BUG-175 is not back). The learned rows file is clean (240 rows, none before the goal).

## Options, with numbers (all 47 real lobs from three bags kept)

| Rule | Non-real tracks passing today's rule that survive | Published false events surviving |
| --- | --- | --- |
| Start speed at least 1000 mm/s | 26 of 52 | 6 of 7 |
| Upward speed vz at least 2500 mm/s | 4 of 52 | 4 of 7 |
| vz at least 2500 and horizontal speed at most 1500 mm/s | 1 of 52 | 1 of 7 |
| Fit landing within 700 mm of (-300, 280) | 2 of 52 | 2 of 7 |

Real lobs have headroom: lowest vz 3160 mm/s, highest horizontal speed 1076 mm/s. A fixed-cell exclusion for the static markers (one 60 mm cell holds 69 percent) would clean the GUI and log only. It is housekeeping, not a safeguard.

## Owner decision

vz at least 2500 mm/s plus horizontal speed at most 1500 mm/s, or a Fit-landing radius of 700 mm; and whether to add the fixed-cell exclusion. Both are detection thresholds.

## Sitting

- setup: level, armed
- why: The shape test (upward speed at least 2500 mm/s, horizontal at most 1500 mm/s at detection) was chosen from bags; only the robot shows that no false track reaches /human_throws in a standing room and that real lobs are not rejected by it.
- do:
  - With the launch up and the Platform Active, start a human_catch goal with human Throw detection on and stand still for 60 seconds without throwing.
  - Then throw 15 lobs from your usual place and height.
- pass: no track reaches /human_throws during the 60 seconds of standing still, and none of the 15 lobs is rejected by the new rules (no `HUMAN-THROW-REJECTED` line naming min_start_vz or max_start_horizontal for a lob).
- record: the count of `HUMAN-THROW-REJECTED` lines by rule over the whole goal, any `/human_throws` event during the standing time, and the 15 lob results.
- minutes: 8

## Progress

- 2026-12-07: 2026-12-07: owner chose the shape test (upward speed >= 2500 mm/s, horizontal <= 1500 mm/s at detection, in HumanThrowEventConfig). Landed on main (unflown); the exclusion cells and the landing radius were not approved. Needs the Sitting below before closing.
