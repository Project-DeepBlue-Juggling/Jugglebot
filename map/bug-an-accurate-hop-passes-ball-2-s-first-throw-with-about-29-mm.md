---
id: BUG-198
kind: bug
title: An accurate Hop passes Ball 2's first Throw with about 29 mm of clearance and 5 of 25 fed Attempts lost both balls at once
status: in_progress
created: '2026-12-07'
updated: '2026-12-07T04:42:22Z'
owners: []
priority: high
effort: s
hardware: robot
owner: decision
radius: subsystem
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
filed_by: claude
---

Now that the Hop lands on its Site, it passes Ball 2's first Throw with about 29 mm of clearance. Five of 25 fed Columns Attempts lost both balls at once (Attempts 6, 8, 9, 11, 12), and the owner saw an immediate mid-air collision at each.

## Evidence (launch log fits, bag not read)

- The Hop's median first-Throw error fell from 64 mm to 21.5 mm over Attempts 4 to 25.
- The end line 0/2 at skill 3 appeared 0 times in 36 Attempts on 2026-12-06 and 5 of 25 today.
- All 5 lost Hops landed inward (dx -17.7 to -34.2 mm, toward Ball 2's column). The 20 caught Hops average dx -0.6 mm. Hop dx at or below -17 mm: 5 of 8 lost, above: 0 of 17 (one-sided Fisher p about 0.001).
- Nominal ballistics (ball radius 37 mm, 125 mm separation, Ball 2 released 0.575 s after the Hop, 0.88 s flights): closest approach 103 mm centre to centre for a Hop on its Site, contact below 74 mm, about 152 ms after Ball 2's release. A Hop 30 mm inward closes that to 79 mm. Last Sitting the Hop landed 145 mm clear.
- The Hop scatter is sd 18 mm in x and its mean sits 7 mm inward.

## Owner decision

Bias the Hop target outward, or delay Ball 2's first Throw. Both change a geometry limit, so the numbers come to the owner first.

## To confirm

A bag read of Attempts 6, 8, 9, 11 and 12 (Ball 1 and Ball 2 tracks from Ball 2's release to +0.3 s) would confirm or kill the collision inference. Related: BUG-74 (mid-air collisions), BUG-186 (the Hop learns its offset).

## Sitting

- setup: bb-fed
- why: Check that the Hop's 15 mm outward bias (hop_outward_bias_mm) stops the Hop colliding with Ball 2's first Throw without costing the Hop's Catch.
- do:
  - Fly 25 fed Columns Attempts at Sep. 125 mm, Apex 0.95 m, Dwell 0.27 s with the launch default hop_outward_bias_mm 15, alternating Empty and Holding starts.
  - Fly one rotating Columns goal at the same Apex and Dwell.
- pass: No Attempt ends 0/2 at skill 3, no Hop is lost at its Catch while the tracker's fit lands within 30 mm of the biased point, no LIMIT_ or REJECTED refusal on skill 0 or the Hop's Catch, and no Leg lifts off its Base joint.
- record: Attempts ending at skill 3, Hop landing dx and dy per Attempt against the biased point, HOP-COMMAND lines, closest approach from the bag where read.
- minutes: 45
- branch: offline/fixes-2026-12-07-hop

## Progress

- 2026-12-07: Fixed on offline/fixes-2026-12-07-hop: hop_outward_bias_mm (default 15 since the owner follow-up, 0 disables, max 30; the Hop's Catch measures its outward re-aim authority from the Site) moves the Hop's y_d outward along Feed Site -> target; planner geometry 103 mm on Site, +0.8 mm per mm; unflown
