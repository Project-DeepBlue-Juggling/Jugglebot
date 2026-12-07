---
id: BUG-198
kind: bug
title: An accurate Hop passes Ball 2's first Throw with about 29 mm of clearance and 5 of 25 fed Attempts lost both balls at once
status: inbox
created: '2026-12-07'
updated: '2026-12-07T01:16:43Z'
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
- why: Check that the chosen remedy stops the Hop colliding with Ball 2's first Throw.
- do: Fly 25 fed Columns Attempts with the Hop remedy loaded, alternating Empty and Holding starts.
- pass: No Attempt ends 0/2 at skill 3, and the bag shows Ball 1 to Ball 2 closest approach above 74 mm at every Attempt.
- record: Attempts ending at skill 3, Hop dx and dy per Attempt, closest approach from the bag.
- minutes: 45
