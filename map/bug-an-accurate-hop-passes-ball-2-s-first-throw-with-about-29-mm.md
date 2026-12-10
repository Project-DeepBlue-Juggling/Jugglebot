---
id: BUG-198
kind: bug
title: An accurate Hop passes Ball 2's first Throw with about 29 mm of clearance and 5 of 25 fed Attempts lost both balls at once
status: complete
created: '2026-12-07'
updated: '2026-12-09T23:41:11Z'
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
- logbook/2026-12-10-hop-branch-lands.md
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

## Options (2026-12-08)

Rough numbers, interpolated linearly from the body's two ballistic points (103 mm closest approach for a Hop on its Site, 79 mm for one 30 mm inward, so about 0.8 mm of clearance per mm inward), with the measured Hop scatter (sd 18 mm in x, mean 7 mm inward) and contact below 74 mm:

- **A. Bias the Hop target outward by about 15 mm.** The mean Hop then sits about 8 mm outward (about 109 mm clearance) and a Hop 2 sd inward (about 28 mm inward of its Site) still clears at about 81 mm. Cost: the Hop's Catch moves 15 mm outward; no timing changes.
- **B. Delay Ball 2's first Throw.** Ball 2 rises after the Hop has passed. It changes the Pattern's timing at its first Beat, and the delay has to come from a sim sweep, not from these two points.
- **C. Bag read first.** Read Ball 1 and Ball 2 tracks for Attempts 6, 8, 9, 11 and 12 (Ball 2's release to +0.3 s) to confirm or rule out the collision before changing a geometry limit. Offline and read-only: a night can run it.
- **D. C, then A at the bias you name.**

Recommendation: D. The bag read is cheap and settles the inference; the outward bias is the smaller change and moves no timing.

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

## Sitting result (2026-12-09 20:30)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 10) [derived: Steps 8 and 10, ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log lines 848-20503, hop_outward_bias_mm 15. No Attempt ended 0/2 at skill 3 (the one skill-3 end, line 1060, was 3/4).
  - The Hop is skill 0 of a Holding start (HOP-COMMAND skill 0, 33 lines) and its Catch is that start's skill 1: 16 Holding starts across both steps, one ended early (line 16212, LIMIT_ACC at skill 2, 1/2 caught, after the Hop's Catch), none lost the Hop and none has a LIMIT_ or REJECTED line on skill 0 or 1.
  - The four REJECTED_CYCLE_INFEASIBLE lines at skill 1 (3135 and 8939 REPLAN_WINDOW, 4445 and 20189 CATCH_AXIS) are RESEND re-aim refusals in Empty starts, where skill 1 is the Catch of Ball Butler's Feed, not a Hop; the committed Catch was kept each time. The rotating LIMIT_ACC (18816, leg 2 5317 > 5200 mm/s2) is skill 2 of an Empty start. No Leg lift in the operator's notes.
  - Mid-air collisions noted by the operator: step 8 Attempt 7 (an Empty start, no Hop) and rotating Attempt 2; Platform-top collisions in rotating Attempts 1 and 6. Hop landing dx/dy against the biased point not read (not needed: no Hop was lost).]

## Progress

- 2026-12-07: Fixed on offline/fixes-2026-12-07-hop: hop_outward_bias_mm (default 15 since the owner follow-up, 0 disables, max 30; the Hop's Catch measures its outward re-aim authority from the Site) moves the Hop's y_d outward along Feed Site -> target; planner geometry 103 mm on Site, +0.8 mm per mm; unflown
- 2026-12-09: Passed at the Sitting of 2026-12-09 (owner confirmed): over 16 Holding starts at hop_outward_bias_mm 15 no Hop was lost or refused, and no Attempt ended 0/2 at skill 3. The 4 REJECTED re-aim refusals at skill 1 were Feed Catches of Empty starts. Mid-air collisions fell to 3 in about 550 Throws.
- 2026-12-09: Stays in progress: its branch offline/fixes-2026-12-07-hop is held because it also carries unflown Items (BUG-176, BUG-187, BUG-188) and now BUG-201's fix (a54bd386).
- 2026-12-10: Landed on main 2026-12-10 with offline/hc-land-2026-12-10 (the Hop branch plus BUG-205 and the owner's human Catch defaults), after its Sitting pass; --full gate PASS.
