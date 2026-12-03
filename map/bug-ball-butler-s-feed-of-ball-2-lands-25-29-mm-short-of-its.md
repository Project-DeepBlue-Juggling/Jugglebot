---
id: BUG-160
kind: bug
title: Ball Butler's Feed of Ball 2 lands 25-29 mm short of its announced landing in Columns
status: complete
created: '2026-11-28'
updated: '2026-12-03T02:44:50Z'
owners: []
priority: high
effort: s
hardware: robot
owner: none
radius: subsystem
diagnosis: hypothesis
area: ball-butler
blocked_by: []
links:
- logbook/2026-11-28-first-flight-of-the-learner-merge-and-the-15-mm-catch-authority-trial.md
- bug-two-ball-columns-runs-end-on-a-missed-catch-of-ball-2-with
- logbook/2026-11-30-sitting-debrief.md
- logbook/2026-11-30-bb-aim-learner.md
- logbook/2026-12-01-sitting-debrief.md
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-03-offline-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
parent: learner-generalisation
filed_by: claude
---

Ball Butler's Feed of Ball 2 in Columns lands about 25 to 29 mm short of the point it announced, so it arrives outward of Ball 2's Site, past the 10 mm outward Catch authority. The owner confirmed this matches what he sees and decided to trim it in software.

## Findings

- Free-fall fit of the Mocap ball track to the Catch plane against the Platform body xy, 28 Ball 2 Feeds (bags 2026-11-28_12-21-52, 2026-11-28_12-31-28, 2026-11-27_19-13-16). Mean dx / sd (mm): -25.1 / 6.8, -16.6 / 5.7, -27.8 / 6.5. Mean dy: +4.9, +7.7, +6.5. +x is toward Ball 1's Site.
- Ball Butler lands 29 +/- 7 mm short of its own announced landing (`/throw_announcements`) on every Feed. The ball arrives with 6 to 7 % less horizontal speed than announced (drag or a slower exit, inferred, not fitted).
- Arrival time is within about 2 ms of the Schedule, so timing is ruled out.
- In the first and last bags every Feed with dx <= -26 mm was lost (11 of 11). Ball 2 Feed lost: 6 of 10, 7 of 10 and (with the 15 mm authority) 2 of 8.
- Ball 1's Feed has the same bias but 30 mm of Catch authority, so it is caught.
- `columns_feed_bb_bias_mm` was [0, 0] in all three Sittings.

## Sign

`columns_feed_bb_bias_mm` is `landing - request` in the schedule frame, and Ball Butler is asked to hit `aim_site - bias` (docstrings in `skill_node.py` and `executor.py`). With the bias at 0 the Feed lands at aim + (-25, +5), so the bias to set is the measured miss, [-25.0, +5.0]: Ball Butler is then asked for aim + (25, -5) and lands on the aim. Recipe for later trims: new bias = bias in force + measured dx, dy.

## Unknown

- Why the bias reads about -25 mm now when it read +4 mm on 2026-10-11. No Feed-aim code changed between 2026-11-27 and 2026-11-28, and Ball Butler ran FW 10 throughout.
- Why Attempt 7 of the 2026-11-28 12:31 bag had a clean Feed (landed only 6.8 mm short, same logged throw parameters).

## Sitting

- setup: level, armed, bb-fed
- why: Ball Butler's aim learner (on by default since 2026-12-01, the old aim table off) has not flown; the replay of 153 Feeds puts Ball 2's Feed inside 10 mm from about the fourth Feed. This flight checks that on the robot. The refit campaign is no longer the route.
- do:
  - Launch with no aim argument (`bb_aim_learner` defaults to true, `apply_aim_correction` to false). Once the launch is up (Ball Butler itself may still be off), `grep -n "aim learner" <launch log>` must show a `Ball Butler node up: aim learner ON g=0.3 cap 40 mm` line and no `aim learner NOT started` line.
  - Before arming: `ros2 param set /skill_node columns_feed_bb_bias_mm "[0.0, 0.0]"` (the default; confirm it reads zero).
  - Before arming: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27'}"` and read the margins.
  - Fly 8 Columns Attempts (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21) at the default Catch outward authority. After each Feed the launch log prints a `BB aim learner` line with where the Feed landed and the new correction.
  - A WARN `correction at the 40 mm cap` or `consecutive OUTLIERs` means the learner hit its cap or reset itself to zero: note the time and fly on; if it comes again in the next Attempt, stop this row and check Ball Butler.
- pass: from the fourth Feed of the launch on, median |dx| of Ball 2's Feed at the Catch plane, measured from the bag against the schedule Site (not against the Cup, which follows the ball), is 10 mm or less, and no more than 1 of 8 Attempts is lost to Ball 2's Feed.
- record: the end code and caught of thrown per Attempt, where Ball 2's Feed landed in the Cup by eye, and any cap or OUTLIER WARN with its time. The `BB aim learner` lines are in the launch log. The debrief measures the offsets with `python tools/probes/feed_site_offset.py <bag> <launch.log>`.
- minutes: 20

## Sitting result (2026-11-28)

- verdict: fail
- notes (split into bullets):
  - Attempts:
  - 1 - Finished without issue. Some catches were pretty aggressive on the leg joints and the base seemed to move around a bit, with Leg 2 looking close to separating, but it held for the whole Attempt!
  - 2 - Ball2 feed collided with the Platform.
  - 3 - Finished, though Leg 1 was extremely close to being pulled from the Base on the last catch. Ball2 feed was very smooth.
  - 4 - Ball2 feed collided with the Platform
  - 5 - Mid-air collision right at the start
  - 6 - Ball2 feed collided with the Platform
  - (sheet 2026-11-28-robot, step 7)
  - derived: bag 2026-11-28_19-38-37, six Attempts of step 7: Ball 2 Feed dx against the Site +5.6, +14.1, +16.6, +13.3, +20.5, +24.2 mm (schedule frame), median |dx| 15.3 mm; Attempts 2, 4 and 6 ended MISSED_CATCH at skill 3 (launch log 2026-11-28-19-38-37), so 3 of 6 lost to the Feed.
  - derived (cont.): The trim moved BB's aim 25 mm inward as intended, but BB's own shortfall this evening was about 8 mm (Attempts 1-12) and about 35 mm (13-16), not the morning's steady 25-29 mm.

## Evening Sitting 2026-11-28: fail, the steady-bias hypothesis is withdrawn

- Trim `[-25.0, 5.0]` flown on 6 Attempts: Ball 2 Feed dx against the Site +5.6, +14.1, +16.6, +13.3, +20.5, +24.2 mm, median |dx| 15.3 mm (bar 10); Attempts 2, 4 and 6 lost to the Feed (bar: at most 1 of 6).
- The trim did what it asked: Ball Butler was told to land at the Site minus the bias, and the Catch prior stayed at the Site.
- Ball Butler's shortfall against its own announced landing was not steady: morning -29.2 mm and -24.6 mm, evening Attempts 1-12 -8.2 mm (sd 8.7), Attempts 13-16 -35.0 mm (sd 4.6). Nothing in the launch log changed between Attempts 12 and 13; the jump is unexplained.
- Lead: Ball Butler applies a static fitted aim correction (`ros_ws/src/jugglebot/resources/throw_affine_correction.json`, 116 pairs, last refit 2026-10-09) to its target just before the throw solve, and the announcement is built from the uncorrected target. At the Columns Feed target it amounts to about (-30, -3) mm in robot x, y.
- In the morning the ball landed at announced plus that correction to within 0.8 and 5.4 mm in x, so the correction is the shortfall and an uncorrected aim would have been about on target. Double application is ruled out (it would read about -60 mm).
- The Mocap was re-calibrated before the Sitting: in the Robot frame Ball Butler's base origin moved (+10.5, +14.4) mm and its heading +0.8 deg, about 10 mm of lateral aim at 750 mm range (inferred, not demonstrated).
- Owner decision 2026-11-29: refit the table against the new Mocap before flying Columns again; the software trim returns to [0, 0].

## Sitting result (2026-11-30 22:03)

- verdict: fail
- notes (split into bullets):
  - Attempts: 1 - ended quickly with NO_ADMISSIBLE_COMMAND 2 - Clean completion 3 - Made it through to completion, but Leg2 almost separated a few times 4 - Clean completion 5 - Same as attempt 1 6 - Clean completion (sheet 2026-11-30-robot, step 37) [derived: bag 2026-11-30_20-26-48, aim correction off: Ball 2 Feed dx -11.2, -11.7, -17.4, -27.2, -21.5, -23.9 mm, median |dx| 19.5 mm against 10; 0 of 6 Attempts lost to the Feed.
  - With the old correction on (step 19, bag 2026-11-30_19-47-17): median |dx| 38.1 mm and 4 of 8 Attempts lost to the Feed. The old table makes the shortfall worse; without it the Feed is still about 20 mm short.]

## Sitting result (2026-12-01 10:23)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-12-01-robot, step 8) [derived: Launch 1 (~/.ros/log/2026-12-02-08-26-37-618471-jetson-2010444/launch.log): Ball 2 Feed from the 4th Feed on, n=17, median |dx| 7.0 mm (radial median 13.5 mm, max 28) by the aim learner lines (Tracker Fit against the announced Site: a proxy, the bag sample at the Catch plane was not taken); no cap or OUTLIER WARN in 60 Feeds over the three launches;
  - correction moved (-14,+15) to (+2,+10) mm. Loss clause undecided: by the log 0 of the first 8 Attempts ended at Ball 2 Feed; the operator notes call Attempt 5 messy and Attempt 6 a Feed that hit the Platform (both Feeds landed 12 mm from the announcement), which would be 2 of 8.]

## Sitting result (2026-12-02)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-12-02-robot, step 8) [derived: ~/.ros/log/2026-12-02-21-58-04-828329-jetson-2867322/launch.log: median |dx| from Feed 4 on is 8.1 mm from the executor Fit against the schedule Site (log), 11.3 mm from the raw bag fit against Ball Butler announced aim, 10.5 mm on the Ball Butler learner line; no bag-against-Site measure exists.
  - 2 or 3 of 25 Attempts lost to Ball 2 Feed (Attempts 12-14 in a row). Launch 2: 6.3 mm, 0 lost.]

## Progress

- 2026-11-28: The BUG-161 re-aim fix is on main, so at the default 10 mm authority the Cup now moves to the clamp edge on a short Feed. Judge the trim on the Feed's dx against the Site, which the fix does not change; read the lost-Feed count with that in mind.
- 2026-11-29: Failed at the Sitting of 2026-11-28 (evening): trim [-25, 5] left Ball 2 Feed median |dx| 15.3 mm against the 10 mm bar, 3 of 6 Attempts lost to the Feed. Steady-bias hypothesis withdrawn; lead is BB's static aim correction table; refit it against the new Mocap (detail below)
- 2026-11-30: Failed at the Sitting of 2026-11-30: with Ball Butler's aim correction off, Ball 2's Feed lands a median 19.5 mm short in x (6 Attempts, 0 lost to the Feed); with the old table on, 38.1 mm short and 4 of 8 Attempts lost. The old table makes the shortfall worse. Bar is 10 mm. Next: the refit, or as an owner decision a Feed trim of about +20 mm in x.
- 2026-11-30: 2026-11-30 offline, 153 Feeds from 10 launches: the error is a drifting range error along the throw line (launch means -18 to +17 mm; lateral -5 to +2 mm) that jumps within a launch at the same target. The 2026-10-09 table now adds about 30 mm of shortfall (pooled median |dx| 23.9 mm with it, 10.5 without). Scatter floor about 5.7 mm.
- 2026-11-30: (design) an online aim learner, one offset per target in Ball Butler's frame, c <- c - 0.3 r from the Tracker's Fit after every Feed, gated on Fit quality, capped at 40 mm (largest needed in replay 29.7). Replayed from zero: launch 3 8.8 mm (from 19.1), launch 2 7.7 mm (from 23.2), 6.4 mm pooled, inside 10 mm from about Feed 4.
- 2026-11-30: The Catch side does not learn from past Feeds, so the two do not interact.
- 2026-12-01: (built 2026-12-01) Ball Butler aim learner: on by default (launch arg bb_aim_learner), gain 0.3, cap 40 mm, three outliers in a row reset the correction to zero; the old table's launch default is now off and the two never stack. It acts only on Feeds the skill stack requests. An independent audit verified the sign, the frame, the cap and the uncorrected announcement. Not flown.
- 2026-12-01: Owner confirmed 2026-12-01: the aim learner's 40 mm cap, and the reset of the correction to zero after three outliers in a row. Next: the no-motion rehearsal and a flown pass at the next Sitting.
- 2026-12-02: Sitting 2026-12-01 (flown 12-02), aim learner's first flight, inconclusive: Ball 2's Feed from the fourth Feed on landed a median 7.0 mm in |dx| from the announced Site (radial 13.5 mm, n=17; 19.5 to 38 mm on 11-30), no cap or OUTLIER WARN in 60 Feeds. The figure is the learner's own Fit, not a bag sample at the Catch plane.
- 2026-12-02: Loss clause undecided (same Sitting): the notes call Attempt 5's Feed messy and say Attempt 6's hit the Platform, yet both landed 12 mm from the announcement, so Ball Butler's aim is not shown as their cause. Still needs the bag measurement at the Catch plane, and why a Feed 12 mm from its Site is lost at the Catch.
- 2026-12-03: Flown at the Sitting of 2026-12-02, verdict unresolved: median Feed offset from Feed 4 on is 8.1 mm by the executor Fit against the Site (log) and 11.3 mm by the raw bag against Ball Butler's aim; a bag-against-Site measure does not exist. 2 or 3 of 25 Attempts lost to Ball 2's Feed, Attempts 12 to 14 in a row; launch 2: 6.3 mm, none lost.
- 2026-12-03: Tool built 2026-12-03: tools/probes/feed_site_offset.py measures Ball 2's Feed from the bag against the schedule Site. On 2026-12-02: launch 1 median 9.5 mm with 2 of 22 Attempts lost to the Feed (two in a row), launch 2 median 5.8 mm with none lost. Whether 2 of 22 meets 'no more than 1 of 8' is the owner's reading.
- 2026-12-03: Passed, owner reading 2026-12-03: 2 of 22 Attempts lost to the Feed meets 'no more than 1 of 8'. Sitting of 2026-12-02, measured from the bag against the schedule Site with tools/probes/feed_site_offset.py: median Feed offset 9.5 mm in launch 1 and 5.8 mm in launch 2, against the 10 mm bar.
