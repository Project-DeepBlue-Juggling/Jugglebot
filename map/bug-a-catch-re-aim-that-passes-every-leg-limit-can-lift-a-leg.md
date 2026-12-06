---
id: BUG-163
kind: bug
title: 'A Catch re-aim that passes every Leg limit can lift a Leg off the Base: the gate checks along-Leg motion, not the load at the Base joint'
status: complete
created: '2026-11-29'
updated: '2026-12-06T02:43:38Z'
owners:
- night-shift
priority: high
effort: m
hardware: robot
owner: none
radius: subsystem
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- bug-two-ball-columns-runs-end-on-a-missed-catch-of-ball-2-with
- logbook/2026-11-28-sitting-debrief-evening.md
- logbook/2026-11-30-sitting-debrief.md
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-03-offline-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-06-sitting-debrief.md
parent: learner-generalisation
filed_by: claude
---

A Catch re-aim installed late can lift a Leg off its Base joint although it passes every Leg limit: the gate bounds along-Leg motion, and the failure is at the Base joint. Found at the Sitting of 2026-11-28 (evening).

## The event

- BUG-78's 25 mm trial, last Attempt (skill 17): a RESEND re-aim of 30.8 mm (21.5 mm outward, 30.8 mm across, clamped from 51.5) installed 0.567 s before contact.
- Realized Leg peaks 348 mm/s, 5015 mm/s^2, 137k mm/s^3: 58 to 69 % of the limits 600 / 8000 / 200000, so every check passed.
- The Platform rose about 8 mm above its median (184.5 mm) and tilted 4.8 deg within 125 ms; Leg 1 separated from the Base and reseated on the deceleration.
- Near-miss at the default 10 mm: BUG-160's step 7 Attempt 3, last Catch, 5754 mm/s^2, z 179.3 mm, tilt 2.4 deg.

## The gap

`validate_cycle` and the bump gate check only along-Leg velocity, acceleration and jerk on the plan. Nothing checks Leg axial tension, lateral load at the Base joint, or Platform lateral acceleration.

## Benign envelope (BUG-78 at 15 mm, 2026-11-28 morning)

- RESEND up to 34.9 mm at 0.544 s or more before contact; BUMP up to 28.8 mm at 0.265 s or more.
- Realized Leg acceleration at most 4394 mm/s^2, tilt at most 2.9 deg, z within 1 mm.

## Decisions (owner, 2026-11-29)

- Default Catch outward authority becomes 15 mm, and a value above 15 is refused at nomination.
- The Leg acceleration Sitting limit goes from 8000 to 5200 mm/s^2 (owner, 2026-11-29, after measuring 4500 and 5000). Planned Leg acceleration per installed Catch: morning maximum about 4700, separation re-aim about 5230, near miss about 5750. Realized: 4394, 5015, 5754. 5200 is about 0.6 % under the separation's planned value, a thin guard until the Base-joint load check exists.

## Options not taken

- Cap the combined lateral re-aim vector at 30 mm (today 30 across plus 25 outward allows 39 mm).
- A Mocap lift guard: abort on tilt above 3.5 deg or z more than 3 mm above the median.
- Longer term, a Leg tension check (J^-T W including inertia) in the gate.

## Sitting

- setup: level, armed, bb-fed
- why: the 15 mm default with the 5200 mm/s^2 Leg acceleration limit has to be shown not to lift a Leg; BUG-78's 15 mm trial is this Item's flight.
- do:
  - Fly it with BUG-78's 15 mm trial (see BUG-78's Sitting section), after BUG-160's refit.
  - Before arming: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27'}"` and read the margins.
  - Fly 8 Columns Attempts (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21) at the default authority.
- pass: no planned Leg acceleration above 5200 mm/s^2 at any installed Catch (read from the launch log) and no Leg base joint moves.
- record: caught of thrown and the end code per Attempt, anything heard or seen at the Leg base joints.
- minutes: 15

## Sitting result (2026-11-30 22:03)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-11-30-robot, step 19) [derived: Log clause met: step 19 planned Leg acceleration at most 4758 mm/s^2 over 185 installed Catches (launch log 2026-11-30-19-47-17 line 5088); launch 3 at most 4815 mm/s^2; over-limit asks were refused, not installed.
  - The joint clause has no record for step 19, and in launch 3 Attempt 3 (same code, same 15 mm authority) the owner saw Leg 2 almost separate with planned acceleration only 3 to 6 points above the other Attempts (Leg 2 peak 13.8 A). The 5200 bar does not separate that Attempt from the rest.]

## Sitting result (2026-12-01 10:23)

- verdict: fail
- notes (split into bullets):
  - (sheet 2026-12-01-robot, step 8) [derived: Numeric clause met in launch 1 (~/.ros/log/2026-12-02-08-26-37-618471-jetson-2010444/launch.log): 366 installed Catch segments, max planned Leg acceleration 4737 mm/s^2 (5175 over all accepted moves, bag), none above 5200; arm D max 5138.
  - Physical clause not met: owner 2026-12-02 saw Leg 2 almost lift out of its Base joint in a few Attempts (more in arm D), none separated. So a Catch that passes the 5200 limit still nearly lifts a Leg, which is this Item s claim.]

## Sitting result (2026-12-02)

- verdict: fail
- notes (split into bullets):
  - (sheet 2026-12-02-robot, step 8) [derived: ~/.ros/log/2026-12-02-21-58-04-828329-jetson-2867322/launch.log: no installed Catch planned above 5200 mm/s^2 (max 5023, 96.6 %); the owner notes say nothing about Leg Base joints for launch 1.
  - Context ~/.ros/log/2026-12-02-22-17-40-741582-jetson-2923430/launch.log: Leg 1 lifted off its Base in Attempt 6 (owner note), where a re-aim install reached 5034 mm/s^2 (96.8 %). The owner confirmed no Base joint moved in launch 1 and flipped inconclusive to fail on the launch 2 lift: a re-aim under the limit lifted a Leg.]

## Sitting result (2026-12-06 13:40)

- verdict: pass
- notes: (sheet 2026-12-06-robot, step 13) [derived: Owner flipped fail to pass 2026-12-06: an audible lift that reseats does not count as a Base joint moving; the Leg 2 lift is documented. owner: Leg 2 Base joint audibly lifted on some hard Catches and reseated. launch.log: planned Leg acceleration at most 4924 mm/s^2 (94.7 % of 5200) at every installed Catch; realized Leg 2 peaks to 8370 mm/s^2 (bag, estimator may inflate)]

## Progress

- 2026-11-29: Night Shift 2026-11-29: held on night-shift/2026-11-29-BUG-163: authority 15 mm refused above at nomination, Leg acc 4500 in config; (f) config and (c) robot; admissible box not re-swept, no audit or gate; unblocked by a day Session merge, then the Sitting
- 2026-11-29: Day Session 2026-11-29 landed authority 15 bounded at 15 and Leg acceleration 5200 on main; the Night Shift branch night-shift/2026-11-29-BUG-163 (Leg acc 4500) is superseded and must not be flown; the owner or the next Night Shift deletes it
- 2026-11-30: Flown at the Sitting of 2026-11-30 on main, verdict unresolved: planned Leg acceleration at most 4758 mm/s^2 (step 19) and 4815 (launch 3), yet in launch 3 Attempt 3 the owner saw Leg 2 almost separate (Leg 2 peak 13.8 A, 14 outward-clamped re-aims).
- 2026-11-30: The 5200 bar does not separate that Attempt from the others, which supports this Item's point that the gate needs the Base joint load. The held branch was not flown.
- 2026-12-03: Failed at the Sitting of 2026-12-02: no Base joint moved in launch 1 (owner), but in launch 2 Attempt 6 Leg 1 lifted off its Base on a Catch re-aim installed at 5034 mm/s^2 (96.8 % of the limit). No installed Catch was above 5200.
- 2026-12-03: Tilt tool, 2026-12-03: at the Leg 1 lift of 2026-12-02 the Mocap Platform pose departs from the pose the Leg encoders imply by 1.17 and 1.63 deg over two Catches, from the re-aim install on (launch median 0.22 deg, 99th percentile 0.75). A 1.0 deg threshold also flags 2 or 3 unexplained Catches per launch: a flag, not a detector.
- 2026-12-06: Passed at the Sitting of 2026-12-06 (owner ruling): planned Leg acceleration at most 4924 mm/s^2 (94.7 % of 5200) at every installed Catch. Leg 2 Base joint audibly lifted on some hard Catches and reseated (untimed); realized Leg 2 peaks to 8370 mm/s^2 by the bag estimate. Documented, not acted on. Held branch night-shift/2026-11-29-BUG-163 stays superseded.
