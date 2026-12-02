---
id: BUG-174
kind: bug
title: Leg 0 tripped SPINOUT_DETECTED at its 20 A current clamp during a Columns Catch
status: inbox
created: '2026-12-02'
updated: '2026-12-01T23:31:27Z'
owners: []
priority: high
effort: s
hardware: robot
owner: hands
radius: subsystem
diagnosis: unknown
area: legs
blocked_by: []
links:
- logbook/2026-12-01-sitting-debrief.md
- bug-a-catch-re-aim-that-passes-every-leg-limit-can-lift-a-leg
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-03'
night_skip_note: Cause unknown; its Sitting section (Leg 0 inspection, then Columns flights) is ready to fly.
---

At the Sitting of 2026-12-02 (sheet 2026-12-01-robot, second launch, 08:50:51) Leg 0 tripped SPINOUT_DETECTED alone during a two-ball Columns Attempt at 14/14 caught. It was back-driven at its 20 A current clamp near the end of a routine fast move, during a Catch re-aim planned at 5054 mm/s^2 (97.2 % of the 5200 limit).

Its peak current in normal flight that day was 9.3 A. Log: `~/.ros/log/2026-12-02-08-43-19-589238-jetson-2111740/launch.log` line 5477; bag `~/Desktop/rosbags/2026-12-02_08-43-19`.

The cause is not determined. Candidates: an external load on the Leg; the Leg-lift class of BUG-163 (the owner saw Leg 2 almost lift at the same Sitting); a Leg frame that arrived late; a drive-side fault like the 2026-08-10 case that a config reset cured.

What followed worked as designed: the firmware froze Legs 1 to 5 and held the Platform for 33 s, and the orchestrator refused the mixed-case recovery (SPINOUT_DETECTED is not known to keep the position reference, and Leg 0 sagged 0.36 rev against 0.25 rev). Diagnosis and timeline: `logbook/2026-12-01-sitting-debrief.md`.

A comparison of Leg 0's ODrive configuration with its backup JSON is also worth doing (a config reset cured the 2026-08-10 case). It is not a Sitting step yet: it needs USB access to the drive and a command a Session has checked first.

## Sitting

- setup: level, armed, bb-fed
- why: Leg 0 dropped out alone at more than twice its normal peak current and the cause is unknown; a mechanical cause has to be ruled out, and the next Columns flights show whether it comes back.
- do:
  - Before powering: inspect Leg 0's Base joint and Platform joint by hand for seating, wear and play, and its string and spool for slip or fraying. Check the encoder or magnet mount and turn the motor by hand.
  - Fly the Sitting's fed two-ball Columns Attempts (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21); BUG-160's and FEAT-72's Attempts at these values count. Watch Leg 0.
  - If Leg 0 trips SPINOUT_DETECTED again in flight: support the Platform, press the E-stop button without Ctrl-C, and note the time and what the Leg was doing.
- pass: the inspection finds a cause that is then fixed, or finds nothing and Leg 0 flies the next Sitting's Columns steps with no SPINOUT_DETECTED and a peak current under 15 A.
- record: what was found at each joint, the string and the spool; Leg 0's peak current over the Sitting (the debrief reads it from the bag).
- minutes: 10
