---
id: IDEA-12
kind: idea
title: 'JP-11 Rotating columns: the pair turns a few degrees every Beat'
status: complete
created: '2026-10-30'
updated: '2026-12-06T05:45:14Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: hands
radius: cross-cutting
area: skill-stack
blocked_by: []
links:
- logbook/2026-11-27-jp11-rotating-columns-compile.md
- logbook/2026-11-27-jp11-rotating-standin-rule.md
- logbook/2026-11-30-sitting-debrief.md
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude (jugglebot-f5, pattern exploration 2026-10-30)
parent: pattern-progression-columns-to-centre-and-orbit
---

Columns whose Site pair rotates about +z continuously. Pose-only.

## Numbers

- Per-Beat displacement 2r sin(d_theta): 11 / 22 / 43 mm per Beat at 5 / 10 / 20 deg with separation 125 mm, aim under 0.7 deg.
- A full turn takes 41 / 21 / 10 s.
- Offline probe: feasible under pose up to about 45 deg per Beat; ball clearance collides at 90 deg per Beat.
- Reads as rotating at 20 deg per Beat or less.

## Blocker and routes

Blocked on per-Beat Sites: the executor, admissible box and learner all assume a Pattern's two Sites are fixed for the Attempt. Two routes:

- The learner-generalisation plan P3 and P4 (online admissibility, per-Beat BeatEvent stream).
- The cheaper pattern-relative admissible-box key proved by JP-10.

## Sitting

- setup: level, armed, bb-fed
- why: plan pattern-progression.md step P8, the JP-11 Rung, a re-fly: the first flight (2026-11-30) ended its 10 deg Attempts on Hand cover lapses after bridge stalls, which the stall work (FW 56, 7-Knot frames, the forwarder hold) addresses. Does two-ball Columns keep catching while its Site pair turns about the Platform centre every Beat, with the Learner on the model command?
- do:
  - Rehearse each step, nothing moves, and wait for each reply (under a minute each; BUG-155 was the command line, not the node): `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns_rotating,apex_m=0.95,separation_mm=125,dwell_s=0.27,num_cycles=38,step_deg=10'}"`, then the same with `num_cycles=74,step_deg=5`. Each must reply success: True. The goal's accept reuses these, so the counts below must match.
  - Put the Learner on the model command: a fresh Memory answers exactly the model command, and the rotating Throws then leave the fixed-Site Memory alone. `ros2 param set /skill_node plant_id rotating-<date>`, then read it back with `ros2 param get /skill_node plant_id`.
  - `ros2 param set /skill_node columns_angle_deg 0.0` then `ros2 param set /skill_node columns_step_deg 5.0`
  - `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: columns_rotating, apex_m: 0.95, separation_mm: 125.0, dwell_s: 0.27, num_cycles: 74}" --feedback`, up to 3 Attempts.
  - `ros2 param set /skill_node columns_step_deg 10.0`, then the same goal with `num_cycles: 38`, up to 5 Attempts (the gate).
  - Restore: `ros2 param set /skill_node columns_step_deg 0.0` and `ros2 param set /skill_node plant_id jugglebot`
- pass: at 10 deg per Beat, one Attempt with 36 consecutive Catches (one full turn of the pair) and no install refusal.
- record: per Attempt the step, Catches of Throws, the end reason and the Site name at the end; every `rotating stand-in` line that says stepped back; every AIM-LATERAL-CLAMPED line; the rehearsal's worst margin; the Hand iq peak; the bag directory.
- minutes: 45

## Sitting result (2026-11-30 22:03)

- verdict: fail
- notes (split into bullets):
  - Attempts: 1 - Ball-ball collision ended it pretty quickly 2 - LANE_REFUSED 3 - MAX_DEVIATION then LANE_REFUSED (sheet 2026-11-30-robot, step 26) [derived: launch log 2026-11-30-19-47-17 lines 14210-15657: three Attempts at 10 deg per Beat, 7 of 8 (MISSED_CATCH Ball 2), 9 of 9 and 21 of 21 (both LANE_REFUSED after a Hand cover lapse; the last 2 and 3 counted Catches never flew). Longest run about 18 Catches against 36.
  - Five Catch re-aim installs refused (lines 14432, 14500, 15277, 15429, 15450). At 5 deg per Beat the best was 26 of 27; at 20 deg, 10 of 12.]

## Sitting result (2026-12-06 13:40)

- verdict: fail
- notes (split into bullets):
  - Attempts: 1 - Good run. 26 catches ended with a very slight mid-air collision 2 - Same as attempt 1 3 - Ended with a Ball hitting the Platform 4 - Very slight mid-air collision made a ball uncatchable 5 - Ball1 landed slightly out of reach 6 - Mid-air collision Overall, a similar level of success as for 5 deg increments. No complete revolution was achieved, but we got damn close.
  - (sheet 2026-12-06-robot, step 17) [derived: launch.log lines 18608 to 21752: six 10 deg Attempts, best 28 Catches of 30 Throws (310 of 360 deg); 23 of 117 re-aims refused, none ended an Attempt; no stop, lapse or LANE_REFUSED in any of the 12 rotating Attempts. 5 deg best 56 of 57]

## Sitting result (2026-12-06 16:43)

- verdict: pass
- notes (split into bullets):
  - Attempts: 1 - Super close!! Reached 33 catches and ended with a mid-air collision. Really clean throughout. 2 - A very slight mid-air collision redirected a ball, making it uncatchable 3 - The first LANE_REFUSED for some time, which was recovered from immediately. the LANE_REFUSED came up just after a ball was dropped, and had no obvious cause to my eye.
  - 4 - A ball collided with the top of the Platform, making it uncatchable 5 - Same as Attempt 4 6 - Same as Attempts 5 and 6 7 - SUCCESS! Full completion, extremely cleanly.
  - (sheet 2026-12-06-robot-2, step 9) [derived: launch.log line 21078: Attempt 7 columns_rotating done 37/37 caught at 10 deg per Beat (one full turn, 15:57:42), Memory 317 rows at its start; 6 Catch re-aim installs refused in it (each Catch still caught on its committed plan), no nominated install refused; the other 6 Attempts 33/35, 20/21, 14/15 (LANE_REFUSED), 25/26, 9/10, 10/12.]

## Progress

- 2026-11-27: 2026-11-27 design (offline): JP-11 needs no yaw support; the rotation can be explicit per-Beat Sites on compile_beats, as the held Centre and orbit branch did. Every rotating Throw is cross-site and gets no command-time admissibility check; a new rule is proposed. The Learner follows about 40 % of the turning pull (estimate). Build of four units proposed; owner to decide.
- 2026-11-28: 2026-11-28: built and merged to main (compile, wiring, command-time check rule iv, I-ADMIT-1 amended with the owner's wording). Sim at the live limits: 40 of 40 full-turn trials with every Catch at 5, 10 and 20 deg per Beat; no Learner in the sim. Full-turn nominations viable, worst margin 0.31 to 0.33 (jerk). Ready for its Ladder; the Sitting section is above.
- 2026-11-30: Failed at the Sitting of 2026-11-30 (first flight): 5 deg per Beat 26 of 27 and 13 of 14; 10 deg 7 of 8, then two LANE_REFUSED ends at about 7 and 18 real Catches (the counted 9 of 9 and 21 of 21 include Throws that never flew); 20 deg 10 of 12, 7 of 8, 3 of 5. The gate is 36 in a row. The 10 deg Attempts were stopped by Hand cover lapses after bridge stalls, not by Catches.
- 2026-11-30: (replay) rotating does not ask for larger re-aims than plain Columns (first re-aim 18.6, 20.0, 22.1 mm at 5, 10, 20 deg against 19.9 to 20.4). True runs: 5 deg 25 and 12; 10 deg 6, 7, 18; 20 deg 11, 6, 4. The missed-Catch ends share a Throw landing 40 to 45 mm off aim, not the Feed; the Learner commands about (-33, -22) mm at one Site from a Memory keyed on fixed Sites.
- 2026-11-30: Before the next flight: BUG-167 is fixed; the Hand cover lapses need FEAT-72; fly the first re-test with the Learner on the model command (or keyed on the turn angle); re-fly 5 and 10 deg only. Re-aim installs were refused on 0.24 and 0.13 of Catches at 5 and 10 deg (WINDOW_TOO_SHORT, INFEASIBLE on 3 to 26 mm asks); none ended an Attempt.
- 2026-12-05: Re-fly planned on sheet 2026-12-06-robot (5 and 10 deg, fresh plant_id so the Learner starts on the model command; the 20 deg step dropped).
- 2026-12-06: Failed at the Sitting of 2026-12-06: 10 deg best 28 Catches of 30 (310 of 360 deg); 5 deg best 56 of 57, a record. No stop, lapse or LANE_REFUSED in 12 Attempts on the stall build. Loss rate matches fixed Columns (4 to 7 ends per 100 Throws), so a full turn is about a 1 in 8 chance per Attempt. Re-aim refusals 0.2 per re-aim against 0.04 fixed.
- 2026-12-06: Passed at the Sitting of 2026-12-06 (sheet 2026-12-06-robot-2): Attempt 7 flew 37 of 37 Catches at 10 deg per Beat, one full turn (Memory 211 rows); the 10 deg gate is met, 6 re-aim installs refused in it, each Catch still caught
