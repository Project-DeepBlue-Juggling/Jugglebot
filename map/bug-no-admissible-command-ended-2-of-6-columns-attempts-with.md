---
id: BUG-170
kind: bug
title: 'NO_ADMISSIBLE_COMMAND ended 2 of 6 Columns Attempts with Ball Butler''s aim correction off: learned commands sit at the Leg-limit margin'
status: complete
created: '2026-11-30'
updated: '2026-12-02T21:30:41Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: none
radius: subsystem
diagnosis: hypothesis
area: learner
blocked_by: []
links:
- logbook/2026-11-30-sitting-debrief.md
- bug-ball-butler-s-feed-of-ball-2-lands-25-29-mm-short-of-its
- logbook/2026-11-30-admissibility-refusal-names-limit.md
- logbook/2026-12-01-sitting-debrief.md
- logbook/2026-12-02-sitting-debrief.md
filed_by: claude
---

Sitting of 2026-11-30, launch 3 (~/.ros/log/2026-11-30-20-26-48-321931-jetson-3978709/launch.log, lines 938 and 3384; apply_aim_correction:=false). Two Columns Attempts ended NO_ADMISSIBLE_COMMAND at the CATCH: 'ADMISSIBILITY skill 4: candidate (-2.8, 6.3) mm, apex 0.879 m refused MARGIN' and 'skill 2: candidate (1.9, 5.0) mm, apex 0.883 m', margins -0.021 and -0.061. The apex of 0.88 m is the Learner's command for a 0.95 m Throw (K about 1.08), not a low Throw.

The gate refused correctly; no defect was found in candidate generation or the check. The log prints only the scalar margin, so which limit went negative (Leg acceleration is inferred) is unproven.

Launch 3 ran far closer to the limit than launch 2: 67 % of CATCH installs at 89 % or more of the Leg acceleration limit against 6 %, and launch 2 had no such refusal (smallest margin +0.020). A link to the aim correction being off is not proven.

Next: log the limiting quantity with the margin. Any change to MARGIN_FRAC is the owner's decision; two Attempts are thin evidence for one.

## Options (2026-12-01)

1. MARGIN_FRAC 0.90 to 0.94: admits the plain model command in both refused Attempts; installs already flew at up to 92.6 % of the limit.
2. Raise the Leg acceleration limit to about 5800 mm/s^2: peaks at 82 to 86 %. Against it: 5230 already lifted Leg 1 (BUG-78).
3. Change nothing and fly more Columns 0.95/125 Attempts with the new binding-quantity log line: two Attempts are thin evidence.
4. Price the Mocap frame difference between the two launches first (origin moved 65 mm, yaw 2.5 deg).

Recommendation: 3. Two refusals in six Attempts is thin, the log line that names the binding quantity is new, and both changes touch the Leg-limit margin that BUG-78 showed is real.

## Sitting

- setup: level, armed, bb-fed
- why: since 2026-12-02 (owner decision) the command check admits Leg acceleration up to 0.94 of its limit (4888 of 5200 mm/s^2; 0.90 before, and still 0.90 on Leg velocity and jerk). This flight shows whether the NO_ADMISSIBLE_COMMAND ends stop, and that the smaller headroom brings no install-time LIMIT_ACC refusal and no Leg lifting at its Base joint.
- do:
  - Before arming: `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27'}"` and read the margins.
  - Fly 6 Columns Attempts (Sep. 125, Apex 0.95, Dwell 0.27, Throws 21) at the default Catch outward authority. BUG-160's Columns Attempts at the same values count toward the 6 when they fly in the same Sitting.
  - After any Attempt that ends NO_ADMISSIBLE_COMMAND, note the clock time and fly on.
- pass: the 6 Attempts are flown, none ends NO_ADMISSIBLE_COMMAND with leg acceleration named as the binding quantity, and no install in them is refused LIMIT_ACC (both read from the launch log at the debrief).
- record: the end code and caught of thrown per Attempt, the clock time of each NO_ADMISSIBLE_COMMAND end, anything seen at the Leg Base joints, the launch log path.
- minutes: 5

## Sitting result (2026-12-02)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-02-robot, step 8) [derived: ~/.ros/log/2026-12-02-21-58-04-828329-jetson-2867322/launch.log: 25 Attempts, 0 NO_ADMISSIBLE_COMMAND ends, 0 check refusals, but 15 installs refused LIMIT_ACC (16 in launch 2), all 31 Catch re-aims or bumps and none a first install of an admitted command. Fail on the wording only: the criterion says no install refused LIMIT_ACC.
  - Highest admitted planned Leg acceleration about 4760 mm/s^2; at least 3 commands admitted in the 4680-4888 band. The owner flipped fail to pass at the debrief: the re-aim refusals are the older class the margin does not touch.]

## Progress

- 2026-11-30: (logging) a refused ADMISSIBILITY check and the NO_ADMISSIBLE_COMMAND end now name the binding Leg quantity (velocity, acceleration or jerk) with peak against 0.9 x limit. Which Leg is not named: the gate report keeps only the maximum over the six.
- 2026-11-30: (replay) not the Learner and not the aim correction. The plain model command was refused too (-0.043 and -0.026). Implied peak 91.9 to 95.5 % of the 5200 mm/s^2 limit, inside the check's 10 % band; installs flew at up to 92.6 %.
- 2026-11-30: The 8000 to 5200 change of 2026-11-29 put Columns 0.95/125/0.27 on the edge in both launches (plain-Columns install median 84 to 89 % in launch 2, 89 % in launch 3).
- 2026-11-30: Owner numbers, no change made: MARGIN_FRAC 0.94 would admit the model command in both Attempts and 0.96 every candidate; a 5800 limit would put the peaks at 82 to 86 %, but 5230 lifted Leg 1 (BUG-78). Unpriced difference between the launches: the Mocap frame (origin moved 65 mm, yaw 2.5 deg).
- 2026-12-02: Sitting 2026-12-01 (flown 12-02): 2 of 36 Attempts ended NO_ADMISSIBLE_COMMAND on Leg acceleration against 0.9 x 5200 = 4680 mm/s^2 (candidates 4824 and 4802; plain model commands 4765 and 4726, refused too, so the learner is not the cause). Owner 2026-12-02: MARGIN_FRAC raised 0.90 to 0.94 (4888). Open until flown.
- 2026-12-02: 2026-12-02: the 0.94 change is not on main. The one fraction gates Leg velocity, acceleration and jerk; at 0.94 an Oval refused at P4 nominates OK, a high-low alternative changes and two more human lobs plan level. Parked on branch debrief/margin-094 (4 tests failing) until the owner says all three channels or acceleration only.
- 2026-12-02: 2026-12-02 owner decision: the command check admits Leg acceleration up to 0.94 of its limit (MARGIN_FRAC_ACC; velocity and jerk stay 0.90). On main; first flight is sheet 2026-12-02-robot. Branch debrief/margin-094 (all three at 0.94) is superseded.
- 2026-12-03: Passed at the Sitting of 2026-12-02: 50 Columns Attempts on the 0.94 Leg acceleration margin, no NO_ADMISSIBLE_COMMAND end, no check refusal, no first install refused. The 31 LIMIT_ACC refusals were all Catch re-aims, the older class (BUG-163). Highest admitted planned Leg acceleration about 4760 mm/s^2.
