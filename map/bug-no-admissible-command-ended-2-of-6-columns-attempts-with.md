---
id: BUG-170
kind: bug
title: 'NO_ADMISSIBLE_COMMAND ended 2 of 6 Columns Attempts with Ball Butler''s aim correction off: learned commands sit at the Leg-limit margin'
status: inbox
created: '2026-11-30'
updated: '2026-11-30T11:07:10Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: decision
radius: subsystem
diagnosis: hypothesis
area: learner
blocked_by: []
links:
- logbook/2026-11-30-sitting-debrief.md
- bug-ball-butler-s-feed-of-ball-2-lands-25-29-mm-short-of-its
filed_by: claude
---

Sitting of 2026-11-30, launch 3 (~/.ros/log/2026-11-30-20-26-48-321931-jetson-3978709/launch.log, lines 938 and 3384; apply_aim_correction:=false). Two Columns Attempts ended NO_ADMISSIBLE_COMMAND at the CATCH: 'ADMISSIBILITY skill 4: candidate (-2.8, 6.3) mm, apex 0.879 m refused MARGIN' and 'skill 2: candidate (1.9, 5.0) mm, apex 0.883 m', margins -0.021 and -0.061. The apex of 0.88 m is the Learner's command for a 0.95 m Throw (K about 1.08), not a low Throw.

The gate refused correctly; no defect was found in candidate generation or the check. The log prints only the scalar margin, so which limit went negative (Leg acceleration is inferred) is unproven.

Launch 3 ran far closer to the limit than launch 2: 67 % of CATCH installs at 89 % or more of the Leg acceleration limit against 6 %, and launch 2 had no such refusal (smallest margin +0.020). A link to the aim correction being off is not proven.

Next: log the limiting quantity with the margin. Any change to MARGIN_FRAC is the owner's decision; two Attempts are thin evidence for one.
