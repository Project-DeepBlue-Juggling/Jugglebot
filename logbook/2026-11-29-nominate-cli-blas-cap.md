---
title: "BUG-155 was the command line's uncapped BLAS pool, not the nomination: skills_gate now caps itself at one thread, and a full-turn rotating Columns nomination takes 10 s (was 6 min 48 s)"
type: bugfix
date: 2026-11-29
status: resolved
phase: "Offline 2026-11-29"
related_plan: ""
related_issues: [BUG-155]
files_changed:
  - sim/skills_gate.py
  - tests/sim/test_skills_gate_nominate.py
subsystem: [skill-stack, sim]
tags: [nomination, blas, jp-11]
---

The owner answered TKT-111 (BUG-155) with three questions: why a 38-Throw rotating Columns nomination takes 6 min 48 s, whether 38 to 74 Throws grows non-linearly, and whether one cycle could be checked instead, with a ceiling of 5 minutes. Measuring it answered all three: the time was never the nomination's.

## What was wrong

`sim/skills_gate.py --nominate` run from a shell used numpy's default six-thread BLAS pool. A plan is thousands of small numpy calls, the idle workers busy-spin, and on a loaded box every call pays a scheduler round trip (the table in `jugglebot_launch.py`, `logbook/2026-09-06-uh3-first-attempt-refusals-and-estop.md`). The launch caps the planner nodes at one thread and `run_tests.sh` caps the gate; the command line had no cap. The 6 min 48 s of `logbook/2026-11-27-jp11-rotating-columns-wiring.md` (1100 s user at 270 % CPU) and the 47 min for 74 Throws overnight were both that.

The inference in that entry and in BUG-155, that the goal accept in `skill_node` would block as long, was never measured and is wrong: the node runs capped (`skill_node ready · BLAS 1 thread` in the launch log of 2026-11-28 19:38).

## Measurements (2026-11-29, this box, load average 5 to 8, `nice -n 10`)

| What | Uncapped | One thread |
|---|---|---|
| One solve, 6-Throw prefix, rung -20 % (scratchpad `probe_nom.py`, wraps `segments.plan_segment`) | 2.61 s wall, 7.03 s CPU | 0.04 s wall, 0.03 s CPU |
| `python sim/skills_gate.py --nominate --pattern columns_rotating --step-deg 10 --n-throws 38 --no-search` | 6 min 48 s (2026-11-27) | 9.7 s |
| The same with `--step-deg 5 --n-throws 74` | 47 min (overnight, 2026-11-27) | 14.5 s |
| `nominate.nominate(cfg)` in process, what the goal accept calls: 38 Throws / 74 Throws | not run | 4.9 s (117 solves) / 9.3 s (225 solves) |
| `nominate.nominate(cfg, aim=LAUNCH_AIM)` in process, what `/skills/nominate` calls, 74 Throws | not run | 14.6 s |

Margins are identical to 1e-9 between the two columns (7 of 7 Segments compared). Both wall times include about 4 s of imports, so the walk itself is 4.9 s for 117 solves and 9.3 s for 225: linear in the Throw count, one solve per Segment per rung, no growth with length.

The worst margin reads 0.320 today against the 0.327 recorded on 2026-11-27. The planner changed in between (BUG-152, BUG-159); not chased further.

## Could one cycle be checked instead

Not exactly, and there is no longer a reason to. The pair turns against six fixed Legs, so each Beat loads the Legs differently. Measured over the full turn at rung -20 %: Catch margins run 0.372 to 0.463; a Catch and the one 120 degrees later (12 Beats at 10 degrees) agree within 0.011, a Catch and the one 60 degrees later differ by up to 0.07. A third of a turn would be an approximation that saves 4 s.

## Fix

`skills_gate.main` runs under `threadpoolctl.threadpool_limits(1)` (`_one_blas_thread`); the old body is `_main`. Not an environment variable at import: numpy is already loaded by then, and a module that sets it on import caps the test process that imports it (BUG-162). With the variable unset the 38-Throw command now takes 8.2 s. Nothing the robot runs imports this file.

The JP-11 Sitting section's "up to several minutes" is corrected to under a minute. The rehearsal step stays: it prints the margin and the re-aim figure.

## Verification

- 2026-11-29, `pytest tests/sim/test_skills_gate_nominate.py -q -k one_blas`: 1 passed. With the `with _one_blas_thread():` line replaced by `if True:` it fails (restored).
- 2026-11-29, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` (scratch worktree on origin/main 95c5575e plus this change, before this line was added): parallel 11856 passed, 51 skipped, 2 xfailed in 890 s; serial 18 passed in 62 s; both rc 0.
