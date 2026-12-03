---
title: "BUG-75: a second Catch re-aim with under 0.20 s left after its splice is declined before the solve (SECOND-WINDOW, I-CATCH-9); it removes 228 of November's 430 refused second re-solves and gives up 18 of 1,365 installed"
type: bugfix
date: 2026-11-29
status: resolved
phase: "Offline 2026-11-29"
related_plan: ""
related_issues: [BUG-75]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/motion/test_skills_executor.py
  - tools/probes/late_reaim/second_reaim_window.py
  - tools/probes/README.md
subsystem: [skill-stack]
tags: [catch, re-aim, fence]
---

The owner's TKT-110 answer proposed sending no second re-aim at all, because it is "very often impossible". The November launch logs did not support that, so the question went back as TKT-113; the owner chose its option 1 the same day: decline only the late ones.

## What the logs show

Every launch log of 2026-11 (120 logs), second re-aims that reached a re-solve, counted by `tools/probes/late_reaim/second_reaim_window.py`:

| Time between the splice and the asked touch-down | Installed | Refused |
|---|---|---|
| under 0.20 s | 18 | 228 |
| under 0.26 s | 138 | 382 |
| all | 1,365 | 430 |

Three in four second re-solves are installed, so dropping them all would give up 1,365 re-aims to remove 430 solves. The refused ones are the late ones: the Hand is already moving on the first re-aim and has no runway left to the contact floor. By Pattern the fence removes 115 of 173 refused on turned Columns, 52 of 69 on high-low Columns and 50 of 142 on Columns.

The first cut of this count, quoted in TKT-113 (23 installed and 237 refused under 0.20 s), ignored the ask's own time shift and the first re-aim's. The probe applies both, as the executor does; its numbers are the ones above. The totals did not change. TKT-113's per-Pattern split named the Pattern from fewer log lines than the probe does and left 353 asks without a name, so its rows differ from the probe's; the totals agree.

## Discussion

- **Why not drop every second re-aim.** They are mostly installed, and the Sitting of 2026-11-27 showed an installed second re-aim takes back about 22 % of the first one's noise. On Columns in November, Catches with two re-aims missed 5 of 1,907 and those with one missed 14 of 2,265: small counts, not a controlled comparison, but no sign the second is worthless.
- **Why 0.20 s and not 0.26 s.** At 0.26 s the fence removes 382 refused solves but gives up 138 installed re-aims (10 %). At 0.20 s it gives up 18 (1.3 %). The owner chose 0.20 s.
- **What it changes in flight.** A refused second re-aim leaves the Hand on the first; so does the decline. The only flown difference is the 18 in 246 that would have installed. What is saved is a 40 to 130 ms solve that could only refuse, on the worker, 0.3 to 0.4 s before a Catch. That solve's CPU was never measured on its own.
- **Not terminal.** The decline spends no cap count and keeps the catch live, like PINNED-BUDGET. Time only shrinks, so a later ask for the same Catch is declined again without a second log line.
- **Scope.** First re-aims keep CONTACT-WINDOW (0.125 s) and MIN_WINDOW. The BUMP route (Columns, I-CATCH-5) has its own freeze and never reaches this fence.

## Fix

`executor.RESEND_SECOND_MIN_WINDOW_S = 0.20` and one branch in `SkillExecutor._resend_live_catch`, after CONTACT-WINDOW: with one re-aim already installed for the Catch and less than the window between `t_s` (`_resend_splice_instant`) and the asked touch-down, return `RESEND-SKIPPED SECOND-WINDOW` without calling the installer. Invariant I-CATCH-9 in `motion/skills/INVARIANTS.md`.

Three older tests asked for a second re-aim 0.13 to 0.18 s before the touch-down to exercise other things (the refused branch, the direction suffix, the cap); they now use a 0.6 s catch window so their second ask is clear of the fence.

## Verification

- 2026-11-29, `python -m pytest tests/motion/test_skills_executor.py -q -p no:cacheprovider`: 333 passed. The four new tests fail 2 of 4 with the constant set to 0.0 (the decline test and the value pin), as they should.
- 2026-11-29, `python tools/probes/late_reaim/second_reaim_window.py`: 120 logs, 1,795 second re-solves, 1,365 installed and 430 refused; under the fence 18 and 228. With `--threshold 0.26`: 138 and 382.
- 2026-11-29, `flock /tmp/jugglebot-tests.lock ./run_tests.sh` (scratch worktree, load average 19 to 23): parallel 11,852 passed, 1 failed, 51 skipped, 2 xfailed in 2054 s; serial 9 passed in 35 s. The one failure is `tests/teensy_link/test_stream_forwarder.py::test_newest_only_drain_counts_drop` (two frames forwarded where the test wants one after a SIGSTOP and a 0.1 s sleep). This change does not touch `teensy_link/`; `python -m pytest tests/teensy_link/test_stream_forwarder.py -q -p no:cacheprovider` then passed 17 of 17 five times in a row. Read as a timing flake under load, filed as its own Bug.
- One audit pass (`audit-reporter`, read-only) on the diff: no behaviour finding; its wording findings are applied.

Not verified: the fence on the robot. The sim gate flies an ideal tracker and asks for no re-aim (`python sim/skills_gate.py --pattern columns_turned --angle-deg 90 --catch-aim-source tracker --planner-mode pose --seeds 0 --n-throws 20`, 2026-11-29: PASS, 20 of 20 caught, no RESEND line), so the evidence is the unit tests and the log replay. BUG-75 carries the Sitting section.
