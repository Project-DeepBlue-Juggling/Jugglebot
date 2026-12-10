---
title: "The Hop branch lands on main with BUG-205 and the owner's human Catch defaults (learned Landing correction ON, re-aim floor 0.43 s); --full gate PASS"
type: change
date: 2026-12-10
status: complete
phase: "Landing"
related_plan: human-partner-juggling.md
related_issues: [BUG-184, BUG-186, BUG-198, BUG-176, BUG-188, FEAT-74, BUG-201, BUG-197, BUG-187, BUG-205]
files_changed:
  - logbook/2026-12-10-hop-branch-lands.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
---

# The Hop branch lands on main

**What.** `offline/hc-land-2026-12-10` was fast-forwarded onto `main`. It carries three pieces of work.

**The Hop branch, `offline/fixes-2026-12-07-hop` at `73e867fc`.** It is built on `offline/fixes-2026-12-06-int` and holds:
- the emitter step backstop (BUG-184);
- the Hop learning its offset (BUG-186);
- the Hop's outward bias and its Site-measured Catch authority (BUG-198);
- the TILT_PIN frame identity and re-seat (BUG-176);
- the tilted-frame Cup solver (FEAT-74);
- the learned human Catch Landing correction (BUG-188);
- the fault wording (BUG-187);
- the end of a waiting goal on a Fault (BUG-197);
- the fix for the deadlock that change caused (BUG-201), with a static lock-order test.

**BUG-205.** A SEATED sample in a NOT LIVE Cup window now counts as a human Catch (`logbook/2026-12-10-human-catch-undercount.md`).

**The owner's defaults (2026-12-10).** `human_catch_learned_landing` is now true, and `human_catch_reaim_min_lead_s` is now 0.43 s (`logbook/2026-12-10-human-catch-defaults.md`). INVARIANTS.md I-LEARN-3 was amended to match.

**Why it went in by hand.** `tools/sitting_merge.sh` lands only `night-shift/<date>-<ID>` branches. This branch was landed by the owner's instruction of 2026-12-10, after its Items passed at the Sittings of 2026-12-07 and 2026-12-09.

**Flown and passed:** BUG-184, BUG-186, BUG-198, BUG-176, BUG-188, FEAT-74 and BUG-201. All are closed.

**Landed unflown:**
- BUG-197: no Fault has happened during a waiting goal.
- BUG-187: no Hand jam recovery or wild release has happened.

Both stay open, and their Sitting sections now fly `main`.

**What changes on the robot.**
- **`hop_outward_bias_mm` is 15 by default.** This is not specific to human Catches: it applies to every fed two-ball Columns and rotating Columns goal. The Hop's Throw lands 15 mm outward of its Site, and the outward Catch authority is measured from the Site. The bias is bounded to 0-30 mm, is zero for high-low and unequal Apexes, and passed on hardware on 2026-12-09.
- **The learned correction moves every human Catch aim.** Once the rows file has enough Throws, the aim moves by up to the 60 mm cap.
- **A corrupt or unreadable rows file now refuses the goal before anything moves.** Before, it only warned, because the correction was off. The file is `temp/runtime/learn/<plant_id>/human_catch_v1.csv`. A refusal is fail-closed, and it is pinned by `test_learned_landing_a_bad_file_refuses_the_goal`.
- **Re-aims are accepted down to 0.43 s of lead.** Those moves are harder, and the Feasibility gate still refuses any that are infeasible.
- **Rebuild needed.** `jugglebot_interfaces` gained `HumanThrowTruth.msg`, so build both packages.

**Audit.** One `audit-reporter` pass covered the commits after the integration branch's own audit (`a81949f8`): 0 behaviour findings open. The narrative findings are recorded in the session scratchpad. One of them, a stale comment on `human_caught` in executor.py, is fixed with IDEA-34's branch.

**Verification.** `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q` on the tip `d86f417f`, run 2026-12-10: **RESULT: PASS** (parallel phase 1159 s with rc=0, serial phase 91 s with rc=0, 1250 s in total). This commit changes only `map/`, `docs/` and `logbook/`. Its readers, `pytest tests/sim -k "mapkit or sitting or map_items or logbook"`, are cited in the commit message.
