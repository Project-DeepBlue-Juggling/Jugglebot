---
title: "The human_exchange joined Dwell default is 0.45 s (was 0.70 s): one literal, ExchangeConfig.joined_dwell_s; the skill node, nominate walk and gate all derive from it, and the nominate walk reads 9 of 9 cells OK with the gap sweep"
type: feature
date: 2026-12-15
status: complete
phase: "Offline after the Sitting of 2026-12-14"
related_plan: human-partner-juggling.md
related_issues: [FEAT-85]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - tests/ros/test_skill_node_joined_exchange.py
  - tests/motion/test_joined_exchange.py
---

# Joined Dwell default 0.45 s

## Summary

Owner decision 2026-12-15 (FEAT-85): `ExchangeConfig.joined_dwell_s` goes from 0.70 to 0.45. Evidence, `logbook/2026-12-14-sitting-debrief.md`: at the Sitting of 2026-12-14 Dwell 0.45 flew 7 of 10 joined lobs caught and thrown, 0.40 flew 8 of 9, no Fault; 0.35 fell back on margin 4 of 10 times. The offline study of 2026-12-13 found 0.45 plans in all 9 rehearsal cells at Level with the same margin as 0.70. No limit, margin, floor or fence changed; `joined_rest_tail_s` stays 0.40.

The default lives in one place, `exchange.py` `ExchangeConfig.joined_dwell_s`. `skill_node.py` declares `human_exchange_joined_dwell_s` from `_HX_CFG.joined_dwell_s`; `nominate.walk_joined_exchange`, `human_catch.py` and the gate read `hx.joined_dwell_s`. Nothing restates the literal, so there is nothing to drift. Tests that read the default now derive it from `ExchangeConfig()`; tests that pass an explicit dwell (0.70 or a parametrized list) are untouched.

What follows from Dwell (all derived from `t_rel = t_land + dwell`, none holds 0.70): the release time, the OWN_THROW window (`own_throw_window_end_s` from `t_release_abs_s`), the Catch verdict window and the scoring window (`hx.t_score`, `hx.t_end`, `t_rel + flight + 0.05`). Each moves 0.25 s earlier per lob; the 0.40 s tail and every guard are unchanged. A joined lob now releases 0.45 s after touch-down, so the Catch-to-Throw-back interval shortens by 0.25 s.

Left on purpose: logbook entries, closed Items, past Sitting sheets and results (map/sheets) that say 0.70, the plan's 2026-12-12 DECIDED line (history), and the Items FEAT-85 / joined-exchange Sitting text.

## Verification

- 2026-12-15, nominate walk at the default (`node._svc_nominate('human_exchange,joined=1')`, test node of tests/ros/test_skill_node_joined_exchange.py): 9 of 9 `OK joined` cells, each "Dwell 0.45 s", sweep 0.025-0.125 s 5 of 5 OK, worst margin 0.342 (right 100); at `dwell_s=0.70` also 9 of 9 OK.
- 2026-12-15, scoped run over the 48 test files found by `grep -rlE "joined_dwell|human_exchange|joined_exchange|nominate|walk_joined" tests` (hardware/ excluded), `flock /tmp/jugglebot-tests.lock pytest <files> -q -n 3 --dist loadfile`: 1954 passed, 1 failed in 393 s. The failure, `test_joined_exchange.py::test_the_joined_claim_freezes_a_point_that_holds_this_lobs_origin`, hard-coded the 0.70 default; it now derives it from `ExchangeConfig()`. Its re-run was still queued behind the full gate when this entry was written, so that one test is not re-verified here.

- 2026-12-15, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q` on `0c4a01fc` (covers the re-run above): RESULT PASS, parallel 1191 s rc=0, serial 84 s rc=0, total 1275 s. The commit was amended while the gate was in its pre-build step, before test collection.
