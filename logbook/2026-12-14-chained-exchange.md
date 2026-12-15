---
title: "Chained exchange (FEAT-87): the robot claims the owner's next lob while holding the previous Ball and splices C's Catch after B's release (one writer, B set aside); lead rule re-derived 2026-12-15: plan 0.075 s before B's release, Delta 0.59-1.10 s; unflown, default off"
type: feature
date: 2026-12-14
status: complete
phase: "Offline after the Sitting of 2026-12-14"
related_plan: human-partner-juggling.md
related_issues: [FEAT-87]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/juggle_request.py
  - tests/motion/test_chained_exchange.py
  - tests/motion/test_chained_walk.py
  - tests/motion/test_skills_executor_human_catch.py
  - tests/ros/test_skill_node_chained_exchange.py
  - tests/ros/test_skill_node_joined_exchange.py
---

# Chained exchange

## Summary

With one hand, the owner juggles three Balls with the robot: B is in the Cup, the owner has already thrown the next lob C, and the robot should catch C without first waiting for B's Throw back to finish. Today a lob seen while B's joined Segment streams is BUSY forever. The chained exchange claims C while B streams, plans C's plain Catch so that it splices onto B's record after B's release, then upgrades it to C's joined Segment. Three units, commits on branch `offline/3b2h-chained-catch` (not pushed, not on main):

- **Unit 1 (1228f166): policy, plan instant, lateral offsets** (its lead table was replaced on 2026-12-15, see "2026-12-15 lead rule re-derived"). `ExchangeConfig.chained` (switch `human_exchange_chained`, default off) and the chain parameters. `HumanCatchPolicy` takes a lob in phase JOINED, computes Delta = touch-down of C minus B's scheduled release, and decides: Delta under 0.45 s declines `EXCHANGE_CHAIN_TOO_EARLY`; over 0.60 s the lob is held and planned as an ordinary lob once WAITING; in band it waits for the plan instant given by a lead table (Delta 0.45 to 0.525 s: plan at lead 0.635 s; 0.525 to 0.60 s: 0.675 s; the 40 Hz poll claims in the 0.025 s below that). Missed instant: `EXCHANGE_CHAIN_MISSED_INSTANT`; no CAUGHT evidence for B: `EXCHANGE_CHAIN_NOT_OPEN`. C's verdict window opens at B's release + 0.10 s (I-CATCH-10). `release_lateral_mm` / `aim_lateral_mm` move B's and C's release and aim across the bearing from the wait Site to the stand (zero = today bit for bit).
- **Unit 2 (cf48a44b): the executor hand-off.** B's joined executor stays live until its verdict at B's release + 0.15 s, which is after C's plan instant (0.06 to 0.185 s before B's release). The node now sets B's executor aside as a verdict-only observer and installs C's through a new single writer (I-EXCH-5, below).
- **Unit 3 (this entry): the walk and the lines.** `nominate.walk_chained_exchange`, reachable as `skills/nominate` with `human_exchange,joined=1,chained=1`; the goal start line `HUMAN-EXCHANGE-CHAINED`; chained counts in the goal result; the order-dependent node test fixed.

## Discussion

**The owner's design was withdrawn: "hold the Ball until the next lob is seen, then throw it and catch the next".** It is infeasible at today's lob heights (study `3b2h-study.md` section 1.3, planner output). The first usable Fit comes 0.676 s before the Catch (median; 0.569 to 0.865 s over 93 lobs). From a Level rest the ordinary THROW cannot carry 550 mm at any window from 0.25 to 0.50 s, and needs 0.40 s of window to carry 300 mm. The trigger to the release is the tick look-ahead 0.05 + the fresh THROW lead 0.325 + the window: 0.775 s for a 300 mm carry, at least 0.78 s, against a first-Fit lead of 0.68 s, before the release-to-Catch move. The design that works keeps today's joined Segment as the unit of work and adds one capability: plan C while B streams.

**The chain could not fire until the executor hand-off existed.** Unit 1's policy was ready, but `_hc_service` runs only while no executor is live, and B's executor stays live until B's release + 0.15 s. C's plan instant is before B's release, so every in-band C would have been declined `MISSED_INSTANT`. Unit 2 exists for that. Rejected: one executor accepting a second Catch while owing B's verdict. The 9200-line executor, the policy callbacks, the log lines and the Learner rows all assume one Skill per lob, and the change would have touched the executor's dispatch and evidence core for a mode that is off by default.

**Ownership rule: one writer.** The stream is written only through `SkillExecutor.installer`; the node's `_installer` is the only path to `trajectory/install_segment`. At the set-aside, B's executor's installer is replaced by `_SetAsideInstaller`, which never reaches the node: it returns `SET_ASIDE`, counts the call and logs an ERROR. C's executor is `self._executor` and the single writer. B's aside is ticked only for its Catch evidence and is never `_executor`, so the stop paths and the upgrade service cannot reach it. B's verdict is booked exactly once, by the aside's retire; a C that moves nothing is unwound (`chain_unwind`, the exact inverse of the claim's bookkeeping) and B's release stays the pending event on the stop paths (`_pending_event_next_mono`). An Attempt-ending code that B's aside raises is propagated through C's executor. I-EXCH-5 states this in `INVARIANTS.md`.

**Continuity at the splice.** C's plain Catch goes through the ordinary installer and `trajectory_node` splices it onto the streaming record at the first Knot at or after install + 0.225 s, keeping every Knot up to it bit for bit. B's release is always in the kept head (the claim needs lead at most L*, so the splice lands at least 0.04 s after B's release), and I-PLAN-11's protected block is the planner's own refusal.

**Why `own_throw_window` must be off.** C's first event comes 0.2 to 0.4 s before B's release; with the BACKSTOP window on it sits inside B's window and would be declined `OWN_THROW`. I-HX-OWN-1 already says the cascade runs on identity alone. Chained mode refuses to start with the window on (at `ExchangeConfig` construction, at goal accept and by `skills/nominate`). Alternative not taken: keep the window and exempt PERSON origins while a chain is open, which narrows a backstop.

**The lead table is the band's upper edge, not the study's values.** The claim fires at the first 40 Hz poll at or under L*, so the planned lead lies in (L* - 25 ms, L*]. With the study's 0.62 s it is 0.595 to 0.62 s, and the probe found 0.59 s refused `UPGRADE-LEAD` (C's upgrade lead = L - 0.05 - 0.115 = 0.425 s, under the 0.43 s re-aim floor). Hence 0.635 / 0.675 s and a slack of 0.025 s. The walk plans both ends of the window and keeps the worse.

**Owner decisions taken as defaults** (with their numbers, each changeable): Delta min 0.45 s and max 0.60 s (the largest the study computed); no chain on a Ball without CAUGHT evidence for B, including after an empty stroke (physically the same Segment, declined); lateral release offset bounded +-60 mm (the existing absolute release box still clips it, so from W at (-50, 0) the release can move only 10 mm toward -x) and aim offset +-550 mm, with + meaning left of the bearing; `own_throw_window` off; a later lob D may still chain onto B after a refused C.

## The walk (unit 3)

`walk_chained_exchange(hx, wait_xy, limits, geom, cfg)` follows the robot's real sequence of solves as `skill_node` runs it: B's plain Catch (lead 0.62 s) from a Level rest at W, B's joined upgrade (Dwell `hx.joined_dwell_s`, the launch release shape, the live Sitting limits exactly as the joined walk loads them), C's plain Catch compiled at the plan instant with its window open at B's release + 0.10 s and spliced after B's release on B's record, C's joined upgrade one solve later, then `exchange.joined_refusals` over C's release. Every solve is charged the latency through `install_segment(t_install_s=ask + latency)`; the latency is swept over 0.08, 0.115 and 0.15 s (min, p50 and p90 of the 65 upgrade lines of 2026-12-14; the max was 0.176). Grid: C's Catch cell W and 60 / 120 mm toward, away from, left and right of the Partner bearing (9 cells) x Delta 0.45, 0.50, 0.55, 0.60 x 3 latencies x 2 lead ends = 216 chains. If B itself is refused at a latency, that is reported once as `B at W (every cell)` and C is still planned behind a B planned at the largest earlier latency, labelled in the message (never silently dropped).

Reply: `chained OK N of M cells; worst margin X at <cell>, Delta D s, latency L s (grid ...)`, then every refused cell (cell, Delta, latency, plan lead, code, margin). The full grid is what the service runs: 109 verdicts took 12 to 20 s here on a mostly idle box (16.8 s the last time), under the 60 s that would have forced a reduced grid. The reply is cached per config. The refusals never gate the goal accept; the walk is not part of `nominate()`.

Result of the real planner, 2026-12-14, Partner point (448, 440, 1100) mm, W (-50, 0), Dwell 0.70 s (the default; the table at Dwell 0.45 s differs by under 0.02 in margin and has the same refusals). Margin of C's joined upgrade, X = refused. Columns: Delta 0.45 / 0.50 / 0.55 / 0.60 s.

```
 latency 0.080 
  W           0.474 | 0.347 | 0.474 | 0.348
  toward 60   0.533 | 0.341 | 0.464 | 0.362
  away 60     0.435 | 0.340 | 0.435 | 0.334
  left 60     0.473 | 0.358 | 0.473 | 0.371
  right 60    0.460 | 0.328 | 0.458 | 0.334
  toward 120  0.318 | 0.265 | 0.318 | 0.318
  away 120    0.378 | 0.378 | 0.378 | 0.281
  left 120    0.365 | 0.257 | 0.400 | 0.369
  right 120   0.265 | 0.265 | 0.265 | 0.265
 latency 0.115 
  W           0.474 | 0.124 | 0.258 | 0.164
  toward 60   0.533 | 0.091 | 0.161 | 0.087
  away 60     0.435 | 0.118 | 0.247 | 0.162
  left 60     0.473 | 0.128 | 0.260 | 0.179
  right 60    0.460 | 0.096 | 0.251 | 0.159
  toward 120  0.318 | 0.009 | 0.121 | 0.023
  away 120    0.378 | 0.173 | 0.210 | 0.120
  left 120    0.352 | 0.032 | 0.232 | 0.155
  right 120   0.265 | 0.042 | 0.202 | 0.107
 latency 0.150 (C solves; B planned at 0.115 when latency is 0.150)
  W           X:J_PLAN | X:J_PLAN | 0.217 | 0.140
  toward 60   X:J_PLAN | X:J_PLAN | 0.079 | 0.026
  away 60     X:J_PLAN | X:J_PLAN | 0.229 | 0.165
  left 60     X:J_PLAN | X:J_PLAN | 0.192 | 0.132
  right 60    X:J_PLAN | X:J_PLAN | 0.214 | 0.146
  toward 120  X:J_PLAN | X:J_PLAN | 0.027 | X:J_MARGIN -0.046
  away 120    X:J_PLAN | X:J_PLAN | 0.210 | 0.135
  left 120    X:J_PLAN | X:J_PLAN | 0.151 | 0.094
  right 120   X:J_PLAN | X:J_PLAN | 0.168 | 0.105
```

**`chained OK 89 of 109 cells; worst margin 0.009 at toward 120, Delta 0.50 s, latency 0.115 s`** (Dwell 0.70 s; at Dwell 0.45 s: 89 of 109, worst 0.006, same cell). Read straight, without tuning any limit, margin, floor or fence:

- **All 72 cells at latency 0.080 and 0.115 plan.** This includes every off-centre cell, the first real-planner check of them. The margins are thin at 120 mm: at latency 0.115, `toward 120` at Delta 0.50 s is 0.009 and at Delta 0.60 s 0.023 (0.006 / 0.018 at Dwell 0.45 s); `left 120` at 0.50 s is 0.032. A real solve a few milliseconds slower than the walk's would refuse these. Delta 0.50 s is the weakest column at 0.115 s, Delta 0.45 s the strongest (0.265 to 0.533).
- **At latency 0.150 s, 20 verdicts are refused.** B's own plain Catch is refused `ORIGIN_TOO_LATE` at lead 0.62 s with a 0.150 s solve (this is a property of the joined Throw alone, not of the chain: the joined walk's own latency is 0.125 s). With B planned at 0.115 s instead: every Delta 0.45 and 0.50 s cell is refused `EXCHANGE_JOINED_PLAN` (C's upgrade lead 0.410 s under the 0.430 s floor), and `toward 120` at Delta 0.60 s is refused `EXCHANGE_JOINED_MARGIN` -0.046 (-0.049 at Dwell 0.45 s). Delta 0.55 and 0.60 s hold at 0.150 s except that one cell. A plain solve at or above about 0.150 s (today's p90) therefore breaks the chain in the Delta 0.45 to 0.525 s band, and the walk does not say how often that happens beyond the 65-line latency spread (C then takes the plain Catch and the stand-still Throw back; nothing unsafe moves).

**Walk after the audit pass (2026-12-15): the grid now has Delta 0.52 and 0.53 s, and the summary line is `chained OK 101 of 162 cells; worst margin 0.009 at toward 120, Delta 0.50 s, latency 0.115 s; B itself refused at 1 latency(ies)`** (Dwell 0.70 s, 30.3 s wall; Dwell 0.45 s: `101 of 162`, worst 0.006 at the same cell, 23.2 s). The 162 is the 9 cells x 6 Deltas x 3 latencies; the B-refusal row (B's own plain Catch, `ORIGIN_TOO_LATE` at latency 0.150 s) is no longer counted as a cell (the old line said 109 for a 108-cell grid). The two new Deltas straddle the lead table's switch at 0.525 s and **the old four-Delta grid missed that both sides of it refuse**, nothing tuned, nothing moved by a refusal:

- **Delta 0.53 s (L* 0.675 s) is refused in every cell at every latency**: `C_PLAIN_HAND_LIMIT_C2` at latency 0.080 s and 0.115 s (8 of 9 cells each; only `away 120` plans) and `C_PLAIN_SPLICE_TOO_LATE` at 0.150 s (9 of 9). The plain Catch planned at lead 0.675 s is infeasible for the Hand just above the switch, yet Delta 0.55 and 0.60 s at the same L* plan. So the band [0.525, 0.60] is not uniformly plannable: the table's upper band edge works at 0.55 and 0.60 but not at 0.53.
- **Delta 0.52 s (L* 0.635 s) at latency 0.115 s** is refused in 8 of 9 cells (`EXCHANGE_JOINED_MARGIN` -0.005 to -0.109 in seven, `EXCHANGE_JOINED_PLAN` with `LIMIT_JERK` 205320 mm/s^3 at `toward 120`); at 0.150 s refused in 9 of 9. Delta 0.45 and 0.50 s unchanged from the table above (refused at latency 0.150 s in every cell, 18 cells; `toward 120` at Delta 0.60 s and 0.150 s `EXCHANGE_JOINED_MARGIN` -0.046).
- Refusals by (Delta, latency, code): 0.45/0.150 PLAN 9; 0.50/0.150 PLAN 9; 0.52/0.115 MARGIN 7 + PLAN 1; 0.52/0.150 MARGIN 2 + PLAN 7; 0.53/0.080 C_PLAIN_HAND_LIMIT_C2 8; 0.53/0.115 C_PLAIN_HAND_LIMIT_C2 8; 0.53/0.150 C_PLAIN_SPLICE_TOO_LATE 9; 0.60/0.150 MARGIN 1 (61 refused cells plus B's row = the 62 REFUSED lines of the reply; the full lines are in `deb9/fx_walk_0.70.txt` and `fx_walk_0.45.txt` beside the audit). The same table at Dwell 0.45 s.
- **The lead table's switch, not the cells, is what the new Deltas indict**: L* 0.635 s below 0.525 s refuses at 0.52 s (a lead long enough for the upgrade but the margin goes negative), L* 0.675 s above refuses at 0.53 s (the plain Catch is infeasible). The window around Delta 0.52 to 0.53 s is therefore a hole in the chain (declined by the planner, C falls). This is for the owner; no table value, margin, floor or fence was touched.

**Tick quantisation of C's upgrade ask (audit finding 8a), verified, not extended.** The node asks C's plain Catch in the claim tick itself (the executor's dispatch look-ahead equals the compile look-ahead, 0.05 s) and C's upgrade in the same tick one plain solve later (`_jx_upgrade_service`); `test_the_plain_and_the_upgrade_are_asked_in_the_claim_tick` pins it. So the 40 Hz phase of both asks is the claim's lead end, (L* - 0.025, L*], which the walk already plans at both ends and keeps the worse: there is no second quantisation. A first attempt that added a 0 / 25 ms dispatch phase on top refused W at Delta 0.45 s at latency 0.115 s (UPGRADE-LEAD 0.420 s) and was removed: it double-counted. The converse is an OPEN RISK, below: the walk's executor has no dispatch look-ahead and asks the plain install 0.05 s AFTER the plan instant where the node asks it AT the plan instant, so the walk is conservative against the node by about 0.05 s of lead on both asks; correcting it would move many cells from refused to planned, so it is left for the owner (a model change is not a fix).

The walk does not model the Platform's ringing.

## Audit pass (one, 2026-12-15) and what was fixed

One `/audit` pass on `05f24582` found 8 behaviour-affecting items and no BLOCKING, none reachable with the switch off at default offsets. Fixed in the next commit (every fix behind `human_exchange_chained`, each with a test that failed before and passes after; before/after run 2026-12-15, `pytest -q -n 4` over the chained node, policy and walk files: 7 failed on the old source, 58 passed on the new):

1. **A set-aside executor held a second writer.** `_jx_set_aside` swapped only `installer`; `bumper` (and `catch_bump_enabled`) still reached `trajectory/install_segment` with `KIND_BUMP`. Both are now nulled at the set-aside, so the object holds no writer of any kind; I-EXCH-5 says so. `test_a_set_aside_executor_cannot_write` is rewritten: it now drives a direct install, the joined upgrade (B's Throw taken off so the executor gets past `UPGRADE_NO_CATCH`), the re-aim re-send and the bump route for real, asserts each is refused `SET_ASIDE` or never reaches an installer, with the mock client's call count unmoved; the dead `executor.set_aside = True` is removed.
2. **UNKNOWN origin was held instead of declined.** With `own_throw_window` forced off, an event of UNKNOWN origin (a Fit not yet descending) during JOINED was held as a lob. `_chain_is_person` now holds only a key the identity rule classifies PERSON; everything else keeps today's BUSY (I-HX-OWN-1's wording stays true: identity alone decides what the robot's own Ball is).
3. **An aside ending `MISSED_CATCH` is never stopped: the finding's premise was WRONG, and the decision is written down.** The empty-Cup-before-release end needs a PREVIOUS release of the same Ball in the same Schedule (`_previous_release`), which B's one-Skill Schedule does not have, so it cannot fire for B; B without release evidence ends `ABORTED_NO_RELEASE`, outside the allowlist, which the aside DOES propagate to C's executor. Had it fired it would be at B's release + `RELEASE_GRACE_S` (0.5 s), after B's release has gone out, so there is no pending B release to hold; the one event a stop could then cancel is C's, and `MISSED_CATCH` is a continue code. No code change; the behaviour is pinned (`test_an_aside_ending_missed_catch_stops_nothing_and_cannot_cancel_c`) and in I-EXCH-5.
4. **`_jx_aside_retire` released the aside before booking.** It now books the goal totals first and clears `_jx_aside` last (`try/finally`), so `_maybe_signal_goal_done` cannot signal in between and drop B's `human_caught`. Test: `test_the_aside_is_cleared_only_after_b_is_booked`.
5. **B's miss lost on the stand-still fallback.** `_hx_install` did `misses.append(None)` for B's unscored Throw back; it now parks it in `ctx.hx_prev` in chained mode as `_jx_installed` does. Test: `test_a_stand_still_throw_back_after_a_chain_scores_b_once`.
6. **Walk honesty.** Deltas 0.52 and 0.53 s added to the grid; the summary counts cells only (162) and names B's refusal separately; the tick quantisation was checked and found already covered (above). New numbers are in "The walk".

## 2026-12-15 lead rule re-derived

Owner decision 2026-12-15: "Re-derive the lead table". Joined Dwell derived at 0.45 s (the new default on main), checked at 0.40 and 0.70 s. No limit, margin, guard, floor or fence was changed.

**Step 1, the walk now asks as the node asks.** `skill_node` compiles C's plain Catch at the claim tick with the dispatch look-ahead (0.05 s) and its executor dispatches with the same look-ahead, so the plain install is asked IN the claim tick and the upgrade in the same tick one plain solve later (`test_the_plain_and_the_upgrade_are_asked_in_the_claim_tick`). The walk's executors had no look-ahead, so both asks were 0.05 s late. Both walk executors (B and C) now pass `dispatch_lookahead_s` and tick at the claim instant (pinned by `test_the_walk_asks_each_install_at_the_claim_instant`). With that, the plain Splice lands at the first Knot at or after claim + 0.225 s, independent of latency (latency only moves the wire-fence check), and C's upgrade sees lead L - latency.

**Step 2, the map** (real planner, W, node ask timing, B claimed at lead 0.62 s with the Knot phase of B's release moved over five 5 ms steps; scratchpad `deb9/lead/fine/H_*.jsonl`, `G_0.jsonl`). In terms of the plain Splice's Knot after B's release:

| Splice after B's release | result |
|---|---|
| up to 0.055 s | QP-infeasible, every Delta |
| 0.08 to 0.135 s | `HAND_LIMIT_C2` for every Delta >= 0.50 s (and scattered at 0.44 to 0.48) |
| 0.140 s and later | plans (margin 0.47 at the low edge), until one of the upper bounds below |
| upper bound 1 | C's upgrade lead L - latency under 0.43 s (`UPGRADE-LEAD`), and a negative upgrade margin within about 0.02 s of it |
| upper bound 2 | plain span (Splice to touch-down) under about 0.28 s: `LIMIT_JERK` |
| long Deltas | Splice 0.20 to 0.25 s with a span of 0.60 s or more: `LIMIT_JERK` (W at Delta >= 0.90; `toward 120` at 0.80); Splice 0.30 to 0.40 s plans at every Delta 0.80 to 1.20 s; from 0.405 s (B's record end) the Catch is from rest, refused `ORIGIN_TOO_LATE` at latency 0.150 s like any Catch from rest |
| latency 0.150 s | one Knot phase in five `SPLICE_TOO_LATE` (claim exactly on a Knot: zero slack against the 0.150 s wire budget), any rule |

**Why the hole existed.** The old table claimed at L 0.61 to 0.635 s for Delta 0.45 to 0.525 and 0.65 to 0.675 s above. At Delta 0.52 the late end (L 0.61) left the upgrade 0.445 s of lead at latency 0.115 s, inside the band where the margin is already negative (upper bound 1). At Delta 0.53 the early end (L 0.675) put the Splice in the 0.08 to 0.135 s `HAND_LIMIT_C2` band. At latency 0.150 s Delta 0.45 to 0.50 could not satisfy both the upgrade lead and that band. Physically the 0.08 to 0.135 s band is B's Hand coming off its post-release peak (10.2 rev at 0.08 s, deceleration 1060 to 380 rev/s^2 and falling fast) while the Platform un-tilts (8.2 to 7.1 deg); a Splice there carries the BUG-146 seam error into a Hand acceleration step the gate reads as `HAND_LIMIT_C2`. It is a planner seam artefact, not a Hand limit.

**Step 3, the rule** (`exchange.chain_plan_lead_s`, parameters on the node). **C is claimed at the first 40 Hz poll 0.075 s before B's release, whatever Delta is, so C's plain Splice lands at least 0.15 s after B's release** (`chain_splice_after_release_s` 0.15: one Knot step past the measured 0.140 s edge); **the plain Catch spans at most 0.55 s from Splice to touch-down** (`chain_max_splice_to_catch_s`; L* = 0.225 + min(Delta - 0.15, 0.55), continuous, flat at 0.775 s from Delta 0.70); **and nothing is claimed with less than 0.615 s of lead** (`chain_min_plan_lead_s` = re-aim floor 0.43 + p90 solve 0.15 + 0.035, the margin `toward 120` needed at Delta 0.575). The claim window runs from L* down to 0.615 s, so it is two ticks wide at the minimum Delta and wider above: a late tick still plans (audit finding 7 fixed). Delta band 0.59 to 1.10 s (`chain_delta_min_s`, `chain_delta_max_s`); under 0.59 `EXCHANGE_CHAIN_TOO_EARLY`, a poll with lead under 0.615 `EXCHANGE_CHAIN_MISSED_INSTANT`. The table (`chain_lead_table`, `chain_lead_slack_s`, `_hx_lead_table`) is gone: 0 references left in `ros_ws/` and `tests/`.

**Discussion.** Ruled out: (a) a two-branch rule keeping Delta 0.44 to 0.46 at a Splice of 0.11 to 0.13 s. That pocket is 0.015 to 0.025 s of Knot wide, bounded by `HAND_LIMIT_C2` below and the upgrade lead above, so one tick of phase or one late tick lands outside it. (b) Splicing later for every Delta (in B's slow tail, 0.30 to 0.40 s): it costs the upgrade lead that the short Deltas cannot spare. (c) A minimum plan lead at the p50 latency (0.58 s, Delta floor 0.555 s): C's upgrade would then be refused `UPGRADE-LEAD` whenever the solve runs at p90. That is an owner choice, below. What remains refused: Delta under 0.59 s (declined by name). At latency 0.150 s, Delta 0.94 s and above, because the late-tick Splice falls after B's record end and becomes a Catch from rest with the 0.150 s solve budget (the fence that refuses B's own plain Catch at 0.150 s). Also at latency 0.150 s, one Knot phase in five (`SPLICE_TOO_LATE`, any rule). Delta floor for a two-tick window by latency: 0.52 s at 0.080, 0.555 s at 0.115, 0.59 s at 0.150.

**Step 5, the walk** (`walk_chained_exchange`: the plan instant L* and a two-tick-late claim, the worse kept). The service grid is `CHAINED_DELTAS_S` (0.59, 0.65, 0.70, 0.80, 0.90, 1.00, 1.10; 189 cells, 725 solves, 32 to 44 s with BLAS pinned to one thread as `jugglebot_launch.py` pins it; unpinned on this loaded box it ran over 3 min). The fine grid `CHAINED_DELTAS_FINE_S` (16 Deltas, 0.01 to 0.02 s around 0.59, the 0.70 kink, the 0.955 record end and 1.10) is run by the probe below:

- Dwell 0.45 s: `chained OK 387 of 432 cells; worst margin 0.094 at toward 120, Delta 0.60 s, latency 0.150 s` (service grid: 171 of 189, worst 0.109).
- Dwell 0.40 s: `chained OK 387 of 432 cells; worst margin 0.054 at toward 120, Delta 0.59 s, latency 0.150 s` (service: 171 of 189, worst 0.054).
- Dwell 0.70 s: `chained OK 387 of 432 cells; worst margin 0.099 at toward 120, Delta 0.60 s, latency 0.150 s` (service: 171 of 189, worst 0.114).
- Refused, the same at all three Dwells: Delta 0.94, 0.96, 1.00, 1.09, 1.10 at latency 0.150 s, all 9 cells, `C_PLAIN_ORIGIN_TOO_LATE` (45), plus B's own row (`B_PLAIN_ORIGIN_TOO_LATE` at 0.150). Every Delta 0.59 to 0.90 s plans in every cell at every latency.

**Owner decisions surfaced** (numbers in the handoff): (1) the Delta floor is set by p90 latency (0.59 s); at p50 it could be 0.555 s, accepting `UPGRADE-LEAD` (C plain + the stand-still Throw back) on slow solves. (2) Getting Delta 0.45 to 0.59 back needs a design change, not a parameter. One option is to fix the BUG-146 seam class for Splices in B's post-release transient: ESTIMATE floor about 0.52 s at latency 0.150. The other is the one-solve joined Catch for C (study T2), which removes the upgrade-lead term (study floor 0.40 to 0.45 s). (3) Delta 0.955 to 1.10 s chains a Catch from rest (fenced at 0.150 s like the ordinary path). The alternative, a maximum of 0.90 s, leaves a 0.90 to 1.03 s band that neither path plans. (4) From Delta 0.775 s the plan instant is after B's release. From Delta 0.925 s it is after B's verdict, so the claim goes through the JOINED branch with B retired. That path exists (unit 1), but the node tests exercise only the pre-release claim (Delta 0.65 s).

## What is unverified

- Everything above is planner output and mock-installer node tests. The chain has never run on the robot, and no node test runs the real planner through the chained splice (`tests/motion/test_chained_exchange.py` pins W at Delta 0.45 and 0.55 only; the walk covers the grid offline).
- That B's executor never needs to install after the set-aside (its one CATCH skill is dispatched, its re-aims ended at the freeze, no survivor tail, no closing decay): if one fires, the install is refused `SET_ASIDE` and logged as an ERROR; if it then ends with that code the Attempt ends through C's executor.
- `_chained_installer` keeping both B's and C's pending release events when both lie ahead: not exercised with a real clock-ahead event (the mocks' release instants are in the past).
- A fault while only the aside is live (C refused, before B's verdict): unit-tested for the propagate-to-writer case only.
- **Open risk, left as is (loose end from unit 2).** If B's verdict window goes blind after early SEATED samples, the policy has already counted B CAUGHT at the claim (`joined_caught`, from the raw early SEATED read, BUG-205) while the node books B `JOINED_NOT_CONFIRMED` at B's final verdict. A raw SEATED sample vetoes a MISSED verdict, so B can never be booked missed after a chained claim; the two counts only differ by that one category. Not unified because the claim's count gates the next chain decision and the final record arrives after the plan instant; unifying would mean unwinding a claim after C is installed. It affects the result text only.

- **Open risks recorded by the audit (2026-12-15), no code:**
  - *B's miss scoring can pick up C's track* (finding 6): B's `preexisting` ids are taken at B's install, before C's lob exists, so when the identity rule does not classify B's Ball (UNKNOWN) `pick_flight_track` falls back to plausibility and a descending C lob near the Cup can be scored as B's Throw back. Only the `HUMAN-EXCHANGE-MISS` line and the `misses` tally are affected; nothing trains on it.
  - *(Resolved 2026-12-15, below: the claim window is two ticks wide at the minimum Delta.)* *The lead slack equals one 40 Hz tick* (finding 7, 0.025 s): one late or skipped tick makes the first poll land more than 25 ms under L* and the key is a permanent `EXCHANGE_CHAIN_MISSED_INSTANT` decline (`_on_tick` returns early when `_tick_lock` is busy; the node's measured emit-gap maximum is 47 ms). Nothing moves, but on a loaded Jetson the chain rate will fall below the walk's prediction. The band behind L* is narrow on the other side too (at L* 0.635 s and latency 0.115 s the upgrade lead is 0.445 s at the earliest claim and 0.420 s, under the 0.43 s floor, one tick later), so the slack cannot simply be widened. Nothing moved.
  - *The walk's remaining limits*: B is fixed at the wait Site (the node chains B caught anywhere); C's cells reach 120 mm (the node chains any lob inside the 400 mm association radius); the grid is at phase 0 of the Knot grid; the Platform's ringing after a release is not modelled; the existing joined walk (`walk_joined_exchange`) ignores `release_lateral_mm` / `aim_lateral_mm`, so with nonzero lateral knobs the joined rehearsal disagrees with the node; and the walk asks C's plain install 0.05 s after the plan instant where the node asks it at the plan instant (conservative by about 0.05 s of lead, see above).
  - *The lateral knobs act with the chain off*: `release_lateral_mm` and `aim_lateral_mm` move the joined Throw whether or not `human_exchange_chained` is on (default 0 = today bit for bit); only the chain is behind the switch.
  - *(Resolved 2026-12-15, below: Delta under 0.59 s is declined by name; every Delta 0.59 to 0.90 s plans in all 9 cells.)* *The holes at Delta 0.52 and 0.53 s* in the lead table (walk, above): a lob there is claimed and then refused by the planner, nothing moves, C falls.

## First-flight risks

- **The Platform still rings after a release.** (Since 2026-12-15 C's plain Splice lands at least 0.15 s after B's release.) It is quiet about 0.67 s after B's release, and C's Catch starts 0.06 to 0.16 s after it (C touches down at least 0.45 s after). The first Catch of a chain is on a moving Platform.
- **A fixed pillar on the Platform's -y side strikes Balls arriving from that side (BUG-229): land lobs on the +y side.** The lateral offsets exist to separate the Throw back and the incoming lob (16 to 22 mm closest approach for a coplanar pair, study section 2); choose the side with the owner.
- **Leg 0 SPINOUT (BUG-174)**, the encoder that slips on its shaft, and the doubled Hand-stroke rate of a chained pair.
- First flight of two executors alive at once: the tick cost doubles for about 0.3 s per pair (one extra `tick` with a `_seat_window` scan of the 100 Hz history). Watch tick lateness.
- A Stop in the 0.06 to 0.19 s between C's plain install and B's release: the stop REST cannot precede B's release, so the legacy `trajectory/hold` fallback decides, and C's Catch is also cut. Dress-rehearse it if possible.
- Expect `HUMAN-EXCHANGE-CHAIN-REFUSED` at the 120 mm cells and at Delta 0.45 to 0.50 s when solves run slow: B's tail finishes at W, WAITING empty, C falls.

## Fix (unit 3)

- `nominate.py`: `walk_chained_exchange`, `ChainedVerdict`, `chained_summary`, `chained_reply_lines` (cached), constants `CHAINED_RADII_MM`, `CHAINED_DELTAS_S`, `CHAINED_LATENCIES_S`.
- `juggle_request.py`: `chained` in `NOMINATE_EXTRA_FIELDS`. `skill_node.py`: `_svc_nominate` refuses `chained=1` for any other pattern and for a config the policy would refuse (joined off, window on), then appends the walk; `_chain_goal_line` (`HUMAN-EXCHANGE-CHAINED`: Delta band, lead table, slack, lateral offsets, the three decline codes); the result text adds `; chained: N Catches planned behind the previous Ball, D declined (codes), R refused by the planner with nothing moved (codes)` in chained mode only; `_jx_chain_unwind` tallies the refused chains by code.
- `tests/ros/test_skill_node_joined_exchange.py::test_an_error_in_the_upgrade_leaves_the_plain_catch_streaming` made order-independent: the goal-accept nomination is cached per process (`nominate._CACHE`), so the class-wide patch of `upgrade_live_catch` was reached by the walk only when the test was first in its process for that config. The test now clears the cache and patches after the accept. Product behaviour is unchanged.
- `tests/motion/test_skills_executor_human_catch.py::test_only_compile_human_catch_sets_the_window_start_in_source`: the structural pin on `catch_open_abs_s=` allows `nominate.py` exactly once (the argument of `compile_human_catch`, as the node passes it); every other file still counts zero.

## Verification

- 2026-12-14, `python /tmp/claude-1000/s/488690367557/scratchpad/deb9/run_walk.py 0.70` (full grid, worktree, venv): 16.8 s; `chained OK 89 of 109 cells; worst margin 0.009 at toward 120, Delta 0.50 s, latency 0.115 s` (Dwell 0.45 s: 89 of 109, worst 0.006).
- 2026-12-14, `python -m pytest -q tests/motion/test_chained_walk.py tests/ros/test_skill_node_chained_exchange.py -p no:randomly`: 20 passed in 13.84 s.
- 2026-12-14, `python -m pytest -q tests/ros/test_skill_node_joined_exchange.py::test_an_error_in_the_upgrade_leaves_the_plain_catch_streaming -p no:randomly`, five times: 5 of 5 passed (3.8 s each); the whole file three times under `-p no:randomly`: 20 passed ×3; under `-n 4` three times: 20 passed ×3.
- 2026-12-14, `flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4` over the chained, joined, human_catch, human_exchange, executor_human_catch, nominate files (14 files): 609 passed, 1 failed (the structural pin above, then fixed: 23 passed, `tests/motion/test_skills_executor_human_catch.py`).
- Units 1 and 2 verification: see the commits' messages (476 scoped passed; `-m "not nightly" tests/ros/` 5274 passed, 2 skipped, 2026-12-14).
- 2026-12-15, `flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4 tests/ros/test_skill_node_chained_exchange.py tests/motion/test_chained_exchange.py tests/motion/test_chained_walk.py` (worktree, venv): 58 passed in 13.85 s after the audit fixes; the same command on the pre-fix source of `skill_node.py`, `human_catch.py`, `nominate.py` (tests kept): 7 failed, 51 passed.
- 2026-12-15, `python /tmp/claude-1000/s/488690367557/scratchpad/deb9/run_walk.py 0.70` and `... 0.45`: `chained OK 101 of 162 cells; worst margin 0.009 ...` (30.3 s) and `... worst margin 0.006 ...` (23.2 s).
- (Before the lead rule.) 2026-12-15, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q` on `04133f37` (the tip before this line was filled in; logbook-only edit after it): RESULT PASS, parallel 1069 s rc=0, serial 88 s rc=0, total 1157 s. The pre-audit tip `05f24582` also passed on 2026-12-14 (1153 s).
- 2026-12-15 (lead rule), `OMP_NUM_THREADS=1 python deb9/lead/walk_full.py <dwell> fine` (fine grid, worktree, venv): Dwell 0.45 / 0.40 / 0.70 s: 387 of 432 cells each, 103 to 118 s each (three in parallel); `deb9/lead/svc.py <dwell>` (service grid, `chained_reply_lines`): 171 of 189 cells each, 33 / 32 / 44 s.
- 2026-12-15 10:44 (lead rule), `OMP_NUM_THREADS=1 flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4` over the chained node/policy/walk files, the joined, human_catch, human_exchange and nominate files, the executor and INVARIANTS readers and the logbook tests (20 files, list in the commit): **1004 passed in 49.11 s**.
- FULL GATE (after the lead rule): 2026-12-15, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q` on `1403306c` (the lead rule `df20bcc2` merged with main, which carries the 0.45 s Dwell default): RESULT PASS, parallel 1120 s rc=0, serial 72 s rc=0, total 1192 s.

## 2026-12-15 seam fix: chain floor 0.515 s

The 0.59 s Delta floor and the 0.15 s Splice offset stated above (lead rule, Step 3, the walks, the owner decisions) are **superseded**; the text is left as written. The HAND_LIMIT_C2 refusals of Splices 0.08-0.135 s after B's release that set them were a seam artefact (BUG-223's root cause, I-PLAN-20), see `logbook/2026-12-15-post-release-splice-seam.md`. Now: `chain_splice_after_release_s` 0.075, `chain_delta_min_s` 0.515 (0.445 / 0.48 / 0.515 s at latency 0.08 / 0.115 / 0.150 s), `chain_min_plan_lead_s` 0.615 kept; the plan instant is 0.150 s before B's release; the kink where the plain Catch's span cap takes over is Delta 0.625 s; the service grid is 216 verdicts. Unflown.
