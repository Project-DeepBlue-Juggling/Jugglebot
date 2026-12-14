---
title: "Chained exchange (FEAT-87): the robot claims the owner's next lob while it still holds the previous Ball, splices C's Catch after B's release (one writer, B's executor set aside as a verdict-only observer), and a real-planner walk over 108 cells reports every refusal; unflown, behind human_exchange_chained (default off)"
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

- **Unit 1 (1228f166): policy, plan instant, lateral offsets.** `ExchangeConfig.chained` (switch `human_exchange_chained`, default off) and the chain parameters. `HumanCatchPolicy` takes a lob in phase JOINED, computes Delta = touch-down of C minus B's scheduled release, and decides: Delta under 0.45 s declines `EXCHANGE_CHAIN_TOO_EARLY`; over 0.60 s the lob is held and planned as an ordinary lob once WAITING; in band it waits for the plan instant given by a lead table (Delta 0.45 to 0.525 s: plan at lead 0.635 s; 0.525 to 0.60 s: 0.675 s; the 40 Hz poll claims in the 0.025 s below that). Missed instant: `EXCHANGE_CHAIN_MISSED_INSTANT`; no CAUGHT evidence for B: `EXCHANGE_CHAIN_NOT_OPEN`. C's verdict window opens at B's release + 0.10 s (I-CATCH-10). `release_lateral_mm` / `aim_lateral_mm` move B's and C's release and aim across the bearing from the wait Site to the stand (zero = today bit for bit).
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

Nothing in the walk models a real tick-phase on the robot (the same phase-0 simplification as the joined walk) or the Platform's ringing.

## What is unverified

- Everything above is planner output and mock-installer node tests. The chain has never run on the robot, and no node test runs the real planner through the chained splice (`tests/motion/test_chained_exchange.py` pins W at Delta 0.45 and 0.55 only; the walk covers the grid offline).
- That B's executor never needs to install after the set-aside (its one CATCH skill is dispatched, its re-aims ended at the freeze, no survivor tail, no closing decay): if one fires, the install is refused `SET_ASIDE` and logged as an ERROR; if it then ends with that code the Attempt ends through C's executor.
- `_chained_installer` keeping both B's and C's pending release events when both lie ahead: not exercised with a real clock-ahead event (the mocks' release instants are in the past).
- A fault while only the aside is live (C refused, before B's verdict): unit-tested for the propagate-to-writer case only.
- **Open risk, left as is (loose end from unit 2).** If B's verdict window goes blind after early SEATED samples, the policy has already counted B CAUGHT at the claim (`joined_caught`, from the raw early SEATED read, BUG-205) while the node books B `JOINED_NOT_CONFIRMED` at B's final verdict. A raw SEATED sample vetoes a MISSED verdict, so B can never be booked missed after a chained claim; the two counts only differ by that one category. Not unified because the claim's count gates the next chain decision and the final record arrives after the plan instant; unifying would mean unwinding a claim after C is installed. It affects the result text only.

## First-flight risks

- **The Platform still rings after a release.** It is quiet about 0.67 s after B's release, and C's Catch starts 0.06 to 0.16 s after it (C touches down at least 0.45 s after). The first Catch of a chain is on a moving Platform.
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
- FULL GATE: <to be filled by the orchestrator>
