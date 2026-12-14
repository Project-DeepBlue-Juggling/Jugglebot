---
title: "The splice rule refusing Knots 1..2 now applies only to a plan that follows a release (CycleMeta.follows_release, from the seed, default True), ending the 10 of 40 joined upgrades refused at Knot 2 of a plain Catch from rest; the nominate walk sweeps the upgrade gap"
type: bugfix
date: 2026-12-14
status: complete
phase: "Offline after the third Sitting of 2026-12-13"
related_plan: human-partner-juggling.md
related_issues: [FEAT-82]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/motion/test_unified_cycle_splice.py
  - tests/motion/test_joined_upgrade.py
  - tests/motion/test_joined_exchange.py
---

# The splice rule applies only after a release

## Summary

At the third Sitting of 2026-12-13, 10 of 40 joined exchange upgrades fell back to the plain Catch, refused `REPLAN_WINDOW` "splice knot 2 <= detach knots 2". Each upgrade was asked 31 to 50 ms after the plain Catch's grid-snapped origin request, so it spliced at Knot 2. `_refuse_splice_into_a_detach_cone` refused any splice at Knot 2 or earlier, unconditionally. Its stated reason, that Knots 1..2 carry the detach-cone equalities of the release the plan follows, is false for a Catch planned from rest. That plan follows no release, so it has neither cone rows nor the post-release hold.

The owner chose (2026-12-14) to scope the rule. `CycleMeta.follows_release` is set by `plan_cycle` from the seed's `post_release`, the same flag the cone and hold rows are built on. `extend` and `_head_view` carry it, and `tail_view` keeps it through `dataclasses.replace`. It defaults True, so any constructor that does not state it keeps today's refusal (fail closed). The first bound reads it; the second bound, the pre-release hold and every limit, lead, margin and guard value are unchanged. Diagnosis: scratchpad `deb8/fallback-diag.md` section A.

## Discussion

**Scoping beat delaying the upgrade by one tick.** The alternative was to defer the upgrade ask in `upgrade_live_catch` by one tick whenever its splice Knot fell at or under the protected count. That costs up to 25 ms of lead against the 0.43 s re-aim floor: ask leads were 0.481 to 0.561 s, so lob 110 would have dropped to 0.456 s. It would also keep a refusal whose stated reason is false, and a rule that cites a ball that does not exist is the kind that later gets loosened by hand. Scoping keeps the rule's reason true in every case where it still fires. It adds no latency, and it needs no special case in the exchange code.

**Why not `stroke_clear_s`.** That field is set from the window KIND (`_KIND_SHAPE`), not from the seed, so a LANDING planned from rest carries one. Only `state.post_release` decides whether `cup_cycle` builds the cone and hold rows.

**Control walk (dt 25 ms).** The plain Catch is a fresh origin from rest. Knot 0 is `t0 = ceil_grid(t_plain) + LEAD_S` (9 Knots), at zero rate (I-PLAN-17). Knots 1 and 2 are its first jerk-limited motion out of rest. An upgrade asked at `ceil_grid(t_plain) + 26..50 ms` gets `k_s = 2`. Its solve is fenced by `install_segment`: it is refused `SPLICE_TOO_LATE` unless `k_s > floor((t_inst - t0)/dt) + WIRE_READ_KNOTS` (3, the committed Knots of a 3-Knot frame). For `k_s = 2` the cliff is `t0 - 25 ms`, which is 150 to 175 ms after the ask, so the wire has read at most Knot 0 when the splice lands. Knots 0..2 stay bit for bit the plain plan's. Knot 2's velocity is re-derived as for any truncating splice (I-PLAN-11 baseline). From Knot 3 on, the Hand and Legs follow the joined Segment, seeded from the plain plan's exact state at Knot 2 with `post_release = False`, which is correct because no Ball is leaving. `validate_cycle` gates the spliced whole. The emitter sees one seam, as on the 30 lobs upgraded at Knots 3 and 4. A late solve is refused by the same fence and the plain Catch streams on.

**Blast radius.** A stand-still re-aim of a plain Catch (`_resend_live_catch`) may be dispatched 25 ms (`resend_min_interval_s`) after the plain install is accepted, so a re-aim at Knot 1 or 2 is now possible where it was refused before. No launch log from November or December shows one: all 10 of the rule's refusals are the joined upgrades of `launch_2026-12-13_4.log`. Such a re-aim is protected by the same wire fence, the seam check, I-PLAN-10, `validate_cycle` on the spliced whole, `MIN_WINDOW_S`, the contact-window decline and the re-aim floor. A splice at Knot 1 also becomes possible when the plain request and the upgrade fall inside one Knot of the grid; the walk's 25 ms gap exercises that case (9 of 9 cells OK).

## Fix

- `unified_cycle.py`: the `CycleMeta.follows_release` field (default True); `_meta_for(follows_release=)`, fed by `plan_cycle` from `state.post_release`; `extend` and `_head_view` carry it; `_refuse_splice_into_a_detach_cone` applies its first bound only when it is set. The refusal text now says an unstated plan is treated as following a release.
- `nominate.py`: `walk_joined_exchange` replays the upgrade at every gap from one Knot up to the solve latency (`joined_upgrade_gaps_s`: 0.025 to 0.125 s), with the plain request at grid phase 0, so a gap of j Knots splices at Knot j and the sweep reaches every splice Knot 1..5 that any solve time and grid phase can give. The verdict names the worst gap. The text keeps "plain Catch OK at planner lead" and "upgrade OK at lead", followed by "gap sweep 0.025-0.125 s: N of 5 OK, worst gap G s (splice Knot K)".
- `INVARIANTS.md`: I-PLAN-11 gains the protected-block sentence, its enforcement point and its tests.
- Tests: `test_unified_cycle_splice.py` (the bound still refuses after a release and for an unstated flag; a from-rest plan splices at Knot 2 with its head intact); `test_joined_upgrade.py` (the Sitting's gaps of 26 to 50 ms install at Knot 2 with margin >= 0, and refuse when the flag is forced True; the walk sweeps Knots 1 and 2); `test_joined_exchange.py` counts one upgrade plan per cell per gap.

## Verification

- 2026-12-14, `python -m pytest -q tests/motion/test_joined_upgrade.py tests/motion/test_joined_exchange.py tests/ros/test_skill_node_joined_exchange.py tests/ros/test_skill_node_human_exchange.py tests/motion/test_unified_cycle_splice.py -n 3` (under the test lock): 144 passed in 20.77 s. This includes the Sitting replay: plain Catch at a grid-snapped origin, upgrade asked 26, 30.8, 49.7 and 50 ms after it, lobs 284 and 303, installed at Knot 2 with margin >= 0, and refused `REPLAN_WINDOW` "detach knots" with the flag forced True. The walk at the Sitting limits also passes: 9 of 9 cells, 5 of 5 gaps OK.
- 2026-12-14, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q`: **RESULT PASS**. Parallel phase: 13609 passed, 68 skipped, 1 xfailed, 0 failed (rc 0, 1057 s). Serial phase: 18 passed (82 s). Total 1139 s. An earlier run of the same command failed 14 tests in `tests/ros/test_skill_node_human_exchange.py`; that failure came from the worst-phase model described under Open, which was withdrawn.

## Open

- Unflown. `sim/human_exchange_gate.py` still charges one fixed 0.125 s per solve; only the nominate walk sweeps the gap.
- Not modelled, and an open question for the owner: the origin a late grid phase costs. On the robot the plain Catch's origin is `ceil_grid(t_plain) + LEAD_S`, up to one Knot later than at phase 0, which leaves both plans up to 25 ms less window. A first version of the sweep modelled the worst phase (request just after a grid node). Under the default limits of the skill_node tests (`tests/ros/test_skill_node_human_exchange.py`), the upgrade at gap 0.125 s (Knot 5) was then refused INFEASIBLE in all 9 cells, so the nomination refused human_exchange. Under the Sitting limits of `tests/motion/test_joined_upgrade.py` (600 / 5200 / 200000, Hand 4500), every gap passed in all 9 cells. Nothing changed on the robot. The walk models phase 0, as it did before this change.
