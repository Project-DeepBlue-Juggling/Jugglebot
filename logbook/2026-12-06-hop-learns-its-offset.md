---
title: "The Hop that opens a Holding start writes and reads its own Memory rows (release kind holding_start), so its fixed landing offset is learned"
type: feature
date: 2026-12-06
status: complete
phase: "learner efficacy, Hop offset"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/plant_model.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/memory.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/motion/test_skills_executor.py
  - tests/motion/test_skills_executor_learner.py
  - tests/motion/test_plant_model.py
  - tests/firmware/test_hand_copied_constants.py
  - logbook/2026-12-06-hop-learns-its-offset.md
  - logbook/INDEX.md
---

# The Hop learns its own offset

## What and why

At Sitting 2026-12-06-robot-2 the first Throw of every fed Columns Attempt (the Hop that opens a Holding start)
landed on a fixed offset: mean (+44, -47) mm from the Site in fixed Columns (sd 16, 11 mm; n 19), (+24, -30) mm in
the earlier Sitting, (+25, -35) and (+29, -15) mm in rotating Columns. Later Throws averaged (+0.3, -1.6) mm. With a
first-Throw error of 70 mm or more, 6 of 10 Attempts were lost at Throw 1; under 70 mm, 0 of 10 (one-sided Fisher
p 0.005). The Hop's command was a model-only correction, `HOP-COMMAND skill 0: P1 column correction: apex 0.950 ->
0.887 m, dy (-20, -30) mm (no memory row)`, and the Hop wrote no Memory row, so the Learner could never see the
offset. Owner, 2026-12-06: let the hop learn its own offset in the Memory.

## Discussion

**Why the Hop had no row.** Owner decision 2026-10-05 (R5 sitting-6 prep): the Memory was then keyed on the release
Site's xy and the seat offset, and the Hop is a cross-Site Throw released from the Feed Site, so its rows would have
pooled with that Site's vertical Throws and corrupted both. On 2026-10-11 the Hop started borrowing the column
correction read-only (its uncorrected Apex overshot 7 to 9 %), and on 2026-11-06 (learner-generalisation P1) that
became the free_cup MODEL command, still with no row. The pooling argument was right for the key it was made
against; the P1 Learner later gained the tool that answers it, the categorical release kind that never pools
(I-LEARN-1, BUG-138), but the Hop was never moved onto it.

**What the offset is, relative to the command.** Under the borrowed command (-20, -30) mm the Hop landed (+44, -47),
so the plant moved it (+64, -17) mm from where it was commanded. The free_cup correction is wrong for the Hop in y
(it commands -30 where the Hop needs +17) and too small in x (-20 where it needs -64). The free_cup law describes
P1's vertical Throws; the Hop is a ball that has sat in the Cup since before the Attempt, thrown across to the
other Site, and its landing offset is its own.

**The design: a third release kind, `holding_start`.** `executor._release_kind` returns it for `Skill.entry_hop`;
`plant_model.RELEASE_KINDS` and `memory.RELEASE_KINDS` gain it (the Schedule's own tuple does not: it is a
Learner kind keyed on the Skill, never a Schedule event's). The Hop then commands `learner.command(ctx, y_d)` like
any Learner Throw, still clipped to the lateral authority (30 mm) about `y_d`, its envelope fallback included, and
`_finalise_outcome` writes its row through the ordinary Catch evidence path (tracker landing against the target
Site, observed Apex, the possession latch). This reuses three things already proven: the per-kind lateral law of the
plant model (a kind with no rows is the identity laterally, BUG-138), the exact-match residual pool, and the L3
evidence cap. The shared apex gain K takes the Hop's rows as it takes the oval's (the Hop's Apex followed K: 0.943 m
median for 0.950). The Hop's Catch prior (`predict`) now reads the same kind, so its Catch is planned at the Hop's
learned landing instead of at `y_d`.

**Trust and the prior.** There is no new constant. With no `holding_start` rows the Hop commands the identity
laterally plus K, not today's free_cup correction: at this Sitting's numbers that lands (+64, -17), 66 mm, against
today's 64 mm; at the earlier Sitting (+44, 0) against (+24, -30), 44 against 38 mm. That is one or two Attempts at
today's error. The lateral law's b_y leaves its prior after about 2 rows; at one off-centre Site b_x and s are
confounded and the axis-0 offset stays at its prior (the BUG-137 guard), so x is carried by the residual memory,
inside the L3 cap (30 mm times 1 - exp(-sum w / 2)) and with trust sum w / (sum w + 2). Its first rows pass the plant model's 100 mm lateral
gate (innovation 64 mm).

**What the clip leaves.** The lateral authority (30 mm about `y_d`, unchanged) lets the Hop correct y fully (+17
mm) but x only to -30 of the -64 mm it needs, so the converged Hop is expected to land about (+34, 0) mm, 34 mm,
instead of 64. The synthetic test reaches x at the clip by the third Hop and y at +20 to +26 mm, with its last
four landings averaging about (+35, +6) mm. The x remainder is an owner question (the clip is a limit, not a gain).

**Ruled out.** (1) *A fixed Hop offset constant* (subtract the measured bias): one Sitting's number, already
different between Sittings ((+44, -47) and (+24, -30) fixed, (+25, -35) and (+29, -15) rotating), and a model
constant that cannot follow the plant; the Learner exists so this is learned. (2) *Widening the outward Catch
authority for Throw 1* (15 mm outward, 35 mm inward): it treats the symptom at the Catch, leaves the bias in every
Hop, and is a safety-bearing limit. (3) *A sibling Memory file for Hop rows*: no header change, but a second seed /
runtime / commit path for the debrief to carry, and a second Learner. (4) *Hop rows in the free_cup kind*: the
pooling the 2026-10-05 decision named, and the free_cup lateral law at the Feed Site would move by the Hop's
offset. (5) *Keeping the free_cup model command as the Hop's prior and pooling only its residual*: a split between
the f0 kind and the pool kind for 2 to 6 mm of cold-start difference over one or two Attempts.

**Memory files.** The header and `SCHEMA_VERSION` are unchanged; the column `release_kind` gains a value. Every
tracked `temp/learn/*/memory_v2.csv` holds only free_cup and carried rows and loads as before. A reader older than
this commit drops a `holding_start` row as malformed (logged, `n_dropped`) and keeps the rest; the tools read the
Memory through `memory.Memory`, so they follow the tuple. One Memory per plant (I-LEARN-1): a rotating experiment's
scratch copy starts from the main Memory's Hop rows and learns its own from there. Fixed and rotating Hops share
one `holding_start` law in one Memory; the rotating offset was about 20 mm smaller in x, so a switch between them
costs a few Attempts while the most recent 16 rows (k) turn over. Whether the residual kernel (release-position
bandwidth 50 mm) separates the two is not checked here.

## Fix

- `executor.py`: `_release_kind` (new), `_throw_context` uses it; `_hop_command` asks `learner.command` and logs
  `HOP-COMMAND skill 0: <Site> holding_start correction: apex ... dy (..) mm (holding_start rows used N)`; the
  Hop's envelope fallback is clipped like its candidate; `_finalise_outcome` writes the Hop's row; the OUTCOME tag
  is `(Holding start)`.
- `plant_model.py`, `memory.py`: `RELEASE_KINDS` gains `holding_start`.
- `INVARIANTS.md` I-LEARN-1 amended first.
- Tests: `test_the_hop_learns_its_own_offset_in_its_own_release_kind` (real Learner, free_cup rows at the Feed Site
  offset (+20, +30), then 12 Hops landing (+64, -17) mm off their command with the measured scatter: identity first
  command, free_cup lateral command bit-identical after, x at the clip and y at +17 within 10 mm); the Hop row test
  now expects one `holding_start` row; plant model and RELEASE_KINDS tests for the third kind.

## Verification

GATE_PLACEHOLDER

Scoped (2026-12-06, `python -m pytest -q -n 3 tests/motion/test_skills_executor.py tests/motion/test_skills_executor_learner.py tests/motion/test_plant_model.py tests/motion/test_learner.py tests/motion/test_memory.py tests/motion/test_migrate_memory_schema_v2.py tests/firmware/test_hand_copied_constants.py tests/motion/test_skills_nominate.py tests/ros/test_skill_node.py`): 994 passed, 2 failed in 7056.84 s on a loaded box: `test_skills_executor_learner.py::test_the_holding_start_commands_the_model_command_and_writes_no_row` pinned the old no-row design and was rewritten as `::test_the_holding_start_commands_its_kinds_command_and_writes_its_row` (rerun 2026-12-06, `python -m pytest -q tests/motion/test_skills_executor_learner.py`: 8 passed); `tests/ros/test_skill_node.py::test_reload_with_a_ball_already_in_hand_skips_bb_reload` fails identically on unmodified origin/main 58a72c92 (2026-12-06, run alone with the change stashed: 1 failed), so it is pre-existing and not this change's.

A Sitting check: the HOP-COMMAND line reads `holding_start correction` and `holding_start rows used N`; over the
first 5 fed Columns Attempts the first-Throw error should fall from about 64 mm to about 34 mm, x near +34 and y
near 0.
