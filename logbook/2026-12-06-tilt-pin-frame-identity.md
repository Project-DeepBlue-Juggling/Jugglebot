---
title: "BUG-176 again: a held-Tilt Catch now inherits its record's levelling frame by identity (same offset, trim and tilt map), not by a 2e-3 rad size bound that read map travel as a re-level; refused human Throws leave the goal's Throw cap and get their own count in the result line"
type: bugfix
date: 2026-12-06
status: complete
phase: "BUG-176 offline fix 2"
related_plan: tilted-frame-cup-solver.md
related_issues: [BUG-176, FEAT-74]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/magazine_throw.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/sim/test_tilt_pin_seed_frame.py
  - tests/ros/test_skill_node_human_catch_audit.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/segments.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot_interfaces/srv/InstallSegment.srv
  - tests/ros/conftest.py
  - tests/ros/test_unified_cycle_levelling.py
  - tests/ros/test_levelling_frame.py
  - tests/ros/test_install_segment.py
  - tests/ros/test_skill_node_check.py
subsystem: [skills, planner, levelling]
tags: [human-catch, tilt, levelling, tilt-map]
---

# BUG-176 again: the held Catch inherits its frame by identity

## Symptom

Sitting 2026-12-06 (robot-2, `temp/logs/launch_2026-12-06_2.log`): in the
tilted `human_catch` goals, `TILT_PIN` refused 29 of 53 claimed Throws (G4 7,
G5 9, G6 10, G7 3). The first fix (`logbook/2026-12-03-tilt-pin-seed-mismatch.md`)
planned the first Catch after each pre-tilt REST. Then one Catch ended at a
Site far from the wait Site, the return REST brought the Platform back, and
every later lob was refused with one gap per goal (0.1263, 0.1447, 0.1714,
0.2389 deg). A refusal moves nothing, so the record, the seed and the gap
stayed the same until the goal ended. The refused Throws also counted toward
the goal's cap of 15, and the result line lumped them into "not confirmed".

## Root cause

`executor._held_seed_frame` inherited the record's frame only while the live
frame differed from it by less than `FRAME_INHERIT_TOL = 2e-3` rad per
element. It was sized from the 0.06-0.09 deg (1.1-1.5e-3 rad) of 2026-12-02,
where the REST ran from the Active pose. A return REST from a far Catch Site
crosses more of the tilt map: 2.2e-3 to 4.2e-3 rad on the night, and up to
5.2e-3 rad over the +-200 mm box. The guard read that map travel as a
re-level and kept the live frame, so the pin refused as before the fix.

**Probe** (`scratchpad/probe2/probe_gap.py`, 2026-12-06; shipped map
2026-08-10-3bf7964f, the Sitting's offset, `check_segment` with an ended REST
record and the node's re-keyed `seed_rest`, lob 490):

| REST start (platform) | Tilt | Gap | max element diff | shipped | bound lifted |
|---|---|---|---|---|---|
| (0, 0) | 4 deg | 0.0774 deg | 1.23e-3 | plans | plans |
| (127, 10) | 4 deg | 0.1362 deg | 1.71e-3 | plans | plans |
| (-34, 124) | 4 deg | 0.1702 deg | 2.97e-3 | `TILT_PIN` | plans (0.645) |
| (150, -70) | 4 deg | 0.2468 deg | 3.41e-3 | `TILT_PIN` | plans (0.672) |
| (-34, 124) | 8 deg | 0.1697 deg | 2.97e-3 | `TILT_PIN` | plans (0.667) |
| (150, -70) | 8 deg | 0.2437 deg | 3.42e-3 | `TILT_PIN` | plans (0.694) |

The refusal follows the bound exactly: the same Catch at the same gap plans
once the bound is lifted. That confirms the K2 claim (about 85 % sure before
the probe) that the 2e-3 guard is what stood aside.

## Discussion

**Why identity beats widening the tolerance.** The bound was trying to tell
two things apart by size: map travel (the same levelling read at two places,
safe to inherit) and a re-level or a trim (a new levelling, where the old
frame is stale). The two overlap in size. Map travel reaches 5.2e-3 rad over
the box, and a re-level moves the frame by 3e-3 to 12e-3 rad. No single number
separates them. Widening to 6e-3 would cover today's map and box, but it
would also inherit a stale frame after a small re-level, and a new map
capture or a bigger box would need a new number. The difference is not a
magnitude. It is whether the frame was built from the same inputs, and those
inputs are exact: the effective offset (`/gravity_offset` plus
`level_trim_deg`) and the active map's content hash. So the node now builds
a token `(offset_x, offset_y, map_version)` at the one E8 site that builds
the matrix (`trajectory_node._cycle_start_state`), every copy of the matrix
copies the token beside it (`CycleState`/`CycleMeta.levelling_source`), and
the held Catch inherits only when the record's token equals the seed's. This
is also stricter than before: a re-level that moves the frame by less than
2e-3 rad used to be inherited (the red check below shows one at 1e-3 rad);
now it is not.

**What was ruled out.**
- *A node-side epoch counter stamped on the record at install.* A splice
  keeps its predecessor's frame (C-LEVEL-1's in-flight rule). A re-level
  during a streaming record would stamp the new epoch on a record whose frame
  is old, and a held Catch would then inherit the stale frame. The token has
  to travel with the frame. A counter would also need a bump at every writer
  of the offset, the trim and the map (five sites). The token is read at the
  build site and needs none.
- *Keying every REST on its terminal x/y* (option 2 of 2026-12-03, B1(b) of
  the K2 report). It still needs the terminal pose before the solve, and it
  changes the frame of every REST, Columns and Ball Butler Feeds included.
- *Re-seating on a `TILT_PIN` refusal* (B1(c)). It moves the Platform after a
  refusal that promises "nothing moved". That is a behaviour change for the
  owner, not part of this fix (adopted by the owner in the second commit,
  below).
- *Widening `HOLD_TILT_SEAM_TOL_RAD`.* Rejected again, for the 2026-12-03
  reason: at 0.24 deg the held window would walk the centroid 3.2 mm under a
  line the QP holds fixed.

**Safety property kept.** After a re-level, a trim change or a new map load the
seed's token differs from the record's. The live frame is kept, the next
install takes it (C-LEVEL-1), and the pin may refuse until the next REST
re-seats the Platform, exactly as before. A token that is unknown (`None`)
when a frame is present never counts as the same, so any path that loses the
token fails closed: the Catch is refused, nothing moves. Every sim and pure
caller has no frame and no token, which is unchanged.

**Tradeoffs accepted.**
- The inherited frame can now be up to the map's full change across the box
  (0.30 deg, 5.2e-3 rad) off the map-true frame at the Catch's seed, against
  0.09 deg before. That is the attitude the Platform already holds. On the
  Cup it is up to about 3.9 mm through the 748 mm lever, against Fit-to-aim
  errors of 25 to 85 mm on the night. The first commit left the return REST
  keyed at its seed; I-LEVEL-4 (second commit) levels it at the wait Site.
- The Feed CATCH (`hold_tilt`, Ball Butler Feeds and the Columns lead-in) still keeps the live lookup until a Sitting
  has flown it under I-LEVEL-3.

**Refused Throws and the cap.** The goal's cap now counts `claimed - refused`,
where refused means the policy's `TO_WAITING` outcome: a continuing code
with nothing moved. A Stop, or a code outside the allowlist, ends the
Attempt and is not counted as refused. One consequence: a goal of 15 in which
the planner refuses every lob never reaches its cap. Nothing in the node
bounds that except the operator's Stop (Ctrl-C or a goal cancel). There is no
WAITING timeout, the same as an unbounded goal (`num_cycles` 0). A lob needs
a person to throw it, so the goal cannot loop by itself. Whether a run of
refusals should end the goal is an owner question, not added here.

## Fix

- `motion/skills/INVARIANTS.md` I-LEVEL-3: rewritten first. It names the
  `levelling_source` equality test, explains why a size bound cannot separate
  the cases, and adds the two new tests.
- `motion/unified_cycle.py`: `CycleState.levelling_source` and
  `CycleMeta.levelling_source` (default `None`), copied at every site that
  copies `levelling_correction`: `at_rest`, `release_state_from_meta`,
  `state_at_knot`, `_meta_for` (through `_realize`), the splice's joined meta
  (known only when both halves agree), and the head meta. Also
  `nominate._chain_seed`, `magazine_throw`'s meta and `executor._rest_seed`.
- `trajectory_node._cycle_start_state`: builds the token beside the matrix.
  The degrade path, which is offset-only, names no map.
- `motion/skills/executor.py`: `_same_levelling` replaces `FRAME_INHERIT_TOL`.
  `_held_seed_frame` copies the record's token along with its frame.
- `skill_node.py`: `_goal_human_refused` is counted on `TO_WAITING`, and the
  cap reads `claimed - refused`. The result line appends `, R refused by the
  planner (nothing moved)` after the unchanged `C of N human Throws caught,
  M missed, X not confirmed (...)`, and X no longer includes R.
  `human_catch.HumanCatchPolicy.finished`'s docstring says so.

## Owner decisions of 2026-12-06 (second commit)

After reading the first commit's open questions the owner decided three
things. Each is recorded with its reason.

1. **"Fix the return move."** With identity inheritance a held Catch holds the
   frame of the REST before it, and that REST was levelled at ITS seed (where
   the previous Catch ended). The held Catch was therefore up to 0.30 deg
   (3.9 mm at the Cup through the 748 mm lever) off map-true at the wait Site.
   This is option 2 of `2026-12-03-tilt-pin-seed-mismatch.md`. That entry
   rejected it because the node would have to predict the REST's terminal
   platform pose. The prediction turns out to be closed-form, because
   `cup_realize.decompose` places the centroid `arm * cup_axis_xy` from the
   Cup with `arm = cup_z - 744.3`. The owner scoped it to `human_catch`
   RESTs, so Columns and Feeds are untouched.
2. **"Also re-seat after TILT_PIN."** This is a safety net. If a held-Tilt lob
   is still refused `TILT_PIN` (a re-level or trim since the REST, or a case
   nobody has found yet), the Platform re-seats in place so that the next lob
   can plan, instead of staying stuck on the same gap. There is no
   refusal-count limit, and the detection gates are unchanged.
3. **The ledger counts accepted Throws.** The `docs/records.md` human_catch
   row's Throws is N minus the refused Throws. The goal's Result and its
   result line keep N, as the first commit left them.

**I-LEVEL-4 (new row) and E8 (amended).** The E8 row read: "MUST take ONE
correction lookup per cycle, at the seed". It now says "at the seed (a
`human_catch` REST: at its rest Site, I-LEVEL-4)". The I-LEVEL-4 row reads: a
`human_catch` REST (the opening REST, every return REST and the re-seat)
carries `RestTerminal.frame_at_site`. On a FRESH origin from a seed that is
not post-release, that REST is planned in the frame looked up at the platform
x/y it ends at (`executor.rest_site_key_xy`). The frame is built at
`trajectory_node._rest_site_frame` from the same reads and the same source
token as E8, and applied at one point, `executor._segment_origin`
(`_site_frame_seed`). A spliced REST keeps the head's frame, because
`unified_cycle._joined_correction` refuses a joined plan whose two halves
carry different frames (I-LEVEL-2). Every other REST keeps the lookup at its
seed. The flag is a new wire field, `InstallSegment.rest_frame_at_site`, which
is written only when set. A stale interface build refuses the REST
`REST_FRAME_NOT_ON_WIRE` with nothing sent. That is the FEAT-74 P6 idiom: a
dropped flag would silently level at the seed.

**Control walk: one REST from a far Catch to the wait Site.** The seed is the
previous Catch's terminal hold, commanded in frame `C_old`. The REST is now
planned in `C_W`, the frame at its predicted end.
- Knot 0. `_realize` maps the seed's plan-frame tilt into gravity through
  `C_W` (`_seed_tilt_pins`). The rate is zero at rest. `tilt_schedule`'s
  `rest_slew` smoothstep runs from that gravity tilt to `rest_tilt`. The whole
  series goes back to the plan frame through `C_W`, and knot 0 is overwritten
  with the seed's own float. So knot 0 IS the record's last knot, bit for bit,
  and there is no step at the seam. The REST is a fresh origin, so nothing is
  joined to the record. Its first knot equals the wire's held value, which
  `_install_continuity_ok` measures at 0.0000 rev.
- Across the window. Read in gravity, the seed's attitude is off the hold by
  the frame difference `C_old` vs `C_W`, at most 5.2e-3 rad over the box and
  0.30 deg measured. The smoothstep spreads that difference over the whole
  REST, beside the pre-tilt slew it already carries (1.75 s at a Tilt). The
  gate measures the result: `validate_cycle` runs on the realised plan, so
  plan == emitted == gated. The probe below plans both Tilts with the
  knot 0-to-1 attitude step at 1.3e-6 / 2.9e-6 rad, and a largest per-knot
  step of 1.19e-3 / 2.70e-3 rad (the pre-tilt slew itself). This is the same
  mechanism every fresh REST seeded live already uses: the node's lookup at
  the seed x/y has always differed from the frame the seed was commanded in.
  The change moves the lookup key and adds no new seam class.
- Knot n-1. The Platform ends at `rest_site_key_xy`. The probe found the
  prediction equal to the plan's end x/y within 2e-13 mm. The key moves with
  the frame only through the lever (under a millimetre), so the node
  iterates the key and the lookup three times from the mechanical frame.
  Each pass shrinks the key's error by about 1e-3 (map gradient times `arm`).
  The new build site is registered in `tests/ros/test_levelling_frame.py`'s
  call-site manifest as `build:E8`. The end attitude read through
  `C_W` is the hold within 5.8e-5 deg (4 deg) and 1.2e-4 deg (8 deg), against
  0.2469 / 0.2467 deg before.
- The next held Catch. Its seed is the REST's terminal. The record's frame
  `C_W` and the node's fresh lookup at that x/y are the same frame, under the
  same source token, so I-LEVEL-3's inheritance and a fresh lookup agree. The
  pin's gap is 1e-4 deg instead of up to 0.25 deg.
- 40 Hz emitter. Nothing changes: the frame is one matrix per window, applied
  before `decompose`. The re-seat REST is an ordinary fresh REST from W to W.

**The re-seat.** After a `TILT_PIN` refusal at a held Tilt (policy `tilted`),
the node sets `reseat_after_s` = the refused lob's predicted landing + 0.5 s
and logs `HUMAN-CATCH-RESEAT-DUE`. In WAITING, once that time has passed, with
no executor live (so no Catch committed) and no event pending,
`HumanCatchPolicy.begin_reseat` goes WAITING -> RETURNING at the current W.
The return path then compiles a pre-tilt REST in place with `frame_at_site`
and logs `HUMAN-CATCH-RESEAT in place at (x, y) mm`. Loop guards:
- one re-seat per refusal: a later refusal moves the due time and never queues
  a second;
- any return REST discharges a pending re-seat, because it re-levels at W
  anyway;
- a refused re-seat REST ends the Attempt, the existing rule for every
  `human_catch` REST that ends with a code, so it never re-seats itself;
- a level goal never re-seats.

The refusal still counts in `_goal_human_refused` and on the result line. The
refusal itself still moves nothing; the re-seat is a separate, logged REST.

**The ledger.** `rec_throws = result.throws - _goal_human_refused`. Nothing
else reads the human_catch row's Throws: `tools/runtime_records.py` merges
files and never counts.

**Declined here.** The Feed CATCH (`hold_tilt`) is not given I-LEVEL-3 or
I-LEVEL-4, which stays the 2026-12-03 decision. The closing level REST keeps
its seed lookup, since nothing held follows it. A spliced return REST (a miss
whose Catch record still streams when the REST is dispatched) keeps the
Catch's frame. After this change that frame is already `C_W` (the Catch
inherited it), so the residual is the map's change between an old and a moved
W, bounded by the wait Site's deadband.

## Audit fixes (2026-12-07)

- The re-seat's due time now follows every human lob seen, not only the
  refused one: each Fit event, and each refusal back to WAITING, pushes it to
  at least that lob's landing + 0.5 s, and the tick also waits 0.5 s past the
  latest landing seen (`_hc_note_lob_landing`). A `TILT_PIN` refusal with no
  aim schedules no re-seat (the old `-inf` fired at once). Tests:
  `tests/ros/test_skill_node_human_catch_audit.py::test_a_reseat_waits_for_a_later_lob_refused_in_flight`,
  `::test_a_declined_lob_in_flight_pushes_a_pending_reseat`,
  `::test_a_tilt_pin_refusal_with_no_aim_schedules_no_reseat`.
- The Discussion's "re-seat ruled out" and "return REST keyed at its seed"
  lines now say the second commit superseded them.

## Verification

Full-tier gate on the integration branch offline/fixes-2026-12-06-int-audit at d94f529e (this change merged with the other four of 2026-12-06), run 2026-12-07, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`: parallel phase 13,012 passed, 58 skipped, 1 xfailed in 1008.51 s; serial phase 18 passed; RESULT PASS. An earlier run on 863b64ad (2026-12-07) failed with 222 failures in four classes, each fixed on the branch before this run. Not yet flown.

Second commit (I-LEVEL-4, the re-seat and the ledger):
- Probe (2026-12-06, `scratchpad/probe2b/probe_site.py`): the flagged return
  REST from (150, -70) ends map-true at the wait Site within 5.8e-5 deg
  (4 deg) and 1.2e-4 deg (8 deg), against 0.2469 / 0.2467 deg unflagged. Its
  key prediction is within 2e-13 mm, knot 0 equals the seed bit for bit, and
  the knot 0-to-1 tilt step is 1.3e-6 / 2.9e-6 rad.
- Scoped readers (2026-12-06, `flock /tmp/jugglebot-tests.lock python -m pytest`
  over the 59 test files that `grep -rlE` finds reading `RestTerminal`,
  `compile_reload_wait`, `_segment_origin`, `install_segment(`,
  `check_segment(`, `_hc_rest_schedule`, `_segment_request`,
  `_request_fields`, `_wire_lacks_field`, `InstallSegment.srv`,
  `INVARIANTS.md`, `human_catch`, `begin_return`, `_offer_record`,
  `rest_tilt_set`, `_cycle_start_state` or the new symbols, plus the logbook,
  plans and avoid-words tests, `-n 4 --dist loadfile -m "not nightly and not serial"`):
  **2892 passed, 7 failed in 4817.65 s**, on a box shared with other
  sessions' runs. Two of the failures were the known load-sensitive
  `test_solver_worker.py` identity tests. Five were real: the REST wire-map
  test and four request field-for-field snapshots did not yet know
  `rest_frame_at_site`. Fixed in the tests: the flag is mapped, and
  `site_frame` is excluded as node-built. Rerun (2026-12-06,
  `python -m pytest tests/ros/test_skill_node_check.py tests/ros/test_install_segment.py::test_every_rest_terminal_field_is_wire_mapped_or_excluded tests/motion/test_solver_worker.py -q`):
  **59 passed in 204.60 s**.

- Red check (2026-12-06, `python scratchpad/probe2/red_old.py`, which
  monkeypatches the old `_held_seed_frame` and its 2e-3 rad bound from
  `git show HEAD:...executor.py` into the new tests): **both fail**. The
  far-travel case is refused `TILT_PIN` at 0.2469 deg. The re-level case
  (offset moved 1e-3 rad in x) **inherits the stale frame**, because that
  re-level moves the matrix by less than 2e-3 rad. So the old bound was also
  open on the safety side, for small re-levels. An earlier red run with the
  file swapped (`pytest tests/sim/test_tilt_pin_seed_frame.py -k "far_from or relevel"`)
  failed all three selected cases, the 8 deg far case at 0.2467 deg.
- (2026-12-06, `python -m pytest tests/sim/test_tilt_pin_seed_frame.py -q`)
  with the fix: **6 passed in 80.92 s**.
- Scoped readers (2026-12-06, `flock /tmp/jugglebot-tests.lock python -m pytest`
  over the 37 test files that `grep -rlE` finds reading `levelling_correction`,
  `CycleMeta(`, `_cycle_start_state`, `_held_seed_frame`, `_segment_origin`,
  `_rest_seed`, `_chain_seed`, `magazine_throw`, `_goal_human`, `human_catch result`,
  `finished(`, `solver_worker` or `INVARIANTS.md`, plus `tests/sim/test_human_catch*.py`
  and `tests/sim/test_glossary_avoid_words.py`, `-n 4 --dist loadfile -m "not nightly and not serial"`):
  **2184 passed, 3 failed, 1 xfailed in 2840.05 s** on a box shared with
  other sessions' runs. The 3 were `test_unified_cycle.py::test_the_qp_and_the_gate_stay_within_an_order_of_magnitude`
  (a wall-clock ratio) and two `test_solver_worker.py` round-trip identity
  tests. Rerun alone (2026-12-06, `python -m pytest tests/motion/test_solver_worker.py
  tests/motion/test_unified_cycle.py::test_the_qp_and_the_gate_stay_within_an_order_of_magnitude -q`):
  **27 passed in 7.76 s**.
- The default gate and `--full` were not run here (the unit brief). The change
  is under `ros_ws/` (tier 1) and touches `unified_cycle.py`, which the
  nightly tier reads, so `./run_tests.sh --full` is owed before merge.
- Integration gate (2026-12-07): the new `Skill.rest_frame_at_site` failed all 227 cases of `test_columns_golden_field_for_field`; it joined `_OMITTED_AT_DEFAULT` in `tools/probes/columns_golden.py` (omitted while False, like `banking_scale` at 1.0) and the golden was not regenerated.
- With that rule alone (2026-12-07, `python -m pytest tests/motion/test_skills_beats.py -q`): **320 passed in 1.91 s**, so every Columns compile, the `feed_hop` and `t0_hop` cases included, is bit for bit the pre-branch one.
