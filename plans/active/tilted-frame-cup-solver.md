---
title: Tilted-frame Cup solver - a held Tilt toward the thrower that the Legs do not pay for
created: 2026-12-01
status: active
owner: Harrison
last_updated: 2026-12-10
pathway: human-partner-juggling
branch: main
scope: >-
  FEAT-74: pose the human_catch Cup QP in the tilted frame (cup = Platform + stroke along the held axis,
  Platform lateral free) so a held Tilt toward the thrower costs no Leg jerk, then wire the held Tilt to the
  node behind one level-on-every-exit rule. The planner piece of P6 (Held tilt) of human-partner-juggling.md
  for the Catch. Six build steps (five offline) and one Rung.
steps:
  - {id: P1, title: Tilted-frame rows, kind: phase, status: complete, effort: m, hardware: none}
  - {id: P2, title: Far-lob Leg acceleration, kind: phase, status: complete, effort: s, hardware: none}
  - {id: P3, title: Held Tilt in the policy and the nomination, kind: phase, status: complete, effort: m, hardware: none}
  - {id: P4, title: Level on every exit, kind: phase, status: complete, effort: m, hardware: none}
  - {id: P5, title: Stow from a Tilt, kind: phase, status: complete, effort: s, hardware: none}
  - {id: P6, title: Wire and dress rehearsal, kind: phase, status: complete, effort: s, hardware: none}
  - {id: P7, title: First tilted Catches, kind: rung, status: not_started, effort: s, hardware: robot}
related_logbook:
  - 2026-11-30-human-catch-fit-and-pretilt.md
related_code:
  - ros_ws/src/jugglebot/jugglebot/motion/trajectory/cup_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - sim/human_catch_gate.py
---

# Tilted-frame Cup solver (FEAT-74)

Design written 2026-12-01 from the code on main at `ea370bc2`. Line numbers are that commit's. The prototype behind § 3 is `temp/probes/feat74/` (gitignored, not committed; the results are in § 3 so nothing depends on it).

## 1. Context and the math

**What the Item says, checked.** "The Cup solver plans its lateral motion without knowing the Hand's stroke" is true of the window that matters and false as a general statement:

- The human_catch CATCH is a `LANDING`, so it is solved by the **level program** (`cup_cycle._assemble`). The pose planner, which already has a Leg-jerk objective with the lever terms (`_pose_augment` block 1, `cup_cycle.py:2650`), runs only for a folded `STEADY` (`unified_cycle.py:2179`) and refuses a held axis.
- The level program's decision variables are the cup's world jerk `x = (j_x, j_y, j_z)`, `n` knots each (`cup_cycle.py:1405`). Every lateral row is written on the cup's world xy: the objective (mean-square acceleration, lateral weight 1 + `lateral_accel_weight` 3, `cup_cycle.py:1412-1418`), the jerk box `|j_xy| <= max_jerk_xy` 300 m/s^3 (`cup_cycle.py:2066-2076`), the ±0.15 m workspace box (`cup_cycle.py:2077-2100`).
- `decompose` turns the cup track into the Platform with `centroid_xy = cup_xy - (cup_z - C) * axis_xy`, `C = CUP_TILT_CENTER_Z_MM` 744.3 mm (`cup_realize.py:1817-1823`). Under a constant attitude the Platform's lateral jerk is therefore `j_xy - lam * j_z`, `lam = axis_xy` (sin 8 deg = 0.139). The stroke's lateral projection `lam * j_z` (up to 0.139 x 6000 m/s^3 on the slider's own box) reaches the Legs **unboxed and unpenalised**: that is the 204-295k Leg jerk of the logbook.
- The solver does know the axis in three narrower places: the held-axis equality that slaves `j_xy = kappa * j_z` (`hold_tilt`, `CatchEvent.axis`, `cup_cycle.py:585-603`), the capture span, which already boxes the Platform channel `j_xy - kappa * j_z` (`cup_cycle.py:2072-2073`), and the soft match's projection onto the pinned axis (`vel_target`, `unified_cycle.py:1790-1804`). FEAT-74 generalises the capture span's row to the whole `fixed_tilt` window and adds the matching objective.

**The formulation.** Over a `fixed_tilt` window the attitude is one constant (`unified_cycle.py:2489-2537`: banking off, seed seam within `HOLD_TILT_SEAM_TOL_RAD`, terminal keeps it), so the map from the cup to (Platform lateral, stroke) is constant and linear: `p_xy = cup_xy - lam * (cup_z - C)`, stroke ~ `cup_z`. It is a unit-triangular change of variables, so **the feasible set of every cup row is unchanged**; only the rows that are about the Legs move to the Platform channel:

| Row | Today (cup world xy) | Tilted frame |
|---|---|---|
| objective, lateral | `(1+3)/n * sum |a_xy|^2` | `(1+3)/n * sum |a_xy - lam a_z|^2` |
| objective, z (stroke) | `1/n * sum a_z^2` | unchanged |
| jerk box, lateral | `|j_xy| <= 300 m/s^3` | `|j_xy - lam j_z| <= 300 m/s^3` (the capture-span row, `lam` for `kappa`) |
| `max_acc_xy` box (off today, `cup_cycle.py:2209`) | on `a_xy` | on `a_xy - lam a_z` if it is ever turned on (P2) |
| catch position, runway, z box, contact floor, seed and terminal equalities | cup | unchanged (ball physics and the slider) |
| soft catch match | cup velocity to 0.7 x the arrival projected on the axis | unchanged: a Platform at rest with the stroke along the axis meets it exactly |
| ±0.15 m workspace box, `SETTLE_SITE` | cup xy | unchanged (OWNER DECISION D3) |

`lam = axis_xy`, not the held line's `kappa = axis_xy / axis_z`: `lam` is `decompose`'s own coefficient, so the channel the QP boxes is exactly the centroid the gate measures. They differ by 1/cos(tilt): 1.0 % at 8 deg, 2.2 % at 12 deg. `decompose`'s slider adds `arm * (1 - axis_z)`, so the z box and the runway understate the stroke by the same 1 % over the dive; that is true of every tilted plan today and the realised Hand checks (`HAND_LIMIT_C2`, I-PLAN-5) stay the authority.

**The seam.** One optional field `CatchEvent.lateral_lever: Optional[np.ndarray] = None` (the `lam` pair); `_events_for` sets it from `goals.fixed_tilt` only; `_assemble` writes the two rows in the table on it when it is not None and leaves today's code path untouched when it is None. `CatchEvent.__post_init__` maps an all-zero `lam` to None, so a zero Tilt can never take the new branch (a BLAS sum in another order would not be bit-identical). No new kind, no new window, no change to `decompose`, the gate or the wire.

**Zero Tilt is today's plan, tested three ways.** `compile_human_catch` passes `fixed_tilt` only when tilted (`schedule.py:2898-2908`), so a level Catch never sets the field. Tests: the T-U2 parity fixtures (`tests/motion/test_cup_cycle.py`) unchanged; a new test that a `CatchEvent` with `lateral_lever=(0, 0)` assembles `H, f, Aeq, beq, C, bc` `array_equal` to one without; `tests/sim/test_human_catch_gate.py::test_fixed_tilt_none_or_level_is_the_level_catch_bit_for_bit` and the level oracle counts unchanged.

**Constraints, all unchanged in authority.** Leg stroke, velocity, acceleration and jerk are not QP rows; they are gated on the realised plan by `feasibility.validate_cycle` (I-PLAN-1, 2, 4) through `executor.check_segment` at the Sitting limits (600 mm/s, 5200 mm/s^2, 200000 mm/s^3), then the Admissible box margin (`adm.margin`). What changes is that at a constant attitude the Leg rates are `J [p_dot; 0]`, so the lateral jerk box now bounds what the Legs actually see. Hand limits (z jerk box 6000 m/s^3, runway, z box, realised `HAND_LIMIT_C2`) unchanged.

## 2. Decisions

**Tilt selection.**

- *Amount*: one per goal, parameter `human_catch_tilt_deg`, default 0 (today, bit for bit). First Rung at 4 deg, then 8 (D1).
- *Direction*: the azimuth the Cup axis leans toward (the thrower's side), parameter `human_catch_tilt_az_deg`, schedule frame. The 27 lobs of 2026-11-30 arrive with a mean axis 9.8 deg off vertical leaning toward az +36 deg, and the thrower stood at +x, +y: the incoming direction and the thrower's position give the same answer for a lob, so v1 takes one owner-set pair, which the nomination can check before motion (I-ADMIT-2). A running mean of the last N Fits' arrival directions is v2 (D6).
- *When*: acquired by the opening REST (a `rest_tilt` REST to the wait Site over at least `PRETILT_S` 1.0 s, the Feed's flown path) and kept by every RETURN REST. It never changes after the Fit: the CATCH's seed must already be at the attitude (seam check), and acquiring 8-10 deg inside a 0.335 s window is refused `LIMIT_JERK` / `HAND_LIMIT_C2` (report 2026-11-30 § 3). A trim at the plan instant needs a prescribed tilt series with its lever terms (pose block 1's `a1..a3`); out of scope.
- *During HOLDING*: the Ball stays in the tilted Cup until the owner takes it out (no extra motion; D7).

**Banking and the retry ladder.** `fixed_tilt` turns Banking off (`unified_cycle.py:1963-1968`), so a tilted Attempt has no Banking to step down: the parallel unit's ladder (full, half, none on refusal) applies to level lobs only, and in a tilted Attempt it is a single rung. A Tilt rung cannot join that per-lob ladder: a refused lob cannot retry at a smaller Tilt inside its window (the seed is at the held attitude; changing it in the window is the refused dynamic tilt). Tilt rungs are therefore Attempt-level: the operator's goal parameter, changed only in a REST. IDEA-32's level-with-Banking-off is the same planner at Tilt 0 with the attitude pinned; P3 can carry it as `human_catch_banking` (default on, today) if the owner folds it in (D5).

**Exits.** One enforcement point, `SkillNode._hc_close` (P4), new INVARIANTS row I-PLAN-19 (§ 5). Stow from a Tilt is measured offline before anything tilts on the robot (P5).

## 3. Expected benefit (prototype, 2026-12-01)

`temp/probes/feat74/tilted_frame_probe.py` patches the two rows of § 1 into `_assemble` for a `fixed_tilt` CATCH and runs `sim/human_catch_gate.py --catch-mode fixed` over the 27 recorded lobs, az +36 deg, limits 600/5200/200000/4500 (run 2026-12-01, `python temp/probes/feat74/tilted_frame_probe.py --tilts 0,2,4,6,8,10,12`). 10 lobs are `SETTLE_SITE` at every Tilt (the box, § 2 of the 2026-11-30 report); 17 reach the planner; level plans 15 (480 MARGIN, 541 LIMIT_JERK).

| Tilt deg | today's `fixed_tilt`: OK, median / max Leg jerk (k mm/s^3) | tilted frame: OK, median / max | tilted frame loses (vs level) | Cup-axis residual median deg |
|---|---|---|---|---|
| 0 (level) | 15, 99 / 143 | same | - | 11.2 |
| 2 | 16, 77 / 171 | 13, 69 / 112 | 469, 532 (MARGIN) | 9.3 |
| 4 | 12, 101 / 152 | 13, 66 / 135 | 469, 532 | 7.6 |
| 6 | 12, 130 / 177 | 13, 63 / 159 | 469, 532 | 6.2 |
| 8 | 8, 163 / 176 | 13, 63 / 168 | 469, 532 | 4.9 |
| 10 | 0 | 12, 63 / 161 | + 520 | 3.5 |
| 12 | 0 | 11, 65 / 112 | + 520, 543 | 3.9 |

The return REST at the Tilt plans for every planned lob. Reading:

- **The idea pays for the lobs near the wait Site.** Per-lob Leg jerk in the tilted frame is flat in the Tilt (lob 462: 51-58k from 2 to 12 deg; 490: 47-48k; 534: 22-50k), and the median is a third under the level Catch's 99k. At 8 deg it plans 13 where today's `fixed_tilt` plans 8.
- **It does not meet the 2026-12-01 acceptance rule** ("plan every lob the level gate plans") at any Tilt: the two far edge-aimed lobs 469 and 532 (aim (-128, -150) and (-131, -150), about 165 mm from the wait Site, opposite the thrower) are already the level plan's tightest on Leg acceleration (4320 and 4438 of 5200 mm/s^2, margin 0.05-0.08) and go over: 469 reads 4700 at 2 deg, 5641 at 8, 6116 at 12. The new rows do not cause it: at 8 deg the objective row alone gives 469 5655 mm/s^2 and the jerk row alone 5640, and today's `fixed_tilt` (neither row) refuses 469 and 532 from 4 deg on (`temp/probes/feat74/split.py`, 2026-12-01). It is a property of a tilted Catch of a far lob that the tilted frame does not fix, and the QP has no Leg acceleration row; P2 is the bounded attempt to shape it.
- **The far-lob cost follows the lob's direction against the lean.** At 8 deg, tilted frame, leaning toward az 36 / 126 / 216 / 306 deg plans 13 / 14 / 16 / 16 (median jerk 63k / 76k / 77k / 73k): leaning toward 216 (toward 469 and 532, which land beyond the Cup, away from the thrower) plans both at 3186 and 3539 mm/s^2, and loses only 480 (`WORKSPACE`); leaning toward 126 saves 480 and loses 469 and 532 (`temp/probes/feat74/az_sweep.py`, 2026-12-01). So a lean toward the thrower costs the long lobs; that is the price of facing the arrival (D1).
- **What the planning number does not say.** No skid or bounce-out model: whether a residual of 4.9 deg against 11.2 Catches more is unmeasured. The 2026-11-30 misses give a bound of +1 (543, the steepest arrival, aim inside the Cup) to +3 (with 532 and 541) per 15 lobs. Against that the tilted frame drops 2 far lobs of 27 at 4-8 deg. Honest net for single lobs: about +1 per 15, unproven; the stronger reason to build is steps P6 to P8 of `human-partner-juggling.md`, where the Throw back needs a held 9-12 deg Tilt and today's planner plans 0 lobs at 10-12 deg.

## 4. Safety and exits

**What exists.** Today's human_catch is level at every Segment terminal (opening REST, level-pinned CATCH, RETURN REST), so no exit leaves a Tilt. Columns' Feed holds 10 deg through PRE-TILT REST, held CATCH and DECAY REST, and I-PLAN-9 (`executor._plan_closing`, `executor.py:5429`) dispatches the schedule's own DECAY REST on every end but three. `_plan_closing` already counts a `fixed_tilt` CATCH as a tilted terminal (`executor.py:5475`) but then needs a level REST later in the same schedule; a human_catch schedule holds one skill, so it would no-op silently. Ends while WAITING have no executor at all. Hence a node-level point.

**The enforcement point.** `SkillNode._hc_close(ctx, code, message)`, the only code that releases a human_catch ctx (today `self._reload_ctx = None` at `skill_node.py:7047` (count reached), `7112` (`_hc_end_in_lock`), `7174` and `7191` (`_hc_on_retire`), and in `_end_attempt` (`skill_node.py:3363`) for cancel and Stop). If the ctx's held Tilt is not level and the last accepted install's terminal attitude is not level and `code` is not in `CLOSING_EXCLUDED_END_CODES`, it builds `_hc_rest_schedule(xy, max(PRETILT_S, lift_s), t_floor, tilt=(0, 0))` at that terminal's xy, installs it as the Attempt's closing executor and reports the goal's end only when it retires or is refused. `t_floor` is I-PLAN-9's: never before the last CATCH's touch-down + `REST_TAIL_S` + `REST_FRESH_MARGIN_S` - `LEAD_S` (un-tilting under a falling Ball moves the Cup from under it).

| Exit | Where the Platform is | What `_hc_close` does |
|---|---|---|
| 1. Normal end (count reached, `skill_node.py:7047`) | wait Site, at the Tilt | level REST in place, then `done` |
| 2. Goal cancel or Stop | WAITING / HOLDING / RETURNING: at a rest; mid-CATCH: the installed CATCH plays to its rest terminal | level REST at that terminal, after `t_floor` |
| 3. `HC_RETURN_UNSCHEDULABLE` (`skill_node.py:7086`) | the CATCH's terminal, at the Tilt | level REST **in place** (no translation, the smallest move); refused: end line names the Tilt and the remedy |
| 4. A refused or failed lob ending the Attempt (rule E, `HC_PLAN_ERROR`) | wait Site (nothing moved) | level REST in place |
| 5. Lane or Guard fault (`LANE_REFUSED`, `ABORTED_FAULT`) | wherever the firmware holds it | nothing (the firmware has the lane); end line names the Tilt; remedy `/recover` then `go_home` |
| 6. Node shutdown | at the last terminal | nothing from the node; the bridge's shutdown runs DISARM then the profiled DEACTIVATE (`teensy_bridge_node.py:1081-1101`) |

**Stow and Homing for exits 5 and 6.** Homing is already refused until the Platform is at Stow with Legs Idle (I-FW-19, FW 53): a tilted Platform is not at Stow, so Homing cannot start from a Tilt, and the standing rule (never Home a posed Platform) holds without new code. Stow is the open case: DEACTIVATE drives every Leg to 0 rev in `TRAP_TRAJ` at the same limits (`leg_deactivate.cpp:289-324`), so the Legs' length offsets (the Tilt) persist until the shorter Legs stop: a tilted descent, never measured. P5 measures it offline and the owner decides (D4).

## 5. Invariant text (lands with P4)

> **I-PLAN-19. A human_catch Attempt held at a Tilt ends Level.** When a `human_catch` Attempt ends (Throw count reached, goal cancel or Stop, `HC_RETURN_UNSCHEDULABLE`, a refused or failed lob that ends it under rule E) and the last accepted install's terminal attitude is not level, the node MUST install a level REST at that terminal's xy, dispatched no earlier than I-PLAN-9's decay instant for the last CATCH, and report the goal's end only after it retires or is refused. On `LANE_REFUSED`, `ABORTED_MODE_CHANGED` and `ABORTED_FAULT` (I-PLAN-9's exclusions) it MUST NOT command, and the end line MUST name the Tilt and the remedy. A refused level REST is logged once (`HC-LEVEL-ON-END refused`) with the same end-line wording. Enforcement: `skill_node.py::SkillNode._hc_close`, the only writer that releases a human_catch ctx. Test: `tests/ros/test_skill_node_human_catch_tilt.py::test_every_exit_levels_or_names_the_tilt` (parametrised over the six exits) and `::test_only_hc_close_releases_a_human_catch_ctx` (structural).

## 6. Steps

Each step is one agent of under 80 tool calls. Gate tiers per CLAUDE.md: anything under `ros_ws/` is tier 1 (`./run_tests.sh` at commit), and `--full` at each step's closure because `motion/` is the planner substrate (the nightly tier covers `sim/`).

### P1: Tilted-frame rows

- Do: `CatchEvent.lateral_lever` and the two rows (§ 1) in `cup_cycle._assemble`; `_events_for` sets it from `fixed_tilt`. Sim/offline only: the node still refuses `FIXED_TILT_NOT_ON_WIRE` (`skill_node.py:2780`).
- Tests: `tests/motion/test_cup_cycle.py` (zero-lever parity; the rows read `j_xy - lam j_z`), a decompose-consistency test (the realised centroid jerk of a tilted plan equals the QP's Platform channel within 1e-6 and stays inside the box), `tests/sim/test_human_catch_gate.py` (pin § 3's counts at 4 and 8 deg).
- Gate: `./run_tests.sh --full` at commit.

### P2: Far-lob Leg acceleration

- Do: find why the Leg acceleration of the two far lobs rises with the Tilt under every formulation (instrument 469 at 0, 2 and 8 deg: the Platform-channel acceleration against the Leg acceleration, to separate the lever-arm offset between the seed's and the catch's cup heights from the Jacobian at the tilted pose), then try one shaping row: the existing `max_acc_xy` box written on the Platform channel at a value derived from the Leg limit and the Jacobian row norm. No limit changes. Pass: 469 and 532 plan at 4 and 8 deg with no lob lost elsewhere; otherwise record the result and stop (D2).
- Tests: P1's gate tests updated with whatever lands. Gate: `./run_tests.sh --full`.

### P3: Held Tilt in the policy and the nomination

- Do: `HumanCatchPolicy(tilt_deg, tilt_az_deg)` and the (rx, ry) it yields; `_hc_rest_schedule` takes a `rest_tilt`; the opening and RETURN RESTs end at the Tilt; `_hc_plan` passes `fixed_tilt`; `nominate.HumanCatchPattern` plans the chain (opening REST to the Tilt, the nominal CATCH at `fixed_tilt`, the RETURN REST, the closing level REST) so a tilted goal is refused before motion (I-ADMIT-2); `sim/human_catch_gate.py` reads the policy's Tilt.
- Tests: `tests/motion/test_skills_human_catch_policy.py`, `test_skills_nominate_human_catch.py`, `test_skills_schedule.py`, `tests/ros/test_skill_node_human_catch.py`. Node default 0; the wire still refuses. Gate: `./run_tests.sh --full`.

### P4: Level on every exit

- Do: `SkillNode._hc_close` and its six-exit table (§ 4); route the five ctx-release sites through it; the I-PLAN-19 row (§ 5).
- Tests: the two named in § 5, plus I-PLAN-9's existing table unchanged. Gate: `./run_tests.sh`.

### P5: Stow from a Tilt

- Do: an offline probe (`tools/probes/stow_from_tilt.py`): IK of the Active pose at 4, 8 and 12 deg toward az +36, the per-Leg `TRAP_TRAJ` descent at the firmware limits (`GENTLE_MOVE_VEL_LIMIT_RPS`, `TRAP_ACC_LIMIT_RPS2`), numeric forward kinematics at each instant: the peak Tilt and the joint margins during the descent. Then the owner decides D4; if the answer is "refuse", the bridge's DEACTIVATE (service and shutdown) refuses above a level tolerance with the remedy `go_home` first.
- Tests: the probe's own; for the refusal, `tests/ros/test_teensy_bridge_*`. Gate: tier 2 for the probe alone, tier 1 if the bridge changes.

### P6: Wire and dress rehearsal

- Do: carry `fixed_tilt` on the InstallSegment wire (drop the name exclusion pinned in `tests/ros/test_install_segment.py:1701` and the `FIXED_TILT_NOT_ON_WIRE` refusal), launch parameters `human_catch_tilt_deg` (default 0) and `human_catch_tilt_az_deg` (default 36), the `## Sitting` section on FEAT-74 (map write by the main session).
- Tests: `tests/ros/test_install_segment.py`, `tests/ros/test_skill_node_check.py`. Gate: `./run_tests.sh --full` (before any Sitting).

### P7: First tilted Catches

- Setup: level, armed; the launch running on the loaded Jetson (bag recording, GUI up).
- Dress rehearsal, nothing moves: `ros2 param set /skill_node human_catch_tilt_deg 4.0`, then `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'human_catch'}"`: success True, and the line lists a margin for each of the opening REST at the Tilt, the CATCH, the RETURN REST and the closing level REST, every refusal reported at once.
- Do: Activate. Goal of 2 lobs at 4 deg: watch the Platform lean toward you at the wait Site; Ctrl-C after the first Catch: the Platform levels before the end line (exit 2). Goal of 15 lobs at 0 deg, then 15 at 4 deg (an A/B at one Sitting); then 15 at 8 deg if 4 deg passed. If the Platform moves in a way you do not expect, press the E-stop button.
- Pass: every goal end Level (Mocap Platform tilt under 0.5 deg within 2 s of the end line; an `HC-LEVEL-ON-END` line per tilted end); no refusal code the sim gate did not predict for that lob class; Catches at 4 deg at least the level goal's.
- Record: every result line, lobs thrown per goal, the Tilt per goal, start and end clock times, the bag directory.

## 7. Owner decisions

**Decided by the owner, 2026-12-01.** D1: first Rung 4 deg toward the thrower (az +36), then 8. D4: Stow from a Tilt is allowed, no new refusal and no firmware change (Stow from odd poses has long worked; Legs arriving at different times is not a problem). D5: Banking is a fixed scale chosen up front (`human_catch_banking_scale`), flown as an A/B of full against off; the ladder stays sim only, and a per-move jerk budget waits for that A/B. D6: no adaptive Tilt (**reversed by the owner 2026-12-10**, see the D6 entry below). D7: the Platform stays tilted while holding a caught Ball.

Also decided: the goal ends when the level REST is installed; a stale Hand reading at the end falls back to a 1 s level REST; a Stop mid-Catch may hold the Tilt about 0.5 s before levelling. D2 and D3 as written below.

- **D1 Tilt and azimuth for the first Rung.** Recommend 4 deg toward az +36 (the 2026-11-30 mean arrival): 13 planned, median Leg jerk 66k, residual 7.6 deg. 8 deg second (13 planned, 63k, residual 4.9). The lean toward the thrower is what loses the two long lobs (§ 3); a lean at 90 deg to the throw line plans more but faces the arrival less, so the azimuth stays the arrival's.
- **D2 Acceptance rule.** Closed 2026-12-01: P2 landed. With the Platform-channel acceleration box the tilted frame plans 16 of 17 at 2, 4, 8 and 12 deg (level 15) and loses no lob the level Catch plans at 2 to 8 deg (logbook 2026-12-01-tilted-frame-far-lob-acceleration). The box works in a narrow band (6.5 m/s^2 refuses lob 469 at 8 deg, 7.0 passes).
- **D3 Workspace box on the cup or the Platform.** At 8 deg the cup and the centroid differ by `(cup_z - 744.3) x 0.139`, 12 mm at the 830 mm catch plane. Recommend: the cup (unchanged; it is what `SETTLE_SITE` and the edge aim speak to); the Legs' reach is gated by `WORKSPACE` anyway.
- **D4 Stow from a Tilt.** After P5: allow DEACTIVATE from a Tilt up to the tested angle if the offline descent stays inside the measured envelope, else refuse above 1 deg with the remedy `go_home`. Recommend allow-if-benign: a refusal at shutdown leaves the Platform standing when the launch dies.
- **D5 IDEA-32.** Fold its Banking-off switch into P3 as `human_catch_banking` (default on), A/B at the P7 Sitting. Recommend fold (one Sitting, one parameter).
- **D6 Adaptive Tilt** (running-mean azimuth, step down after K refusals). Recommend not in v1: a fixed pair is nominated before motion and its failures have one cause.
  **Reversed by the owner, 2026-12-10 (IDEA-34):** "the Platform should tilt during the return move to match the average arrival so far" -- in three-ball juggling with a human partner the human's Throws arrive at similar angles and the robot's Throws should depart at about the same angle, so the Platform should hold ONE juggling attitude nearly all the time, not swing level -> colinear -> level per Throw. Built behind `human_catch_adaptive_tilt` (default off): the held attitude starts at the `tilt_deg` / `tilt_az_deg` prior and follows the running mean arrival direction, changed only by the RETURN REST (step <= 2 deg, deadband 0.5 deg, prior weight 4 Throws, clamp 12 deg), held through every Catch with `fixed_tilt` (I-LEVEL-5). Why the 2026-12-01 reason no longer holds: a changing attitude is still never changed inside a window, so each Catch's failures keep one cause; each RETURN REST and Catch is gated at install as before; the nomination rehearses the prior only (an open item). The per-Throw colinear receive pin tried the same morning planned 1 of 103 lobs and was withdrawn. Logbook `2026-12-10-human-catch-adaptive-held-tilt`.
- **D7 HOLDING at the Tilt.** Recommend hold (no extra motion while the owner reaches in); the alternative levels and re-tilts every lob (two more 1 s moves).

## 8. Risks and open questions

- No skid or bounce-out model: the Catch benefit of a smaller residual is the Rung's to measure.
- The far-lob acceleration rise is explained and fixed (P2, 2026-12-01): the lean carries the rising Cup toward the thrower, so a lob beyond the Cup needs a longer reach and an overshoot. § 3's table predates P2.
- Stow from a Tilt is unmeasured (P5); until P5 lands, nothing tilted reaches the wire (P6 after P5).
- The owner may aim differently at a Cup that leans toward them.
- `executor._plan_closing` no-ops for a held-attitude CATCH whose schedule has no level REST after it; I-PLAN-19 covers human_catch at the node, and P4 adds a test that the executor logs it rather than staying silent.
