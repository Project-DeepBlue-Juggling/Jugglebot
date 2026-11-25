---
title: "Holds and graceful stops are seeded at the wire horizon (emit-lead P3): the running record plays exactly to the first unsampled stamp and the stop starts on its state there, zero promotion step at both emit leads; guard descents, backstop freezes and stops during a known lane or guard latch stay seeded at now"
type: feature
date: 2026-11-25
status: complete
phase: "emit-lead P3"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/ros/test_stop_at_wire_horizon.py
  - tests/motion/test_emit_lead_one_tier.py
  - logbook/2026-11-25-emit-lead-p3-stops-at-wire-horizon.md
subsystem: [motion, ros]
tags: [safety, testing]
---

## Summary

`trajectory_node` seeded every hold and graceful stop from the stream at `now` with its origin at install. The 40 Hz emitter had already built frames up to the wire horizon and cannot recall them, so the running record played on to the first new stamp and the stop arrived seeded from an earlier instant: a promotion step of the jerk difference over `(0, dt]` at emit lead 0 and `(dt, 2dt]` at lead 1. **This is a behaviour change at the configured lead 0.** A new helper, `TrajectoryNode._install_stop_at_wire_horizon` (the one enforcement point), seeds the stop with the stream view's state at `h = t_next + EMIT_LEAD_KNOTS*dt` and installs it with `t0 = h` and a StreamHandoff, so the record plays exactly to `h`. Four sites are converted; four kinds of site stay at `now`, on purpose.

## Discussion

The design (emit-lead design study, sections 4 and 6 P3, doubt 1) was checked against the code before any edit. Five answers.

**1. The seed-at-now sites** (found by grepping every `_current_state(`, `_commanded_hand_state(`, `_install(`, `HoldPlan(` and `_active_plan =`):

| Site | Trigger, thread | Urgency, protects against | Verdict |
|---|---|---|---|
| `_svc_hold` | skill_node: Attempt end with a pending release (fallback after the REST stop), and the forced hold on a `LANE_REFUSED` END; service thread | a release still streaming after END; a refused lane walking on | converted, except during a known lane or guard latch |
| `_install_graceful_stop` | `_on_control_mode`: a mode change between streaming modes mid-move; ROS thread (the docstring's `_svc_arm_catch` caller no longer exists) | a move running on after the operator left its mode | converted, same exception |
| `_retry_pending_stop` (build and install) | emitter thread, post-publish, after a deferred stop | an outward near-boundary stop that could not be built yet | converted |
| `_follower_tick` input-loss stop | emitter thread, post-publish (the design did not list it) | a dead SpaceMouse leaving the platform drifting | converted |
| `_install_guard_descent` | guard latch rising edge, `/recover` reseed; ROS threads | a runaway command collapsed onto the frozen encoder | excluded |
| escalation backstop, the two emitter step backstops, `_freeze_in_place` | `HoldPlan(self._last_pose)` assigned directly | a corrupt seed or a step violation | excluded (not seed-at-now: they hold the last EMITTED pose) |
| go_home, go_to_pose, follower tracking replans, measured reseeds | moves and reseeds, not stops | | out of scope (same seed-at-now mismatch for go_home/go_to_pose; noted, not changed) |

**2. Is any stop made later on the wire?** Define the wire switch as the first frame built from the stop. An install can only reach ticks that sample after it; the first such tick is `t_next`, and `h` is exactly that tick's stamp, so the stop's knot 0 is that frame's u0. Before the change the same tick carried the stop (at `tau = h - now`). So the first stop frame is the same tick in every case, which the tests pin against a seed-at-now twin. What does move: the stop's plan no longer pretends to have started at `now`. Before, its first `h - now` of plan time was never on the wire; it was replaced by the promotion step. So the rest is reached up to that interval later (≤ dt at lead 0, ≤ 2dt at lead 1), and a hold returns to the pose the record had at `h`, not at `now`: up to `v*Δ` further along the record. Where the firmware follows the stream, that is where the machine is and the change is exact. Where it does not, the shift is not harmless, and those sites keep `now`:
- **Guard latched.** Leg output is suppressed, so continuity with the stream buys nothing. The descent targets the encoder, and a later seed only lengthens the collapse by `v*Δ`. The guard descent always runs latched, so it is excluded outright. A hold or graceful stop while `_guard_frozen` falls back to `now` inside the helper.
- **Lane latched or recovering** (`_lane_frozen`, from the bridge's `sched_hold_latched`). The firmware holds the lane and the guard measures the refused command, so a hold ending `v*Δ` further along would widen the deviation. Fallback to `now`. Residual: link_status is 10 Hz, so a `LANE_REFUSED` hold that reaches the node before the latch flag does is converted. For a refused HAND lane that changes nothing, because holds are hand-less, so the Hand frames stop at the same tick either way. For a refused LEG lane the commanded hold ends up to `v_leg*Δ` further along (≤ 25 ms of leg travel at lead 0) than before. skill_node learns `LANE_REFUSED` from the same link_status message the node reads, so in practice the flag is already set; that ordering is unchecked.
- **Soft E-stop.** The mode leaves the streaming set and the emitter goes silent. No stop is installed, so it is not a site. The firmware's own STOP (BUG-58: host hold about 113 ms later) reaches the node as the `_svc_hold` case above.
- **Emitter stall** (the loop overran and will skip forward). `t_next` is floored at `ceil_to_grid(now) - dt`, so a stale claim never seeds a stop in the past. If the loop then skips further, the first frame samples the stop at `tau ≥ 0`, the same frame that would have carried it before.
- **Discontinuous record.** Seeding at `h` samples exactly what the wire will play at `h`. The step backstops that catch a discontinuity are excluded and unchanged.

The firmware Guard (MAX_DEVIATION) and the firmware's own STOP are untouched.

**The Hand: the design's 8 / 34 rev/s figures do not apply to these sites.** `build_hold`, `build_graceful_stop` and `build_follow` produce leg-only plans, and the StreamHandoff carries `hand_at` only when its head does. So the first post-install frame is hand-less both before and after this change, and the firmware's HAS_HAND falling-edge rule (Hermite to u1, extrapolate, decay; `leg_interp.cpp`) continues the Hand from the last hand-bearing frame. No host-seeded Hand step exists. During a Hand stroke the converted mismatch is on the legs (the cup track), and the tests pin that the first hand-less frame is the same tick.

**3. `_current_state(at_mono=h)` edge cases.**
- Past the record's end, `state_at` returns the terminal rest, which the wire also plays, so `build_hold` returns a HoldPlan there: exact.
- No record: the hold refuses unless seeded, the graceful stop needs a move in flight, and `_current_state` returns the neutral pose exactly as before.
- The record is already a hold: the HoldPlan is constant and a ramp hold is sampled exactly.
- A pending fresh-THROW handoff is sampled per sample: the REST tail if `h` is before the THROW's origin, the THROW's own knot (already on the wire) if not. The stop re-wraps that handoff as its source and is the planning head at once, so "stop wins" still holds.
- A tick that fires between computing `h` and the install would play the record at `h`, and the stop would start from `h + dt`: a mismatch over exactly `dt`, today's lead-0 worst case, as the design said. Rather than accept it, the install carries a `precondition` under `_plan_lock` (where the tick now claims `_emit_claimed_t_k`): the claimed tick is still before `t_next` and the stream plan is unchanged. If it fails, the stop is re-seeded one horizon later. There are 3 attempts and the last installs unconditionally. If a re-seed's build is refused, the previous attempt's stop is installed. The re-seed never delays the first stop frame, because the raced tick had already been built from the record before.
- No tick has sampled yet (claim None): seed at `now` (the pre-P3 code verbatim). This is the path every pre-existing `start_emitter=False` test takes.

**4. "Stop wins" (I-INSTALL-1) tests, unchanged and green:** `test_install_segment.py::test_a_stop_landing_during_a_fresh_throw_solve_still_refuses_stale_state`, `::test_a_graceful_stop_between_install_and_origin_wins_from_the_live_tail`, `::test_a_direct_active_plan_assignment_retires_the_handoff_by_identity`, `::test_a_hold_landed_during_the_solve_supersedes_the_install`, `::test_a_launch_throw_at_the_fresh_throw_lead_takes_over_the_opening_lift_tail`. None drives the emitter before its stop, so they exercise the no-tick-sampled branch. The sampled branch is covered by the new file.

**5. Control-cycle walk** (dt 25 ms, request at `now = t_{g-1} + φ·dt`, tick `g-1` already emitted).
- **Lead 0, before.** Frame `g-1` = (old(g-1), u1 old(g), u2 old(g+1)). The stop is seeded old(now) with `t0 = now`. Frame `g` u0 = stop(Δ) with Δ = (1-φ)dt. At promotion, u0 differs from the previous u1 = old(g) by Δj·Δ³/6 in position and Δj·Δ²/2 in velocity.
- **Lead 0, after.** `h = g`, the stop is seeded old(g), and frame `g` u0 = old(g), v0 = v_old(g), the previous frame's u1/v1 exactly. Only that frame's u2 (old(g+1)) is rewritten, and it is used only while frame `g` is late, which is the generic lead-0 span-2 effect, unchanged.
- **Lead 1, before.** Frame `g-1` is stamped `g`, and frame `g` is stamped `g+1` with u0 = stop(dt + Δ): mismatch over (dt, 2dt].
- **Lead 1, after.** `h = g + dt`, and frame `g` = stop(0) = old(g+1): exact.
- **Hold during a moving REST, measured on these scenarios** (legs 32-72 mm/s): before, lead 0 up to 0.053 mm / 6.7 mm/s, lead 1 up to 0.47 mm / 27 mm/s. After, ≤ 4e-8 mm / ≤ 6e-7 mm/s (IK float noise) at both leads. The design's sitting-limit worst case (legs 1.0 mm / 125 mm/s at lead 0, 7.3 mm / 375 mm/s at lead 1) is the bound for faster records; it was not re-measured.
- **During a Hand stroke** the legs behave the same way (THROW from an offset site: before, 0.0026-0.026 mm / 0.4-4.8 mm/s at lead 0 and 0.022-0.235 mm / 3.2-13.7 mm/s at lead 1; after, numerical zero). The Hand goes hand-less on the same tick as before.

Alternatives rejected:
- `h = ceil_to_grid(now) + L*dt` alone, the design's formula. It is one knot late when the request lands after a tick's grid instant but before that overdue tick has run, because the overdue tick would play the record where it used to carry the stop. The claim fixes that (`test_a_stop_requested_before_an_overdue_tick_runs_starts_on_that_tick`).
- Accepting the race. A stop build takes a few ms of the 25 ms tick, so a sizeable fraction of stops would keep today's worst case.
- Seeding the stop on the last lookahead knot so that no u2 is rewritten. That makes every stop two knots later.

## Changes

- `trajectory_node.py`:
  - `_emit_claimed_t_k`, claimed by `_emit_once` under `_plan_lock` on every tick;
  - `_wire_horizon()` and `_install_stop_at_wire_horizon(build, **install_kw)`;
  - `_WIRE_SEED_ATTEMPTS = 3`;
  - `_svc_hold`, `_install_graceful_stop`, `_retry_pending_stop` and the follower's input-loss stop route through the helper;
  - the `_install` docstring's `stream_handoff` paragraph is updated.
- `INVARIANTS.md` I-INSTALL-1: the PLANNED P3 sentence is replaced by the landed rule (sites, exclusions, enforcement, tests); the lead sentence and the enforcement cell now name the helper.
- `tests/ros/test_stop_at_wire_horizon.py` (13 tests); added to the nightly lead-1 tier list.

## Verification

- 2026-11-25, `python -m pytest -q -p no:cacheprovider tests/ros/test_stop_at_wire_horizon.py`: **13 passed in 10.45 s**; with `JUGGLEBOT_TEST_EMIT_LEAD_KNOTS=1`: **13 passed in 8.19 s**.
- Fails without the change (trajectory_node.py restored to HEAD 826a1253, both leads): 11 of 13 fail on the step assertion or the re-seed count (for example hold/rest at phase 0.37: 0.0231 mm, 4.31 mm/s at lead 0; 0.279 mm, 18.5 mm/s at lead 1). The 2 exclusion pins pass by design, because they pin unchanged behaviour.
- 2026-11-25, lead 0, `flock /tmp/jugglebot-tests.lock nice -n 10 python -m pytest -q -n 3 -m "not nightly" -p no:cacheprovider` over the new file, `tests/ros/test_trajectory_node.py`, `test_install_segment.py`, `test_levelling_frame.py`, `test_hand_lane_stall_host.py`, `test_stream_tuning.py`, `test_trajectory_node_console.py`, `test_trajectory_node_rt_param.py`, `test_trajectory_tilt_map.py`, `test_unified_cycle_levelling.py`, `test_skill_node.py`, `test_choreography_map.py`, `tests/motion/test_skills_executor.py`, `test_skills_schedule.py`, `test_emit_lead_derivation.py`, `tests/sim/test_night_shift_gate.py`, `test_docs_links.py`: **1552 passed, 1 skipped in 2828.65 s** (box shared with other agents).
- 2026-11-25, lead-1 tier, `flock /tmp/jugglebot-tests.lock nice -n 10 python -m pytest tests/motion/test_emit_lead_one_tier.py -q -m nightly -p no:cacheprovider` (inner: the 13 listed files, the new one included, at `JUGGLEBOT_TEST_EMIT_LEAD_KNOTS=1`, `-n 3`): **1 passed in 694.42 s** (the inner run's exit code is the assertion; its count is not printed).
- `tests/sim/test_logbook_index.py` fails until `python -m mapkit gen` regenerates `logbook/INDEX.md` (left to integration per the unit brief); `test_logbook_front_matter.py` 10 passed.
