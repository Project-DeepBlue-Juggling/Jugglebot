---
title: "The joined exchange Throw (I-EXCH-2): with human_exchange_joined on, a lob's Level Catch carries the Throw back to the Partner point as ONE Segment (Dwell 0.70 s, 0.40 s SETTLE tail), checked whole before it is installed; any refusal falls back for that lob to the flown plain Catch and stand-still Throw back. Default OFF, unflown."
type: investigation
date: 2026-12-13
status: complete
phase: "Human Catch"
related_plan: human-partner-juggling.md
related_issues: [IDEA-16, BUG-146, BUG-214]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/juggle_request.py
  - ros_ws/src/jugglebot_interfaces/srv/InstallSegment.srv
  - ros_ws/src/jugglebot/jugglebot/motion/skills/segments.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - sim/human_exchange_gate.py
  - tests/ros/conftest.py
  - tests/ros/test_install_segment.py
  - tests/ros/test_skill_node_joined_exchange.py
  - tests/motion/test_joined_exchange.py
  - tests/ros/test_skill_node.py
  - tests/ros/test_skill_node_check.py
  - tests/sim/test_skills_gate_online.py
  - tools/probes/columns_golden.py
  - plans/active/human-partner-juggling.md
  - logbook/2026-12-13-joined-exchange-throw.md
subsystem:
  - motion
  - ros
  - sim
tags:
  - human-exchange
  - joined-throw
  - I-EXCH-2
---

# The joined exchange Throw (stage 2 of the joined-Throw design)

## What and why

P5 flew on 2026-12-12 with Catch-to-release 1.92 s: the Throw back waited for a CAUGHT verdict and 0.1 s of debounced SEATED (I-EXCH-1), then flew the stand-still MAGAZINE shape. A cascade partner needs a Dwell of 0.45 to 0.70 s. The owner approved design A of the read-only design study (2026-12-12), with six decisions:

1. The Throw is committed with the Catch: one Segment, Catch-to-release = the Dwell.
2. A missed Catch strokes empty and the goal carries on.
3. BUG-146 (the Hand tilt-drop rate) is fixed at its root first (ported onto this branch, cc602c10).
4. The first Dwell is 0.70 s, by parameter; then 0.55 and 0.45.
5. The 0.40 s SETTLE tail is per request, `human_exchange` only.
6. A refused joined plan falls back, for that lob, to the flown path (plain Catch, then the stand-still MAGAZINE Throw back).

Plus: the joined mode is behind a parameter, default OFF, so with it off the node behaves as main does.

What landed, in four commits on `offline/joined-exchange`:

- **A (d399a420):** `InstallSegment.srv` gains `rest_tail_s_set` / `rest_tail_s`; `CatchTerminal.rest_tail_s` (0.30 to 1.0 s, None = the global 0.30 s bit for bit); the emitter echoes the tail it decoded so a stale build is caught by name (`REST_TAIL_NOT_ON_WIRE`, `TILT_NOT_HONOURED`).
- **B to E (1b1253d9):** the pure layer: `schedule.PointThrow`, `executor.joined_exchange_terminal`, `exchange.joined_refusals` (THE I-EXCH-2 verdict), the policy's phase `JOINED`, the nomination walker, the three parameters.
- **This unit:** the node wiring, the nomination keys, the sim gate's joined mode, the tests and this entry.

Parameters (ROS, read at goal accept): `human_exchange_joined` (false), `human_exchange_joined_dwell_s` (0.70), `human_exchange_joined_rest_tail_s` (0.40; a value outside 0.30 to 1.0 s refuses the goal before motion).

## The node, per lob (joined mode on)

1. `_hc_plan` -> `_jx_prepare`: `begin_joined` freezes the Partner point at the claim (the mean already holds this lob's origin) and lists the claim-time reasons (a held Tilt; the point outside the bounds measured from the release xy). Any reason: one `HUMAN-EXCHANGE-JOINED-REFUSED` line and the plain Catch, on the same tick.
2. `_jx_check_and_install`, run by `_hc_service` AFTER `_reload_lock` is released (it blocks on the planner service, as `_hx_install` does): the whole Segment goes to trajectory_node as `check_only` through the P3a `_checker` (the live record, the same seed, limits and fresh-origin lead the install meets). Then, under the lock: `joined_checked` (THE verdict: planned, margin >= 0; not evaluated = `EXCHANGE_JOINED_UNCHECKED`, fail closed). Pass: the schedule is recompiled at the post-check instant (the terminal does not depend on it) and the joined CATCH is swapped in. Refused: the fallback line, then the plain Catch of the same lob.
3. The executor installs the CATCH carrying `then_throw`; `_installer` arms `_pending_event_mono` for the release and `_maybe_announce` publishes the Throw to the Tracker (BUG-214 by construction). The announced physics and I-HX-OWN-1 agree: a Fit of that flight starts at the Cup (`test_the_announced_throw_is_declined_by_the_identity_rule`).
4. `_jx_on_retire`: nothing moved -> `TO_PLAIN`, the plain Catch on the same tick (never counted twice against the goal's cap). Else the per-lob result line now; the policy decision waits.
5. `_hc_service`'s JOINED branch: nothing is planned or installed until the record has ended (release + tail + the fresh-origin margin). Then WAITING at once when ready at W, else the RETURN REST. A CAUGHT verdict can arrive before the release, so this wait is what keeps a next CATCH from splicing onto a Segment still carrying its release.

Log lines (verbatim prefixes): `HUMAN-EXCHANGE-JOINED mode on: ...` at goal start (Dwell, tail, W, the Partner point seed); per lob `HUMAN-EXCHANGE-JOINED-PLANNED id I seq S rev R: lead, Catch at, Throw back to the Partner point (x, y, z) mm, D mm from the release xy, release Tilt T deg, Dwell (Catch-to-release) 0.70 s, tail 0.40 s, margin M; release at t=, at rest at W at t=`; `HUMAN-EXCHANGE-JOINED-REFUSED id I seq S: CODE: text; ...; falling back to the stand-still Throw back (...)`; `HUMAN-EXCHANGE-JOINED-RESULT id I seq S: CAUGHT and thrown ... | MISSED (MISSED_CATCH): the Hand stroked empty and the goal carries on | NOT CONFIRMED by the cup history ...`; `HUMAN-EXCHANGE-JOINED-DONE: ...`; the goal's result line gains `joined: N Segments flown, N caught and thrown, N empty strokes (missed), N not confirmed; N fallbacks to the stand-still Throw back (CODE n, ...)`.

**A Stop mid-window (read in code, unflown).** While the joined CATCH's executor is live, the Stop takes the executor path: `_maybe_hold_pending_event` -> `_stop_with_rest` -> `stop_terminals`. The joined CATCH is not "carried" (it releases at its own Site), so it offers 'before' (a REST at the Landing xy, Level, no Throw) when the release is at least `LEAD_S + MIN_WINDOW_S + STOP_BEFORE_MARGIN_S` ahead, else 'after' (the Throw completes, rest at W), else the legacy `trajectory/hold`. After the executor has retired (phase JOINED, record still streaming), the Stop holds a release still ahead with `trajectory/hold`, as THROWING does (new `hc_phase == JOINED` branch).

**Nomination (nothing moves):** `human_exchange,joined=1,dwell_s=0.70` (also `0.55`, `0.45`; optional `tail_s=`). Under `joined=1`, `dwell_s=` is the joined Catch-to-release, not the MAGAZINE's seat Dwell. The reply lists every one of the 9 cells (`OK joined ...` / `REFUSED joined ...`) with Catch-to-release, release Tilt and margin, every reason at once. `joined=` or `tail_s=` on another Pattern, or `tail_s=` without `joined=1`, is refused by name.

## Discussion

**Why commit the Throw with the Catch.** The 1.92 s has two structural parts: 0.67 s of waiting for the verdict and the debounced seat, and 0.91 s of MAGAZINE shape. Only committing with the Catch removes both, and it reuses the contract Columns already flies (one window, caught-xy release, rest-terminal, an empty stroke on a miss).

**What was ruled out:**
- **Design B** (Throw after a fast seat, two Segments): it tops out near 0.95 s Catch-to-release, because a Throw split from its Catch is infeasible in short windows (the 480-cell grid of 2026-09-12, re-confirmed by the design probe). A dead end for the cascade.
- **A global `REST_TAIL_S` of 0.40 s:** it would move every Columns plan. The tail is per request (decision 5): every other install is bit-identical.
- **Checking in-process instead of through the service:** a solve in skill_node holds the GIL for the whole node, and the record-seeded check is what the install will actually meet.
- **Checking under `_reload_lock`:** the response is delivered on the helper node, so it would not deadlock. But it would park every `_on_human_throw` callback for the length of a solve.

**Tradeoffs accepted:**
- **An empty stroke near a person** (decision 2). The Hand strokes and the Platform tilts about 10 deg with no Ball after a miss. The owner ruled no person-in-reach rules (2026-11-18).
- **No PRE cue.** The MAGAZINE's 0.8 s PRE carry warned the owner a Throw was coming; the joined Throw goes 0.70 s after touch-down with no cue.
- **The OWN_THROW window opens at the commit,** about 0.6 s before touch-down. A second person lob first seen in it is declined `OWN-THROW-BACKSTOP`. Harmless at one Ball; it matters at P8, where the identity rule alone should decide.
- **The re-aim choice (doubt b).** A re-aim re-solves the whole window with the release instant, target and rest frozen and the release at the re-aimed caught xy, gated only by the install's hard limits. The I-ADMIT-1 margin and the release-xy bound are checked at the claim only. Acceptable for a first flight, not a defect:
  - a re-aim moves the Catch by at most `reaim_authority_mm` (50 mm), once per lob (`max_reaims_per_throw` 1);
  - the walked Catch box (plus or minus 100 mm) is admissible at every cell (margins 0.149 to 0.511);
  - the hard gate plus the firmware's `MAX_DEVIATION` Guard remain the safety authority;
  - declining a re-aim would keep a release xy where the Ball no longer is, which is worse.
  - It can still carry the point at most 50 mm past the 700 mm guard. If that shows on hardware, re-check `joined_refusals(require_check=False)` in `reaim_target` and decline that re-aim.

**The 700 mm far bound from the release xy (doubt a).** The owner's 2026-12-11 ruling stands: keep 700 mm, stand closer, the bound is a guard, never widened. A cell "away r" from the Partner bearing is out when d + r > 700 mm, where d is the Partner distance from W. Left and right cells are at sqrt(d² + r²).

| Partner distance d (2026-12-12 Sitting) | Cells of 9 inside 700 mm | Out |
|---|---|---|
| 567 to 600 mm | 9 of 9 | none |
| 600 to 640 mm | 8 of 9 | away 100 |
| 640 to 677 mm | 7 of 9 | away 60, away 100 |

Every out-of-bound lob falls back at the claim (no solve) to the flown MAGAZINE path (`test_a_point_outside_the_release_bound_falls_back_at_the_claim`). The operator's stand-closer hint applies.

**I-EXCH-1's wording (doubt c)** now names I-EXCH-2's joined Throw as its ONE exception, installed only under I-EXCH-2's own admissibility verdict. With the mode off, and for every lob handed back, it governs unchanged. Nothing it forbade is now allowed without a gate.

## Verification

**Sim gate** (`sim/human_exchange_gate.py --joined`). The pass lines were stated before the first joined run and were not moved after it:

| Line | Criterion |
|---|---|
| J1 | every real lob caught |
| J2 | no fallback except the bound codes |
| J3 | every injected miss strokes empty, with no Attempt end |
| J4 | joined crossing at the Partner point: p50 at most 10 mm, max at most 30 mm |
| J5 | measured Catch-to-release within 0.025 s of the Dwell |
| J6 | release to WAITING at most 0.50 s |
| J7 | the own Ball is never planned; every decline is by the identity rule |

2026-12-12, `python sim/skills_gate.py --pattern human_exchange --joined --seeds 0 1 2 3 4 --n-throws 10 --inject-miss-every 5 --verbose`: **FAIL, 3 of 7 lines pass**.

| Line | Result | Measured |
|---|---|---|
| J1 | ok | 40 of 40 real lobs caught |
| J2 | FAIL | 19 joined Segments on 50 lobs; 31 lobs fell back: `EXCHANGE_JOINED_PLAN` 14 (`LIMIT_JERK` 7, `LIMIT_ACC` 6, `HAND_LIMIT_ACC` 1), `EXCHANGE_JOINED_MARGIN` 9 (margins -0.100 to -0.001), `EXCHANGE_POINT_TOO_FAR` 8 (707 to 760 mm). 27 of the 31 were then thrown by the MAGAZINE; the other 4 were injected misses. |
| J3 | FAIL | 6 of 10 injected misses were joined and stroked empty with no Fault; the other 4 had fallen back to the plain Catch. No seed ended its Attempt: all 5 end WAITING. |
| J4 | FAIL | joined crossing p50 16.7 mm, max 18.5 mm, crossing about 12 ms early. The MAGAZINE Throws of the same run: p50 about 8 mm, 3.7 ms. |
| J5 | ok | Catch-to-release planned 0.70 s, measured error at most 0.018 s |
| J6 | FAIL | release to WAITING 2.27 s, p50 and max |
| J7 | ok | own Ball planned 0 times; 80 declines, all 80 by identity |

What the numbers say:
- **The joined Segment is admissible only near W.** The gate's Catch seeds are W and four corners at (+-110, +-110) mm, 160 to 200 mm from W. The walked box is +-100 mm. Seed 0 (at W) joined every lob; at the corners the joined plan refuses or sits under the margin, and the fallback took each lob without an end.
- **The joined record ends with the Hand at the stroke bottom** (-0.001 rev against REST 0.061 rev). The ready-at-W rule (0.05 rev) therefore always runs the RETURN REST, on the node exactly as in the sim (`_hx_ready_at_w`). Safe, but it costs about 1.45 s per lob.
- **The 12 ms early crossing** is systematic for the STEADY-window release in sim. Not investigated here.

**Tests:**
- 2026-12-12, `python -m pytest -q tests/ros/test_skill_node_joined_exchange.py`: **15 passed** in 2.59 s.
- 2026-12-12, `python -m pytest -q tests/motion/test_joined_exchange.py tests/ros/test_skill_node_human_exchange.py`: **50 passed** in 552.67 s, with the node wiring in. This is the parameter-off path; the existing human_exchange node tests were not edited.

**Full gate (2026-12-12, `./run_tests.sh --full`: 227 failed, 13296 passed).** The new `Skill.point_throw` and the two `InstallSegment` fields broke the Columns golden (218) and the installer-request pin (4); both were resolved by those tests' own procedure (`point_throw` joins `_OMITTED_WHEN_NONE` in `tools/probes/columns_golden.py`, the fixture untouched and every case still bit for bit; the request pair is listed at its rosidl defaults), so Columns records are unchanged. The other four were the 270 mm Hop and the +30 mm biased-plant hop no longer refusing: bisected to the BUG-146 port (cc602c10), every refusal on main was `HAND_LIMIT_C2` (5.09 and about 4.9 rev/s^2 over the 4.5 tolerance, jerk margins +0.25 and +0.32), the drop-rate kink that commit removes, so the tests now use a 290 mm Hop refused on real Leg limits and pin that no gate refusal is `HAND_LIMIT_C2`.

## Unflown

All of it. Not shown on hardware:
- the joined plan on the robot;
- an empty stroke;
- a Stop mid-window;
- the 0.40 s tail's un-tilt;
- the release at 650 mm from a STEADY window (the QP Hand overshoot class, BUG-211, may show);
- a late-seating rim Ball tilted by the Dwell.

Both ROS packages need `colcon build` (the srv changed).
