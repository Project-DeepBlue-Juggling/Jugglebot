---
title: "IDEA-34: the adaptive held Tilt for the human Catch behind human_catch_adaptive_tilt (default off): one juggling attitude that follows the running mean arrival, changed only by the RETURN REST (I-LEVEL-5); the per-Throw colinear pin is withdrawn"
type: feature
date: 2026-12-10
status: complete
phase: "IDEA-34 adaptive held Tilt, held branch offline/idea34-adaptive-tilt"
related_issues: [IDEA-34, BUG-176, BUG-146, FEAT-74]
related_plan: tilted-frame-cup-solver.md
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/juggle_request.py
  - sim/human_catch_gate.py
  - tools/probes/human_catch_colinear_sweep.py
  - tests/sim/test_human_catch_adaptive_tilt.py
  - tests/ros/test_skill_node_human_catch_adaptive.py
  - tests/ros/test_skill_node_human_catch.py
  - tests/ros/test_skill_node_nominate.py
  - plans/active/tilted-frame-cup-solver.md
  - logbook/INDEX.md
---

# IDEA-34: the adaptive held Tilt

## Context

The owner, 2026-12-10, after reading the colinear-Cup prototype
(`2026-12-10-human-catch-colinear-cup`): the Cup should NOT swing level ->
colinear -> level for each incoming Ball. "The Platform should tilt during the
return move to match the average arrival so far." In three-ball juggling with a
human partner, the human's Throws arrive at similar angles and Jugglebot's own
Throws to the partner should leave at about the same angle, so the Platform
should hold about that one throw/catch attitude all the time. This reverses
decision D6 of `plans/active/tilted-frame-cup-solver.md` ("no adaptive Tilt";
the plan now records the reversal and why).

## Discussion (written before the code)

**Why the per-Throw pin was withdrawn.** The morning's switch
`human_catch_colinear_cup` pinned each Catch knot to the Throw's own colinear
tilt through the receive-pin route. Its sweep planned 1 of 103 lobs of
2026-12-09 and 0 of 27 of 2026-11-30 (LIMIT_JERK, HAND_LIMIT_C2, LIMIT_ACC). A
diagnostic run that matched only the vertical velocity still planned 0, so the
cost is the attitude excursion inside the Catch window. It also does not
match what the owner meant. The switch, its nomination key
(`colinear_cup`, `hc_colinear_cup`, `HC_COLINEAR_NOMINAL_DEG`), its
`compile_human_catch` argument and its tests are removed. Kept: the LOB fields
`cup_tilt_deg` / `cup_res_deg` (now the held attitude and its residual on every
goal) and the sweep probe.

**1. Where the attitude lives and when it may change.** In the policy
(`HumanCatchPolicy._attitude`, read by `held_tilt_rad()`). It changes in ONE
place, `begin_return`, which the node calls only when it compiles a RETURN
REST, with no Ball committed. The opening REST acquires the prior. The
`TILT_PIN` re-seat (`begin_reseat`), observing a Throw, and a CATCH never
change it. Seam identity: the node compiles the RETURN REST with
`rest_tilt = held_tilt_rad()` and every later CATCH with
`fixed_tilt = held_tilt_rad()`, and nothing reassigns it in between, so the
two are the same float pair, bit for bit on the wire. I-LEVEL-3 (the frame) and
I-LEVEL-4 (levelled at the Site) are unchanged: the held Catch inherits the
REST's frame as before. Only the attitude value moves, and only at a RETURN.
That is what a constant held Tilt already does. BUG-176 showed that a seed/pin
gap of 0.06-0.24 deg refuses most held Catches; this design leaves no gap
because no second computation exists.
*A Throw during a slewing RETURN.* Decided: **hold**, which is today's rule
and needs no code. The policy plans only from WAITING, and `return_done`
enters WAITING once the REST is at rest. A revision-0 event that arrives
during RETURNING is declined as BUSY (a test pins this). So a Catch is never
planned from a moving attitude. The planner cannot do that today anyway: a
`fixed_tilt` window needs its seed at the attitude ("dynamic tilt" refused).
*A refused RETURN REST* (nothing moves) ENDS the Attempt: either the
compile refuses (`HC_RETURN_UNSCHEDULABLE`) or the planner refuses at the
executor, where `_hc_on_retire`'s `elif code:` branch calls `_hc_close` and
HC-LEVEL-ON-END levels from the previous terminal. Neither reaches WAITING, so
no CATCH follows and `TILT_PIN` cannot occur. (This entry first claimed the
next CATCH would refuse `TILT_PIN` and re-seat; the audit showed the code does
not do that, and a node test now pins the real behaviour.) A rollback hook was
not built: the Attempt cannot loop, and the sweep plans every RETURN REST.
*Superseded the same day by the owner:* a refused RETURN REST that retilted
now rolls the attitude back and carries on; see "Rollback (owner,
2026-12-10)" below.

**2. The estimator.** A running mean of arrival DIRECTION: unit vectors of
each Throw's final Fit velocity, or of the planned Fit when the Throw ended
without a later Fit. Averaging unit vectors weights a fast lob the same as a
slow one, and it avoids averaging azimuth angles across a wrap. The prior is
the reversed Cup axis at `tilt_deg` / `tilt_az_deg`, weighted
`adaptive_prior_n` Throws. The target is `tilt_to_receive(mean)`, clamped at
`MAX_TILT_DEG` = 12 deg (unchanged). Defaults from the data: the 103 Throws
of 2026-12-09 scatter 1.95 deg rms about their mean, and the seven per-goal
means spread about 1 deg. The mean of four Throws is good to about 1 deg, so
**prior weight 4**. **Deadband 0.5 deg**: once the mean has converged, a new
Throw moves it by about 2/(4+k) deg, so the attitude goes quiet. Missing by
0.5 deg costs little against 1.95 deg of per-Throw scatter. **Step 2 deg
per RETURN**: this limits what a wild Throw (or the 2026-11-30 scatter, 4.9
deg rms) can do to the next Catch. Feasibility (point 3) did not set it: a
step this size is nowhere near any limit. Persisting the learned attitude
across goals or Sittings is proposed, not built. The partner's mean could be
written beside the human-Catch Memory and offered as the next goal's prior.
It is not built because it needs a partner identity, and the prior parameters
already let the owner carry it by hand.

**3. Feasibility of a RETURN REST with a tilt change.** The RETURN REST is
at least `PRETILT_S` = 1.0 s whenever it ends tilted
(`_hc_rest_schedule`). A 2 deg step on a quintic smoothstep over 1.0 s peaks
at 1.875 * 0.0349 = 0.065 rad/s, 5.77 * 0.0349 = 0.20 rad/s^2 and
60 * 0.0349 = 2.1 rad/s^3. Through the 219 mm Platform radius that is about
14 mm/s, 44 mm/s^2 and 460 mm/s^3 of Leg motion, against the Sitting limits
of 600 / 5200 / 200000. The Cup lever adds 1.66 mm/deg (3.3 mm) of lateral
shift, which the centroid compensates. Walk of one RETURN: the Catch ends at
its rest terminal at attitude A and touch-down xy. `begin_return` sets
A' = A + step, the REST is compiled to the wait Site at A' and planned from the
Catch's terminal state, so knot 0 is the seed's commanded attitude A.
Over 1 s it smoothsteps xy and the attitude together (the same REST shape
the opening pre-tilt flies, level -> 8 deg). It is gated at install like
every REST, and it ends at rest at A'. The next CATCH is compiled with
`fixed_tilt = A'` and seeded on that rest. The sweep measured the RETURN
RESTs at 797 mm/s^2 / 33.5k mm/s^3 max (the xy return dominates; it exists
today), 93 of 93 OK.

**4. Goal end and Banking.** HC-LEVEL-ON-END (I-PLAN-19) is unchanged. It
levels from the last accepted install's terminal attitude, whatever the goal
reached (a test runs the cancel and count exits with the switch on). Banking
is as today, decided per window by the attitude. Under a non-level held
attitude the window has no Banking (`fixed_tilt`). From a Level prior, the
Catches before the first retilt are Level Catches with `banking_scale`, and
after the attitude leaves level, Banking is off.
`HumanCatchPolicy.tilted` is the live attitude's non-zero test under the
switch, so the terminal record and the level-on-end start as soon as the
attitude leaves level. An adaptive attitude never returns to exactly level
mid-Attempt: a zero step target holds the current attitude, because the
untargeted level REST is not the smooth slew.

**5. The Throw side (no code).** A Throw from this attitude would read
`held_tilt_rad()` as its release tilt, so the Platform would stay at the
juggling attitude from Catch to Throw. Today's planner already has the hook.
`unified_cycle` sets `throw_tilt = hold` when a window holds a tilt (line
~2590, the Feed's held-axis Throw), and `_throw_tilt_from_velocity` pins the
release to the release velocity otherwise (`magazine_throw` carries
`throw_tilt` too). The known risk is **BUG-146**: an aimed Throw from a level
rest is refused HAND_LIMIT_C2 past about 6.3 deg of release tilt. A release
from a rest already held at the juggling attitude is a different case (no
level -> tilt swing in the window), and that is the case to probe first. It
is not tested here. human_catch has no Throws.

**Rejected alternatives.** (a) The per-Throw pin, above. (b) A per-Throw
`fixed_tilt` reached by a pre-tilt REST before each Catch: the 0.43-0.6 s
lead has no room for a 1 s REST. (c) Averaging the last N Throws only (a
window) instead of a cumulative mean with a prior: noisier once converged,
and the prior already gives the early weighting. With the deadband it is not
needed.

## Fix

- `motion/skills/human_catch.py`: `HumanCatchPolicy` takes `adaptive_tilt`
  (False), `adaptive_prior_n` (4.0), `adaptive_max_step_deg` (2.0) and
  `adaptive_deadband_deg` (0.5). It also gets `observe_arrival`,
  `mean_arrival_dir`, `adaptive_target_rad` and
  `_retilt`. `_retilt` is called only from `begin_return` and sets
  `retilt_log` (`HUMAN-CATCH-ATTITUDE throws=<k> mean_arrival=<deg> deg az
  <deg>: <old> -> <new> (step <deg>[, step-bounded]), last Catch residual
  <deg>`). `held_tilt_rad()` / `tilted` read the live attitude under the
  switch, and are unchanged off. `attitude_text` names it. The colinear
  switch is removed; the LOB fields are kept.
- `skill_node.py`: the four parameters `human_catch_adaptive_*` (through
  `_HC_PARAM_NAMES`). Each Throw's end feeds `observe_arrival` (final Fit,
  else the aim). The RETURNING branch logs `retilt_log`. The colinear
  parameter and nomination key are removed.
- `schedule.py`, `nominate.py`, `juggle_request.py`: the colinear changes
  are reverted.
- `sim/human_catch_gate.py`: `adaptive=True` replays lobs in order as one
  Attempt (CATCH from the last RETURN REST's terminal at the held attitude,
  then the RETURN REST at the stepped attitude); `--adaptive`.
- `tools/probes/human_catch_colinear_sweep.py`: the arms `adaptive8` and
  `adaptive0` and a convergence table replace `colinear*`.
- `INVARIANTS.md`: new row I-LEVEL-5 (one change point, the seam identity,
  BUSY during RETURNING, a refused RETURN REST ends the Attempt; amended by
  the Rollback below).

## Outcome: the sweep

`python tools/probes/human_catch_colinear_sweep.py`, 2026-12-10, Sitting
limits 600/5200/200000/4500,
`temp/probes/human_catch_colinear_sweep/20261210-113448.md`:

| lobs | arm | n | planned | refused | Leg acc med/max | Leg jerk med/max | residual plan med/max | residual final med/max |
|---|---|---|---|---|---|---|---|---|
| 11-30 | level | 27 | 16 | LIMIT_JERK 1, SETTLE_SITE 10 | 1784/4754 | 98.9k/173k | 11.2/15.3 | - |
| 11-30 | held8 | 27 | 17 | SETTLE_SITE 10 | 1760/4858 | 74.4k/166k | 4.9/8.7 | - |
| 11-30 | adaptive8 | 27 | 17 | SETTLE_SITE 10 | 1770/4558 | 74.8k/166k | 4.7/9.1 | - |
| 11-30 | adaptive0 | 27 | 17 | SETTLE_SITE 10 | 1746/4748 | 91.0k/164k | 6.3/12.2 | - |
| 12-09 | level | 103 | 87 | LIMIT_ACC 5, MARGIN 1, SETTLE_SITE 10 | 1983/4461 | 97.4k/150k | 8.3/12.7 | 8.0/11.7 |
| 12-09 | held8 | 103 | 93 | SETTLE_SITE 10 | 1978/4812 | 86.3k/169k | 1.6/4.7 | 1.7/4.6 |
| 12-09 | adaptive8 | 103 | 93 | SETTLE_SITE 10 | 1983/4815 | 85.4k/168k | 1.8/4.9 | 1.7/5.1 |
| 12-09 | adaptive0 | 103 | 92 | MARGIN 1, SETTLE_SITE 10 | 1970/4684 | 83.1k/167k | 2.3/9.7 | 2.0/9.8 |

| lobs | arm | residual med: first 10 / rest / last 10 | attitude first -> last | retilts | step med/max deg | RETURN REST | RETURN Leg acc/jerk max |
|---|---|---|---|---|---|---|---|
| 11-30 | adaptive8 | 5.1 / 6.0 / 3.3 | 8.0 -> 9.7 | 4 | 0.82 / 2.00 | OK 17 | 635 / 26.7k |
| 11-30 | adaptive0 | 7.4 / 6.3 / 4.1 | 0.0 -> 8.5 | 9 | 0.65 / 2.00 | OK 17 | 633 / 26.6k |
| 12-09 | adaptive8 | 2.2 / 1.5 / 1.6 | 8.0 -> 8.0 | 5 | 0.54 / 0.83 | OK 93 | 797 / 33.5k |
| 12-09 | adaptive0 | 2.5 / 2.1 / 1.6 | 0.0 -> 7.7 | 10 | 0.59 / 1.96 | OK 93 | 796 / 33.5k |

Read: the adaptive attitude plans exactly as the held 8 deg does (93/103,
17/27), and every RETURN REST plans, far inside the limits. On 2026-12-09
the 8/36 prior was already the partner's mean (7.95 deg), so adaptive8 only
matches held8 (1.7 deg median). It earns its keep when the prior is wrong:
from a Level prior it converges to 7.7 deg and the last-10 residual is 1.6
deg. On the wider 2026-11-30 set (mean 10.3 deg) it walks 8 -> 9.7 deg and
the last-10 residual falls to 3.3 deg. The 10 SETTLE_SITE refusals are the
reach box, independent of attitude. Planning only: no rim or bounce-out
model, so nothing here says a Catch is more likely.

## Rollback (owner, 2026-12-10)

Owner decisions on the open questions, the same day:

- **A refused return move rolls the attitude back and carries on**, not end
  the goal. When the `begin_return` that compiled a RETURN REST CHANGED the
  attitude and that REST is refused with nothing moved, the policy restores
  EXACTLY the previous attitude (`HumanCatchPolicy.rollback_retilt`, the
  tuple the last installed REST ended at, where the Platform is) and the node
  re-issues the RETURN REST once at it, to the same xy: the REST a fixed-Tilt
  goal would have sent. One line, `HUMAN-CATCH-ATTITUDE-ROLLBACK <code> at
  <compile|install>: <new> -> back to <old>`. One retry per RETURN (the undo
  is consumed); a second refusal ends the Attempt exactly as before, and so
  does a refused RETURN that did not retilt (a fixed-Tilt goal is bit for bit
  unchanged: `_retilt` never records an undo with the switch off). The
  estimator keeps its Throws, so the next RETURN may step again, bounded from
  the restored attitude.
- **Step stays 2 deg** per RETURN.
- **No persistence across goals**: each goal adapts afresh from the prior,
  because the owner will throw from different positions in different goals.
  The persistence proposal in point 2 above is dropped.

The two refusal sites, from the code:

- *Compile* (`_hc_rest_schedule` raises in `_hc_service`'s RETURNING
  branch): nothing was built or sent. The same tick rolls back and compiles
  again; a second raise ends `HC_RETURN_UNSCHEDULABLE` as before. The
  hand-lift refusal (`_opening_rest_period`) does not depend on the attitude
  and still ends at once.
- *Install* (the RETURN REST's executor ended with a code): rolled back only
  when the executor holds NO accepted install and the code is in the new
  `human_catch.ROLLBACK_CODES` (`CONTINUE_CODES` less `MISSED_CATCH` and
  `NO_LANDING`: the planner's and the node's "cannot be flown" refusals).
  What makes that safe, checked: the executor's REST dispatch copies the
  installer's `InstallResult` (`executor._dispatch`, `end_code = res.code`
  when not accepted); the installer returns `accepted=False` either before
  sending (stale state, missing wire field) or from the emitter's answer,
  and `trajectory_node._reject_segment` fills the refusal with "THE ACTIVE
  PLAN IS UNTOUCHED". The two refusals that may be streaming,
  `TILT_NOT_HONOURED` (the emitter accepted, the honoured tilt is skewed) and
  `SERVICE_TIMEOUT` (nobody knows), are outside the set, as are STOPPED,
  ABORTED_* and every REJECTED_* precondition: those end the Attempt as
  before. `_hc_note_terminal` records no terminal for an unaccepted install,
  so HC-LEVEL-ON-END after a later end still starts from the last installed
  REST. `_hc_on_retire` (under `_reload_lock`) only restores the tuple and
  sets `return_retry` / `return_due`; the RETURNING branch of `_hc_service`
  (the same tick, the same lock order as every RETURN) compiles the retry
  without a second `begin_return`. No new lock, no re-entry.

The seam identity after a rollback: the retry REST's `rest_tilt` and the next
CATCH's `fixed_tilt` both read `held_tilt_rad()`, the restored tuple, so they
are the same floats on the wire (pinned bit for bit by the node tests at both
sites). `sim/human_catch_gate.py` mirrors the rule (a refused retilted RETURN
REST is re-planned once at the restored attitude and the sequence goes on;
`HumanCatchGate.rollbacks` counts them).

Tests: `tests/sim/test_human_catch_adaptive_tilt.py` (restores exactly once
per RETURN, keeps the estimator and steps again; a no-op without a retilt,
after `return_done` and for a re-seat; the code set; the sim gate carries on)
and `tests/ros/test_skill_node_human_catch_adaptive.py` (the install site and
the compile site each roll back and the next CATCH holds the installed REST's
tilt bit for bit; the next RETURN retilts again; a second refusal at either
site ends the Attempt with one rollback line; a refused RETURN that did not
retilt, a fixed-Tilt goal and a retilted `SERVICE_TIMEOUT` end it as before).
The old test `test_a_refused_return_rest_ends_the_attempt_and_installs_nothing_after`
became the parametrized `test_a_refused_return_rest_that_cannot_roll_back_ends_the_attempt`.

Verification, 2026-12-10: `flock /tmp/jugglebot-tests.lock python -m pytest
-q -n 4 --dist loadfile tests/sim/test_human_catch_adaptive_tilt.py
tests/ros/test_skill_node_human_catch_adaptive.py
tests/motion/test_skills_human_catch*.py tests/ros/test_skill_node_human_catch*.py
tests/sim/test_human_catch_gate.py tests/sim/test_*tilt*
tests/ros/test_skill_node_lock_order.py tests/sim/test_logbook_index.py
tests/sim/test_logbook_front_matter.py`: **447 passed in 176.03 s**. This
paragraph was written after that run (frontmatter unchanged).
`./run_tests.sh --full` is still owed before this branch is flown.

## Verification

2026-12-10, `flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4
--dist loadfile tests/sim/test_human_catch_adaptive_tilt.py
tests/ros/test_skill_node_human_catch_adaptive.py
tests/motion/test_skills_human_catch*.py tests/ros/test_skill_node_human_catch*.py
tests/ros/test_skill_node_nominate.py tests/sim/test_*tilt*
tests/sim/test_human_catch_gate.py tests/ros/test_skill_node_lock_order.py
tests/sim/test_logbook_index.py tests/sim/test_logbook_front_matter.py
tests/sim/test_plans_index.py tests/sim/test_mapkit*.py`: **784 passed in
429.76 s**. An earlier run of the two new files failed once on a wrong
attribute in the new node test (`Skill.frame_at_site` does not exist), which
was fixed in the test. `./run_tests.sh --full` is owed by the orchestrator
(the change touches `sim/` and `ros_ws/`).

Not flown. A Sitting must fly it (see the IDEA-34 Item).

**Full gate on the final tip (rollback included).** 2026-12-10, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q` on `c18dab9d`: **RESULT: PASS** (parallel phase 977 s with rc=0, serial phase 78 s with rc=0, 1055 s in total). One `audit-reporter` pass on the pre-rollback code found 0 behaviour findings; its three narrative findings were applied in `6467c32c`.
