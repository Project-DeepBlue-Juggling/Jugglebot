---
title: "IDEA-34 prototype: a per-Throw colinear Cup pin for the human Catch behind human_catch_colinear_cup (default off); the offline sweep refuses it on 102 of 103 Throws at the Sitting limits, so it is not flyable as built"
type: feature
date: 2026-12-10
status: complete
phase: "IDEA-34 prototype, held branch offline/idea34-colinear-cup"
related_issues: [IDEA-34]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/juggle_request.py
  - sim/human_catch_gate.py
  - sim/human_catch_lobs_2026-12-09.json
  - tools/probes/human_catch_colinear_sweep.py
  - tests/sim/test_human_catch_colinear.py
  - tests/ros/test_skill_node_nominate.py
  - logbook/2026-12-10-human-catch-colinear-cup.md
  - logbook/INDEX.md
---

# IDEA-34 prototype: the colinear Cup

## Context

Owner, 2026-12-10: "The Cup's axis should point perfectly colinear with the
incoming Ball's velocity" at each human Catch, per Throw, behind a switch,
default off. The Sitting of 2026-12-09 measured that a Level human Catch is
pinned LEVEL at the Catch knot (`compile_human_catch` passes
`receive_tilt=(0, 0)`), so the residual between the Cup axis and the arrival
is the whole arrival angle (median 7.9 deg, 4.0-10.5 over 92 Throws); the 8 deg
held Tilt toward az 36 left 1.5 deg and was the best goal (14 of 15 caught).

## Discussion (written before the code)

**Where the pin is set.** Two routes exist. (a) The receive pin Feeds and
columns Catches already use: `Skill.receive_tilt` -> `CatchTerminal.receive_tilt`
-> `CycleGoals.receive_tilt`, which `cup_realize.tilt_schedule` pins exactly at
the Catch knot while Banking (scaled by `banking_scale`, rate, accel and jerk
bounded) carries the Platform there from the seed and back to level for the
rest terminal. (b) A per-Throw `fixed_tilt`: rejected, because a held window
needs its seed AT the attitude (`HOLD_TILT_SEAM_TOL_RAD`, the pre-tilted wait
REST) and a Throw's attitude is only known after its Fit, inside the Catch
window; it would need a second pre-tilt REST per Throw, which the 0.43-0.6 s
plan lead cannot fit. So route (a): `compile_human_catch(colinear_cup=True)`
sets the pin to `tilt_to_receive(landing_vel)` of the plan-instant Fit, clamped
at `MAX_TILT_DEG` 12 deg. `compile_reload` derives its tilt the same way.

**Re-aim.** The pin rides on the Skill, and the executor builds every re-aim
terminal from the same Skill (`_catch_terminal`: `receive_tilt=skill.receive_tilt`),
so a re-aim keeps the first plan's attitude and moves only the touch-down and
its time. Letting the pin follow each re-aim is mechanically possible (the
splice seam pins tilt and tilt rate, I-PLAN-11) but buys little: over the 103
planned Throws of 2026-12-09 the Fit's arrival direction moved 0.73 deg median,
1.04 p90, 1.22 max between the planned and the final revision (bag
/human_throws). Keeping the first attitude therefore leaves at most ~1.2 deg,
and a re-aim already re-solves with 0.43 s or less to touch-down, where a new
attitude ramp would cost jerk the re-aim cannot afford.

**Clamp.** 12 deg (`MAX_TILT_DEG`, unchanged). No Throw of 2026-12-09 exceeded
10.5 deg, so the clamp never binds there; 3 lobs of 2026-11-30 did (residual
up to 3.3 deg). The LOB line records the residual whenever it binds.

**Held Tilt.** Refused together (`HumanCatchPolicy` raises at goal accept, the
compiler raises too): the held Tilt holds ONE attitude from the pre-tilted wait
REST through the rest terminal, the colinear Cup commands a new one per Throw
from a level wait; `CycleGoals.fixed_tilt` already excludes `receive_tilt`.
Precedence would silently fly one of two settings the operator set.

**Banking.** Composes: Banking scale 1 or 0 both apply; at 0 only the pins
remain (seed level, Catch pin, level rest terminal).

**Return to the wait Site.** Unchanged: the CATCH's rest terminal is level
(the throw pin of a LANDING), and the RETURN REST stays level at its Site
(I-LEVEL-4). No invariant text changes: the colinear window is an ordinary
slewing window with the live levelling lookup (I-LEVEL-3's "every other
window" clause).

**One control cycle at the Catch knot.** No step: the fresh origin seeds knot 0
with the level REST's attitude and zero rate, the Catch knot is pinned, and the
banking branch of `tilt_schedule` is rate- (3 rad/s), accel- and jerk-bounded
between them; the 40 Hz emitter streams the planned knots, so the Legs see the
planned tilt ramp, never a jump. A re-aim splices at a knot with the head's
tilt and rate (I-PLAN-11), same pin. The cost is the ramp itself: a level ->
8 deg -> level excursion inside a 0.4-0.55 s window, about 30 mm of extreme-Leg
stroke each way plus the 1.66 mm/deg centroid lever, which the gate judges.
That is the question the sweep answers.

**The soft-catch match** (found while reading, not changed): with a pin the
Catch's velocity match is the arrival projected onto the pinned axis. A level
pin matches the vertical only, so the Ball's velocity RELATIVE to the Cup at
contact is (v_xy, 0.3 v_z), about 3x the arrival angle off the Cup axis; a
colinear pin matches along the axis and the relative velocity stays colinear.

## Fix

- `schedule.compile_human_catch(colinear_cup=False)`: on, the Skill's
  `receive_tilt` is `tilt_to_receive(landing_vel, 12 deg)`; off, bit for bit.
- `HumanCatchPolicy(colinear_cup=False)`: validated against `tilt_deg`, named
  in the HC-ATTITUDE line. `skill_node` declares `human_catch_colinear_cup`
  (via `_HC_PARAM_NAMES`), passes it to the compiler, and the HUMAN-CATCH-LOB
  line gains `cup_tilt_deg` (the commanded attitude at the Catch knot: pin or
  held Tilt) and `cup_res_deg` (its angle to the final Fit's arrival), for
  every goal, so a Sitting reads the residual per Throw from the log.
- `skills/nominate` takes `colinear_cup=1`; the nomination then plans an
  arrival 12 deg off vertical toward `tilt_az_deg` (`HC_COLINEAR_NOMINAL_DEG`,
  the largest pin), since the vertical nominal arrival would pin level and
  rehearse nothing.
- `sim/human_catch_gate.py --colinear`; `tools/probes/human_catch_colinear_sweep.py`;
  `sim/human_catch_lobs_2026-12-09.json` (103 Throws, plan-instant and final
  Fits, frame validated by the held-8 residual 1.3 deg vs u6's 1.5).

## Outcome: the sweep says not flyable as built

`python tools/probes/human_catch_colinear_sweep.py` (2026-12-10, limits
600/5200/200000/4500, output `temp/probes/human_catch_colinear_sweep/20261210-102544.md`):

| lobs | arm | n | planned | refused | Leg jerk med / max | residual vs final Fit med / max |
|---|---|---|---|---|---|---|
| 11-30 | level | 27 | 16 | SETTLE_SITE 10, LIMIT_JERK 1 | 98.9k / 173k | (plan) 11.2 / 15.3 |
| 11-30 | held8 | 27 | 17 | SETTLE_SITE 10 | 74.4k / 166k | (plan) 4.9 / 8.7 |
| 11-30 | colinear | 27 | 0 | SETTLE_SITE 10, LIMIT_JERK 11, LIMIT_ACC 5, HAND_LIMIT_C2 1 | - | (plan) 0.0 / 3.3 |
| 12-09 | level | 103 | 87 | SETTLE_SITE 10, LIMIT_ACC 5, MARGIN 1 | 97.4k / 150k | 8.0 / 11.7 |
| 12-09 | held8 | 103 | 93 | SETTLE_SITE 10 | 86.3k / 169k | 1.7 / 4.6 |
| 12-09 | colinear | 103 | 1 | SETTLE_SITE 10, LIMIT_JERK 56, HAND_LIMIT_C2 28, LIMIT_ACC 8 | 135k (one) | 0.7 / 1.2 |
| 12-09 | colinear, Banking 0 | 103 | 0 | same | - | 0.7 / 1.2 |

Banking 0 changes nothing, so Banking is not the cause. A diagnostic run
(scratch, 40 lobs) that kept the colinear pin but matched only the vertical
velocity still planned none of the 35 reachable lobs (LIMIT_JERK 18,
HAND_LIMIT_C2 14, median refused jerk 211k), so the lateral velocity match is
not the cause either: the in-window level -> pin -> level attitude excursion
is. This matches the `CycleGoals.fixed_tilt` note that a receive pin at 8 deg
refused LIMIT_JERK 204-295k. No limit was changed.

The held Tilt is the flyable form: one attitude acquired while WAITING,
1.7 deg median residual on 2026-12-09, 93 of 103 planned. The colinear
residual would be 0.7 deg. Next design, for the owner: an adaptive held Tilt
(the RETURN REST slews to the colinear tilt of the running-mean arrival, the
next Catch holds it), which keeps the held-window machinery and moves the
attitude only while WAITING.

## Verification

- 2026-12-10, `flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4 --dist loadfile
  tests/sim/test_human_catch_colinear.py tests/ros/test_skill_node_nominate.py
  tests/motion/test_skills_human_catch*.py tests/ros/test_skill_node_human_catch*.py
  tests/sim/test_*tilt* tests/sim/test_human_catch_gate.py tests/ros/test_skill_node_lock_order.py
  tests/sim/test_logbook_index.py tests/sim/test_logbook_front_matter.py
  tests/sim/test_plans_index.py tests/sim/test_mapkit*.py`: **776 passed, 1 failed in 364 s**;
  the failure was the new nominate test expecting the colinear rehearsal to
  pass. It is refused, consistent with the sweep, and the test now pins that
  refusal. Rerun of that file:
  `flock /tmp/jugglebot-tests.lock python -m pytest -q tests/ros/test_skill_node_nominate.py`
  (2026-12-10): **69 passed in 56.92 s**.
- Consequence: with the switch on, a `human_catch` goal is refused at goal
  accept by its own nomination (I-ADMIT-2), so it cannot move the robot as
  built.
