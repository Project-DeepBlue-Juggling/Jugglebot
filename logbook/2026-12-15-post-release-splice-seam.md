---
title: "The Hand C2 refusals 0.08-0.135 s after a joined exchange release were a seam artefact (the BUG-223 class): I-PLAN-20 states the seam Hand rate, the chained exchange's Delta floor falls from 0.59 to 0.515 s; unflown"
type: bugfix
date: 2026-12-15
status: complete
phase: "Offline after the Sitting of 2026-12-14"
related_plan: human-partner-juggling.md
related_issues: [FEAT-87, BUG-223, BUG-146]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - tests/motion/test_splice_seam_hand_rate.py
  - tests/motion/test_post_release_splice_seam.py
  - tests/motion/test_chained_exchange.py
  - tests/motion/test_chained_walk.py
---

## Summary

The owner asked for Delta 0.45-0.59 s back in the chained exchange (FEAT-87; Delta = lob C's touch-down minus the robot's release of Ball B). The lead rule of 2026-12-15 held C's plain Splice at least 0.15 s after B's release because Splices 0.08-0.135 s after it were refused `HAND_LIMIT_C2`. That refusal was an artefact of one stored number, the seam Knot's Hand rate, and is the same root cause as BUG-223. With the Night Shift's BUG-223 fix brought onto this branch and stated as a contract (I-PLAN-20), every Knot from the release Knot + 3 on is spliceable. The chain's parameters now put the Splice 0.075 s after B's release and the Delta floor at **0.515 s** at the p90 solve latency of 0.150 s (0.48 s at 0.115, 0.445 s at 0.08; the policy carries the p90 number). 0.515-0.59 s is back; 0.45-0.515 s is not, and what stands between is listed under "What is left to 0.45 s". Unflown, default off.

## Symptom

Real planner, wait Site, Dwell 0.45 s, B planned at latency 0.115 s, the launch release shape (continuous). B's record is 51 Knots, releases at Knot 34 at 8.63 deg of Tilt, and declares no release step. C's plain Catch for Delta 0.52 s spliced at Knot 38 (0.105 s after the scheduled release) was refused: "peak hand knot-acceleration discontinuity 5.493822 rev/s^2 > 4.500000 (1e-03 x hand_acc_limit 4500)". The same request spliced at Knot 40 planned.

At Knot 38 before the fix (`scratchpad/deb9/seam/dump.py`, uncommitted):

| quantity | value |
|---|---|
| Hand position, B's record / head / new Segment | 9.946556944 rev in all three (bitwise) |
| Hand rate in B's own plan (its spline) | -18.411415 rev/s |
| Hand rate of the new Segment's own Knot 0 (dropped by the join) | -18.404626 |
| Hand rate the join installed (3-Knot window) | -18.374125 |
| Hand rate that is C2 against Knots 37 and 39 as carried | -18.391294 |
| Hermite acceleration left / right of Knot 38 | -466.030 / -471.523 rev/s^2 |
| step at Knots 37 / 38 / 39 | -2.983 / -5.494 / -2.440 rev/s^2 |

## Discussion

**Real or artefact.** The question was whether the Hand would be asked for a discontinuous acceleration (then the gate is right and the motion must change) or whether the plan's bookkeeping misdescribes a smooth motion. It is the second. The Knot positions on both sides of the seam are the ones two separately gated plans produced, and the seam position is bitwise the head's. The acceleration is -466 rev/s^2 on one side and -472 on the other: the 5.49 rev/s^2 "step" is 0.12 % of the Hand limit and 1.2 % of the local acceleration. It comes entirely from the seam Knot's stored rate being 0.0172 rev/s (0.09 %) away from the rate the two neighbouring Knots are smooth against. The gate rebuilds each span as a Hermite cubic from (position, rate), so a rate error dv at one Knot reads as 8 dv / dt = 320 dv of acceleration step there: 320 x 0.0172 = 5.49. Put the C2 rate in and the step at the seam is below 1e-11 rev/s^2, with nothing else changed.

**Where the wrong rate came from.** `unified_cycle._seam_velocity` re-derives the seam Knot's rates from a 3-Knot `decompose` window, because the head's stored rate at that Knot was differenced against a tail the Splice discards. For the pose channels that window is exact (central differences). Since BUG-146 a tilted series' Hand rate is a clamped cubic spline over the whole series; inside a 3-Knot window the spline's ends are pinned to one-sided differences, so its middle value matches neither the head's spline nor the new Segment's. The miss grows with the Tilt rate and the Hand's jerk, which is why it peaked in the 0.08-0.135 s after a tilted release: the Hand is coming off its post-release peak (rate -2.7 to -29 rev/s over three Knots) while the Platform un-tilts from 8.2 to 7.1 deg.

**What was ruled out.** (1) The seed: the new Segment is seeded with the cup's position, velocity and acceleration and the tilt's value and rate at the Knot, all exact; the Hand rate is an output of the realisation, never a seed input. (2) The release step (C-HAND-5): the launch default is the continuous release, B's plan declares no step, and the seam is 3 or more Knots after the release. (3) A mix of tilted-frame and Level representations: the positions agree bitwise, and the pose rates are identical under the old and the new rule. (4) A real limit: B's own plan has 0.000 step at the same Knots, and the new Segment's own Knots are C2 from its Knot 1 on.

**Why the spans mattered.** The earlier map read "refused for Delta >= 0.50 s". The miss depends on the new Segment's first Knot, i.e. on how long the Catch has to travel: over Knots 37-39 the window's miss is 0.0005-0.006 rev/s at a 0.30 s span (step 0.2-2.0, accepted) and 0.015-0.018 at 0.42-0.50 s (step 4.8-5.7, refused). At Knot 40 it is 0.011 (3.5, accepted), below 0.005 from Knot 41, below 0.0003 from Knot 46 where the Tilt is under 1 deg.

**The same root cause as BUG-223, not a neighbour.** BUG-223 was filed for REST Splices into an aimed Throw's Tilt slew (0.0098 rev/s, 3.39 rev/s^2). The Night Shift fixed it on `night-shift/2026-12-15-BUG-223`: the seam Hand rate is the 3-Knot clamped spline over the joined Hand Knots with the ends pinned to the rates the two neighbours carry. That rule is exactly "C2 at the seam against what the plan carries", and it removes this refusal with no further change, so the fix here is that fix (cherry-picked, commits listed below) rather than a second one for the same seam.

**Why this rule and not another.** (a) The whole-joined-series spline: the neighbours do not carry it (Knot k_s-1 keeps the head's rate, already on the wire or about to be; Knot k_s+1 keeps the Segment's), so the gate still reads up to 2.5 rev/s^2 at the seam (the Night Shift measured it). (b) Re-solving the new Segment's spline clamped to the head's rate at k_s-1: moves every rate of the new Segment by a decaying amount for the same end result at the seam, touches Knots this rule leaves alone, and still leaves the one-sided step at k_s-1. (c) Raising `HAND_C2_TOL_MARGIN` or shortening the re-gated range: that is loosening the gate; refused outright. The chosen rule changes one stored rate by under 0.02 rev/s and nothing else.

**Tradeoff accepted.** The step does not vanish: making Knot k_s smooth leaves steps on k_s-1 and k_s+1 (2/dt x the rate change each). They are inside the re-gated range and the unchanged tolerance judges them: at most 1.66 rev/s^2 over the whole post-release window, against 2.97-3.04 under the old rule. A truncated-head Splice cannot be C2 everywhere without changing Knots the wire may already hold.

**The band below 0.055 s is real and is a different constraint.** Knot 34 is the release Knot and Knots 35-36 are the protected block (I-PLAN-11: the detach cone or the post-release hold); `splice_at` refuses them by name. The executor solves the Segment before it calls `splice_at`, and the cup QP has no solution from an ordinary seed there (the Hand is braking through 60-100 m/s^2 of cup deceleration inside its stroke), so the refusal reads `INFEASIBLE`. The first spliceable Knot is the release Knot + 3. The release Knot is the Knot nearest the scheduled release (within 0.0125 s; measured at Dwell 0.41, 0.4375, 0.45 and 0.46 over five Knot phases), so "the first Knot at or after release + s" is spliceable at every phase exactly when s > 0.0625 s.

**Control walk across the Splice (one 40 Hz cycle).** Before the install the emitter streams B's Knots; the firmware interpolates each span as a Hermite cubic at 500 Hz and the Hand's acceleration feedforward is that cubic's second derivative. The install replaces the record: Knots up to k_s-1 are bitwise B's, Knot k_s keeps B's position in every channel, Knots from k_s+1 are the new Segment's, and Knot k_s is at least the wire-read Knots ahead of the emitter (`SPLICE_TOO_LATE` otherwise). The Legs see nothing new: pose and pose rate are identical under both rules. The Hand sees one Knot's rate differ by at most 0.018 rev/s (0.59 mm/s of Hand travel) from what the old rule would have streamed had the gate let it: 1.8 um of mid-span position, and a smaller feedforward step at each of the three Knots. No limit, margin, tolerance, guard, floor or fence is changed.


**What the seam fix changes for the other Patterns (census, 2026-12-15; not flown, sim gate seed 0).** `seamlog.py` logged both the old and the new seam Hand rate at every truncated-head seam, same seed and arguments (mode old = the pre-fix rate forced).

| run | truncated-head seams | max / p50 change of the seam Hand rate (rev/s) | Splice lists old vs new | outcome old vs new |
|---|---|---|---|---|
| Columns high-low (default gate, `--apex-ball2 0.9`, 20 Makes) | 20 | 5.9e-4 / 8.5e-7 | 21 OK, identical | PASS / PASS |
| Columns turned 45 deg (`--angle-deg 45`) | 20 | 6.1e-4 / 7.4e-7 | 21 OK, identical | PASS / PASS |
| Columns fed, `--reload` (1 Make) | 4 | 2.8e-5 / 1.9e-6 | 4 OK, identical | PASS / PASS |
| Hop, `--learn --pattern hop` (25 Makes) | 57 | **1.09e-3** / 2.7e-4 (Tilt 2.4 deg, rate -3.4 rev/s) | 59 OK, identical | PASS / PASS, 0 drops |
| Columns two-ball (`--learn --pattern columns`, and turned 45) | 0 (Handoffs are pure extends) | none | none | PASS / PASS |
| stand-still exchange (`--pattern human_exchange`) | 0 | none | none | identical |
| joined exchange from rest (`--joined`) | 4 | 4.7e-4 / 3.0e-4 | 4 OK, identical | same verdict (the J4 crossing fails in old and new: not from the fix) |
| human_catch gate (27 lobs) | 0 | none | none | identical |

Pose rates are bit-identical on every seam (109 seams). The largest change, 1.09e-3 rev/s on the Hop, is 0.036 mm/s of Hand travel at one Knot per Splice (0.35 rev/s^2 of step moved, against the gate's 4.5 rev/s^2 tolerance). No seam is bit-identical, because these plans' joined tilt series are never exactly all-Level. Judged numerical noise and reported as numbers; **awaiting the owner's ruling** that a change of this size on the Hop's Hand rate is acceptable for a pattern already flown.

## The new Delta floor

With every existing margin kept: Delta_min = 0.43 s (re-aim floor) + latency + 0.035 s (upgrade margin) + 0.05 s (two 40 Hz ticks) - 0.225 s (LEAD_S) + 0.075 s (Splice offset) = 0.365 s + latency, i.e. **0.445 / 0.48 / 0.515 s at solve latency 0.08 / 0.115 / 0.150 s**. The policy carries the p90 number. Parameters: `chain_splice_after_release_s` 0.15 -> 0.075, `chain_delta_min_s` 0.59 -> 0.515, `chain_min_plan_lead_s` 0.615 (kept: 0.43 + 0.15 + 0.035). The plan instant moves from 0.075 s to 0.150 s before B's release. 0.075 s is the smallest offset that clears the protected block at every Knot phase (needs s > 0.0625 s) with half a Knot to spare; the walk has one phase, and 0.08 instead of 0.075 would put every claim for Delta 0.52-0.63 exactly on a Knot (all `SPLICE_TOO_LATE` at latency exactly 0.150 s), a boundary, not a better value.

## What is left between 0.515 s and 0.45 s (0.065 s at p90 latency)

- (e) One-solve joined Catch for C: plans 9 of 9 cells at Delta >= 0.40 s for Splice offsets 0.075-0.125 s (0.36 s: 7 of 9 `LIMIT_JERK`); plan lead needed 0.55-0.60 s at Delta 0.45 s. Margins not measured. Cost: I-EXCH-4 makes the joined Segment an upgrade of a streaming plain Catch, so a refused joined solve still catches; a one-solve plan has no such fallback inside the lead. A design and an owner decision.
- (d) Splice at B's release Knot from a release seed (the Columns Handoff shape): moves the Splice 0.075 s earlier, floor about 0.44 s. A planner design change (the new Segment must carry B's detach cone and hold); not probed.
- (a) Budget the claim for p50 latency (min lead 0.58 s): floor 0.48 s; slow solves then end `UPGRADE-LEAD` (C caught plain, stand-still Throw back).
- (b) The 0.035 s upgrade margin: at upgrade lead 0.44 s the worst margin is 0.00 (Delta 0.48 s), 0.11-0.18 at 0.45-0.46 s, so it still earns its keep.
- (c) One-tick claim window instead of two: -0.025 s.

## The late lob is a property of any Catch from rest, not of the chain

Past Delta about 0.955 s the claim comes after B's record could be spliced (record end = release + 0.405 s), so C is a Catch from rest: fresh origin at dispatch + 0.225 s exactly, solve budget 0.150 s, refused at solve >= 0.150 s. Probe (Delta 0.96): latency 0.115 / 0.140 / 0.149 s plan, 0.150 / 0.160 s `ORIGIN_TOO_LATE`. The ordinary empty-robot Catch has the identical limit (B's own row is refused at 0.150 s), so the band is "any Catch from rest when the solve takes >= 0.150 s" (about 1 lob in 10 at the measured p90), in or out of the chain. Smallest change: plan the late claim as a Splice onto B's last Knot (a pure extend from rest). The general cure is the fresh CATCH lead itself (0.225 -> 0.250 s gives 0.175 s, the slowest solve seen, 0.176): a fence, an owner decision, 25 ms of lead on every human Catch. Not built.

## First-flight risk: is B's CAUGHT evidence there at the new plan instant?

The plan instant moved from 0.075 s to 0.150 s before B's release, so `_jx_early_caught` reads B's evidence earlier. It counts raw SEATED samples in B's own pending human Catch window `[t_open, min(t_close, now - MISSED_CATCH_DECIDE_LAG_S)]` (lag 0.03 s) and is True on any one; the window opens before touch-down. B's release is the Dwell after the Catch-plane crossing less 0.011-0.013 s (planned), so the plan instant is about 0.29 s after B's Catch at Dwell 0.45 s and about 0.24 s at 0.40 s (0.30 / 0.25 s ignoring the 0.012 s). The Sitting of 2026-12-14 (`exchange-timing.md`, `verdicts.md`): the Cup sensor's `ball_held_raw` rising edge comes about 0.07 s (0.07-0.1 s) after the Catch-plane crossing. The evidence is therefore needed by about 0.10-0.13 s after the crossing (rise + 0.03 s lag) and the plan instant leaves **about 0.16-0.19 s of slack at Dwell 0.45 s and 0.11-0.14 s at 0.40 s**. Not measured: telemetry transport delay into `_hand_telemetry_hist`, and the rise time of a Catch that bounces; neither number is in the Sitting data. If the evidence does not exist (no SEATED sample yet, or the history does not cover the span), the policy declines `EXCHANGE_CHAIN_NOT_OPEN`, final for that lob, and the lob falls to the flown plain Catch and stand-still Throw back. Watch the NOT_OPEN count at the first chained flight at Dwell 0.40 s. Unchanged code.

## Fix

- `unified_cycle._seam_velocity` (the Night Shift's BUG-223 fix, cherry-picked as `e08d3d38` and `b5abf54e`, conflicts only in generated files, regenerated; not rewritten): the seam Hand rate is the 3-Knot clamped spline over the joined Hand Knots with the ends pinned to the neighbours' carried rates.
- `INVARIANTS.md` I-PLAN-20 and its tests (`a64047f6`): `tests/motion/test_splice_seam_hand_rate.py`, `tests/motion/test_post_release_splice_seam.py`.
- Chain parameters (this unit): `exchange.py` (`chain_splice_after_release_s` 0.075, `chain_delta_min_s` 0.515, the field comments and `chain_plan_lead_s` docstring), `nominate.py` (service grid 0.515-1.10 s, 8 Deltas, 216 verdicts), I-EXCH-5, and the chained tests. With `human_exchange_chained` off nothing changes. No limit, margin, tolerance, guard, floor or fence other than these three chain parameters changed.

## Verification

- 2026-12-15, `python -m pytest tests/motion/test_chained_exchange.py tests/motion/test_chained_walk.py tests/ros/test_skill_node_chained_exchange.py tests/motion/test_post_release_splice_seam.py -q -p no:cacheprovider` (the step-6 sub-agent): 88 passed in 20.8 s.
- 2026-12-15, fine-grid walks (`step6/walk_full.py <dwell> fine`, W, 540 cells each, 2066 solves): Dwell 0.45 s `chained OK 486 of 540`, worst margin 0.265 (right 120, Delta 0.52, latency 0.080), 93.3 s; Dwell 0.40 s 486 of 540, worst 0.256 (left 120, Delta 0.94, 0.080), 122.4 s; Dwell 0.70 s 486 of 540, worst 0.265, 107.0 s. Refused, identical at all three: Delta 0.63 at latency 0.150 `C_PLAIN_SPLICE_TOO_LATE` (9 cells, the ask falls exactly on a Knot); Delta 0.94, 0.96, 1.00, 1.09, 1.10 at 0.150 `C_PLAIN_ORIGIN_TOO_LATE` (9 cells each); B at W at 0.150 `B_PLAIN_ORIGIN_TOO_LATE`.
- 2026-12-15, `python step6/svc.py 0.45` (service grid): `chained OK 198 of 216 cells; worst margin 0.265 at right 120, Delta 0.52 s, latency 0.080 s; B itself refused at 1 latency(ies)`, 35 s wall; refused Delta 1.00 and 1.10 at 0.150 `C_PLAIN_ORIGIN_TOO_LATE` (9 cells each) and B's row.
- 2026-12-15, `grep -rliE 'chained|joined_exchange|human_exchange|human_catch|nominate|splice|seam' tests --include='*.py'` (112 files, archived and conftest excluded), then `OMP_NUM_THREADS=1 flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4 <those files>`: 4566 passed, 1 xfailed in 684.70 s.
- 2026-12-15, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q` on `e0254796` (logbook-only edit after it): RESULT PASS, parallel 1083 s rc=0, serial 81 s rc=0, total 1164 s.
- 2026-12-15, one audit pass on the diff against `e0e9d073` (audit-reporter): no blocking finding. Confirmed: only the seam Knot's Hand rate changes, that Knot is beyond the wire read horizon when the Splice installs, a Splice 0.075 s after the release always lands at or beyond the release Knot + 3, and 22 of the 29 seam tests fail with the fix forced off. Left open: the all-Level exemption tests the joined series, so a Level head spliced off a tilted tail keeps the window rate (the old behaviour, no case constructed); the goal-start line of the chained exchange still says the Splice lands past the Hand's post-release transient, which this entry shows was the seam artefact; the Hop's seam rate change awaits the owner's ruling.
