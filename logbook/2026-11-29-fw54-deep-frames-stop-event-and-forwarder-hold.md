---
title: FW 54 deep frames, STOP event and forwarder hold - 7-Knot frames with 4 committed, a 2 ms STOP event, and a hold that keeps a stopped group off the Guard; built and tested offline on a held branch, nothing flashed or flown
type: investigation
date: 2026-11-29
status: in-progress
phase: "PS3-PS5"
related_plan: stream-delivery-contract.md
related_issues:
  - BUG-89
  - BUG-58
  - FEAT-40
  - FEAT-72
files_changed:
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_interp.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_interp.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/stop_event_tx.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/udp_link.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/canbridge_config.h
  - config/generate_config.py
  - config/generate_udp_protocol.py
  - config/hardware_config.yaml
  - teensy_link/stream_hold.py
  - teensy_link/stop_event.py
  - teensy_link/frame_depth.py
  - teensy_link/setpoint_pump.py
  - teensy_link/stream_forwarder.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/trajectory/emitter.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/firmware/test_stream_stall_twin.py
  - tests/teensy_link/test_stream_forwarder_hold.py
  - tests/motion/test_committed_knots_contract.py
  - tests/motion/test_frame_depth_emit.py
  - tools/probes/fw54_bench_stall.py
  - tests/hardware/session_fw54_bench_b1.md
subsystem:
  - ros
  - can
  - motion
  - config
  - tools
tags:
  - safety
  - performance
  - IPC
  - testing
  - docs
---

# FW 54 deep frames, STOP event and forwarder hold

Continues `logbook/2026-11-29-bridge-stall-chain-and-the-stream-delivery-contract.md`, which holds the evidence, the
reproduction on the real firmware and the three-layer design. This entry records what was built on the held side of
that design, what changed from the plan while building it, and what is still open. The code is on the held branch
`offline/stall-fw54-int`, not on main. Files named below that exist only there are in code font, not links.

> **Renumbered 2026-12-03.** The stall image this entry calls "FW 54" was never flashed. Main took FW 55 (the Stow current limit, FEAT-76) first, so the stall work was merged over it on `offline/stall-fw56-int` and is now **FW 56 / PROTOCOL 15**. Read "FW 54" below as that image; the text is otherwise as written on 2026-11-29. Its host and bench runbook now expect FW 56 and roll back to FW 55 (main).

## Summary

FW 54 / PROTOCOL 15 takes the Setpoint from 240 to 466 bytes: 7 Knots 25 ms apart, with `frame_knots` and
`committed_knots` mandatory. A successor frame is accepted as on FW 53 inside (C-1)T + grace of the playing frame's
stamp (95 ms for the Hand, 105 ms for the Legs at C = 4). Past that it is accepted only within the existing resume
tolerances. Otherwise the group stops at once and latches. Exhaustion is at (N-1)T + grace (170 ms Hand, 180 ms
Legs). A STOP_EVENT (216-byte payload, port 5007) is sent at each stop entry, at the first refusal of a stop and at
each resume, at +0, +2 and +5 ms. The host builds N Knots, reads the wire to `committed_knots`, seeds holds and
graceful stops at the committed horizon, and the forwarder holds a stopped group at the event's final position
until the firmware is confirmed disarmed. Config defaults stay 3 Knots and 3 committed; the flight setting is 7
and 4.

Status is `in-progress`. Nothing is flashed or flown. The full gate on the held branch passed (below), one review
pass found two BLOCKING defects that the gate had not, and the bench dry run found one tolerance cell short by
2 ms.

## Symptoms

None new. The symptom is the one in the companion entry: a 34-58 ms host delay in setpoint delivery becomes a
Hand firmware STOP and then a latched Hand MAX_DEVIATION fault. The measured baseline this work had to beat is the
smallest delivery delay that stops the Hand on FW 53, 38 / 46 / 46 ms at the three stroke phases.

## Diagnosis

The firmware's tolerance to a late frame is (N-2)T + grace - latency by construction, so it grows with the frame
depth N and with nothing else. A Hand STOP during a Throw cannot be survived: it takes the Hand to rest and the
release is gone. The tolerance therefore has to come from plan the firmware already holds, not from a faster
reaction after the stop. After a stop that cannot be prevented, the only thing left to protect is the Guard, and
that needs the stop's final position at the forwarder before the next frame, which a 2 ms event provides and a
10 Hz heartbeat cannot.

Measured on the twin and on the host-compiled real firmware, which agree in every cell (405 cells at 3/3, 1,440
cells at 7/4): the smallest delivery delay that stops the Hand is 38-46 ms at 3/3. At 7/4 it is 144-146 ms with no
plan change during the stall, and 98-100 ms with a plan change that diverges by 2 rev. The predicted guaranteed
bound is 68 ms at harness latency 2 ms. The hold, closed loop over 60-240 ms stalls at three stroke phases, at 7/4
and 3/3: worst Guard deviation 0.240 rev against the 2.5 rev limit and no E-stop latch in any case. With the hold
disabled the same 3/3 cases reach 3.4-4.2 rev and latch every time. The native cross-check gave 0.2367 and 0.2400
rev.

## Discussion

This entry hits all three escalation triggers. This section was written before the Fix section.

### Reframings

**The emit lead gave way to deep frames.** The owner had approved emit lead 1 first. Both buy cover for exactly one
Knot of planner horizon. The lead also moves the first Knot, drops the fresh-REST rebase threshold, and needs the
drain rewritten (the companion entry gives the numbers). Deep frames at lead 0 cost the same one Knot of horizon
and none of the lead's other costs. The lead stays at 0 and the owner approved the switch on 2026-11-29.

**The Leg guard reference.** The plan's I-FW-21 first said "the start Knot of the span being played". Built that
way, a late successor at 3/3 moves the reference to `u1`, which loosens the guard by v*T for a Leg that is ahead
of its plan: about 0.1 rev at 4 rev/s. The built reference lags by one span: `u0` through spans 0-1, then Knot
`max(k-1, 0)` while span `k` plays, kept through STOP and HOLD. It is identical to FW 53 for every 3-Knot frame
and gives no false trip up to about 12.5 rev/s against the 12.0 rev/s Leg velocity limit. The owner approved it on
2026-11-29 as an amendment to I-FW-2. After a refusal the reference is the refused frame's Knot, bounded to one span
of staleness; an earlier version used the refused frame's `u0`, which the review corrected.

**The refusal stop takes the group's normal C1/C2 choice.** The design said a refusal always stops by C2. A C2 stop
from a fast upstroke is the overshoot an earlier Bug fixed. A Hand moving up faster than 50 rev/s takes C1, any
other case C2, and a refusal does the same from the playing frame's state at the handover instant.

**Hold release moved from a confirmed re-arm to a confirmed disarm.** The first design released the hold after a
confirmed re-arm. After a re-arm the firmware has already opened its output on a fully committed hold frame and
spent its arm-edge slew, so the emitter's first frame would be accepted as a step from the held position. The hold
is now released only when the firmware is confirmed disarmed (two disarmed heartbeats and the node disarmed), and
the hold frames carry the arm edge. Nothing in the code guarantees that the emitter's first frame after a recovery
is at rest at the held position; what stands in the way is the lead clamp and the MAX_DEVIATION guard, as at any
FW 53 re-arm. That is recorded as an open risk for the bench.

**A hold that produced no refusal would never have ended the Attempt.** `skill_node` ended an Attempt
LANE_REFUSED only on a refusal. A held group that never sees a refused frame would leave the Attempt running on a
stopped Hand. The hold itself is now a LANE_REFUSED trigger and starts lane recovery. The lane-recovery disarm
dwell went from 0.2 s to 0.4 s so the confirmed disarm exists before the re-arm.

**The fresh-REST rewrite claim was a case, not a bound.** An earlier statement said an un-rebased fresh REST
rewrites rest Knots by 0.035 / 0.046 rev. That was a measured case. The bound is 0.0506 rev at C = 3 and 0.0689
rev at C = 4, against a 0.05 rev resume tolerance. This is OPEN, pinned by a strict expected-failure test, and
waits on an owner decision. The options are: accept it as a documented residual, which produces a soft stop of a
Hand at rest only when a frame is more than 95 ms late during a fresh REST; always rebase; or tighten the
threshold with depth.

### Tradeoffs accepted

- One Knot of planner horizon: plan lead 0.225 to 0.250 s, Catch freeze 0.250 to 0.275 s, handoff lead 0.425 to
  0.450 s. The re-aim budget p50 goes from 276 to 263 ms; that figure is from the 2026-11-25 measurement and was not
  re-measured.
- Every host-initiated hold and graceful stop begins 25 ms later, because it seeds at the committed horizon so no
  install rewrites a committed Knot. Owner-approved, at 3 committed Knots too.
- Every lane recovery is 0.2 s longer. Owner-approved.
- The hold's continuity check is stricter than the firmware's. At one grid point (150 ms, peak upward) it holds
  where the firmware would have resumed. A hold is a soft recovery, a firmware STOP at a Throw is a lost Attempt, so
  the stricter side was kept.
- The Leg torque feedforward can be up to 180 ms stale during a ride-through, against 80 ms.
- The guaranteed bound is 68 ms. The 144-146 ms bound holds only with no plan change during the stall. The
  figure to plan with is the smaller one.

### Why this design, by root cause

A host hold cannot win from `skill_node`: its paths cost 80-340 ms, and the band fills far sooner. A hold in the
process nearest the wire can: the budget is 63 ms at peak speed, measured on the real firmware, and the event
reaches the forwarder within 2 ms. So the event, the forwarder and the hold are one unit. They fail closed
throughout. The forwarder withholds a frame when it is in doubt, holds a group whose final position is unknown,
never sends a non-finite value, treats a RESUME event as information that releases nothing, and releases only on a
confirmed disarm. A release inferred from timing or from a lost event is the failure this design exists to
remove.

## Fix

Built on the held branch in lockstep, one PROTOCOL bump:

- Firmware: the deep Setpoint wire and N-Knot playback, the promotion rule, the lagged Leg guard reference,
  `STOP_EVENT` with an ISR edge detector and a ring, the sequence-gap counter split per source port, committed
  Knots capped at 4 at ingest.
- Host: the emitter and pump build N Knots; the planner's wire-read horizon follows `committed_knots`, f(C) = C;
  stops seed at the committed horizon; the forwarder hold (`teensy_link/stream_hold.py`) with events before frames,
  withheld frames that fail the resume test, a hold at the event's final position, predicted exhaustion if events
  are lost; the bridge's event socket, `hold_clear` at the confirmed disarm and the relayed events.
- The invariants (`INVARIANTS.md` on the held branch): I-FW-2 amended; I-FW-20, I-FW-21, I-FW-22, I-WIRE-8 and
  I-STREAM-2 new; I-WIRE-7 updated.

One review pass, in two halves (host and firmware), found two BLOCKING defects, each fixed with tests:

- Host: the hold's mixed-frame branch re-sent a frame it had just withheld when one group was held and the other
  stopped with an unknown final position. It was reproduced with the Legs' moving Knots at 5.0 rev leaving in the
  frame, and the three new tests fail on the unfixed code.
- Firmware: the immediate stop could start up to one 2 ms tick past the Hand C1 decision instant. Entry was at
  165.000 ms on the twin instead of 164.000 ms before the fix.

Other fixes from the pass: the refusal reference bounded to one span of staleness; committed Knots capped at 4;
hold frames declare at most 4 committed Knots (otherwise the cap would have dropped every hold frame); a withheld
group with an unknown final position reports as a hold; stale stop state dropped at release; the event sequence
reset after a bridge reboot; the bridge refuses to arm when the forwarder has no event socket; a non-finite event
can never become a hold frame; the ingest scratch frame is static, off the 4 KB `task_net` stack (static frame
stack use measured at about 850 B of that stack); every edge from STOP or HOLD back to PLAY emits a RESUME event.

Bench tooling, also on the held branch: a fault-injection parameter that accepts only the value
`bench-only-i-understand` and only with the forwarder on, a service that also refuses unless the firmware reports
the bench rig, the probe `tools/probes/fw54_bench_stall.py` with a dry run, and the runbook
`tests/hardware/session_fw54_bench_b1.md`.

## Verification

- 2026-11-29, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on the held branch at the tip before the
  bench tooling: 12,101 passed, 52 skipped, 3 xfailed in 856.25 s parallel; serial 18 passed in 61.90 s; RESULT
  PASS, total 934 s.
- 2026-11-29, `pio run -e teensy41` (compile only): SUCCESS.
- 2026-11-29, `pytest -q -m nightly tests/motion/test_emit_lead_one_tier.py` (the skill-stack suites at 7/4, and at
  emit lead 1): 2 passed in 1,217 s.
- The first gate on the joined branch FAILED with 2 failures (12,099 passed). Ten test expectations were pinned to
  the emit lead where they follow the wire-read horizon, and a replay tool's override missed the relocated
  stop-curve function. None was a planner or twin defect: a band REST worked by hand at C = 4 must slide 5 Knots,
  the code gave 5, and the test expected the 3-Knot value 4.
- Stroke-clip margin of the new immediate stop, swept at 1 ms between Knots, Apex 0.95 to 1.42, clip 10.501 rev:
  C1 worst 10.066 rev (+0.435), C2 worst 10.281 rev (+0.220), floor +0.024 rev. No overrun. In the grace window,
  which exists on FW 53 today, C1 reaches 11.729 rev (-1.228) at Apex 1.42 and the floor reaches -0.106 rev (C2)
  at Apex 0.95. That is a pre-existing exposure, not introduced here, and is to be filed as its own Bug.
- Emit tick CPU on a loaded box, against a 2 ms budget: 1.09 ms median at 3 Knots; 1.91 ms median and 2.08 ms p99
  at 7. The 7-Knot to 3-Knot ratio is 1.80-1.84 in five runs (2.04-2.11 in an earlier harness).
- Bench dry run on the twin with the bench stroke (top stop 6.0 rev, 60 cells): no STOP at delay <= 66 ms, pass.
  No STOP at <= 140 ms with the plan unchanged: FAIL by 2 ms at peak-up (first unchanged STOP at 138 ms peak-up,
  144 ms elsewhere; the offline quintic stroke gave 144-146 ms). First STOP with a bounded 0.5 rev plan change at
  122 ms. No latch and no fault in any cell. The hold started within 25 ms of every STOP. Worst Guard deviation
  0.161 rev.

GATE AFTER BENCH TOOLING (2026-11-29, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, held branch tip with the bench tooling): **12112 passed, 52 skipped, 3 xfailed in 869.73 s parallel; serial 18 passed in 62.31 s; RESULT PASS, total 952 s.**

## Addendum 2026-11-30: owner decisions and the bench launch gap

- Fresh REST: the owner accepted the residual (2026-11-29). The I-WIRE-8 row states it, the strict
  expected-failure test now pins both sides, and two twin tests show the worst case: a rewrite of 0.0689 rev after a
  stall of 100 or 120 ms is refused, the Hand (at rest) stops with zero travel, the hold ends at the held position
  and the Guard does not latch (peak deviation 0.069 rev against 2.5). At 0.046 rev the frame is accepted.
- Bench launch gap, found by reading the code against the runbook: trajectory_node binds :5557 at startup in every
  mode, so the probe's bind would have failed after validate-only had passed. New launch argument
  bench_stream_probe (bench only, default false) starts neither trajectory_node nor skill_node, and the probe's
  preflight trial-binds the port. The runbook needs no STANDBY: /hand_move_to runs the Hand activate ladder and the
  probe arms the output itself; a zero check at the bottom stop was added because /hand_move_to has no homed gate.
- A test of the Hand lane across a deliberate stop was written and removed: it compared two scenarios with
  different clock origins and failed for that reason alone. The question stays open (plan section 6, item 7).
- Emit tick CPU re-measured 2026-11-30 after the gate (`pytest tests/motion/test_frame_depth_emit.py -q -s -k cpu`):
  1.07 ms median at 3 Knots; 1.86 ms median and 1.97 ms p99 at 7, against the 2 ms budget. Still tight.
- The two other expected failures in the gate are older tests on main (FEAT-32 ZVD row; a plant-model test).
- The held branch is on origin as offline/stall-fw54-int.

GATE (2026-11-30, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, held branch tip): **12119 passed,
52 skipped, 2 xfailed in 918.33 s; serial 18 passed in 62.10 s; RESULT PASS.**

## Outcome

Not yet. The design is built and agrees with the real firmware build on the twin. It has not run on a Teensy, and
the first tolerance check on a bench-stroke plan came in 2 ms short of the 140 ms criterion at one phase.

## Process lessons

- The 7/4 skill-stack suites were run only at integration, which is where the ten stale expectations surfaced. They
  should run in the unit that changes the wire-read horizon.
- Agents queued on the one test lock on a loaded box held it for 110 minutes, with two other sessions' gates behind
  it.
- An audit split by file set found two BLOCKING defects that 12,000 passing tests had not.

## Open Questions

- Bench validation, plan phase PS6. The 2 ms miss at peak-up on the bench stroke must be explained (stroke shape, or
  the 140 ms criterion) before the bench or by it.
- The flight, plan phase PS7.
- Emit tick CPU at 7 Knots on a quiet box against the 2 ms budget (2.08 ms p99 loaded).
- The pre-existing C1 grace overrun at high Apex (-1.228 rev at Apex 1.42 on FW 53 today), to be filed as a Bug.
- The first flight of the stall instruments on FW 53 (FEAT-72), which gives the delivery latency l the tolerance
  figures depend on.
