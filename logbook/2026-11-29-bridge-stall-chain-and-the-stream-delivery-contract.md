---
title: Bridge-stall chain and the stream delivery contract - a 34-58 ms host delay becomes a latched Hand guard fault; evidence, reproduction on the real firmware, and the prevent / tolerate / fail-soft design
type: investigation
date: 2026-11-29
status: in-progress
phase: "PS0-PS1"
related_plan: stream-delivery-contract.md
related_issues:
  - BUG-89
  - BUG-58
  - FEAT-40
  - FEAT-31
files_changed:
  - plans/active/stream-delivery-contract.md
  - teensy_link/stream_forwarder.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/stall_watchdog.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/ros/test_stall_watchdog.py
  - tests/ros/test_teensy_bridge_node_stall_watchdog.py
  - tests/ros/test_teensy_bridge_node_stream_forwarder.py
  - tests/ros/test_teensy_bridge_node_bridge_diag.py
  - tests/teensy_link/test_gap_monitor.py
  - tests/teensy_link/test_stream_forwarder.py
  - tests/firmware/native/stall_chain.cpp
  - tests/firmware/test_stall_stop_guard_chain.py
  - tests/firmware/test_stream_stall_twin.py
  - tools/probes/stall_chain_probe.py
subsystem:
  - ros
  - tools
  - can
  - motion
tags:
  - safety
  - performance
  - IPC
  - testing
  - docs
---

# Bridge-stall chain and the stream delivery contract

> **Renumbered 2026-12-03.** The stall image this entry calls "FW 54" was never flashed. Main took FW 55 (the Stow current limit, FEAT-76) first, so the stall work was merged over it on `offline/stall-fw56-int` and is now **FW 56 / PROTOCOL 15**. Read "FW 54" below as that image; the text is otherwise as written on 2026-11-29. Its host and bench runbook now expect FW 56 and roll back to FW 55 (main).

## Summary

About 1 in 10 two-ball Attempts since 2026-11-18 ends in a Hand MAX_DEVIATION latch. In 15 of the 17 Hand
MAX_DEVIATION latches in that period a firmware STOP came within 0.3 s before the latch. The chain starts with a
34-58 ms delay in the bridge's setpoint forwarding, which the firmware's cover cannot absorb by construction.
This entry records the evidence, the pre-registered test of the solver-load hypothesis (verdict
UNDETERMINED), the reproduction on the real firmware build, and the three-layer design in
`plans/active/stream-delivery-contract.md` (prevent, tolerate, fail soft). The Guard is not loosened. Status is
`in-progress`: the flag-off pieces are built, the firmware and planner pieces are on held branches, and nothing
here has flown.

Owner definition, 2026-11-29: "fixed for good" means no Attempt lost at all to this class.

## Symptoms

The chain, identical in the three events of 2026-11-28 (STOP records #84, #94, #98 in Attempts 7, 3 and 7) and
behind 15 of 17 Hand MAX_DEVIATION latches since 2026-11-18:

1. The setpoint thread in `teensy_bridge_node` stalls 34-58 ms (bridge loop gap 58.2, 34.3 and 47.1 ms). The
   emitter is on time.
2. The :5557 drain holds two frames and forwards only the newer, at a lag of 46-52 ms. It reaches the can-bridge
   firmware 7.7 (A7), 4.7 (B3) and 6.2 ms (B7) after the playing frame's cover (50 ms) plus Hand
   grace (20 ms) ran out. The firmware STOPs the Hand (C2, stamp gap) and latches a hold.
3. The firmware refuses the following frames, because the plan is still moving.
4. The host learns of the STOP in the 10 Hz heartbeat, and its own hold lands 80-340 ms later. The plan walks
   2.7-8.1 rev from the held Hand and the 2.5 rev Guard trips (dev -6.504, -2.660 and +8.090 rev at the trips).
   Hand current was under 4 A at each trip.

The earlier record is the same shape. On 2026-11-13 both LANE_REFUSED ends followed a drain that held two knots,
and the surviving frame arrived 3.6 ms and 0.2 ms after the cover plus grace of 70 ms. On 2026-11-20 there were
72 drain-drop warnings (lag 27.3-52.4 ms) in 14.5 min, and 64 of the 72 were followed by no STOP.

## Diagnosis

### Root cause, from the code

A frame stamped S with N Knots covers S + (N-1)T, with T = 25 ms. In the worst phase the largest delivery delay
with no STOP is (N-2)T + grace - l, where l is the normal stamp-to-firmware latency (6-13 ms in the logs). With
N = 3 that is about 29 ms on the fast upstroke and about 35 ms elsewhere. The observed stalls of 34-58 ms exceed
it by construction. This is the class: a transient host delay of a few tens of ms is converted into a latched
Guard fault. It is not specific to this stall's cause.

### Tabulation (2026-11-18 to 2026-11-28 launch logs)

121 Attempts, 36.5 Attempt-minutes. A stall is defined as a :5557 drain drop with lag of at least 40 ms inside an
Attempt. n = 23.

| Measure | Result |
|---|---|
| Stalls overlapping a solve | 15 of 23, F = 0.652 |
| Solve duty, widened by stall length | D = 0.307 |
| F / D | 2.13 (binomial p = 6.6e-4) |
| Sensitivity, solve interval padded 20 ms / 50 ms | F/D 2.08 (p = 8.7e-5) / 1.96 (p = 3.1e-5) |
| Stalls per solve, top quartile (>= 88.8 ms) | 7 in 1,404 solves, 0.0050 |
| Stalls per solve, bottom half (<= 73.6 ms) | 2 in 2,794 solves, 0.0007 |
| Stalls per minute, solve running | 1.35 |
| Stalls per minute, in Attempt with no solve | 0.32 |
| Stalls per minute, Armed between Attempts | 0.20 |
| Bridge publishers gap at the stall | 6 of 9 decoded events (chance about 0.15) |
| Tracker `/balls` gap at the stall | 0 of 9 |
| Emitter max gap near the stalls | median 27.9 ms, max 30.3 ms (n = 10) |

The stall is inside the bridge process (publishers gap, tracker does not, emitter on time). Solver load raises
the rate. The three latch events had no solve running at the stall: each stall ended 5-21 ms before the
next CATCH solve began (log-time alignment error is +/- 10-20 ms).

Rates by day, for the base rate: 2026-11-28 daytime had 3 latches in 18 Attempts against a base rate of 0.1149
per Attempt (10 in 87 Attempts from 2026-11-18 to 2026-11-27), expected 2.07, Poisson P(>=3) = 0.34. The
evening Sitting had 16 Attempts, 3 Hand STOPs and 0 latches. The 2026-11-28 rate was not distinguishable from
the base rate.

GC is a real second contributor. Two other stalls on 2026-11-28 (loop gaps 93.7 and 71.6 ms) coincide with gen-2
pauses of 79.6 and 61.1 ms. The probe reads n = 0 or a 0.437 ms maximum around the three latch events. GC
explains 2 of the 6 bridge-starvation events of the day and none of the three latches.

Nothing demonstrably loaded the box at the event times: the last gate run before the Sittings ended at 11:51:58,
30 minutes before the first launch, and no test log is dated 12:00-13:30. Other load (a session's untee'd pytest,
the solver worker, a bag compress) cannot be excluded, because no load record exists for the window.

### The stall watchdog could not see this class

The watchdog ran on 2026-11-28 with a 150 ms timeout, re-armed every 50 ms. Its detection floor is therefore
about 100-150 ms. The three loop gaps (58.2, 34.3, 47.1 ms) are below it, and no watchdog line appears in either
launch log. The only dumps ever captured are of a 313-372 ms class (five of six real dumps, 2026-11-23 to
2026-11-26) and each shows an executor thread inside rclpy `publisher.publish`. A seventh stall of 100.5 ms
(2026-11-27) shows the setpoint thread idle in its wait and the main thread in executor dispatch.

### Reproduction on the real firmware build

`tests/firmware/native/stall_chain.cpp` replays the real `leg_interp.cpp` and `fault_machine.cpp` with the 10 Hz
fault task. The Python twin and the native build agree on all 405 cells at 3 Knots. A first twin probe (synthetic
60 rev/s stroke) had given the same ordering.

- Smallest delay that gives a STOP: 38 ms at peak upward speed (C1), 46 ms at the slow top, 46 ms on the way
  down. Minimum over stall-start offsets 0-20 ms in the first probe: the same 38 / 46 / 46 ms.
- STOP to the first Guard exceed: 64-88 ms at about 59 rev/s upward, 106-132 ms at 30 rev/s downward.
- STOP to E-stop latch: 86-160 ms at the peak and 154-230 ms downward.
- Largest host-hold latency that avoids the latch: 63 ms at peak speed, 106 ms downward.
- A stall at the slow top of the stroke stops and resumes with no refusal (0 refusals, deviation 0.24 rev).

## Discussion

This entry hits all three escalation triggers. The reasoning below was written before the Fix section; most of
it is the record of what was believed, what the data did to it, and what was chosen instead.

### Hypotheses withdrawn or reframed

**"A CATCH solve overlapped each stall."** The 2026-11-28 first-flight entry inferred this from log timing, and
the investigation brief carried it. The tabulation does not support it for the events that matter. In all three
latch events the stall ended before the next solve began. Across 23 stalls the overlap is 2.1 times chance. A
pre-registered rule was fixed before the result: conclude "solver load causes the stall" only if F >= 3D on at
least 10 stalls and the stall probability rises with solve duration; drop it if F <= 1.5D or stalls occur at a
comparable rate with no solve; otherwise UNDETERMINED. F/D was 2.13 and the rate with no solve running is not
comparable (0.32 per minute against 1.35) but not zero either. The verdict is UNDETERMINED, and it is recorded
as such. Solver load is a contributor. It is not shown to be the cause, and the design does not depend on it.
Stalls also occur with no solve running (8 of 23, 0.32 per minute in Attempt) and between Attempts (0.20 per
minute).

**"Forward every waiting Knot."** BUG-89's title proposed forwarding both frames the drain holds. This is not the
fix. Each frame carries three Knots, so the dropped older frame's Knots are all in the newer one, and
`sched_tick_begin` promotes only the newest due frame. At emit lead 0 the dropped frame changes nothing the
firmware plays. In the 2026-11-20 data 64 of 72 drop lines had no STOP after them. The drop is a marker of
lateness, not its cause. Newest-only forwarding was confirmed against the firmware and stays.

**The emit lead.** The owner had approved emit lead 1 (+25 ms of cover) as the BUG-89 candidate fix. It is
replaced by deeper frames. Both buy cover for exactly one Knot of planner horizon. The lead also moves the first
Knot, which drops the fresh-REST rebase threshold from 75 to 50 ms (the measured 40 percent, 97 of 243, of
RESTs newly rebased, each starting up to 125 ms later) and relies on the firmware queue. It also needs the drain
rewritten: with today's newest-only drain the twin tolerates only 52 ms at lead 1 against 38 / 46 / 46 ms at
lead 0. Deep frames at lead 0 keep the drain and the rebase threshold.

The orchestrator's own mid-investigation error belongs here. It first said the lead would not cover the 47 and
58 ms stalls. It then said the lead covered all three events with 17 ms to spare. The probe then showed 52 ms.
The lesson is that the tolerance is set by which frame the drain forwards, not by how late the frame is past the
cover. With newest-only forwarding the surviving frame is the late one, and its own stamp, not the dropped
frame's, sets the margin. Neither earlier statement computed that.

**FEAT-40's premise that a faster host hold cannot win.** FEAT-40 argued that at 50-78 rev/s the 2.5 rev band
fills in 32-50 ms, which no hold fed by the 10 Hz heartbeat can beat. That was labelled arithmetic only. On the
real firmware the STOP-to-exceed time is 64-88 ms at the peak and the largest hold latency that avoids the
latch is 63 ms at peak speed and 106 ms downward. A hold nearest the wire (a forwarder fed by a STOP event
within 2 ms) can meet that. The Item's conclusion stands for a hold from `skill_node`, which shares the paths
that cost 80-340 ms in the 2026-11-05 probe.

**The cause of the stall itself.** The working hypothesis is a blocking call under the GIL in an executor thread
that freezes the setpoint thread. It is not shown for the 34-58 ms class. The dumps that name a holder are 313-372
ms events inside `publisher.publish`, and the watchdog needs 100-150 ms to fire at all, so no dump of a 34-58 ms
stall exists. The 2026-11-27 stall of 100.5 ms has a different holder. The design does not depend on the
hypothesis: the forwarder removes every in-process cause at once. What would falsify it at the next Sitting: a
forwarder loop gap over 25 ms in the on arm (the forwarder never imports rclpy, so a gap there is a host or box
cause), or a 30 ms watchdog dump
whose holder is not an executor thread in `publish`.

### Why this approach, by root cause

The class is "a transient host delay of a few tens of ms becomes a latched Guard fault". The firmware's
tolerance is (N-2)T + grace - l, so it grows with frame depth N, and a delay past it is a STOP. A Hand STOP
mid-Throw cannot be survived: it takes the Hand to rest and the release is gone. "No Attempt lost" therefore
rests on preventing and tolerating the delay. The fail-soft layer only turns a rare loss into a soft one (no
FAULT, no CLEAR_ERRORS). The three layers:

- Prevent: the forwarding path runs in a process that never imports rclpy and blocks on its socket. It removes
  the GIL, the DDS lock and the bridge's GC pauses. It leaves delays in the emitter in `trajectory_node` and
  box-wide starvation.
- Tolerate: FW 54 frames carry 7 Knots (150 ms of plan) of which the first 4 are committed. A delay up to X_g
  never STOPs, and up to X_c never STOPs unless an install changed a tentative Knot during the stall.
- Fail soft: FW 54 reports a STOP within 2 ms with the stop's final position, and the forwarder sends no frame
  that fails the resume test and holds the stopped group.

Rejected, each for a root cause:

- Loosening the Guard. At each trip the Hand was within 0.04 rev of the firmware's own command and drew under
  4 A. The Guard reported a real walk-away of the plan from the held Hand, not a false trip.
- Widening the firmware's resume tolerances. A late successor on a moving plan would be a step of up to 17 rev/s
  into the Hand.
- SCHED_FIFO on the solver worker. On 2026-10-28 it stalled the stream 60-96 ms per solve (10 of 10 stalls inside
  solve windows) and ended 3 of 5 goals in a Hand MAX_DEVIATION E-stop.
- CPU partitioning. The 2026-11-18 A/B gave 3.2 drops per minute against 3.3 with the partition on.
- A host hold from `skill_node`, for the latency reason above.
- Forwarding both frames, for the reason above.

### Tradeoffs accepted

- The forwarder is a second process to supervise. Its death means no frames, the firmware's cover STOP, then the
  250 ms stale-setpoint E-stop (I-FW-1), unchanged. It is behind `stream_forwarder`, default false, until the
  first flight.
- The guaranteed no-STOP bound is about 68 ms (X_g, measured on the twin), not the 143 ms (X_c) that holds only
  when no Splice, re-aim or hold changed a tentative Knot during the stall. The honest figure to plan with is the
  smaller one. Five committed Knots would give X_g of about 93 ms for a second Knot of horizon.
- One Knot of planner horizon. The re-aim budget p50 goes from 276 to 263 ms. That figure is from the
  2026-11-25 measurement and was not re-measured here.
- The Leg guard reference. The plan's I-FW-21 wording is "the start Knot of the span being played". The built
  firmware uses Knot max(k-1, 0), a reference that lags by one span. It is identical to FW 53 for every 3-Knot
  frame and has no false trip up to about 12.5 rev/s against the 12.0 rev/s Leg velocity limit. The plan's
  wording would have loosened the guard by about 0.1 rev at 4 rev/s for a Leg ahead of its plan during a late
  successor. The lagged reference was chosen for that reason. It is an amendment to I-FW-2 and awaits the
  owner's sign-off. The plan text and the code disagree until that is settled.
- The Leg torque feedforward can be up to 180 ms stale during a ride-through, against 80 ms today.
- A 30 ms-capable watchdog can false-dump on a real 20-25 ms stall. The ideal margin is 9 ms over a normal 16 ms
  loop gap, so it is tight by design.

## Fix

What is built, and where it stands as of this entry:

On the branch headed for main, flag off:

- A stall watchdog able to dump at 30 ms.
- The `setpoint loop stall: gap ... ending at ...` line, stamped with the stall's own end time.
- Worker-side begin and end epochs on the solve line.
- `teensy_link/stream_forwarder.py` and its bridge integration behind `stream_forwarder` (default false).
- The reproduction tests, and invariant row I-STREAM-3 (the forwarding path never imports rclpy; loop gaps over
  10 ms are counted and reach `/link_status`).

One audit pass found no blocking defect on the flag-off path and seven findings on the flag-on path, all fixed:
the control socket is non-blocking under a lock with retry-then-kill for a failed disable; stats are under a lock
with a reset generation; the STOP verdict is fed the forwarder's open gap; the stall line carries the stall's own
end time; the respawn path sets no parent-death signal; a deterministic watchdog margin test replaces a
load-dependent one that had been loosened from 16 ms to 12 ms; a cap on stall lines per tick.

On held branches, unflown and unflashed:

- FW 54 / PROTOCOL 15: a 466-byte Setpoint with 7 Knots and a committed count, the promotion rule, the lagged Leg
  guard reference, and the STOP event on port 5007.
- The host pump and emitter building N Knots (defaults 3 and 3). Emit tick CPU is 1.09 ms median at 3 Knots and
  1.91 ms median, 2.08 ms p99 at 7 on a loaded box, against a 2 ms budget.
- FW 54 twin parity. The twin and native stall sweep (`tests/firmware/test_stream_stall_twin.py`, harness delivery
  latency 2 ms, 1,440 cells each at 7 Knots with 4 and with 5 committed, no twin-versus-native mismatch) gives the
  smallest STOPping delay at 3 Knots and 3 committed of 38 / 46 / 46 ms, at 7/4 of 144 / 146 / 146 ms with no
  install during the stall and 98 / 100 / 100 ms with one (predicted guaranteed bound X_g 68 ms, X_c 143 ms), and
  at 7/5 of 144 / 146 / 146 ms and 124 ms with an install (X_g 93 ms).

Still in progress: the planner's committed horizon (PS3) and the forwarder's hold rules (PS5).

## Verification

- 2026-11-29, `pytest tests/ros/test_stall_watchdog.py tests/ros/test_teensy_bridge_node_stall_watchdog.py
  tests/teensy_link/test_gap_monitor.py tests/teensy_link/test_stream_forwarder.py
  tests/ros/test_teensy_bridge_node_stream_forwarder.py tests/ros/test_teensy_bridge_node_bridge_diag.py -q`:
  108 passed in 30.56 s (flag-off branch).
- 2026-11-29, `pytest tests/firmware/test_stream_stall_twin.py tests/firmware/test_stall_stop_guard_chain.py
  tests/firmware/test_sched_c2_twin.py tests/firmware/test_hermite_xref.py tests/firmware/test_native_firmware.py
  -q -p no:cacheprovider`: 115 passed in 520.48 s (held branch, not the flag-off branch).
- GATE (2026-11-29, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, on the branch before the map and logbook merges): **11850 passed, 54 skipped, 2 xfailed in 847.92 s parallel; serial 18 passed in 62.04 s; RESULT PASS, total 916 s.**

Nothing in this entry has flown. FW 54 is unflashed.

## Outcome

Not yet. The chain is reproduced on the real firmware build with numbers, the solver-load hypothesis is recorded
as UNDETERMINED, and the flag-off instruments and forwarder are built. The pass criteria are in the plan: PS2 (no
forwarder loop gap over 25 ms and no STOP attributed to a bridge-side stall in the on arm), PS6 (bench), PS7 (at
least 150 two-ball Attempts, none lost to a STOP, a refused lane or a Hand MAX_DEVIATION from delivery delay).

## Withdrawn claims

- "A CATCH solve overlapped each stall" (2026-11-28 first-flight entry, finding 5, and the brief for this entry).
  Withdrawn for the three latch events, and the overall association is 2.1 times chance. Verdict UNDETERMINED.
- "The lead covers all three stalls with 17 ms to spare" (orchestrator, mid-investigation). The twin gives 52 ms
  tolerance at lead 1 with the newest-only drain. An earlier statement that the lead would not cover the 47 and
  58 ms stalls was also wrong in the other direction.
- "Host stream is clean" (BUG-58's title premise). Refuted at both 2026-11-13 ends by BUG-89 and by the drain
  counters. Some earlier "clean" ends (2026-11-03, 2026-11-07) predate the drop counter and may be drain drops.
  That was not re-analysed here.
- "Forward every waiting Knot" (BUG-89's title). The dropped frame changes nothing at lead 0.
- "A faster host hold cannot win" (FEAT-40), for a hold nearest the wire.

Where sources disagree: the plan gives X_g of about 66 ms at l = 4 ms and X_c of about 135-141 ms from the
arithmetic, and the twin sweep gives 68 ms and 143 ms. The measured figures are used here. The plan's I-FW-21
text names the start Knot of the span being played, and the built firmware lags by one span.

## Open Questions

- The owner's sign-off on the Leg guard reference (amendment to I-FW-2), before the bench step PS6.
- Emit tick CPU at 7 Knots (1.91 ms median, 2.08 ms p99, loaded box) re-measured on a quiet box against the 2 ms
  budget.
- The immediate stop's stroke-clip margin between Knots (what the floor clip does to a stop commanded between two
  Knots at 78 rev/s).
- A refusal exactly on a Knot boundary from a single-precision span compare in the firmware.
- The first flight of the flag-off build: plan phase PS2, Item FEAT-72. It decides whether the 34-58 ms stall
  survives the forwarder and gives l under the forwarder (X moves one for one with l).
- Emitter-side delays in `trajectory_node` above about 50 ms would decide 5 committed Knots against moving the
  emitter into the stream process. Not designed.
- Process finding: five agents queued on the one test lock while the Night Shift ran its gates, box load reached
  36, and hours were lost. Rule going forward: scoped runs under the lock, one at a time, and none during
  02:45-04:45.
