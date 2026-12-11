---
title: Emitter process - the Knot stream's emitter leaves trajectory_node
created: 2026-12-11
status: active
owner: Harrison
last_updated: 2026-12-11
pathway: stream-delivery-no-attempt-lost-to-a-host-delay
branch: main
scope: >-
  Two two-ball Attempts were lost to a late frame from the emitter thread inside trajectory_node. The emitter moves
  into its own SCHED_FIFO process with memory locked, in five phases, every flag default off, each gated; the
  planner keeps every planning decision, the emitter becomes the single place that checks each install against
  the wire. The planner-death design review gates Phase E2. Phase E0 (instruments, the GC-probe change, a
  catch-up rule) is built on held branches, unflown.
steps:
  - {id: PE0, title: "Instruments, the GC-probe change and the catch-up rule", kind: phase, status: in_progress, effort: s, hardware: robot}
  - {id: PE1, title: Extract a pure EmitterCore, kind: phase, status: not_started, effort: m, hardware: none}
  - {id: PE2, title: The emitter process, kind: phase, status: not_started, effort: l, hardware: bench-hand}
  - {id: PE3, title: Robot Sitting with the flag on, kind: phase, status: not_started, effort: m, hardware: robot}
  - {id: PE4, title: The folding question, kind: phase, status: not_started, effort: s, hardware: none}
related_logbook:
  - 2026-12-11-pway-12-review-destination-restated.md
related_code:
  - ros_ws/src/jugglebot/jugglebot/motion/trajectory/emitter.py (KnotEmitter.frame)
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py (_emitter_loop, _emit_once, _install, install_segment's swap, _reply_outran_wire)
  - teensy_link/stream_forwarder.py (the model: spawn, SCHED_FIFO, PDEATHSIG, import-graph test)
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py (WIRE_READ_KNOTS, EMIT_LEAD_KNOTS, COMMITTED_KNOTS)
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md (I-WIRE-8, I-STREAM-2, I-STREAM-3, I-FW-1, I-FW-20; new I-EMIT rows)
  - tools/probes/stall_chain_probe.py (the twin harness)
---

# Emitter process

Branch `main`. Pathway PWAY-12 (`map/pathway-stream-delivery-no-attempt-lost-to-a-host-delay.md`), a child of
`plans/active/stream-delivery-contract.md` (its PS8 holds the diagnosis; this plan holds the move). Status
2026-12-11: design approved in direction by the owner; Phase E0's code is built and gated on held branches
(`offline/emitter-tick-instruments`, then `offline/emit-catch-up` on top of it; not on main) and nothing is
flown. Nothing past E0 is built. M2 and M3 are measured (section 6); every other number marked "estimate" is one.

## 1. Context

**What went wrong.** Since the forwarder left the rclpy process and FW 56 landed, the bridge side rides stalls
of 36 to 106 ms with no STOP. Two two-ball Attempts were still lost to a late frame from the emitter thread
in `trajectory_node` (2026-12-06 15:53, BUG-184, fixed; 2026-12-07 rotating Attempt 2, wake gap 50 ms,
forward gap 79.2 ms, END LANE_REFUSED, no Guard latch). The emitter is a thread (`trajectory_emitter`) on a
25 ms grid at ordinary priority, sharing the GIL and CFS with the executor, the solver-result handlers, the
logging and the 1 Hz GC probe. All 17 warned wake gaps are 46 to 54 ms, so the time is lost inside the tick
after the wake.

**Surviving candidate causes** (PS8, 2026-12-11; about two thirds of the gaps fall in the GC-probe window, and the cause of the two lost Attempts is undetermined):

| Cause | Why it may survive today | What removes it |
|---|---|---|
| b1: the GC probe (`get_freeze_count`) holds the GIL | about two thirds of the gaps fall in its 1 Hz window | dropping the probe (Phase E0) or a process with no probe |
| b2: executor C work holds the GIL | both Attempt-ending events sit at the end of a `check_segment` call, outside the probe window | only a separate process: the GIL drop request interrupts bytecode, not a C call |
| e: logging I/O in the tick's process | stderr and file writes under the GIL | the emitter logs on its own stderr |
| d: CFS preemption of a thread that needs the CPU at t_k | no priority class for the thread | SCHED_FIFO in its own process, memory locked (zram is in use) |

**Why not the cheaper options.** Hardening the thread (priorities, `gc.freeze`) cannot bound b2, and a FIFO
thread waiting on a CFS thread that holds the GIL is a priority inversion, so it can make the stall worse. Folding the emitter into the forwarder breaks the forwarder's import graph (I-STREAM-3: it must never
import rclpy, and the emitter needs the `jugglebot.motion` planner modules), gives the forwarder two parents,
and puts the frame build (measured p99 under 1.1 ms, M2) in front of the STOP-event drain that the hold depends on, to save one
localhost ZMQ hop. A deeper frame (5 committed Knots, X_g about 91 ms) tolerates a late emitter but costs
re-aim budget and human Catch levelling; it stays IDEA-35's job (per-goal depth), not this plan's.

**Destination** (Pathway): 3,000 two-ball Catches made on the robot with no Attempt lost to late delivery of
the Knot stream, at the bridge or at the emitter, and a late frame can no longer latch the Guard. Count on
2026-12-11: 886 Catches since the Attempt lost on 2026-12-07 (stream-delivery-contract PS8 holds the count
rule). The plan's robot pass line (section 7) is tied to that count.

## 2. Owner decisions (2026-12-11)

1. **Direction approved:** a standalone emitter process spawned by `trajectory_node`, in phases, every flag
   default off.
2. **Planner death: owner leaning to PLAY-TO-REST, to be confirmed at a design review that gates the build of
   Phase E2** (not final). When the planner process dies or its channel closes, the emitter plays the installed
   view to its rest terminal (capped), then goes quiet, to avoid a jerky stop mid-motion. The review settles the
   five open points of section 4 before any process code is written. Only if the review rejects play-to-rest
   does the emitter fall back to exiting at once (today's behaviour: cover STOP mid-motion, then the
   stale-Setpoint E-stop).
3. **The catch-up overrun rule is tried in Phase E0** behind `emit_catch_up`, default off, with the twin check
   (M4) before any flight.
4. **Decision gate after Phase E0's Sitting** (no pre-judged answer): whether to stop before the process phases
   if the instruments show the gaps are all the GC probe and they vanish. Decided then, on that evidence.
5. **Follower (SpaceMouse and GUI) replans move off the emit tick** onto a planner-side 40 Hz thread, with up to
   one tick (25 ms) more teleop latency: accepted.

## 3. Design

### 3.1 The process

- `motion/trajectory/emitter_process.py`, spawned by `trajectory_node` like the solver worker and the
  forwarder: posix_spawn, a SEQPACKET socketpair, no rclpy. Spawned from the main thread (PDEATHSIG follows the
  spawning thread; `stream_forwarder.py` documents it).
- SCHED_FIFO 19 (one below the forwarder's 20), pinned off CPU0, `mlockall`, `gc.freeze`, its own 40 ms stall
  dump, and the sole binder of :5557 (BUG-96 stays true). The bridge and the forwarder are unchanged.
- It owns the stream view (active plan, t0, handoff), the 25 ms grid loop, frame build, the step backstop
  (BUG-184), `seq`, stats, and the :5557 PUB. It imports numpy, `jugglebot.motion` pieces and the generated
  `hardware_config`, never rclpy.
- It receives the plan objects themselves (a closed, whitelisted set of pickled types) and runs the unchanged
  `KnotEmitter.frame()`. Pre-built Knots are rejected, on weaker ground than first
  written: at about 0.8 ms per 3-Knot frame (M2) a 120-Knot record costs tens of ms of GIL time, not 100 to 200
  ms. It is still work on the contended thread and has to be rebuilt at every Splice, so the choice stands on
  that alone.
- READY handshake: the emitter echoes dt, L, N, C, the geometry fingerprint and the limits hash; any mismatch
  with the planner and it refuses to stream.

### 3.2 Messages

| Direction | Message | Content |
|---|---|---|
| planner to emitter | `config` | dt, L, N, C, limits, geometry fingerprint |
| | `clock` | `{offset}`; the planner stays the one owner (I-EMIT-5) |
| | `stream` | `{on}`; an edge, never a lease (a stalled planner must not stop the stream) |
| | `install` | `{base_ver, mode STRICT or FORCE, plan, t0, handoff, t_change, unsampled_before?, require_no_handoff?, reseed}` |
| | `freeze` | `{reason}` |
| | `limits`, `shutdown` | |
| emitter to planner | `ack` | `{ver, accepted, code, t_apply, claimed_t_k, handoff_wrapped}` |
| | `event` | `{backstop_freeze, ver}` |
| | `stats` | 10 Hz: gaps, overruns, ack latency, claim |

### 3.3 The apply-time install check (the single enforcement point of I-WIRE-8)

The emitter checks every install at the moment it applies it. A STRICT install states `t_change` and is
refused (`WIRE_OUTRAN`, shown to skill_node as `SPLICE_TOO_LATE`) if `t_change <= t_claimed + (L+C-1)*dt`,
where `t_claimed` is the last claimed grid time. FORCE installs (the I-WIRE-8 exceptions: guard descent,
freezes, follower, operator moves, lane hold) apply at the next tick. Every install carries a
compare-and-swap on the stream version, which replaces today's `precondition` and epoch closures. A refused
install leaves the running record playing to its rest terminal.

This closes a gap that exists today (inferred from code, untested): the Splice fence and the swap in
`install_segment` are not atomic, so an executor stall between them is not re-checked, and a late swap goes
through unchecked. In the process the check happens after the claim, where the answer is exact.

### 3.4 The planner's mirror

The planner keeps a mirror of the emitter's view so it can plan the next Segment against what the wire
carries. The mirror and the emitter apply the same pure function (`stream_view.apply`, in the shared module
from Phase E1), and the mirror changes only on an accepted `ack` (I-EMIT-3). Divergence between mirror and
view is the largest code risk of the plan. A late ack is reconciled by `ver`; an ack timeout refuses the
install and leaves the mirror unchanged.

### 3.5 Latency and cost (measured 2026-12-11, section 6)

Today an install is a microsecond swap, then a 0 to 25 ms wait for the tick, then the build. The process adds
pickle and IPC and an ack wait to `install_segment`: measured send-to-ack p99 0.18 ms idle, 0.19 ms loaded,
dumps/loads p99 at most 0.057 ms (M3). The re-aim and
Splice horizons are kept as they are (`WIRE_READ_KNOTS` and one Knot of install flight); the process makes
them exact, it does not shorten them. The process measured about 3 percent of a core, import about 175 ms, RSS 34 to 40 MB (M2).

## 4. Safe state

The Teensy Guard stays the authority; the emitter is not in the safety loop. Hold, graceful stop, Guard latch
to profiled descent and lane recovery stay planner decisions (latency dominated by /link_status at 10 Hz and
the executor, plus the IPC above).

| Case | Result | Firmware sees | Step? |
|---|---|---|---|
| Emitter dies | planner sets `EMITTER_DOWN`, refuses installs, skill_node ends the Attempt; restart only while not streaming and with a fresh seed; never an in-process fallback (I-EMIT-6) | cover runs out, STOP (I-FW-20), forwarder holds (I-STREAM-2), stale-Setpoint E-stop at 250 ms, guaranteed by 350 ms (I-FW-1) | none |
| Emitter hangs | stats silent 300 ms or no ack in 75 ms: `EMITTER_DOWN` and SIGKILL; if it wakes first it resumes on the grid and the resume test decides | as above | none |
| Emitter falls behind | catch-up (if `emit_catch_up`), overruns counted, stall dump at 40 ms | late frames inside the cover | none |
| Planner dies (play-to-rest, reviewed before E2; exit-at-once only if rejected) | the emitter plays the installed view to its rest terminal, capped, then goes quiet | frames end at rest: a STOP at rest, then the stale-Setpoint E-stop | none |
| Planner hangs | no lease: the emitter plays the view to rest and streams that rest, as today | a normal stream at rest | none |
| Channel stalls | non-blocking send; an ack timeout refuses the install; mirror unchanged | the unchanged stream | none |

**Open design point, play-to-rest on planner death** (owner leaning, to be confirmed at the design review that gates Phase E2;
the design did not work these out, and Phase E2 does not start until every one is decided and recorded in this plan):

1. **The cap**: how long the emitter may keep playing after the planner is gone, and what it does if the view
   has no terminal inside the cap (a long record, a Hold).
2. **What "rest terminal" means for each installed plan type**: a REST Segment has one; a HoldPlan is at rest
   already; a CyclePlan or TrajectoryPlan ends in a Segment whose terminal is rest only by the every-segment
   rest-terminal invariant; a plan that is already a stop or a freeze needs no play.
3. **Reaping the orphan**: PDEATHSIG kills the child at once, which is the opposite of play-to-rest, so it
   cannot be used as it stands; the emitter needs channel-EOF detection plus a parent-liveness check, and a
   guaranteed exit after the cap, so a dead planner never leaves a streaming orphan.
4. **What the firmware then sees**: the Setpoint stream stops at rest, so the firmware STOPs at rest and the
   stale-Setpoint E-stop follows (I-FW-1). Unflown on hardware until E2's bench rung.
5. **Interaction with the forwarder hold and a relaunch**: a new planner binding :5557 while the orphan still
   holds it (BUG-96's sole-binder rule).

## 5. Contract

PROPOSED. These rows land in `INVARIANTS.md` with the code of the phase that builds them, not now. Each has one
enforcement point and one test.

| ID | Statement | Enforcement point | Test | Phase |
|---|---|---|---|---|
| I-EMIT-1 | The emitter process never imports rclpy; it runs SCHED_FIFO with a logged fallback | the import graph of `emitter_process.py` | subprocess import test | PE2 |
| I-EMIT-2 | An accepted STRICT install never changes a committed Knot of a published frame | `EmitterCore.apply` (the single check of I-WIRE-8) | published-Knot contract test with acks arriving after the claim | PE1 (in-thread), PE2 |
| I-EMIT-3 | The planner mirror equals the emitter view after every ack | shared pure `stream_view.apply` | random-sequence property test | PE2 |
| I-EMIT-4 | Stamps strictly increase on the grid; no not-yet-due frame is ever sent | `EmitterCore.send` | injected-overrun loop test | PE0 (catch-up), PE1 |
| I-EMIT-5 | One owner of the clock offset | the `clock` message | equality test | PE2 |
| I-EMIT-6 | Emitter down means silence, never another source of frames | the planner (`EMITTER_DOWN`) | kill test on the twin | PE2 |

## 6. Measure first

| Id | Probe | The number that decides |
|---|---|---|
| M1 | the Phase E0 instruments: per-tick timing in `trajectory_node`, a stall watchdog with thread stacks at 40 ms, the GC probe change | what share of wake gaps over 45 ms are the probe (gone after the change) and what runs in the rest: if gaps vanish, decision 4 applies; if some remain with a C call or preemption in the stack, the process is justified |
| M2 | a micro-benchmark of `KnotEmitter.frame()` on the Jetson, idle and under Sitting load | **Measured 2026-12-11** (Python 3.8.10, 5,000 builds, idle and under 4 busy processes): frame build p99 0.73 to 1.04 ms (estimate was 3 to 5 ms; one 6.9 ms sample in 5,000 loaded Throw builds, p99.9 1.08 ms); CPU about 3 percent of a core (estimate 12 to 20). No threshold tripped. Not measured: SCHED_FIFO, pinning, mlockall, a real Sitting load, the rest of the tick, Hop, Tilt or learner plans. Tables: `temp/reports/pway12/emitter_bench_results.md` (gitignored runtime copy) |
| M3 | pickle time and size of the largest CyclePlan, HoldPlan and TrajectoryPlan, and the ack round trip under Sitting load | pickle over about 3 ms, an unpicklable type, or an ack p99 over 2 ms means the install message needs a smaller form before PE2. **Measured 2026-12-11** (same run): every plan type pickles, largest 5.0 KB; dumps/loads p99 at most 0.057 ms; SEQPACKET send-to-ack p99 0.18 ms idle, 0.19 ms loaded (one 3.16 ms sample in 1,000, p99.9 0.68 ms). No threshold tripped; the install message needs no smaller form. |
| M4 | catch-up against skip on the twin (`tools/probes/stall_chain_probe.py`), in-tick delays of 20 to 60 ms, against the forwarder's exhaustion prediction | catch-up must produce no STOP and no refusal where skip does, up to its tolerated delay (about 38 to 46 ms at 3 Knots, estimate; 68 ms at 4 committed, twin, parent plan § 3); otherwise the rule is dropped. **Run 2026-12-11** (`--m4`, FW 56 twin with the forwarder hold logic and pump gate, 138 cells per rule): 26 STOPs with catch-up against 65 with skip, no cell worse than skip. It cannot help a delay before the send (Hand cells at 40 to 60 ms STOP under both). No-STOP delay with the forwarder in the loop: Hand 31 / 44 / 37 ms (peak-up / slow-top / down), Legs 47 ms. **Narrowed criterion, accepted by the owner 2026-12-11:** the agent narrowed the pre-registered criterion after seeing the data; five Legs peak-up cells were excluded (both rules STOP there, and a pump-refused frame never reaches the Legs). Limits: catch-up gains nothing at Legs peak-up, and the twin does not model the Legs' MAX_DEVIATION guard, so the robot arm of FEAT-79 is its first real check. M4 passed. |

## 7. Phases

Every phase lands behind a flag that defaults off. The pass line of a phase is its gate.

### Phase E0: Instruments, the GC-probe change and the catch-up rule

Status 2026-12-11, all on held branches, nothing flown. `offline/emitter-tick-instruments` (8d435d24: tick
instruments, the stall watchdog on the emitter loop, parameter `emitter_tick_instruments` default true, launch
arguments `emitter_stall_watchdog` default true and `emitter_stall_watchdog_timeout_s` 0.03; cb1853f8: the GC
probe reads the frozen-object count once). `offline/emit-catch-up`, on top of it (013db583): the catch-up rule
behind `emit_catch_up` (parameter and launch argument, default false). Both passed `flock /tmp/jugglebot-tests.lock
./run_tests.sh -q` on 2026-12-11 (RESULT PASS; 1003 s and 981 s parallel). Instrument cost, measured: p50 10.8 us,
p99 14.0 us over 10,000 iterations. Flying needs a colcon build of `jugglebot` (no interface change). The
Sitting is Item FEAT-79 (arm A `emit_catch_up:=false`, arm B `:=true`).

As built, after an overrun the loop sends only the newest overdue grid instant at once, stamped on its grid
time, at most one overdue frame per overrun, then returns to the grid; a not-yet-due frame is never sent.

- Per-tick timing and the 40 ms stall watchdog in `trajectory_node` (M1).
- Drop `get_freeze_count` from the 1 Hz GC probe (owner decision of 2026-12-11).
- The catch-up overrun rule at the grid loop, flag `emit_catch_up` default off (owner decision 3): an overdue
  grid frame is sent late, in order; a not-yet-due frame is never sent (BUG-110 was an early frame). A tick
  delay then becomes one late frame instead of a missing one. Control walk-through: with a 45 ms tick, frames
  stamped t_k and t_k+25 go out back to back at t_k+45, each stamped on the grid; the firmware's cover sees
  two frames that are late but monotone, instead of one gap. The risk is a burst that shifts the firmware's
  view of "now" relative to the plan, which is why M4 gates it.
- Gate: M4 on the twin (done, § 6); then the catch-up arm flies on the bench Hand first (owner, 2026-12-11), Item
  FEAT-80; then the Sitting FEAT-79 with the instruments on and the A/B of `emit_catch_up`.
- Why the bench uses the probe, not the emitter: no bench mode runs the emitter of `trajectory_node` (the bench
  launch starts neither `trajectory_node` nor `skill_node`), so `tools/probes/fw54_bench_stall.py` gained
  `--pattern {stall,skip,catchup,both}`, `--pair-gap-ms`, `--pattern-delays` and `--depth` (commit 2e9ad8c4 on
  `offline/emit-catch-up`; probe and its test only). Twin dry-run at 3 / 3, all three phases: 20 ms clean under
  both; 30 ms STOP under skip, clean under catch-up; 40 and 50 ms STOP under both. The bench pass line covers
  the 20 and 30 ms cells; 40 and 50 ms are data. The bench cannot show the emitter's own scheduling or the Legs.
  **Decision gate after the Sitting** (owner decision 4): if the gaps are all the GC probe and vanish, the
  owner decides then whether to stop before PE1; nothing is pre-judged here.

### Phase E1: Extract a pure EmitterCore

- Extract the view, the apply-time check (section 3.3), the step backstop and the send rule into a pure
  `EmitterCore` and the shared `stream_view.apply`; the existing emit thread calls it. No process yet.
- Behaviour identical to today except where a check becomes exact; the extraction is bit-identical in the
  frame stream for the same installs.
- Gate: the sim gate (identical Catch outcomes) and a frame-replay identity test over recorded installs;
  M2 measured here.

### Phase E2: The emitter process

- The process, the IPC, the planner mirror, the ack, status, the stall dump; flag `emitter_process`; the
  follower moves to a planner-side 40 Hz thread; the play-to-rest behaviour (section 4), built only
  after its design review has settled the open points; if the review rejects it, the emitter exits at once on
  channel EOF instead, and this is recorded here. M3 gates the install message.
- Gate 0: the planner-death design review, held before the first line of process code. A design was produced
  2026-12-11 and is with the owner for review (not decided). It recommends play-to-rest in a narrow form: keep
  streaming the installed view, accept no more messages, stop one cover after the view's rest terminal or at a
  provisional 4.0 s cap, exit on a kernel timer; exit at once on Ctrl-C or an orderly shutdown; stream-rest-forever
  rejected. Owner questions: a ball launched with nobody to catch it, whether a Catch on its last aim is
  played, the cap, whether a relaunch kills an orphan past its deadline. Section 4's open points stay open.
- Gate: the dress-rehearsal ladder below, passed on the twin and the bench Hand, then rehearsed against the
  LIVE `/robot_state` on the loaded Jetson (launch up, bag recording, GUI up) before the robot is powered.

### Phase E3: Robot Sitting with the flag on

- It does not start until the E2 bench kill-the-planner rung has passed.
- A robot Sitting with `emitter_process` on; the owner flips the default only after it.
- Robot pass line: no delivery-caused LANE_REFUSED, `max_emit_gap` at most 30 ms, zero emitter overruns, ack
  p99 under 2 ms, and the Catches made since the last delivery-caused loss count toward the 3,000 (886 on
  2026-12-11), by the Pathway's count rule. One Attempt ended by late delivery of the Knot stream, flag on or off, resets that count.

### Phase E4: The folding question

- Revisit folding into the forwarder only if the process shows a cost the design did not expect. Owner decides.

### Dress-rehearsal ladder (Phase E2 gate)

1. Sim gate: Catch outcomes identical with the flag on and off.
2. Twin: planner stalls of 50 to 500 ms leave no wire gap; a Splice after the claim is refused; killing or
   stopping the emitter gives a cover STOP with no step.
3. Bench Hand on FW 56: SIGSTOP `trajectory_node` mid-Throw and the Segment completes; kill the emitter and a
   hold forms with the stale latch by 350 ms; the ring shows no step; kill the planner and the emitter plays to
   rest (play-to-rest as settled at the review; or, if it was rejected, the emitter exits at once and the cover STOP follows with no step).
4. Robot: the pass line of Phase E3.

## 8. Not verified by the designer

Carry this list unsoftened; each item is a risk until checked.

- Only M2 and M3 are measured (idle and four busy processes, not a Sitting load; no SCHED_FIFO, pinning or
  mlockall; Hop, Tilt and learner plans not built). The cost of the rest of the tick is unmeasured.
- Whether every installed plan type pickles (HoldPlan, TrajectoryPlan, the largest CyclePlan) is unchecked.
- skill_node's handling of reply codes (how `WIRE_OUTRAN` and `EMITTER_DOWN` reach it) is unread.
- `executor.install_segment`, the follower, the `ForwarderProcess` spawn code in detail and the firmware were
  not read for this design.
- The Splice check-then-swap gap (section 3.3) is inferred from code and untested.
- Planner-mirror against emitter-view divergence is the largest code risk and has no test yet.
- FIFO 19 under the forwarder's 20 on the 6-CPU box is assumed acceptable, not measured.
- The tolerated catch-up delay (38 to 46 ms at 3 Knots) is a twin figure; the Legs' MAX_DEVIATION guard is not modelled there.

## 9. What this plan does not do

- It does not loosen the Guard, the grace values, SETPOINT_STALE, or any firmware threshold, and does not
  widen the firmware resume tolerance (stream-delivery-contract § 6 item 5).
- It does not change the Hand step at the Catch to fresh-origin REST handover (owner, 2026-12-06: accepted).
- It does not change frame depth (3 Knots, 3 committed); per-goal depth is IDEA-35.
- It does not add a fallback that emits from the planner process when the emitter is down (I-EMIT-6).
- It does not touch the bridge, the forwarder or the can-bridge firmware.
- BUG-185 (the refused hold) stays in PS8.
