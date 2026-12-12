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
  the wire. The planner-death review (Gate 0 of Phase E2) was held 2026-12-11: play-to-rest adopted,
  cap 4.5 s, passed. Phase E0 (instruments, the GC-probe change, a
  catch-up rule) is built on held branches, unflown.
steps:
  - {id: PE0, title: "Instruments, the GC-probe change and the catch-up rule", kind: phase, status: in_progress, effort: s, hardware: robot}
  - {id: PE1, title: Extract a pure EmitterCore, kind: phase, status: in_progress, effort: m, hardware: none}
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
2. **Planner death: PLAY-TO-REST adopted in a narrow form (owner, 2026-12-11, Gate 0 of Phase E2); cap 4.5 s,
   ceiling 10 s (owner, 2026-12-11).** Section 4.1 holds the decisions and the figures behind them.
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
| | `install` | `{base_ver, mode STRICT or FORCE, kind, plan, t0, handoff, t_change, unsampled_before?, require_no_handoff?, reseed}` |
| | `freeze` | `{reason}` |
| | (`kind`) | a closed set: skill Segment or REST, operator move, handoff, hold, guard descent, follower, `timed_target`, graceful stop; it drives the play-out decision (I-EMIT-7) |
| | `limits`, `shutdown` | |
| emitter to planner | `ack` | `{ver, accepted, code, t_apply, claimed_t_k, handoff_wrapped}` |
| | `event` | `{backstop_freeze, ver}` |
| | `stats` | 10 Hz: gaps, overruns, ack latency, claim |

### 3.3 The apply-time install check (the single enforcement point of I-WIRE-8)

The emitter checks every install at the moment it applies it. A STRICT install states `t_change` and is
refused (`WIRE_OUTRAN`, shown to skill_node as `SPLICE_TOO_LATE`) if `t_change < t_claimed + (L+C-1)*dt`,
where `t_change` is the seam time and `t_claimed` the last claimed grid time (strict `<`: a wire-horizon stop's
seam lands exactly on the bound and must pass; inferred from code, untested). FORCE installs (the I-WIRE-8 exceptions: guard descent,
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
| Planner dies, unannounced (SIGKILL, OOM, segfault, uncaught exception) | play-to-rest: the emitter streams the installed view unchanged, accepts no message, builds no plan, stops one cover after the view's rest terminal or at the cap (kind rules in 4.1), exits | planned motion to rest, then a zero-motion STOP and the stale-Setpoint E-stop 250 to 350 ms after the last frame; the ODrives hold position, the Platform stays up | none |
| Planner exits orderly, or SIGINT, SIGTERM, SIGHUP | the emitter sends nothing more and exits at once (the forwarder and bridge are going down too; frames would reach nothing) | cover STOP, then as above | none |
| Planner hangs | no lease: the emitter plays the view to rest and streams that rest, as today | a normal stream at rest | none |
| Channel stalls | non-blocking send; an ack timeout refuses the install; mirror unchanged | the unchanged stream | none |

### 4.1 Planner death: decided 2026-12-11 (owner, Gate 0)

- **Detection:** control-socket EOF or a parent-pid change, checked every tick; never time-based, so a stalled
  planner (SIGSTOP, GIL hold) cannot look dead. No PDEATHSIG (it would kill the child at once).
- **Play-out:** the view plays unchanged; the emitter stops sending one cover after the view's rest terminal
  (the first frame wholly on the terminal hold, T_end + 50 ms at 3 Knots) or at the cap, then exits. A kernel
  timer (SIGALRM at its default action, plus RLIMIT_RTTIME against a FIFO spin) guarantees the exit. Streaming
  the rest pose forever is rejected: an Armed robot nobody plans for, no fault shown, a process that never exits.
- **Exit-at-once is rejected as the default** (owner: hard stops are to be avoided as far as possible).
  COMPUTED FROM CONSTANTS, NOT MEASURED: the firmware STOP decelerates the Legs at up to 250 rev/s^2 against a
  planned 5.2 m/s^2 equivalent (about 3.4x, about 7x the jerk). A Hand STOP mid-upstroke is a C1 stop whose
  acceleration steps to about 4500 rev/s^2 (about 15 g): before release it throws the ball off its path, and
  above Apex 1.10 it overruns the stroke clip. Both options end in the same held state (stale-Setpoint E-stop
  250 to 350 ms after the last frame, ODrives holding position, Platform up); only the motion before it differs.
- **A Throw in progress is finished** (the ball lands on a Cup that is still); the option to drop a Segment not
  yet started is not taken. **A Catch on its last aim is played out** (no re-aim is possible).
- **Relaunch:** the orphan writes `temp/run/emitter.pid` with its pid and deadline. A new emitter whose bind
  fails waits until deadline + 0.5 s; past it, it verifies the pid is that emitter, SIGKILLs it, then binds. It
  never streams beside the orphan (BUG-96).
- **Not played, nothing to play:** Stow, Activate, Park and Homing are bridge and firmware ladders, not installs.

**DECIDED (owner, 2026-12-11): the cap.** Census 2026-12-11 (code limits and the launch logs of 2026-12-06 to
2026-12-10): longest remaining time at install observed 3.82 s (a rebased REST of 3.50 s plus a 0.32 s slide,
2026-12-07; p99 3.45 s, n=128); opening REST worst case from code 3.61 s; CATCH 1.10 s plus 0.225 s lead; THROW
0.725 s plus 0.35 s lead; go_home 2.0 s; go_to_pose 0.20 s observed. Unbounded in code: `timed_target` (up to
60 s of lead, `max_timed_lead_s`, then its move), a `go_to_pose` with a large `duration_s`, a
`go_home_duration_s` above the cap; no code cap on Segment or REST length exists.
- **Cap 4.5 s from the moment of death** (covers the 3.82 s observed maximum and the 3.61 s opening REST).
- **Past the cap** the emitter continues only until the first frame that is fully at rest, then stops sending.
- **Absolute ceiling 10 s from death**, enforced by the kernel timer: the process exits there whatever it plays.
- **Not played out (the emitter stops sending at once on planner death):** a Guard descent, a follower
  (teleop) plan, a `timed_target` and a long operator move (owner: risky to play out with no planner).
  Consequence, plain: stopping at once mid-motion hands that motion to the firmware's cover STOP, accepted for
  these kinds. A `timed_target` caught in its lead is at rest, so its stop produces no motion.
- **"Long operator move" (Claude's reading, to be confirmed at the PE2 build):** a `go_to_pose` or `go_home`
  whose remaining time at death exceeds the 4.5 s cap is stopped at once; one that ends within the cap is
  played out like a Segment. With that reading the continue-to-first-at-rest rule applies only to a skill
  Segment or REST that outlasts the cap (none observed; no code bound on their length).
- The play-out decision is made in one place, from (`kind`, remaining time), and has a test per kind (I-EMIT-7).

### 4.2 Failure modes play-to-rest adds, each with its single bound

| Failure mode | Bound |
|---|---|
| motion nobody supervises | the cap; disarm, Stow and the E-stop button stay live |
| a bad plan that killed the planner is played anyway | the step backstop, the non-finite checks, I-EMIT-8 at apply |
| an orphan that never exits | the kernel timers (SIGALRM, RLIMIT_RTTIME) |
| an orphan blocks a relaunch | the bind wait, then the kill past its deadline (I-EMIT-9) |
| a stalled planner taken for dead | impossible by construction (EOF or parent-pid change only) |
| a ball launched with no catcher | accepted by the owner |

Accepted double fault: an emitter already hung when the planner dies never arms its timer; it is silent, and
the next relaunch now kills it.

### 4.3 Not determined, each with its measurement

- **PD-1:** whether any ODrive has its own watchdog configured (it lives in ODrive NVM, not in the repo). Latch
  the stale-Setpoint E-stop at rest on the bench, then on the robot, and watch the Leg positions for 60 s.
- **PD-2:** the stale-Setpoint latch has never been shown on FW 56 hardware at a guaranteed gap; both options end in it.
- **PD-3:** the real C1 and C2 stop magnitudes (Platform IMU), to measure what play-to-rest avoids.
- **PD-4:** what the forwarder and the bridge do on Ctrl-C (inferred, not observed).
- **PD-5:** the duration census gaps above; and whether skill_node cancels a requested Ball Butler feed when the
  Attempt ends.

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
| I-EMIT-7 | On an unannounced planner death the emitter streams the installed view unchanged, accepts no message, builds no plan, sends nothing after `min(T_end + (N-1)dt, t_death + 4.5 s)` (past 4.5 s only until the first frame fully at rest; never past 10 s) and exits; for the kinds guard descent, follower, `timed_target` and a move longer than the cap it stops sending at once, the decision made in one place from (`kind`, remaining time); on SIGINT, SIGTERM, SIGHUP or `shutdown` it sends nothing more and exits at once; the kernel ends it by deadline + 0.5 s | `EmitterCore.orphan_deadline()` and the single send gate `EmitterCore.send`, plus the ITIMER_REAL backstop | twin kill test, one case per `kind`: SIGKILL the planner at five moments (mid-Throw upstroke, mid-Catch, REST, operator move, handoff); the frame stream is bit-identical to the no-death stream up to the deadline and empty after; exit within deadline + 0.5 s; SIGSTOP of the planner for 2 s changes nothing | PE2 |
| I-EMIT-8 | Every view the emitter accepts is rest-terminal: just before `total_duration`, all six pose channels and the Hand have velocity and acceleration below a small epsilon (today only Segments have a test proving it) | `stream_view.apply` refuses `NOT_REST_TERMINAL` | property test over every builder (move, follow, graceful stop, descent, the three Segment kinds, Splice, bump, StreamHandoff) plus a fabricated moving-end plan that is refused | PE2 |
| I-EMIT-9 | An emitter that cannot bind :5557 because an orphan holds it waits until the orphan's recorded deadline + 0.5 s, then kills it (after verifying the pid) and binds; it never streams beside it | the `emitter_process` bind | spawn an orphan with a deadline, then a second emitter: it binds after the deadline; with a hung orphan it kills it | PE2 |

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

Split in two on 2026-12-11 (seam design, unit 1), built on the held branch `offline/emit-catch-up`, so it
cannot land on main before FEAT-79 flies. Branch `offline/emitter-core`, held, unflown.

- **E1a, the pure extraction (built 2026-12-12).** The grid, overrun and catch-up send rule, the step
  backstop and `seq` live in `motion/trajectory/emitter_core.py`; the view in `stream_view.py`; the
  existing emit thread calls them. The thread, logging and the follower and pending-stop planning that run
  after a publish stay in the node (they move to a planner thread in E2).
- **E1a gate: the frame-replay golden** (`tests/ros/test_emitter_frame_replay_identity.py`, 10 synthetic
  scenarios, 464 frames, exact bytes), which passes on the code before and after the extraction. The sim
  gate is NOT a gate for this phase: `sim/skills_gate.py` runs its own `KnotEmitter` loop and cannot see
  the node's emit path. The golden does not cover follower modes, the Guard and lane-latch paths, the bump,
  emit lead 1 or 7/4 frames. Frame bytes differ between one OpenBLAS thread and several, so the test pins
  one.
- **E1b, the exact apply-time check (section 3.3), built 2026-12-12 on the owner's go.** A probe on the old
  code reproduced the gap: a Catch spliced into a rebased REST, stalled 60 ms between check and swap, was
  accepted and rewrote a committed Hand velocity Knot by 0.197 rev/s (0.867 rev/s at 90 ms); stalls up to
  40 ms changed nothing. `stream_view.seam_clears_wire`, run under `_plan_lock` as the `_install`
  precondition and in the bump's `still_ok`, now refuses those as `SPLICE_TOO_LATE` or `ORIGIN_TOO_LATE`,
  on top of the wall-clock checks. All 10 `_install` call sites are classified; the I-WIRE-8 row names the
  check. The audit found no way for it to refuse without a stall of more than about 50 ms between the
  transit guard and the swap (from code, not measured); a band REST is refused first by the existing
  34.5 ms fence.
- **Gate and audit (2026-12-12):** `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q` PASS (parallel
  936 s, serial 37 s); one audit pass over the four commits, no behaviour findings.
- **M2 on the extracted tick (2026-12-12, loaded box):** p50 per tick rose 12 to 24 us (hold 888 to 908,
  moving REST 1202 to 1214, Throw 1045 to 1069); p99 on the quieter runs 0.96 to 1.49 ms with no
  separation between trees. The tail was unmeasured: load 15 to 19 spoiled it.
- **M2 on the extracted tick, idle box (2026-12-12 23:23, load 0.16, no live Sitting, five alternating
  rounds of 2,100 ticks each, one BLAS thread, pre-extraction `ec3ed7ad` against `offline/emitter-core`):**
  median of the five rounds, p50 / p99 per tick in us: hold 884 / 925 before, 904 / 965 after; moving
  REST 1215 / 1320 before, 1231 / 1356 after; Throw 1057 / 1189 before, 1073 / 1237 after. The extraction
  costs +16 to +20 us at the median (+1.3 to +2.3 percent). The p99 reads +36 to +48 us but the rounds
  overlap (the pre-extraction hold p99 alone spans 908 to 968), so no tail difference is claimed. The
  slowest single tick in any round was 1.59 ms, against the 25 ms grid. Raw rows are in a scratchpad
  file and not kept; the harness is the loop of `emitter_frame_replay_identity` with the tick timed.
- Not verified: no sim or robot run; emit lead 1 and 7/4 frames; the `timed_target` exemption rests on
  reading. Lands with PE0 after FEAT-79.

### Phase E2: The emitter process

- The process, the IPC, the planner mirror, the ack, status, the stall dump; flag `emitter_process`; the
  follower moves to a planner-side 40 Hz thread; the play-to-rest behaviour (section 4.1). M3 gates the install message.
- Gate 0 (held 2026-12-11, passed in full): the planner-death review. Play-to-rest is adopted in its narrow
  form with the cap decided; the decisions and PD-1 to PD-5 are in sections 4.1 and 4.3. The review no longer
  blocks the build; E2 stays sequenced after PE0's Sitting decision gate and PE1.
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
   hold forms with the stale latch by 350 ms; the ring shows no step.
4. Planner death, four rungs: (a) twin: SIGKILL the planner at the five I-EMIT-7 moments (no mid-motion STOP,
   one zero-motion STOP, the stale-Setpoint E-stop by T_end + 400 ms, the orphan's exit time), then Ctrl-C, a
   SIGSTOP, a FIFO-spin injection and a relaunch inside the deadline; (b) bench Hand: `kill -9` of the planner
   mid-Throw upstroke (no ball, then a ball), mid-Catch and at REST, the ring showing the planned profile to
   rest and then the latch; (c) robot with the drives unpowered (45 V off, launch loaded, live `/robot_state`):
   the same kills, checking the wire, the orphan's life, skill_node's end code, Ball Butler and the relaunch;
   (d) robot powered, one rung each with the owner watching, Platform IMU on.
5. Robot: the pass line of Phase E3.

## 8. Not verified by the designer

Carry this list unsoftened; each item is a risk until checked.

- Only M2 and M3 are measured (idle and four busy processes, not a Sitting load; no SCHED_FIFO, pinning or
  mlockall; Hop, Tilt and learner plans not built). The cost of the rest of the tick is unmeasured.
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
