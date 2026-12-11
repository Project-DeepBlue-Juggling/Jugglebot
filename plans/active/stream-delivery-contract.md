---
title: Stream delivery contract - no Attempt lost to a host delay (prevent, tolerate, fail soft)
created: 2026-11-29
status: active
owner: Harrison
last_updated: 2026-12-11
pathway: stream-delivery-no-attempt-lost-to-a-host-delay
branch: main
scope: >-
  About 1 in 10 two-ball Attempts ends in a Hand MAX_DEVIATION latch after a host delay of 34-58 ms in delivering
  the Knot stream. Three layers close the class: the forwarding path leaves the rclpy process (prevent), FW 56 (the stall work, formerly called FW 54) frames
  carry 7 Knots of which 4 are committed (tolerate), and the firmware reports a STOP at once so the forwarder holds
  (fail soft). The Guard is not loosened.
steps:
  - {id: PS0, title: Evidence and offline reproduction, kind: phase, status: complete, completed: 2026-11-29, effort: m, hardware: none}
  - {id: PS1, title: Forwarder process and stall instruments, kind: phase, status: complete, completed: 2026-11-29, effort: m, hardware: none}
  - {id: PS2, title: Sitting S1 on FW 53 (retired; flown as FEAT-72), kind: phase, status: retired, effort: s, hardware: robot}
  - {id: PS3, title: Committed horizon in the planner, kind: phase, status: complete, completed: 2026-11-29, effort: m, hardware: none}
  - {id: PS4, title: FW 56 deep frames, kind: phase, status: complete, completed: 2026-11-29, effort: l, hardware: none}
  - {id: PS5, title: FW 56 STOP event and the forwarder hold, kind: phase, status: complete, completed: 2026-11-29, effort: l, hardware: none}
  - {id: PS6, title: Bench B1, kind: phase, status: complete, completed: 2026-12-05, effort: s, hardware: bench-hand}
  - {id: PS7, title: Sitting S2 and close-out, kind: phase, status: in_progress, effort: m, hardware: robot}
  - {id: PS8, title: Emitter-side lateness, kind: phase, status: in_progress, effort: m, hardware: none}
related_logbook:
  - 2026-11-29-fw54-deep-frames-stop-event-and-forwarder-hold.md
  - 2026-11-29-bridge-stall-chain-and-the-stream-delivery-contract.md
  - 2026-11-28-first-flight-of-the-learner-merge-and-the-15-mm-catch-authority-trial.md
  - 2026-11-25-emit-lead-planner-derivation.md
  - 2026-11-25-emit-lead-p2-measurements.md
  - 2026-11-23-bridge-stall-watchdog.md
related_code:
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py (the setpoint thread and the :5557 drain)
  - teensy_link/stream_forwarder.py (new in PS1), teensy_link/setpoint_pump.py
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_interp.cpp (cover, STOP, refusal, the latched Hand guard), fault_machine.cpp (the 10 Hz latch)
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py (WIRE_READ_KNOTS, EMIT_LEAD_KNOTS), emitter.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md (I-FW-1, I-FW-2; new rows in § 4)
  - tools/probes/teensy_link_profiling/hermite_xref/teensy_interp.py (the firmware's Python twin)
---

# Stream delivery contract

Branch `main`. Pathway PWAY-12 (`map/pathway-stream-delivery-no-attempt-lost-to-a-host-delay.md`).
It takes over BUG-89, BUG-58, FEAT-40 and FEAT-31. Narrative of the investigation: the logbook entry
written at PS0's close.

## 1. Context

The chain, identical in the three events of 2026-11-28 and behind 15 of 17 Hand MAX_DEVIATION latches
since 2026-11-18:

1. The setpoint thread in `teensy_bridge_node` stalls 34-58 ms. The emitter is on time.
2. The frame it then forwards reaches the can-bridge firmware 4.7-7.7 ms after the playing frame's
   cover (50 ms) plus Hand grace (20 ms) ran out. The firmware STOPs the Hand and latches a hold.
3. The firmware refuses the following frames, because the plan is still moving.
4. The host learns of the STOP in the 10 Hz heartbeat and its hold lands 80-340 ms later. The plan
   walks 2.7-8.1 rev from the held Hand and the 2.5 rev Guard trips.

The Guard reports a real walk-away and is not loosened anywhere in this plan.

**Root cause, from the code.** A frame stamped S with N Knots covers S + (N-1)T, T = 25 ms. In the
worst phase the largest delivery delay with no STOP is (N-2)T + grace - l, where l is the normal
stamp-to-firmware latency (6-13 ms today). With N = 3 that is about 29 ms on the fast upstroke and
35 ms elsewhere. The observed stalls exceed it by construction.

**What the evidence says about the stall** (2026-11-18 to 2026-11-28, 121 Attempts):

| Finding | Evidence |
|---|---|
| The stall is inside the bridge process | The bridge's own publishers gap in 6 of 9 stalls; the tracker in 0 of 9; emitter max gap 30.3 ms |
| Solver load raises the rate, it is not required | 15 of 23 stalls overlap a solve, 2.1 times chance (p = 0.0007); pre-registered bar was 3 times: UNDETERMINED |
| None of the three latch events had a solve running | Each stall ended 5-21 ms before the next CATCH solve began (log time, +/- 10-20 ms) |
| CPU contention is not the lever | `cpu_partition` A/B 2026-11-18: 3.2 against 3.3 drops per minute |
| GC is a second contributor | Excluded for the three latch events (probe n = 0); 61-94 ms pauses at two other stalls |
| A larger class exists | Five watchdog dumps of 313-372 ms show an executor thread inside rclpy `publish` |
| The watchdog is blind to this class | It needs a stall of 100-150 ms to dump |
| 2026-11-28 was not unusual | 3 latches in 18 Attempts, p = 0.34 against the base rate |

Working hypothesis, not yet shown: the setpoint thread shares the GIL with the executor, and a
blocking call under the GIL in an executor thread freezes it. PS2 was retired (flown as FEAT-72) and did not test it; PS8 picks it up for the emitter.
The fix in PS1 does not depend on it: it removes every in-process cause at once.

**Offline reproduction** (the firmware's Python twin, synthetic 60 rev/s stroke): a STOP from 38 ms
of delay at peak upward speed and 46 ms elsewhere; the Guard band fills 62-88 ms after the STOP at
peak speed and 104-132 ms on the way down; a stall at the slow top of the stroke stops and resumes
with no refusal. PS0 replaces these with numbers from the real firmware build.

## 2. Owner decisions 2026-11-29

- "Fixed for good" means no Attempt lost at all to this class.
- A firmware change is in scope (FW 56, PROTOCOL 15).
- The cost of one more Knot of planner horizon is accepted.
- The stall watchdog may be lowered for the next Sitting.
- Nothing on the box is known to coincide with the events.
- Deep frames replace the emit lead (`emit_lead_knots` stays 0).
- The Leg guard reference as built is approved: it lags the played span by one span (I-FW-21, an
  amendment to I-FW-2).
- Holds and graceful stops seed one Knot later, at the committed horizon, so no install of any kind
  rewrites a committed Knot. Every host-initiated stop begins 25 ms later, at 3 committed Knots too.

Open, for the owner (§ 6): whether sessions may run suites during a Sitting.

## 3. Design

Three layers. Each row says what it removes and what it leaves.

| Layer | What | Removes | Leaves | Cost |
|---|---|---|---|---|
| Prevent | The forwarding path runs in a process that never imports rclpy (`teensy_link/stream_forwarder.py`), blocking on the socket | Every in-process stall of the bridge: GIL, DDS lock, bridge GC | Emitter-side delays in `trajectory_node`; box-wide starvation | A second process to supervise; flag on by default since 2026-12-06 (owner, after Sitting S2) |
| Tolerate | FW 56 frames carry 7 Knots (150 ms of plan), the first 4 committed | A STOP for any delay up to X_g; for most delays up to X_c | A delay past X_c; a delay past X_g with an install inside the stall | One Knot of planner horizon (re-aim budget p50 276 to 263 ms); wire 240 to about 466 B; a flash |
| Fail soft | FW 56 sends a STOP event within 2 ms with the stop's final position; the forwarder sends no frame that fails the resume test and holds the stopped group | The Guard latch after a STOP, while the forwarder lives | The Attempt itself: a Hand STOP mid-Throw cannot be survived | A new message and port; hold logic nearest the wire |

**X, the no-STOP delay, worst phase.** X_g = (C-2)T + grace - l, for any install timing, and
X_c = (N-2)T + grace - l, when no Splice, re-aim or hold changed a tentative Knot during the stall.
Measured on the twin and the real firmware build at l = 2 ms: X_g 68 ms and X_c 143 ms predicted;
the first STOP is at 144-146 ms with no install and at 98-100 ms with one (an install only stops
the Hand once the new plan visibly diverges before the late frame arrives). At 3 Knots the same
harness gives 38-46 ms. l under the forwarder is unmeasured and X moves one for one with
it; PS2 was retired, and the forwarder loop gap measured on the robot was 6.1 ms at most (2026-12-06, second flight). Five committed Knots would give X_g of about 91 ms for a second Knot of horizon.

**Why deep frames and not an emit lead.** Both extend the cover and both cost one Knot of horizon.
The lead also moves the first Knot, which drops the fresh-REST rebase threshold from 75 to 50 ms
(the measured 40 % of RESTs newly rebased), relies on the firmware queue, and needs the drain
rewritten: with today's newest-only drain the twin shows lead 1 tolerating only 52 ms. Deep frames
at lead 0 keep the drain and the rebase threshold. `emit_lead_knots` stays 0. Only the
holds-at-the-wire-horizon change from `offline/emit-lead-p3` is still needed.

**Firmware promotion rule (FW 56).** While the playing frame is inside its committed cover plus
grace, a successor is accepted exactly as FW 53 accepts it. Past that, in the tentative spans, a
successor is accepted only within the existing RESUME tolerances; otherwise the group stops at once
and latches, as FW 53 does at exhaustion. Nothing that flies today is refused, and no tolerance
widens.

**Can an Attempt survive a Hand STOP mid-Throw?** No. The STOP takes the Hand to rest; the release
is gone. "No Attempt lost" therefore rests on the first two layers. The third only makes a loss soft:
no FAULT, no CLEAR_ERRORS.

**One 25 ms cycle under the design** (lead 0, N = 7, C = 4):

- On time: the successor is promoted about 4 ms into its first span on the same committed cubic.
  Position, velocity and acceleration feedforward are continuous, as today. A Splice changes Knots
  at least 4 periods ahead, which were sent as tentative and never played.
- 60 ms late: the playing frame runs on through committed Knots; the successor lands inside
  committed cover plus grace and is accepted. No STOP. Today this is the chain in § 1.
- 120 ms late: the playing frame is in its tentative spans. An unchanged plan passes the resume test
  and plays on. A plan changed inside the stall fails it: immediate stop, event, forwarder hold, no
  latch.
- Segment boundary: Knots are Knots; nothing special.

**Rejected.** Widening the firmware's resume tolerances (a 17 rev/s step into the Hand). SCHED_FIFO
on the solver worker (it stalled the stream 60-96 ms per solve on 2026-10-28). CPU pinning (no
effect on drops). A host hold from `skill_node` (it shares the paths that cost 80-340 ms).

## 4. Contract

Rows to land in `INVARIANTS.md` with their phase, each with one enforcement point and one test.

| ID | Statement | Enforcement point | Test | Phase |
|---|---|---|---|---|
| I-STREAM-3 | The forwarding path runs in a process that never imports rclpy; loop gaps over 10 ms are counted and reach /link_status | `stream_forwarder.py` | subprocess import test | PS1 |
| I-WIRE-8 | A frame carries FRAME_KNOTS Knots and declares COMMITTED_KNOTS; no install changes a committed Knot of a published frame | `schedule.py`, emitter `frame()` | published-Knot contract test, every install kind | PS3 |
| I-FW-20 | The promotion rule of § 3; exhaustion at (FRAME_KNOTS-1)T + grace | `leg_interp.cpp` `sched_apply` / `sched_advance` | native scheduler test | PS4 |
| I-FW-21 | The Leg MAX_DEVIATION reference lags the played span by at most one span, and is the first Knot for every 3-Knot frame (amends I-FW-2; approved 2026-11-29) | `leg_interp.cpp`, `fault_machine.cpp` | native fault-machine test | PS4 |
| I-FW-22 | Every STOP, refusal and resume edge is sent within 2 ms with the stop's final position | firmware net task | native test and host decode test | PS5 |
| I-STREAM-1 | A delivery delay up to X_g never produces a Hand STOP; up to X_c never, absent an install in the stall | firmware cover with the forwarder | twin stall sweep: delay by phase by install time | PS4 |
| I-STREAM-2 | While the forwarder lives, a STOP or refusal never produces a Guard latch | `stream_forwarder.py` hold rules | closed loop on the twin, stalls 60-240 ms | PS5 |

## 5. Phases

| Phase | Lands | Flies at |
|---|---|---|
| PS0 | main (tests, probe, logbook) | none |
| PS1 | main, flag off | PS2 |
| PS2 | Sitting | FW 53 |
| PS3 | the held branch, defaults 3 and 3 | PS7 |
| PS4, PS5 | one held branch (PROTOCOL 15 lockstep) | PS6, PS7 |
| PS6 | bench | FW 56 |
| PS7 | Sitting, then merge | FW 56 |
| PS8 | offline diagnosis, then a design if the fallback fires | FW 56 logs of 2026-12-07 and 2026-12-09 |

### Phase S0: Evidence and offline reproduction — COMPLETE 2026-11-29

The tabulation and the digests are done (§ 1). Remaining: the chain promoted to
`tools/probes/stall_chain_probe.py`; `tests/firmware/test_stall_stop_guard_chain.py` pinning it on
FW 53 at lead 0; one native scenario on the real `leg_interp.cpp` and `fault_machine.cpp` that
measures the STOP-to-exceed time and the largest safe hold latency, replacing the twin's estimates.
Close: the logbook entry in full investigation form, with the pre-registered criteria and the
UNDETERMINED verdict.

### Phase S1: Forwarder process and stall instruments — COMPLETE 2026-11-29

- `teensy_link/stream_forwarder.py`: spawned by the bridge (posix_spawn, a socketpair, exit on parent
  death); newest-only drain and the existing pump unchanged; enable and disable by explicit message,
  never a liveness lease; its own sequence counter; stats to the bridge at 10 Hz (loop-gap
  histogram, forward gap, drops, stamp-to-send latency, scheduling class); a 40 ms stall dump of its
  own. SCHED_FIFO 20 is tried and falls back; `gc.freeze()` after import.
- Bridge integration behind `stream_forwarder` (the node's own default stays false; the robot launch default is true since 2026-12-06, owner decision after Sitting S2); stats on /link_status.
- Instruments, flag-independent: a watchdog able to dump at 30 ms; a stall line carrying its own
  event time; begin and end times on each solve line.
- Safe state: forwarder death means no frames, the firmware's cover STOP, then the stale-setpoint
  E-stop (I-FW-1: 250 ms stale, the latch guaranteed only from about 350 ms), unchanged.
- Gate: `./run_tests.sh --full` (bridge-node change). I-STREAM-3 lands here.

### Phase S2: Sitting S1 on FW 53 (retired; flown as FEAT-72)

Never flown as written; its forwarder off-against-on comparison flew as FEAT-72 (complete 2026-12-06). Status `retired`; PS8 takes its open question.
Forwarder off against on, at least 15 minutes of two-ball Attempt time per arm, watchdog at 30 ms,
`gc_freeze` on in both arms. Record: forwarder loop-gap histogram, l, forward-gap p99 and max,
drops, STOPs and latches per Attempt, emitter gap, every stall dump. Pass: no forwarder loop gap
over 25 ms, and no STOP attributed to a bridge-side stall in the on arm. It also names the stall
(or kills the hypothesis in § 1) and gives the emitter-side delay distribution that decides 4
against 5 committed Knots. The hardware Item with its `## Sitting` section is filed when PS1 lands,
so its commands are the real ones.

### Phase S3: Committed horizon in the planner — COMPLETE 2026-11-29

`FRAME_KNOTS` and `COMMITTED_KNOTS` in `schedule.py` and config, defaults 3 and 3 (bit-identical,
checked with `tools/probes/skill_constants_dump.py`). `WIRE_READ_BASE_KNOTS` follows
`COMMITTED_KNOTS`. Holds and graceful stops seed at the wire horizon (the P3 change, rebased). The
fresh-REST rule at C = 4 is decided and documented. Tests extend the published-Knot contract to
C = 4 for every install kind. I-WIRE-8 lands here. Opus: planner timing.

### Phase S4: FW 56 deep frames — COMPLETE 2026-11-29

One held branch. In order: the wire format and N-Knot playback, behaviour-identical at 3 and 3,
with frames deeper than 3 refused until the next unit; the promotion rule and the Leg guard
reference; twin parity, with the 10 Hz fault task and the encoder-freshness gate added to the twin;
the host pump and emitter building N Knots. The twin stall sweep prints the X table and is
I-STREAM-1's test. The Hand C1 grace (14 ms) has no written derivation: the stale comment is
corrected and the value is not relied on. Opus: firmware.

### Phase S5: FW 56 STOP event and the forwarder hold — COMPLETE 2026-11-29

Firmware: the edge detector in the net task, the event message and port, the stop's final position
computed at entry. Forwarder: events handled before any frame; no frame that fails the resume test
against the reported stop curve is sent; the stopped group is held at its final position, or
withheld when that position is unknown; exhaustion is also predicted locally in case all three
event datagrams are lost. The hold is released only on a confirmed firmware disarm (two disarmed
heartbeats with the node disarmed), so the next arm runs the ordinary arm path with its slew.
Amended 2026-12-05 after bench B1: the forwarder's enable edge also releases every hold and ignores
any stop whose entry precedes it, because the firmware's disarm-edge STOP can land after the
confirmed-disarm cutoff and was otherwise held into the next arm (I-STREAM-2). A
hold ends the Attempt LANE_REFUSED and triggers lane recovery; the recovery disarm dwell is 0.4 s.
Committed Knots are capped at 4 in firmware and config. Built on the held branch
`offline/stall-fw54-int`; one audit pass found and fixed two blocking defects (logbook
2026-11-29-fw54-deep-frames-stop-event-and-forwarder-hold). Opus: firmware and the hold rules.

### Phase S6: Bench B1 — COMPLETE 2026-12-05

Bench Hand, production FW 56 image (never the bench-sysid image on the robot; the bench stroke is
shorter, so the top stop is found first). Item FEAT-73; runbook
`tests/hardware/session_fw54_bench_b1.md` and probe `tools/probes/fw54_bench_stall.py` on the held
branch. A bench-only hook in the forwarder injects delays of 30 to 240 ms at peak-up, slow-top and
down phases, with and without a change to a tentative Knot. Pass: no STOP up to 66 ms at any
phase; no STOP up to 136 ms at peak-up and 140 ms elsewhere with the plan unchanged (the dry run
on the bench stroke predicts the first STOP at 138 ms at peak-up, where the fast upstroke takes the
earlier C1 exhaustion); in every cell no MAX_DEVIATION latch, the hold within 25 ms of the event,
recovery by re-arm with no CLEAR_ERRORS. Record l and the event latency (target under 3 ms).

**Flown 2026-12-05 in three bench Hand Sittings (morning, afternoon, evening re-fly) and passed**
(`logbook/2026-12-05-sitting-debrief.md`, `2026-12-05b-sitting-debrief.md`, `2026-12-05c-sitting-debrief.md`).
The morning flew no cell (the probe stopped streaming inside its arm call; fixed). Afternoon, 71 cells:
no stall STOP up to 120 ms in any phase; first stall STOP at 140 ms (peak-up, down) and 160 ms
(slow-top, plan unchanged), as the twin predicted; no MAX_DEVIATION latch and no Fault; the hold came
within 9.7 ms of its event. The afternoon also found BUG-182 (a stop kept by the forwarder after hold
clear held three re-arms at a stale position); the fix releases every hold at the arm edge, and the
evening re-fly re-armed 68 of 68 cells, released 15 stale stops and moved the Hand in none. FEAT-73 and
BUG-182 are closed. Read plainly against the criteria above: the owner ruled the afternoon a pass although
down / 140 ms / plan unchanged stopped (the text allowed no STOP up to 140 ms there, a one-grid-point
miss). The l and event-latency record is not stated in those entries. Not shown on the bench: a staleness
E-stop (guaranteed only from about 350 ms; the bench cap was 300 ms), and the hold release on the Legs.

### Phase S7: Sitting S2 and close-out

FW 56 on the robot, forwarder and hold on, flown as the robot build `sitting/fw56-robot-r1`
(7-Knot frames, 4 committed). Planned: at least 150 two-ball Attempts. **Changed 2026-12-06** to what
FEAT-78 agreed and the Sitting flew: 150 Throws. Pass: none lost to a STOP, a refused lane or a Hand
MAX_DEVIATION from delivery delay; no Guard latch after any STOP; Catch rate not below baseline.
The original pass line also said "emitter tick CPU under 2 ms": **that has no instrument (neither the
log nor the bag records it) and was not measured**; it is dropped as a gate until an instrument exists.

**Sitting S2 flown 2026-12-06 (sheet 2026-12-06-robot, Item FEAT-78) and passed.** 571 Throws in 28
Attempts (337 in 16 fed Columns Attempts, the rest in rotating Columns). No Attempt ended because of a
delivery delay: LANE_REFUSED 0, Hand MAX_DEVIATION 0, every STOP_EVENT with `latched 0`. The
forwarder's own loop gap was 17.8 ms at most, the worst forward gap 62.5 ms, and the bridge node
stalled 29 times, up to 68 ms, each ridden without reaching the Hand or the Legs. Record in
`logbook/2026-12-06-sitting-debrief.md`.

**What the flight did not show.** The deeper frame's tentative Knots were never needed (the worst
delivery gap, 62.5 ms, is inside what 3-Knot frames already cover). No hold ever formed. No staleness
E-stop occurred. The mid-stroke STOP on the robot was not seen. Those four rest on the bench Sittings
of 2026-12-05 and the twin, not on the robot.

**Owner decision, 2026-12-06.** The stall work merges to main with the stream forwarder ON by default
(the robot launch) and the Setpoint frames left at 3 / 3 Knots (`trajectory_op.frame_knots` and
`committed_knots` stay at their defaults). Reason for the frames: at 7 / 4 human Catch plans only 12
of 17 lobs level against 16 at 3 / 3, so the deeper frame stays off until human Catch is fixed at
that depth. **Reviewed 2026-12-11.** The merge, the defaults flip and the landing `--full` gate are done
(`logbook/2026-12-06-stall-work-lands.md`): full gate (2026-12-06, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, at d0ecbdcf): 12895 passed, 1 failed, 53 skipped, 1 xfailed, then 18 serial passed. The one failure was `tests/sim/test_glossary_avoid_words.py` on a word in `logbook/2026-12-06-sitting-debrief.md`, an entry already on `main`; it was fixed on `main` and merged in.
Dispositions 2026-12-11: BUG-89 closed, FEAT-40 dropped, BUG-58 reframed to the emitter side; the
FEAT-31 disposition is still with the owner. Still open: BUG-185, the phase-end audit, a closing `./run_tests.sh --full` and the archive. Emitter-side lateness moved to PS8.

### Phase S8: Emitter-side lateness

Opened 2026-12-11. Restated Destination (owner): **3,000 two-ball Catches made on the robot with
no Attempt lost to late delivery of the Knot stream, at the bridge or at the emitter**, and a late frame
can no longer latch the Guard. The count: Catches made, across Attempts and Sittings, since the last
Attempt ended by late delivery (2026-12-07 so far); missed Catches and mechanical drops neither count nor
reset it. Emitter-side lateness is inside PWAY-12 (owner, 2026-12-11).

Count on 2026-12-11: 886 Catches in 48 two-ball Attempts since 2026-12-07, against 3,000 (per-Throw CAUGHT lines, launch logs of 2026-12-07 to 2026-12-10).

Flight evidence since the landing (FW 56, forwarder on, frames 3 / 3, `~/.ros/log`):

| Date and launch | Bridge-node stalls ridden (max) | Emitter wake gaps over 45 ms (max) | Lost to delivery |
|---|---|---|---|
| 2026-12-07, launch 1 | 36 (61.2 ms) | 8 (54 ms) | 1 Attempt (rotating Attempt 2, LANE_REFUSED) |
| 2026-12-09 18:58 | 35 (106.5 ms, mid-Attempt) | 2 (51 ms) | 0 |
| 2026-12-09 later launches | 6 and 17 | 2 at 22:35 (50 ms) | 0 |
| 2026-12-10 | 11 (48.0 ms) | none | 0 |

No Hand MAX_DEVIATION latch came from delivery (the 2026-12-07 one was BUG-194). Two Attempts were lost to a late emitter frame: 2026-12-06 15:53
(BUG-184, fixed on main 2026-12-10) and the 2026-12-07 rotating Attempt 2 (wake gap 50 ms, forward gap
79.2 ms, bridge loop gap 6.2 ms, END LANE_REFUSED, recovery in 1.4 s, no Guard latch; BUG-185 covers
the refused hold). Clean since: 48 two-ball Attempts.

**Diagnosis, 2026-12-11 (read-only, logs of 2026-12-06 to 2026-12-09): the fallback side.** The
emitter is its own thread (`trajectory_emitter`) on a 25 ms grid at ordinary priority. All 17 warnings
sit at 46 to 54 ms, so the time is lost inside the tick, after the wake. About two thirds of the gaps
(10 or 11 of 16 outside start-up) fall in the 1 Hz GC-probe window, where `get_freeze_count` holds the
GIL (chance 1 in 5), but both Attempt-ending events fall outside it, at the end of a `check_segment`
call. Ruled out: a callback blocking the tick, GC pauses, a box-wide freeze (1 of 17 gaps matches a bridge
stall). Undetermined for the two lost Attempts: GIL contention in the executor, OS preemption.

**Owner decisions on the result:** (1) design the move of the emitter out of `trajectory_node` into its
own process (§ 6 item 3); design first, the owner reviews before any build. (2) Add per-tick timing and
the stall watchdog to `trajectory_node`, a separate small change. (3) Drop `get_freeze_count` from the
1 Hz probe, a separate small change. IDEA-35 (per-goal frame depth) is the cover meanwhile. Open with
this phase: BUG-185. Record: `logbook/2026-12-11-pway-12-review-destination-restated.md`.

**The move is planned in `plans/active/emitter-process.md`** (direction approved 2026-12-11, phases PE0 to PE4,
flags default off); its Phase E0 carries decisions (2) and (3) above. This phase keeps the diagnosis and the count.

## 6. Open questions

1. **Leg guard reference (I-FW-21): decided 2026-11-29.** Built as a lagged reference: the first
   Knot while spans 0 and 1 play, then the start Knot of the previous span. It is identical to
   FW 53 for every 3-Knot frame, does not false-trip below about 12.5 rev/s (the Leg velocity limit
   is 12.0), and trips a stuck Leg under a plan walking away at 126 ms. The design wording (the
   start Knot of the span being played) was not used: it would have loosened the guard by about
   0.1 rev at 4 rev/s during a late successor.
2. **Suites during a Sitting.** The evidence does not show box load causing these stalls. A rule is
   still cheap: no session runs a suite while `live_session` reports a Sitting.
3. **Emitter-side delays.** If PS2 shows delays in `trajectory_node` above about 50 ms, the choices
   are 5 committed Knots or moving the emitter into the stream process. Not designed here. PS2 never measured this; the logs show
   emitter wake gaps over 45 ms and two lost Attempts. PS8 holds the diagnosis and the fallback.
4. **Accepted steps today.** FW 53 accepts a spliced successor inside the grace window with a small
   step. FW 56 keeps that and counts it; PS7 reports the count.
5. **Fresh REST against the resume tolerance: accepted as a residual (owner, 2026-11-29).** An
   un-rebased fresh REST may rewrite rest Knots already published by up to 0.0506 rev at 3
   committed Knots and 0.0689 rev at 4 (envelope; measured 0.035 and 0.046), against the firmware
   0.05 rev resume tolerance. Inside the committed window the successor is accepted regardless.
   Past it (a frame over 95 ms late during a fresh REST) the firmware may stop a Hand that is at
   rest and the forwarder holds: an Attempt ends LANE_REFUSED, with no Guard latch. Stated in the
   I-WIRE-8 row and pinned by tests on the held branch. **Restated 2026-12-06 (owner): the residual stays accepted, at the measured size.** On the robot
   (FW 56, 4 committed Knots) the Catch to fresh-origin REST handover, installed while the Hand
   still moves, stepped the Hand position by up to 0.226 rev (7.4 mm) with a 5 rev/s velocity step;
   the FW 53 baseline showed 0.148 rev and 30 rev/s. The 0.0689 rev envelope above appears to cover a REST
   installed with the Hand at rest, not this case (not verified). Consequence unchanged: a frame
   over about 95 ms late in that window ends the Attempt LANE_REFUSED with no Guard latch; none in
   571 Throws (worst gap 62.5 ms). The step at 3 committed Knots on FW 56 is unmeasured. If
   LANE_REFUSED ends with this signature appear, the follow-up is a planner change so the handover
   never rewrites published Knots; widening the firmware tolerance stays rejected.**
   **Second flight, 2026-12-06 (sheet 2026-12-06-robot-2, main as landed, 3-Knot frames, forwarder
   on):** 411 fed Columns Throws and 156 rotating, forwarder loop gap max 6.1 ms, 0 forwarder stalls,
   43 bridge-node stalls up to 64 ms ridden. One LANE_REFUSED (rotating Attempt 3, 15:53:49), and it
   is not this signature: the emitter skipped a tick and its step backstop compared frames 50 ms
   apart against a 25 ms bound (BUG-184), froze the Hand mid-Throw, and the forwarder's first hold
   was refused by the firmware (BUG-185, the first forwarder hold to form on the robot). The bridge
   delivered on time; the late frame was the emitter's. Option A stands; the step at 3 committed Knots stays unmeasured.
6. **Stops from the end of the grace window: BUG-166.** Pre-existing on FW 53; not in this plan.
7. **The Hand lane across a deliberate stop.** A hold or graceful stop publishes frames without the
   Hand lane, so a Hand that is mid-stroke plays its last frame out and then stops at cover
   exhaustion. The twin shows the same Hand frames before and after the stop-seed change. Two
   things are unchecked: whether the real firmware decays or stops there in scheduled mode, and
   that on FW 56 the STOP event then starts a forwarder hold on a stop the host asked for. Read
   both at the PS7 dress rehearsal.
8. **The bench launch.** trajectory_node binds :5557 in every mode, so the bench probe could not
   run beside it. The held branch adds the launch argument bench_stream_probe (bench only: it
   starts neither trajectory_node nor skill_node) and the probe refuses if the port is taken.
9. **The held branch is on origin** as offline/stall-fw54-int since 2026-11-29, brought up to main
   (FW 55) as offline/stall-fw56-int on 2026-12-03. It merges into main only with the FW 56 flash:
   main's host expects FW 55 and a mismatched pair has no heartbeat.
   The merge landed 2026-12-06. The four origin branches offline/stall-fw54-int, offline/stall-fw56-int,
   -r2 and -r3 were deleted 2026-12-11 (all fully merged into main). Three of the four sitting/fw56-* origin branches went the same day;
   sitting/fw56-bench-r2 is still on origin (its probe commits are on main as b63044f0 and 2ca9252c).

## 7. What this plan does not do

BUG-160 (Feed bias trim), BUG-78 (25 mm Catch authority) and BUG-161 (re-aim fix) are owned
elsewhere. The Hand and Leg guard thresholds, the grace values and SETPOINT_STALE do not change.
