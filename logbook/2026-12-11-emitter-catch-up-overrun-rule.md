---
title: "Emitter catch-up overrun rule behind emit_catch_up (default off): an overrunning tick sends the newest overdue grid frame at once instead of skipping it; twin check M4 passes (STOPs 26 vs 65, no cell worse than skip)"
type: feature
date: 2026-12-11
status: complete
phase: "emitter process, Phase E0"
related_plan: emitter-process.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/emit_tick_instruments.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - tools/probes/stall_chain_probe.py
  - tests/ros/test_emit_catch_up.py
  - tests/firmware/test_emit_catch_up_m4.py
  - logbook/2026-12-11-emitter-catch-up-overrun-rule.md
  - logbook/INDEX.md
---

# Emitter catch-up overrun rule (Phase E0, owner decision 3)

**Why.** When an emitter tick overruns the next 25 ms grid instant, `_emitter_loop` skips to the next instant still ahead, so a 20-45 ms delay inside a tick becomes a MISSING frame and the successor's stamp is a Knot further on. The 2026-12-07 662.2 loss is the case: the successor stamped +75 ms reached the forwarder past its exhaustion prediction and was withheld; the Hand STOPped mid-Throw. The plan (emitter-process.md § 2 decision 3, § 6 M4, § 7 Phase E0) asks for a catch-up rule behind a flag, decided by a twin check.

## Discussion

**The chain with catch-up on, one overrun walked through** (3 Knots, 3 committed, emit lead 0, so frame k is stamped t_k and carries Knots t_k, t_k+25, t_k+50).

- *Emitter.* Tick t_k sends, then something holds it to t_k+D. With catch-up the loop runs floor(now) = the newest grid instant that has arrived, at once, stamped on its own grid time; then it sleeps to the next instant as usual. `_emit_claimed_t_k` stays t_k during the stall and becomes the caught-up instant when that tick claims under `_plan_lock`.
- *Wire horizon and stop seeding.* `_wire_horizon` already floors `t_next` at ceil(now) - dt, and the caught-up instant floor(end) is at least that for any install made during the stall (floor(x) >= ceil(x) - dt for a later x), and at least claimed + dt. So no frame goes out for a grid instant a seeded hold or graceful stop treated as already on the wire; the caught-up frame is exactly the "overdue tick (woken late, not yet run)" the docstring describes, and it samples the StreamHandoff (record before h, stop from h).
- *Splice fence.* `_reply_outran_wire` counts the wire read from the WALL clock, not the emitter's claim. Catch-up never sends ahead of the wall clock, so the fence stays conservative by the same Knot it is today. A Splice installed during the stall is honoured because frames are built at send time from the installed plan; no frame is queued.
- *Step backstop (BUG-184 time base).* The caught-up frame is one Knot after the last shipped frame (`_emit_step_knots` = 1); the next one is one Knot after it. Catch-up never widens the bound. After a long stall the multiplier is capped as before.
- *:5557 and the newest-only drain.* When the delay was BEFORE the send, the tick's own late frame and the caught-up one leave back to back. If both are queued at one drain the older is dropped; that loses nothing, because the newer frame carries every Knot the older one still had to play (all three committed, and committed Knots are never rewritten, I-WIRE-8). So emitting all overdue frames in order is equivalent to emitting only the newest, and the simpler rule was chosen.
- *Pump step gate.* Its budget is the rate times max(elapsed, one Knot). A caught-up frame is one Knot from its predecessor, so it passes whenever the plan does. Skip's successor is two Knots on; after a late frame it can arrive inside one Knot's floor and be refused (found below).
- *Forwarder.* R2 tests any frame that reaches it after (C1 decision - 5 ms) = playing stamp + 59 ms against the predicted stop, withholds a discontinuous one and starts a hold. Under skip a post-send overrun of 25-50 ms leaves the successor at +51 ms: inside, with 8 ms of margin left for any further delay. Under catch-up the caught-up frame (stamp +25) arrives at D + 1 ms and resets the margin to 33 ms. A late frame is still withheld past the line: catch-up does not change that rule, it sends earlier.
- *Firmware.* The caught-up frame's committed Knots equal the playing frame's, so the promotion is on the same cubic (the twin counts no stepping promotion in any cell).

**What catch-up cannot fix.** A delay BEFORE the send makes the tick's own frame late; both rules send it at the same instant, so the outcome is decided before the overrun rule runs (reading 1 of 662.2: one tick blocked about 33-45 ms before its send).

**Failure modes catch-up could add, and the single place that prevents each** (all in `_catch_up_deadline` unless named):
- *A not-yet-due frame (BUG-110):* the target is floor(now), never ahead.
- *Double emission or a backward stamp:* the target is at least `next_deadline` (last t_k + dt).
- *Unbounded burst after a long stall:* only the NEWEST overdue instant is sent, the rest dropped. At most two frames leave back to back (a late own frame plus one caught-up frame), and a caught-up frame is less than one Knot late.
- *A frame for an instant the wire horizon already claimed:* the floor target never precedes `_wire_horizon`'s `ceil(now) - dt` floor (above).
- *A stale frame after a Splice:* frames are built at send time (`_emit_once` samples the installed plan under `_plan_lock`); nothing is pre-built.
- *Hidden overruns:* catch-up shortens the wake gap it fixes, so a WARN `emitter caught up N overdue grid frame(s)` prints whenever the count moved, and the instruments count catch-ups in the window. A caught-up tick's lateness is reported, never as a clean tick.

**The bound.** At most one overdue frame per overrun, then the loop is on the grid again. A longer catch-up buys nothing: the older frames' Knots are carried by the newest one, and a 3-Knot frame later than about 59 ms is withheld by the forwarder anyway.

**Ruled out / considered.** Emitting every overdue frame in order: equivalent through the drain and 3-Knot frames, and a burst. Changing the forwarder's prediction margin: not this unit, and a widened firmware tolerance is ruled out by the owner.

**Pre-registered criterion (M4), and how it was encoded.** Catch-up passes if it is never bad (STOP, refusal, forwarder withhold or hold, pump refusal) where the delay is at or under X(phase, lane); STOPs strictly less often than skip overall; and in no cell is worse than skip. Worse means bad where skip is not, more stepping promotions, or a step reaching the lane beyond the pump gate's rate. The probe's first encoding also counted pump REFUSALS in cells both rules lose. Five such cells exist, all Legs at peak up: two compound cells (post 40/45 + 25 ms) and pre 50/55/60 with both frames forwarded. They were narrowed out because a refused frame never reaches the Legs (the gate holding), and the brief's "worse" names steps at the Hand or Legs. They are listed in the verdict's NOTE.

## What changed

- `trajectory_node.py`: `_floor_to_grid`, `_catch_up_deadline`; node parameter `emit_catch_up` (default false); the overrun branch runs the newest overdue instant at once when on (flag off: unchanged, the same `perf_counter` reads); `_emit_catch_ups` counter and the status WARN.
- `emit_tick_instruments.py`: window slot `W_CATCHUP`, `catch_up()`, `catch-ups N` appended to the window text only when non-zero.
- `jugglebot_launch.py`: launch argument `emit_catch_up` default `false`, passed to `trajectory_node`.
- `tools/probes/stall_chain_probe.py`: `run_closed_loop` takes `group` (Legs or Hand), an explicit `emitter_events` schedule and an optional pump step gate. New: `emitter_schedule` (both overrun rules, delay before or after the send, a second delay for the 662.2 replay), `run_m4_cell`, `m4_x`, `m4_verdict` and `--m4`.

## M4 result (twin + forwarder hold logic + pump gate, 3/3 Knots)

`python tools/probes/stall_chain_probe.py --m4` (2026-12-11): **M4 VERDICT: PASS**. STOPs: catch-up 26 vs skip 65 (138 cells each, the catch-up pair in one drain); with the pair forwarded as two frames the before-send cells give the same verdict; no cell worse than skip. CSV: `temp/probes/emit_catch_up_m4_20261211_130121.csv`. X (closed loop, ms): Hand 31 peak up, 44 top slow, 37 down; Legs 47 at all three (the twin alone gives 38-46; the forwarder's 5 ms early prediction costs the rest).

| cell | skip | catch-up |
|---|---|---|
| after-send overrun 20-50 ms, all phases, both lanes | clean | clean |
| after-send overrun 55 ms, all | STOP (Hand C1/C2, Legs C2) | clean |
| after-send overrun 60 ms | STOP | clean except Hand peak up (C1, the caught-up frame lands at 61 > 59 ms) |
| before-send 20 ms | clean | clean |
| before-send 30-45 ms, Legs peak up | pump refuses the 2-Knot successor, STOP | clean |
| before-send 40-60 ms, Hand | STOP | STOP (identical: the own frame is late) |
| 662.2 replay: overrun 30-45 + next send 8.5 ms late, Hand peak up | C1 STOP, withheld | clean |
| same, next send 15 ms late, Hand peak up/down | STOP | clean |
| same, next send 25 ms late, all phases, both lanes | STOP | clean, except Legs peak up after 40/45 ms (STOP for both rules; catch-up also has one pump refusal) |

## Verification

- `pytest tests/ros/test_emit_catch_up.py tests/ros/test_trajectory_node_instruments.py tests/motion/test_emit_tick_instruments.py -q` (2026-12-11): 31 passed.
- `pytest tests/firmware/test_emit_catch_up_m4.py tests/firmware/test_stall_stop_guard_chain.py -q` (2026-12-11): 19 passed.
- Gate: see the commit message.

**Not verified.** No robot, no native firmware build for the M4 cells (twin only; the native back end replays transport stalls, not these schedules); the real :5557 drain timing of a back-to-back pair (both outcomes were modelled); the Legs' MAX_DEVIATION guard (not in the twin); emit lead 1 and deeper frames (7/4, not flown). The owner's physical judgement is needed on two frames reaching the Hand back to back mid-Throw (identical committed Knots, no stepping promotion on the twin).
