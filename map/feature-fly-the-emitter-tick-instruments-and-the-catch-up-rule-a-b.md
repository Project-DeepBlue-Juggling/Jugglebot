---
id: FEAT-79
kind: feature
title: Fly the emitter tick instruments and the catch-up rule A/B (emit_catch_up off against on)
status: inbox
created: '2026-12-11'
updated: '2026-12-12T10:04:25Z'
owners: []
priority: high
effort: s
hardware: robot
owner: hands
radius: subsystem
area: skill-stack
blocked_by:
- feature-bench-hand-a-late-setpoint-frame-followed-at-once-by-its
links:
- plans/active/emitter-process.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-12'
night_skip_note: Its Sitting section is ready on branch offline/emit-catch-up; it flies after FEAT-80's bench-hand pass.
---

Plan `plans/active/emitter-process.md`, Phase E0 (the plan's Sitting gate; decision 4 follows it). Two lost Attempts of 2026-12-06 and 2026-12-07 were late frames from the emitter thread in `trajectory_node`, and the logs cannot say what held the tick. 

The branch `offline/emit-catch-up` (it contains `offline/emitter-tick-instruments`) adds per-tick timing with scheduler counters, an emitter stall watchdog that dumps thread stacks, a GC probe that no longer reads the freeze count each second, and the catch-up overrun rule behind `emit_catch_up` (default false). 

On the FW 56 twin the rule gave 26 STOPs against 65 for skipping, with no cell worse; it cannot help a delay before the send. Nothing has flown.

Dress rehearsal first (CLAUDE.md rule): with the robot unpowered, launch on the loaded Jetson (bag recording, GUI up) with `emit_catch_up:=false`, then `emit_catch_up:=true`, and confirm the node starts, the `stall watchdog on: timeout 30 ms` line appears and `EMIT_SLOW_TICK` lines can be read. If either launch fails, nothing flies.

After this Sitting the owner takes the decision gate of plan section 2, decision 4: if the gaps turn out to be the GC probe and vanish, whether to stop before Phase E1. No answer is pre-judged.

Open question for the owner's physical judgement: in arm B two frames can reach the Hand back to back in the middle of a Throw (identical committed Knots, no step on the twin, unproven on hardware). If the Hand sounds or looks rougher in arm B, say so; that is load-bearing.

## Sitting

- setup: level, armed, bb-fed
- why: The tick instruments say whether each emitter wake gap over 45 ms is OS preemption or a GIL or lock wait, and the A/B shows whether the catch-up rule turns a late tick into a late frame without a STOP, a step or a refusal on the real Hand.
- do:
  - Rebuild first: `cd ros_ws && colcon build --packages-select jugglebot` on the branch `offline/emit-catch-up` (no interface change; the node and launch file are installed copies).
  - Arm A: launch with `emit_catch_up:=false`, the instruments and `emitter_stall_watchdog` at their defaults (on, 0.03 s). Fly fed Columns and rotating Columns for at least 15 minutes of two-ball Attempt time.
  - Arm B: relaunch with `emit_catch_up:=true`, everything else the same, the same Patterns, at least 15 minutes of two-ball Attempt time.
  - Note the time of any Attempt that ends LANE_REFUSED or on a Hand MAX_DEVIATION, and what else was open on the box.
- pass: no Attempt in arm B is lost to late delivery of the Knot stream; arm B shows no step, STOP or refusal that arm A would not also give; every `emitter wake gap` WARN over 45 ms carries its tick-window fields or a stall dump, so each is classed as preemption (lost time near `run_delay`) or a GIL or lock wait (`run_delay` near zero); and the instruments cause no new emitter gap: arm A's gap count per minute stays near the earlier rates (8 in launch 1 of 2026-12-07, 2 and 2 on 2026-12-09).
- record: per arm, from `~/.ros/log/<run dir>/launch.log`: `grep -c "emitter wake gap"` and the tick-window fields of each; every `grep "EMIT_SLOW_TICK"` line (`run_delay_tick_ms`, `vcs_tick`, `ics_tick`); every `temp/logs/stall_trajectory_node_*.txt` dump; arm B only, `grep -c "emitter caught up"` and those lines; `grep "firmware STOP_EVENT"`; `grep "LANE_REFUSED"`; `grep "stream forwarder is HOLDING"`; the largest `forward gap` in the launch log; Catches made per arm (`grep -c CAUGHT`).
- branch: offline/emit-catch-up
- minutes: 55

## Progress

- 2026-12-11: Owner 2026-12-11: the catch-up arm flies on the bench Hand first (FEAT-80), then this Sitting.
- 2026-12-12: FEAT-80 passed on the bench Hand 2026-12-12, so this Item is clear to fly. Open owner question: fly offline/emit-catch-up as written here, or offline/emitter-core (the same rule plus the EmitterCore extraction and the exact apply-time check, gated 2026-12-12, unflown).
- 2026-12-12: Owner decided 2026-12-12: fly offline/emit-catch-up first, as this Item is written; offline/emitter-core (EmitterCore extraction and the exact apply-time check, gated 2026-12-12, unflown) follows as its own flight afterwards. FEAT-80 passed the same day, so the block on this Item is gone.
