---
id: IDEA-35
kind: idea
title: 'Per-goal Setpoint frame depth: 7 Knots / 4 committed for Columns, 3 / 3 for human Catch'
status: backlog
created: '2026-12-11'
updated: '2026-12-14T15:51:05Z'
owners: []
priority: low
effort: s
hardware: robot
owner: decision
radius: subsystem
area: skill-stack
blocked_by: []
links: []
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
night_skip: input-decision
night_skip_on: '2026-12-12'
night_skip_note: On A, builds the twin handover test and the plumbing on a held branch; on B or C, records the choice and closes or parks the idea.
night_skip_input: Choose A (build per-goal frame depth), B (switch config by Sitting day) or C (leave it behind the emitter move), in its question ticket.
---

Per-goal Setpoint frame depth: the Columns goal flies 7-Knot frames with 4 committed, the human Catch goal stays at 3 / 3.

## Why

- The two Attempts lost to a late emitter frame had forward gaps of 70.6 ms (2026-12-06, a step backstop false trip, BUG-184, fixed) and 79.2 ms (2026-12-07), so the frames were about 46 and 54 ms late.
- The plan's twin figures for the no-STOP delay are 38 to 46 ms at 3 Knots and 68 ms at 4 committed Knots. On those figures 4 committed Knots would cover the 2026-12-07 delay. That is unproven on the robot, and deeper frames would not have stopped the backstop trip.
- 7 / 4 is off on main because human Catch plans only 12 of 17 lobs level at that depth, against 16 at 3 / 3.

## Unknown

- Whether the firmware and the planner accept a depth change between goals.
- The Catch to REST handover step is larger at 4 committed Knots (0.226 rev measured).

## Status

Cover while the emitter move is designed (PWAY-12, plan step PS8).

## Options (2026-12-12)

Night Shift reading of the code (offline, nothing built):

- The wire already allows a depth per frame: every Setpoint carries `frame_knots` in [3, 7] and FW 56 refuses only a declaration over 4 committed Knots (I-FW-20), so no reflash is needed.
- The host does not: the depth is one config value (`trajectory_op.frame_knots` / `committed_knots`), read at import by the planner (`motion/skills/schedule.py` `COMMITTED_KNOTS`, which sets `WIRE_READ_BASE_KNOTS` and the fresh-REST bound), the emitter (`motion/trajectory/emitter.py`, already per instance) and the bridge monitors (`teensy_link/frame_depth.py`, `gap_monitor.py`, `stop_record.py`).
- A change between consecutive frames at a REST is untested, on the twin and on the board.

- A. Build per-goal depth: thread a goal's depth through the schedule and switch the emitter only at a rest-terminal REST; a twin test of the 3/3 to 7/4 handover first, then a bench-hand and a robot Sitting. Effort m to l, touches `config/` and `INVARIANTS.md` (held at (f) for a day Session).
- B. No code: fly 7/4 for Columns-only Sittings by a config edit and relaunch, 3/3 on human Catch days. Effort xs per switch, but a rebuild each time and one depth per launch.
- C. Leave it: the emitter move (`plans/active/emitter-process.md`) is the cure, and the catch-up rule (FEAT-80 then FEAT-79) is the cover already built; keep this idea as backlog.

Recommendation: C. Two Attempts in 48 were lost to emitter lateness since 2026-12-07, the catch-up rule is built and about to fly, and A spends a Sitting on a cover the emitter move retires. B is the cheap hedge if a Columns record attempt needs it before then.

## Progress

- 2026-12-15: Owner chose C in TKT-128 (2026-12-13): leave it behind the emitter move (plans/active/emitter-process.md); kept as backlog, low priority.
