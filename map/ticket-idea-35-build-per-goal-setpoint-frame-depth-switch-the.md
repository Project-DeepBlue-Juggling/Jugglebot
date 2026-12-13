---
id: TKT-128
kind: ticket
title: 'IDEA-35: build per-goal Setpoint frame depth, switch the config by Sitting day, or leave it behind the emitter move?'
status: complete
created: '2026-12-12'
updated: '2026-12-13T00:40:35Z'
owners: []
priority: low
effort: xs
hardware: none
owner: decision
radius: local
area: skill-stack
blocked_by: []
links: []
parent: idea-per-goal-setpoint-frame-depth-7-knots-4-committed-for
type: question
---

IDEA-35 proposes 7-Knot frames with 4 committed for Columns while human Catch stays at 3 / 3, as cover for late emitter frames until the emitter leaves `trajectory_node`. The Night Shift read the code on 2026-12-12: the firmware already takes a depth per frame, but the host reads one depth from config at import (planner, emitter, bridge monitors), so per-goal depth is host work plus an untested depth change at a REST.

## Options

- A. Build per-goal depth (effort m to l, a twin test of the handover, then a bench-hand and a robot Sitting; held at (f) for a day Session because it touches config and INVARIANTS.md). Unblocks: the Night Shift writes the twin handover test and the plumbing on a held branch.
- B. No code: switch the config to 7/4 for Columns-only Sittings and back to 3/3 for human Catch days. Unblocks: a Sitting sheet step for the switch; nothing for the night.
- C. Leave it as backlog: the emitter move (plans/active/emitter-process.md) is the cure and the catch-up rule (FEAT-80, then FEAT-79) is the cover already built. Unblocks: the idea is closed as low priority.

## Recommendation

C. Two Attempts in 48 were lost to emitter lateness since 2026-12-07, and the catch-up rule flies first; A spends a Sitting on a cover the move retires. B is the cheap hedge if a Columns record needs it before then.

## Answer

Agreed. Go with C.
