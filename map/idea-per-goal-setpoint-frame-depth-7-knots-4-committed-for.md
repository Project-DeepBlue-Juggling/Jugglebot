---
id: IDEA-35
kind: idea
title: 'Per-goal Setpoint frame depth: 7 Knots / 4 committed for Columns, 3 / 3 for human Catch'
status: inbox
created: '2026-12-11'
updated: '2026-12-11T00:44:23Z'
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
